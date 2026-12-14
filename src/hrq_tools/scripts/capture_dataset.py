#!/usr/bin/env python3
"""Capture a labelled hazard dataset from the simulation (BR-12, D-039).

For every object layout it writes a temporary world, runs Gazebo headless, moves a camera with
the robot's view from pose to pose, and saves the colour images with YOLO labels computed from
each hazard's mesh and pose and the depth image. hrq_worlds is only read. A plain command-line
tool, not a ROS node (D-028).
Usage:
  ros2 run hrq_tools capture_dataset.py --worlds-dir src/hrq_worlds
  --robot-profile <robot>.yaml --out ~/hrq_data/datasets/<name>
  [--config <capture_dataset.yaml>] [--images N]   N images per layout, for a quick trial
  [--check-labels]   check an existing dataset's labels instead of capturing

Exit code 0 = done; 1 = failed. Refuses to write into a folder that isn't empty.
"""

import argparse
import json
import os
import signal
import sys

from ament_index_python.packages import get_package_share_directory
from hrq_tools.capture import (apply_light, CaptureError, Ground, mount_from_profile,
                               quaternion, sample_light, sample_view)
from hrq_tools.labelling import (box_iou, Camera, difference_box, label_object, LabelRules,
                                 parse_yolo_line, surface_points, Verdict, yolo_line)
from hrq_tools.object_layout import (generate_objects, keep_out_polygons, load_layout,
                                     mesh_scale, objects_block, read_yaml)
from hrq_tools.objects import placed_points
from hrq_tools.sim_camera import SimCamera, SimError
from hrq_tools.terrain_model import replace_objects_block
import numpy as np
from PIL import Image
import yaml

DEMO = 'demo'


def config_path(name: str) -> str:
    """Return the installed config file hrq_tools/config/<name>."""
    return os.path.join(get_package_share_directory('hrq_tools'), 'config', name)


class Capture:
    """Everything read from the configuration, shared by the capture and the label check."""

    def __init__(self, args: argparse.Namespace) -> None:
        self.out = os.path.abspath(os.path.expanduser(args.out))
        self.worlds_dir = os.path.abspath(args.worlds_dir)
        self.cfg = read_yaml(args.config or config_path('capture_dataset.yaml'))
        self.build = read_yaml(config_path('build_objects.yaml'))
        self.layout_spec = read_yaml(config_path('layout_objects.yaml'))
        profile = read_yaml(args.robot_profile)
        self.mount = mount_from_profile(profile)
        cam = profile['camera']
        self.camera = Camera(int(cam['width']), int(cam['height']), float(cam['horizontal_fov']))
        self.names = [n for n, spec in self.build['classes'].items() if spec['hazard']]
        self.rules = LabelRules(**{k: float(v) for k, v in self.cfg['labels'].items()
                                   if k != 'surface_points'})
        for split, spec in self.cfg['splits'].items():
            seeds = spec['layouts']
            if split != 'test' and (DEMO in seeds or self.layout_spec['seed'] in seeds):
                raise CaptureError(f'the demo layout may not be in the {split} split (D-039)')
            if args.images:
                spec['images'] = args.images

    def layout(self, which):
        """Return the placed layout: the demo one, or generated from a seed."""
        objects = None if which == DEMO else generate_objects(
            self.worlds_dir, {**self.layout_spec, 'seed': which}, self.build)
        layout = load_layout(self.worlds_dir, self.build, objects)
        if layout.errors:
            raise CaptureError(f'layout {which}: ' + '; '.join(layout.errors))
        return layout

    def write_world(self, name: str, layout, light, with_objects: bool = True) -> str:
        """Write a temporary world file and return its path."""
        with open(layout.world_path, encoding='utf-8') as handle:
            text = handle.read()
        text = replace_objects_block(
            text, objects_block(layout, self.build) if with_objects else '')
        if light:
            text = apply_light(text, light)
        os.makedirs(os.path.join(self.out, 'worlds'), exist_ok=True)
        path = os.path.join(self.out, 'worlds', f'{name}.sdf')
        with open(path, 'w', encoding='utf-8') as handle:
            handle.write(text)
        return path

    def simulate(self, world_path: str) -> SimCamera:
        """Start Gazebo with a world file."""
        c = self.cfg['camera']
        return SimCamera(world_path, self.build['world'], os.path.join(self.worlds_dir, 'models'),
                         self.camera, (float(c['near_m']), float(c['far_m'])),
                         float(c['rate_hz']), int(c['settle_frames']), float(c['timeout_s']),
                         world_path[:-4] + '.log')

    def ground(self, layout) -> Ground:
        """Return where the camera may stand in a layout."""
        c = self.cfg['clearance']
        obstacles = [(o['x'], o['y'], float(c['object_m'])) for o in layout.objects]
        obstacles += [(x, y, float(c['rock_m'])) for x, y in layout.site.rocks]
        return Ground(layout.site.terrain, layout.site.offset, obstacles,
                      keep_out_polygons(self.worlds_dir, self.build, float(c['embankment_m'])),
                      float(c['edge_m']))

    def hazard_points(self, layout, rng):
        """Return {id: (class, surface points in the world)} of the hazards."""
        count = int(self.cfg['labels']['surface_points'])
        result = {}
        for obj, placed in zip(layout.objects, layout.placed):
            if not obj['is_hazard']:
                continue
            (mesh,) = layout.class_meshes[obj['class']].values()
            points = surface_points(mesh.vertices, mesh.faces, count, rng)
            scale = mesh_scale(obj, self.build['classes'][obj['class']])
            result[obj['id']] = (obj['class'], placed_points(placed, points * scale))
        return result

    def capture_layout(self, split: str, which, images: int, manifest) -> None:
        """Capture one layout's images into a split."""
        seed = [int(self.cfg['sampling_seed']), 0 if which == DEMO else int(which)]
        rng = np.random.default_rng(seed)
        layout, name = self.layout(which), f'{split}_{which}'
        light = None if which == DEMO else sample_light(self.cfg['light'], rng)
        hazards, ground = self.hazard_points(layout, rng), self.ground(layout)
        kept = discarded = 0
        for kind in ('images', 'labels'):
            os.makedirs(os.path.join(self.out, kind, split), exist_ok=True)
        with self.simulate(self.write_world(name, layout, light)) as sim:
            while kept < images:
                view = sample_view(ground, self.mount, layout.objects, self.cfg['views'], rng,
                                   layout.site.rocks)
                turn = quaternion(view.rotation)
                rgb, depth = sim.capture(view.position, turn)
                labels = {oid: (cls, label_object(points, view.position, view.rotation,
                                                  self.camera, depth, self.rules))
                          for oid, (cls, points) in hazards.items()}
                if any(lab.verdict is Verdict.AMBIGUOUS for _, lab in labels.values()):
                    discarded += 1
                    if discarded > self.cfg['max_discard_ratio'] * images:
                        raise CaptureError(f'{name}: {discarded} images dropped for {kept} kept')
                    continue
                found = [(oid, cls, lab) for oid, (cls, lab) in labels.items()
                         if lab.verdict is Verdict.LABEL]
                stem = f'{name}_{kept:04d}'
                Image.fromarray(rgb).save(os.path.join(self.out, 'images', split, stem + '.jpg'),
                                          quality=int(self.cfg['jpeg_quality']))
                with open(os.path.join(self.out, 'labels', split, stem + '.txt'), 'w',
                          encoding='utf-8') as handle:
                    handle.writelines(yolo_line(self.names.index(cls), lab.box, self.camera)
                                      + '\n' for _, cls, lab in found)
                manifest.write(json.dumps({
                    'image': f'{split}/{stem}', 'split': split, 'layout': which, 'light': light,
                    'target': view.target, 'position': [round(float(v), 5) for v in view.position],
                    'quaternion': [round(v, 7) for v in turn],
                    'labels': [{'id': oid, 'class': cls, 'box': lab.box,
                                'distance_m': round(lab.distance_m, 2),
                                'visible_share': round(lab.visible_share, 2)}
                               for oid, cls, lab in found]}) + '\n')
                kept += 1
        print(f'{name}: {kept} images kept, {discarded} dropped (a hazard too small or too '
              'hidden to label)', flush=True)

    def capture(self) -> None:
        """Capture every split."""
        if os.path.isdir(self.out) and os.listdir(self.out):
            raise CaptureError(f'{self.out} is not empty: choose another folder')
        os.makedirs(self.out, exist_ok=True)
        with open(os.path.join(self.out, 'data.yaml'), 'w', encoding='utf-8') as handle:
            yaml.safe_dump({'path': self.out, **{s: f'images/{s}' for s in self.cfg['splits']},
                            'names': dict(enumerate(self.names))}, handle, sort_keys=False)
        with open(os.path.join(self.out, 'manifest.jsonl'), 'w', encoding='utf-8') as manifest:
            for split, spec in self.cfg['splits'].items():
                for which in spec['layouts']:
                    self.capture_layout(split, which, int(spec['images']), manifest)
                    manifest.flush()

    def check_labels(self) -> bool:
        """Compare saved labels with where the objects really change the depth image."""
        c = self.cfg['label_check']
        with open(os.path.join(self.out, 'manifest.jsonl'), encoding='utf-8') as handle:
            entries = [e for e in map(json.loads, handle) if e['labels']]
        rng = np.random.default_rng(int(self.cfg['sampling_seed']))
        layouts = [spec['layouts'][-1] for spec in self.cfg['splits'].values()]
        results = []
        for which in layouts:
            mine = [e for e in entries if e['layout'] == which]
            count = min(len(mine), int(c['images']) // len(layouts))
            if not count:
                raise CaptureError(f'no labelled images of layout {which} in {self.out}')
            picked = [mine[i] for i in rng.choice(len(mine), count, replace=False)]
            layout, depths = self.layout(which), []
            for with_objects in (True, False):
                name = f'check_{which}_{"with" if with_objects else "without"}'
                path = self.write_world(name, layout, picked[0]['light'], with_objects)
                with self.simulate(path) as sim:
                    depths.append([sim.capture(e['position'], e['quaternion'])[1]
                                   for e in picked])
            for entry, with_objects, without in zip(picked, *depths):
                with open(os.path.join(self.out, 'labels', entry['image'] + '.txt'),
                          encoding='utf-8') as handle:
                    boxes = [parse_yolo_line(line, self.camera)[1] for line in handle]
                for box, label in zip(boxes, entry['labels']):
                    truth = difference_box(with_objects, without, box, int(c['margin_px']),
                                           float(c['min_change_m']),
                                           float(c['min_change_share']))
                    results.append({'image': entry['image'], 'id': label['id'],
                                    'class': label['class'], 'label': box, 'depth_box': truth,
                                    'iou': round(box_iou(box, truth), 3) if truth else 0.0})
        mean = float(np.mean([r['iou'] for r in results]))
        passed = mean >= float(c['min_mean_iou'])
        with open(os.path.join(self.out, 'label_check.json'), 'w', encoding='utf-8') as handle:
            json.dump({'mean_iou': round(mean, 3), 'passed': passed, 'boxes': results}, handle,
                      indent=1)
        worst = sorted(results, key=lambda r: r['iou'])[:5]
        print(f'{"PASS" if passed else "FAIL"}: {len(results)} labels overlap the depth change '
              f'by {100 * mean:.1f}% on average (needs {100 * float(c["min_mean_iou"]):.0f}%)')
        for r in worst:
            print(f'  lowest: {r["iou"]:.2f} {r["image"]} {r["id"]} {r["class"]}')
        return passed


def main() -> int:
    """Capture the images, or check their labels, and return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--worlds-dir', required=True, help='hrq_worlds source folder')
    parser.add_argument('--robot-profile', required=True,
                        help='robot profile YAML: camera, its mount and the standing height')
    parser.add_argument('--out', required=True, help='dataset folder (new or empty)')
    parser.add_argument('--config', default='', help='capture_dataset.yaml')
    parser.add_argument('--images', type=int, default=0, help='images per layout (trial runs)')
    parser.add_argument('--check-labels', action='store_true',
                        help='check the labels of the dataset in --out')
    args = parser.parse_args()
    # Leave through the normal exit path when killed, so Gazebo is stopped too.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    try:
        job = Capture(args)
        if args.check_labels:
            return 0 if job.check_labels() else 1
        job.capture()
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError, SimError) as error:
        print(f'FAIL: {type(error).__name__}: {error}', file=sys.stderr)
        return 1
    print(f'wrote {job.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
