#!/usr/bin/env python3
"""Score the trained hazard model against the stock one on the dataset (BR-12, D-040).

Reads the predictions saved by train.py. The confidence threshold is chosen on the val split and
then used unchanged on the test split. A plain command-line tool, not a ROS node (D-028).
Usage:
  ros2 run hrq_tools score_model.py --data ~/hrq_data/datasets/hrq_v1 --model hrq_hazards_v1
  --worlds-dir src/hrq_worlds --robot-profile <robot>.yaml
  [--baseline yolo11n] [--config <train.yaml>] [--runs-dir ~/hrq_data/training]

Writes <runs-dir>/<model>/scores.json. Exit code 0 = better than the baseline and every class
reaches the detection rate within its working range; 1 = not, or unreadable input.
"""

import argparse
from collections import Counter
import json
import os
import sys

from ament_index_python.packages import get_package_share_directory
from hrq_tools.labelling import Camera
from hrq_tools.object_layout import (generate_objects, load_layout, mesh_scale, read_yaml,
                                     ROCK_SHAPE)
from hrq_tools.objects import placed_points
from hrq_tools.scoring import (average_precision, detection_rate, drop_unlabelled, f1, Found,
                               Frame, Outline, outline, score_frames, Truth, what_is_there)
from hrq_tools.terrain import height_at
import numpy as np
import yaml


def config_path(name: str) -> str:
    """Return the installed config file hrq_tools/config/<name>."""
    return os.path.join(get_package_share_directory('hrq_tools'), 'config', name)


def ball(x: float, y: float, z: float, size: float) -> np.ndarray:
    """Return points around a rock: good enough for its outline."""
    corners = np.array([[a, b, c] for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)
                        if abs(a) + abs(b) + abs(c) == 1], dtype=float)
    return corners * size / 2 + [x, y, z]


def rotation_of(q) -> np.ndarray:
    """Return the rotation matrix of a unit quaternion (w, x, y, z)."""
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class Scorer:
    """The dataset, where every object is, and the scoring rules."""

    def __init__(self, args: argparse.Namespace) -> None:
        self.cfg = read_yaml(args.config or config_path('train.yaml'))['score']
        self.build = read_yaml(config_path('build_objects.yaml'))
        self.spec = read_yaml(config_path('layout_objects.yaml'))
        self.worlds_dir = args.worlds_dir
        cam = read_yaml(args.robot_profile)['camera']
        self.camera = Camera(int(cam['width']), int(cam['height']), float(cam['horizontal_fov']))
        self.classes = [n for n, spec in self.build['classes'].items() if spec['hazard']]
        self.runs = os.path.join(os.path.expanduser(args.runs_dir), args.model)
        with open(os.path.join(os.path.expanduser(args.data), 'manifest.jsonl'),
                  encoding='utf-8') as handle:
            self.entries = {e['image']: e for e in map(json.loads, handle)}
        self._objects = {}
        self.outlines = {}

    def objects(self, which):
        """Return [(kind, is hazard, points)] of everything that stands in a layout."""
        if which not in self._objects:
            objects = None if which == 'demo' else generate_objects(
                self.worlds_dir, {**self.spec, 'seed': which}, self.build)
            layout, things = load_layout(self.worlds_dir, self.build, objects), []
            for obj, placed in zip(layout.objects, layout.placed):
                spec = self.build['classes'][obj['class']]
                scale = mesh_scale(obj, spec)
                if spec['shape'] == ROCK_SHAPE:
                    points = ball(placed.x, placed.y, placed.z + scale / 4, scale)
                else:
                    parts = layout.class_meshes[obj['class']].values()
                    points = placed_points(placed, scale * np.vstack([m.vertices for m in parts]))
                things.append((obj['class'], obj['is_hazard'], points))
            site = layout.site
            for x, y in site.rocks:
                z = height_at(site.terrain, site.offset, x, y)
                size = float(self.build['classes']['rock']['size']['size_m'])
                things.append(('rock', False, ball(x, y, z + size / 4, size)))
            self._objects[which] = things
        return self._objects[which]

    def frames(self, model: str, split: str):
        """Return the scored images of a split, with the model's boxes."""
        frames = []
        path = os.path.join(self.runs, f'predictions_{model}_{split}.jsonl')
        with open(path, encoding='utf-8') as handle:
            for item in map(json.loads, handle):
                entry = self.entries[item['image']]
                if item['image'] not in self.outlines:
                    turn, at = rotation_of(entry['quaternion']), np.array(entry['position'])
                    seen = [(kind, hazard, outline((points - at) @ turn, self.camera))
                            for kind, hazard, points in self.objects(entry['layout'])]
                    self.outlines[item['image']] = [Outline(*o) for o in seen if o[2]]
                frame = Frame(item['image'],
                              [Truth(b['class'], tuple(b['box']), b['distance_m'])
                               for b in entry['labels']],
                              [Found(b['class'], b['score'], tuple(b['box']))
                               for b in item['boxes']])
                frames.append(drop_unlabelled(frame, self.outlines[item['image']],
                                              float(self.cfg['object_iou'])))
        expected = sum(e['split'] == split for e in self.entries.values())
        if len(frames) != expected:
            raise ValueError(f'{path} has {len(frames)} images, the dataset {expected}')
        return frames

    def choose_threshold(self, frames, any_class: bool):
        """Return the confidence threshold with the best F1, and that F1."""
        first, last, step = self.cfg['thresholds']
        tried = [round(t, 3) for t in np.arange(first, last + step / 2, step)]
        scores = [f1(score_frames(frames, t, float(self.cfg['match_iou']), any_class),
                     self.cfg['working_range_m']) for t in tried]
        best = int(np.argmax(scores))
        return tried[best], scores[best]

    def evaluate(self, model: str, any_class: bool = False):
        """Choose the threshold on val, then score test once; return the results."""
        threshold, val_f1 = self.choose_threshold(self.frames(model, 'val'), any_class)
        frames = self.frames(model, 'test')
        score = score_frames(frames, threshold, float(self.cfg['match_iou']), any_class)
        edges = [0.0, *map(float, self.cfg['distance_bins_m']), float('inf')]
        ranges = self.cfg['working_range_m']
        causes = Counter()
        for name, box in score.extra:
            thing = what_is_there(box.box, self.outlines[name], float(self.cfg['object_iou']))
            causes[thing.kind if thing else 'ground or sky'] += 1
        return {
            'threshold': threshold, 'val_f1': round(val_f1, 3), 'images': len(frames),
            'map50': round(float(np.mean([average_precision(frames, c)
                                          for c in self.classes])), 3),
            'ap50_any_class': round(average_precision(frames, None), 3),
            'working_range': {c: detection_rate(score, c, 0.0,
                                                float(ranges.get(c, ranges['default'])))
                              for c in self.classes},
            'by_distance': {c: [detection_rate(score, c, a, b)
                                for a, b in zip(edges, edges[1:])] for c in self.classes},
            'wrong_class': Counter(f'{t.cls} named {n}' for t, n in score.wrong_class),
            'repeated': score.repeated, 'false_alarms': len(score.extra), 'causes': causes}


def rate(pair) -> str:
    """Return 'found/present = percent'."""
    found, present = pair
    return f'{found}/{present} = {100 * found / present:.0f}%' if present else '-'


def show(name: str, r, bins) -> None:
    """Print one model's results."""
    print(f'\n{name}: confidence threshold {r["threshold"]} (chosen on val, F1 {r["val_f1"]})')
    print(f'  mAP50 {r["map50"]}, AP50 ignoring class names {r["ap50_any_class"]}')
    heads = [f'0-{bins[0]} m', *(f'{a}-{b} m' for a, b in zip(bins, bins[1:])), f'> {bins[-1]} m']
    print(f'  {"detection rate":12}{"working range":>18}' + ''.join(f'{h:>18}' for h in heads))
    for cls, pairs in r['by_distance'].items():
        print(f'  {cls:14}{rate(r["working_range"][cls]):>18}'
              + ''.join(f'{rate(p):>18}' for p in pairs))
    print(f'  false alarms: {r["false_alarms"]} in {r["images"]} images '
          f'({100 * r["false_alarms"] / r["images"]:.1f} per 100): {dict(r["causes"])}')
    print(f'  right place, wrong class: {dict(r["wrong_class"])}; repeated boxes: {r["repeated"]}')


def main() -> int:
    """Score both models, write the results and return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--data', required=True, help='dataset folder')
    parser.add_argument('--model', required=True, help='trained model name, as given to train.py')
    parser.add_argument('--baseline', default='yolo11n', help='stock model name')
    parser.add_argument('--worlds-dir', required=True, help='hrq_worlds source folder')
    parser.add_argument('--robot-profile', required=True, help='profile used for the capture')
    parser.add_argument('--config', default='', help='train.yaml')
    parser.add_argument('--runs-dir', default='~/hrq_data/training')
    args = parser.parse_args()
    try:
        scorer = Scorer(args)
        ours = scorer.evaluate(args.model)
        # The stock model doesn't know our classes: any box on a hazard counts for it.
        stock = scorer.evaluate(args.baseline, any_class=True)
        with open(os.path.join(scorer.runs, 'scores.json'), 'w', encoding='utf-8') as handle:
            json.dump({args.model: ours, args.baseline: stock}, handle, indent=1)
    except (OSError, KeyError, ValueError, yaml.YAMLError) as error:
        print(f'FAIL: {type(error).__name__}: {error}', file=sys.stderr)
        return 1
    show(args.model, ours, scorer.cfg['distance_bins_m'])
    show(f'{args.baseline} (stock, class names ignored)', stock, scorer.cfg['distance_bins_m'])
    need = float(scorer.cfg['min_detection_rate'])
    checks = [(f'beats the stock model: AP50 ignoring class names {ours["ap50_any_class"]} '
               f'against {stock["ap50_any_class"]}',
               ours['ap50_any_class'] > stock['ap50_any_class'])]
    checks += [(f'{cls} within its working range: {rate(pair)} (needs {100 * need:.0f}%)',
                pair[1] > 0 and pair[0] / pair[1] >= need)
               for cls, pair in ours['working_range'].items()]
    print()
    for text, passed in checks:
        print(f'{"PASS" if passed else "FAIL"}: {text}')
    return 0 if all(passed for _, passed in checks) else 1


if __name__ == '__main__':
    sys.exit(main())
