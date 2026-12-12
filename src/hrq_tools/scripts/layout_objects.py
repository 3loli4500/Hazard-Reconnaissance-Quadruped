#!/usr/bin/env python3
"""
Write a starting hazards.yaml: hazards and distractors spread evenly over the map (D-033).

Seeded best-candidate layout that keeps the placement rules of build_objects.yaml (spacing, spawn,
rocks, embankment, edge). The written file is the ground truth from then on and can be edited by
hand; re-run this only to start a new layout, for example after a map change. Then run
build_objects.py. A plain command-line tool, not a ROS node (D-028).
Usage:
  ros2 run hrq_tools layout_objects.py --worlds-dir $PWD/src/hrq_worlds
  [--config <layout_objects.yaml>] [--build-config <build_objects.yaml>]

Exit code 0 = file written; 1 = the objects do not fit (nothing written).
"""

import argparse
import os
import sys

from ament_index_python.packages import get_package_share_directory
from hrq_tools.object_layout import check_classes, keep_out_polygons, read_yaml
from hrq_tools.objects import generate_layout, Rules
from hrq_tools.terrain import load_terrain, parse_offset, read_files, terrain_bounds
from hrq_tools.zones import rock_poses
import yaml

HEADER = """\
# Ground truth of the hazard and distractor objects in the {world} world (SYS-SIM-03).
# Single source: scripts/build_objects.py (hrq_tools) puts every entry on the terrain and writes
# it into worlds/{world}.sdf as a static model named after its id; hazard_check.py compares
# the world (and the running simulation) with this file. Edit here, then re-run build_objects.py.
#
# Fields: id, class, x, y (world m), yaw (rad), is_hazard (must match the class).
# Optional: variant (colour, or rock mesh number), buried (share of the height below ground,
# 0 to 0.6), scale (size factor, default 1).
# Classes and sizes: hrq_tools/config/build_objects.yaml.
#
# Layout: written by layout_objects.py (seed {seed}): {hazards} hazards and {others} distractors
# spread evenly over the whole map, ids numbered north to south. Hand edits are fine.
objects:
"""


def config_path(name: str) -> str:
    """Return the installed config file hrq_tools/config/<name>."""
    return os.path.join(get_package_share_directory('hrq_tools'), 'config', name)


def entry(obj) -> str:
    """Return one hazards.yaml line in flow style."""
    keys = ['id', 'class', 'x', 'y', 'yaw', 'is_hazard', 'variant', 'buried', 'scale']
    parts = [f'{k}: {yaml.safe_dump(obj[k], default_flow_style=True).strip()}'
             .replace('\n...', '') for k in keys if k in obj]
    return '  - {' + ', '.join(parts) + '}\n'


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--worlds-dir', required=True, help='hrq_worlds source folder')
    parser.add_argument('--config', default='', help='layout_objects.yaml')
    parser.add_argument('--build-config', default='', help='build_objects.yaml')
    args = parser.parse_args()
    try:
        spec = read_yaml(args.config or config_path('layout_objects.yaml'))
        cfg = read_yaml(args.build_config or config_path('build_objects.yaml'))
        check_classes(cfg['classes'])
        root = args.worlds_dir
        terrain_dir = os.path.join(root, 'models', cfg['terrain_model'])
        terrain = load_terrain(terrain_dir)
        offset = parse_offset(read_files(terrain_dir)[terrain.world_file].decode('utf-8'))
        spawn = read_yaml(os.path.join(root, 'config', 'worlds', f"{cfg['world']}.yaml"))['spawn']
        with open(os.path.join(root, 'models', cfg['rocks_model'], 'model.sdf'),
                  encoding='utf-8') as handle:
            rocks = [(x, y) for x, y, _ in rock_poses(handle.read())]
        rules = Rules(**cfg['rules'])
        objects = generate_layout(spec, cfg['classes'], terrain_bounds(terrain, offset),
                                  (float(spawn['x']), float(spawn['y'])), rocks,
                                  keep_out_polygons(root, cfg, rules.embankment_clear_m), rules)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        print(f'FAIL: {type(error).__name__}: {error}', file=sys.stderr)
        return 1
    hazards = [o for o in objects if o['is_hazard']]
    text = HEADER.format(world=cfg['world'], seed=spec['seed'], hazards=len(hazards),
                         others=len(objects) - len(hazards))
    text += '  # Hazards.\n' + ''.join(entry(o) for o in hazards)
    text += '  # Distractors (not hazards).\n' + ''.join(
        entry(o) for o in objects if not o['is_hazard'])
    path = os.path.join(root, cfg['hazards_file'])
    with open(path, 'w', encoding='utf-8') as handle:
        handle.write(text)
    print(f'wrote {cfg["hazards_file"]}: {len(hazards)} hazards, '
          f'{len(objects) - len(hazards)} distractors')
    return 0


if __name__ == '__main__':
    sys.exit(main())
