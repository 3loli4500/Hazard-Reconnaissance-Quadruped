#!/usr/bin/env python3
"""Check that hazards.yaml and the world agree (M2 T4 check, SYS-SIM-03).

Static (always): hazards.yaml is valid, has enough hazards and distractors, keeps the placement
rules, and the world file holds exactly these objects at the poses the file gives (x, y, yaw from
the file, z and tilt from the terrain). With --live, also asks the running simulation for each
object's pose (`gz model -m <id> -p`) and compares it with the file.
A plain command-line tool, not a ROS node (D-028).
Usage:
  ros2 run hrq_tools hazard_check.py [--worlds-dir <hrq_worlds folder>] [--world <name>] [--live]
  [--config <hazard_check.yaml>]   (defaults: installed hrq_worlds share, installed config)

Exit code 0 = PASS; 1 = FAIL.
"""

import argparse
import os
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory
from hrq_tools.object_layout import load_layout, read_yaml, world_objects
from hrq_tools.objects import pose_errors
from hrq_tools.sim_checks import parse_gz_pose
import yaml


def config_path(name: str) -> str:
    """Return the installed config file hrq_tools/config/<name>."""
    return os.path.join(get_package_share_directory('hrq_tools'), 'config', name)


def gz_pose(name: str, timeout_s: float):
    """Return the pose of a model in the running simulation."""
    out = subprocess.run(['gz', 'model', '-m', name, '-p'], capture_output=True, text=True,
                         timeout=timeout_s, check=False)
    return parse_gz_pose(out.stdout)


def main() -> int:
    """Compare the file with the world and return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--worlds-dir', default='', help='hrq_worlds folder (default: installed)')
    parser.add_argument('--world', default='', help='world name (default: build_objects.yaml)')
    parser.add_argument('--config', default='', help='hazard_check.yaml')
    parser.add_argument('--live', action='store_true', help='also check the running simulation')
    args = parser.parse_args()
    failures = []
    try:
        cfg = read_yaml(args.config or config_path('hazard_check.yaml'))
        build_cfg = read_yaml(cfg['build_objects'] or config_path('build_objects.yaml'))
        build_cfg['world'] = args.world or build_cfg['world']
        worlds_dir = args.worlds_dir or get_package_share_directory('hrq_worlds')
        layout = load_layout(worlds_dir, build_cfg)
        with open(layout.world_path, encoding='utf-8') as handle:
            in_world = world_objects(handle.read())
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        print(f'FAIL: {type(error).__name__}: {error}')
        return 1
    hazards = sum(1 for p in layout.placed if p.is_hazard)
    print(f'file: {len(layout.placed)} objects, {hazards} hazards, '
          f'{len(layout.placed) - hazards} distractors')
    failures += [f'rule: {e}' for e in layout.errors]
    extra = sorted(set(in_world) - {p.name for p in layout.placed})
    failures += [f'{name}: in the world but not in the file' for name in extra]
    for p in layout.placed:
        line = (f'{p.name:6} {p.cls:9} {"hazard" if p.is_hazard else "other ":6} '
                f'({p.x:7.2f}, {p.y:7.2f}, {p.z:6.3f}) yaw {p.yaw:+.2f}')
        problems = []
        if p.name not in in_world:
            problems.append('world: missing')
        else:
            problems += [f'world: {e}' for e in pose_errors(
                p, in_world[p.name], cfg['world_tolerance_m'], cfg['world_tolerance_m'],
                cfg['world_tolerance_rad'])]
        if args.live:
            try:
                pose = gz_pose(p.name, cfg['gz_timeout_s'])
                problems += [f'live: {e}' for e in pose_errors(
                    p, pose, cfg['live_xy_m'], cfg['live_z_m'], cfg['live_angle_rad'])]
                line += f'  live ({pose[0]:7.2f}, {pose[1]:7.2f}, {pose[2]:6.3f})'
            except (OSError, ValueError, subprocess.TimeoutExpired) as error:
                problems.append(f'live: no pose ({error})')
        print(f'{line}  {"OK" if not problems else "FAIL: " + "; ".join(problems)}')
        failures += [f'{p.name}: {e}' for e in problems]
    for f in failures:
        print(f'  - {f}')
    if failures:
        print(f'FAIL: {len(failures)} problem(s)')
    else:
        mode = 'file, world and simulation' if args.live else 'file and world'
        print(f'PASS: {mode} agree on {len(layout.placed)} objects')
    return 0 if not failures else 1


if __name__ == '__main__':
    sys.exit(main())
