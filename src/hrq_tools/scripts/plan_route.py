#!/usr/bin/env python3
"""Write a starting test_route.yaml: a walk from the spawn past every hazard and back (SYS-SIM-04).

Plans a short tour of the hazards in hazards.yaml. Each hazard is passed once, beside it and in
view; the legs are joined by free paths that keep clear of hazards, distractors, rocks, the
embankment and the map edge (rules in route.yaml, D-035). The written file is the test route from
then on and can be edited by hand; re-run this only after the hazards or the map change. Nothing
is written unless the route passes route_check's rules. A plain command-line tool, not a ROS
node (D-028).
Usage:
  ros2 run hrq_tools plan_route.py --worlds-dir $PWD/src/hrq_worlds [--world <name>]
  [--config <route.yaml>]

Exit code 0 = file written; 1 = no route fits the rules (nothing written).
"""

import argparse
import os
import sys

from ament_index_python.packages import get_package_share_directory
from hrq_tools.object_layout import read_yaml
from hrq_tools.route import check_route, plan_route
from hrq_tools.route_files import load_scene, route_text, rules
from hrq_tools.world_files import WorldFiles
import yaml

HEADER = """\
# Test route of the {world} world (SYS-SIM-04): the ordered waypoints every KPI run walks.
# Starts and finishes at the spawn point, passes each hazard once ({offset} m beside it, with it
# ahead of the robot on the way in) and visits every zone, passing beside the embankment, not
# over it (D-035). Straight lines between waypoints keep clear of every hazard, distractor, rock,
# the embankment and the map edge (rules: hrq_tools/config/route.yaml).
#
# Fields: name, x, y (world m); passes: the hazard passed at this waypoint (closest approach).
# Written by plan_route.py from hazards.yaml; {hazards} hazards, {length:.0f} m. Hand edits are
# fine: check them with route_check.py.
"""


def config_path(name: str) -> str:
    """Return the installed config file hrq_tools/config/<name>."""
    return os.path.join(get_package_share_directory('hrq_tools'), 'config', name)


def main() -> int:
    """Plan and write the route; return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--worlds-dir', required=True, help='hrq_worlds source folder')
    parser.add_argument('--world', default='', help='world name (default: build_objects.yaml)')
    parser.add_argument('--config', default='', help='route.yaml')
    args = parser.parse_args()
    try:
        cfg = read_yaml(args.config or config_path('route.yaml'))
        build_cfg = read_yaml(cfg['build_objects'] or config_path('build_objects.yaml'))
        build_cfg['world'] = args.world or build_cfg['world']
        files = WorldFiles(args.worlds_dir, build_cfg['world'])
        scene = load_scene(args.worlds_dir, build_cfg)
        clearance, view, shape = rules(cfg)
        route, passes = plan_route(scene, clearance, view, shape, cfg['grid_cell_m'],
                                   cfg['sample_step_m'])
        report = check_route(route, passes, scene, clearance, view, cfg['embankment_visit_m'],
                             cfg['sample_step_m'], cfg['start_tolerance_m'])
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        print(f'FAIL: {type(error).__name__}: {error}', file=sys.stderr)
        return 1
    if report.errors:
        for error in report.errors:
            print(f'  - {error}', file=sys.stderr)
        print('FAIL: the planned route breaks the rules; nothing written', file=sys.stderr)
        return 1
    text = route_text(HEADER.format(world=build_cfg['world'], offset=shape.offsets_m[0],
                                    hazards=len(passes), length=report.length_m),
                      route, passes)
    with open(files.route, 'w', encoding='utf-8') as handle:
        handle.write(text)
    print(f'wrote {files.relative(files.route)}: {len(route)} waypoints, '
          f'{len(passes)} hazards passed, {report.length_m:.0f} m')
    return 0


if __name__ == '__main__':
    sys.exit(main())
