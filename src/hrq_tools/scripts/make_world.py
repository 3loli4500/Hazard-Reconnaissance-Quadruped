#!/usr/bin/env python3
"""Make a new world from real elevation data with one command (SYS-MOD-12, D-049).

Cuts a square out of the terrain and adds rocks, the embankment, mines, other objects and a test
route, by running the map tools in order. Ground and rock textures, zones and object counts are
the same as in the template world. Everything is built in a temporary folder and copied into
hrq_worlds only when it is complete, so a failure leaves no half-finished world and the existing
worlds are never touched. A plain command-line tool, not a ROS node (D-028).
Usage:
  ros2 run hrq_tools make_world.py --terrain <gazebo_terrain_generator zip> --name <world>
  --worlds-dir $PWD/src/hrq_worlds [--center X Y] [--seed N]
Then build hrq_worlds and launch with world:=<world>.

Exit code 0 = world written; 1 = a step failed (nothing written).
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from hrq_tools.object_layout import read_yaml
from hrq_tools.world_files import OBJECTS_MODEL, WorldFiles
import yaml

SCRIPTS = os.path.dirname(os.path.abspath(__file__))
TEXTURES = os.path.join('materials', 'textures')
# Pictures copied from the template world; its height map stays behind.
GROUND_TEXTURES = ('ground_diffuse.jpg', 'ground_normal.jpg')
LAYOUT_TRIES = 8   # mine layouts tried until a test route fits


class StepError(RuntimeError):
    """One of the map tools failed; the message holds what it printed."""


def run_tool(script: str, *args: str) -> str:
    """Run another script of this package and return its last output line.

    Raises:
        StepError: the script reported a failure.
    """
    done = subprocess.run([sys.executable, os.path.join(SCRIPTS, script), *args],
                          capture_output=True, text=True, check=False)
    output = (done.stdout + done.stderr).strip()
    if done.returncode != 0:
        raise StepError(f'{script} failed:\n{output}')
    return output.splitlines()[-1] if output else ''


def run_node(script: str, config: str, **params) -> str:
    """Run a map tool that is a ROS node, with its config file and these parameters."""
    args = ['--ros-args', '--params-file', config_path(config)]
    for name, value in params.items():
        args += ['-p', f'{name}:={value}']
    return run_tool(script, *args)


def config_path(name: str) -> str:
    """Return the installed config file hrq_tools/config/<name>."""
    return os.path.join(get_package_share_directory('hrq_tools'), 'config', name)


def write_yaml(path: str, data) -> None:
    """Write a YAML file."""
    with open(path, 'w', encoding='utf-8') as handle:
        yaml.safe_dump(data, handle, sort_keys=False)


def prepare(template: WorldFiles, new: WorldFiles, zones_file: str, seed) -> None:
    """Fill the temporary folder with what the map tools need before they start.

    Args:
        template: the existing world whose textures and zones are used.
        new: the world being made, in the temporary folder.
        zones_file: zones.yaml to use; '' = the template's.
        seed: seed of the rock positions; None = the one in the zones file.
    """
    for folder in ('worlds', 'config'):
        os.makedirs(os.path.join(new.root, folder))
    ground = os.path.join(new.model_dir(new.terrain_model), TEXTURES)
    os.makedirs(ground)
    for picture in GROUND_TEXTURES:
        shutil.copy(os.path.join(template.model_dir(template.terrain_model), TEXTURES, picture),
                    ground)
    shutil.copytree(os.path.join(template.model_dir(template.rocks_model), TEXTURES),
                    os.path.join(new.model_dir(new.rocks_model), TEXTURES))
    os.makedirs(new.layout_dir)
    shutil.copy(zones_file or template.zones, new.zones)
    if seed is not None:
        zones = read_yaml(new.zones)
        zones['rocks']['seed'] = seed
        write_yaml(new.zones, zones)


def build(new: WorldFiles, args) -> None:
    """Run the map tools in order and print one line per step.

    Raises:
        StepError: a step failed.
    """
    common = {'worlds_dir': new.root}
    print(run_node('import_terrain.py', 'import_terrain.yaml', **common, name=new.world,
                   terrain=os.path.abspath(args.terrain), crop_size_m=float(args.size),
                   crop_center_x=float(args.center[0]), crop_center_y=float(args.center[1]),
                   spawn_center_x=float(args.spawn[0]), spawn_center_y=float(args.spawn[1]),
                   spawn_search_m=4.0, spawn_step_m=1.0, spawn_yaw=float(args.spawn_yaw)))
    print(run_node('build_zone_models.py', 'build_zone_models.yaml', **common, world=new.world))

    place_objects(new, args)
    # A world is usable when a zone is flatter or steeper than planned, so this only warns.
    try:
        print(run_node('zone_report.py', 'zone_report.yaml', **common, world=new.world))
    except StepError as error:
        zones = str(error).rsplit('FAIL: ', 1)[-1]
        print(f'WARNING: not every zone is as planned in zones.yaml: {zones}')


def place_objects(new: WorldFiles, args) -> None:
    """Place the mines and other objects, and plan a test route past every mine.

    With some seeds the objects don't fit or block the way past a mine. Then the next seed is
    tried. If no layout leaves room for a route, the world gets the last layout and no route.

    Raises:
        StepError: the objects don't fit with any seed.
    """
    where = ['--worlds-dir', new.root, '--world', new.world]
    layout = read_yaml(args.layout or config_path('layout_objects.yaml'))
    first = layout['seed'] if args.seed is None else args.seed
    layout_file = os.path.join(new.root, 'layout.yaml')
    placed, failure = [], None
    for seed in range(first, first + LAYOUT_TRIES):
        write_yaml(layout_file, {**layout, 'seed': seed})
        try:
            layout_line = run_tool('layout_objects.py', *where, '--config', layout_file)
            placed = [layout_line, run_tool('build_objects.py', *where),
                      run_tool('hazard_check.py', *where)]
            placed.append(run_tool('plan_route.py', *where))
            break
        except StepError as error:
            failure = error
    else:
        if not placed:
            raise failure
        placed.append(f'WARNING: no test route fits ({LAYOUT_TRIES} layouts tried); try another '
                      '--seed')
    print('\n'.join(placed))


def install(new: WorldFiles, target: WorldFiles) -> None:
    """Copy the finished world into hrq_worlds, replacing a world with the same name."""
    for model in (new.terrain_model, new.rocks_model, new.embankment_model):
        shutil.rmtree(target.model_dir(model), ignore_errors=True)
        shutil.copytree(new.model_dir(model), target.model_dir(model))
    shutil.rmtree(target.layout_dir, ignore_errors=True)
    shutil.copytree(new.layout_dir, target.layout_dir)
    shutil.copy(new.sdf, target.sdf)
    shutil.copy(new.catalogue, target.catalogue)


def parse_args(argv=None) -> argparse.Namespace:
    """Read and check the command line."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--terrain', required=True,
                        help='elevation data: gazebo_terrain_generator zip or folder')
    parser.add_argument('--name', required=True, help='name of the new world')
    parser.add_argument('--worlds-dir', required=True, help='hrq_worlds source folder')
    parser.add_argument('--center', nargs=2, type=float, default=(0.0, 0.0), metavar=('X', 'Y'),
                        help='middle of the square to cut out, m from the middle of the terrain')
    parser.add_argument('--size', type=float, default=50.0,
                        help='side of the square, m; for another size also give --zones, because '
                             'the zones of the template are made for 50 m')
    parser.add_argument('--seed', type=int, help='other rock and mine positions')
    parser.add_argument('--spawn', nargs=2, type=float, default=(16.0, 16.0), metavar=('X', 'Y'),
                        help='the robot starts on the flattest spot near here')
    parser.add_argument('--spawn-yaw', type=float, default=-2.356, help='start heading, rad')
    parser.add_argument('--template', default='hrq_terrain',
                        help='existing world that gives the textures and zones')
    parser.add_argument('--zones', default='', help="zones.yaml (default: the template's)")
    parser.add_argument('--layout', default='',
                        help='number of mines and objects (default: layout_objects.yaml)')
    parser.add_argument('--replace', action='store_true', help='overwrite a world of this name')
    args = parser.parse_args(argv)
    if not re.fullmatch(r'[a-z][a-z0-9_]*', args.name) or args.name in ('upstream', OBJECTS_MODEL):
        parser.error('--name: use small letters, digits and _, starting with a letter')
    return args


def main(argv=None) -> int:
    """Make the world; return the exit code."""
    args = parse_args(argv)
    target = WorldFiles(args.worlds_dir, args.name)
    template = WorldFiles(args.worlds_dir, args.template)
    if os.path.exists(target.catalogue) and not args.replace:
        print(f'FAIL: the world {args.name} exists; use --replace to overwrite it',
              file=sys.stderr)
        return 1
    with tempfile.TemporaryDirectory(prefix='hrq_world_') as folder:
        new = WorldFiles(folder, args.name)
        try:
            prepare(template, new, args.zones, args.seed)
            build(new, args)
        except (OSError, StepError) as error:
            print(f'FAIL: {error}', file=sys.stderr)
            return 1
        install(new, target)
    print(f'PASS: world {args.name} is ready. Build hrq_worlds, then launch with '
          f'world:={args.name}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
