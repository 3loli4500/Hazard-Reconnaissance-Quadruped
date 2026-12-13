#!/usr/bin/env python3
"""Build the hazard and distractor objects from a world's hazards.yaml (SYS-SIM-03).

Writes into the hrq_worlds source folder:
  models/hrq_objects/meshes/<class>.obj   one generated mesh per class, at real size
  worlds/<world>.sdf                          the hrq:objects block: one static model per object,
                                              named after its id, resting on the terrain
Run it after import_terrain.py and build_zone_models.py whenever hazards.yaml changes, then
commit the files. A plain command-line tool, not a ROS node (D-028).
Usage:
  ros2 run hrq_tools build_objects.py --worlds-dir $PWD/src/hrq_worlds [--world <name>]
  [--config <build_objects.yaml>]   (default: the installed hrq_tools/config/build_objects.yaml)

Exit code 0 = objects written; 1 = input rejected (nothing written).
"""

import argparse
import os
import sys

from ament_index_python.packages import get_package_share_directory
from hrq_tools.meshes import obj_text
from hrq_tools.object_layout import load_layout, mesh_file, objects_block, read_yaml
from hrq_tools.objects import ObjectError
from hrq_tools.terrain import TerrainError
from hrq_tools.terrain_model import replace_objects_block
from hrq_tools.world_files import OBJECTS_MODEL
import yaml


def default_config(name: str) -> str:
    """Return the installed config file hrq_tools/config/<name>."""
    return os.path.join(get_package_share_directory('hrq_tools'), 'config', name)


def main() -> int:
    """Build the models, put them in the world and return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--worlds-dir', required=True, help='hrq_worlds source folder')
    parser.add_argument('--world', default='', help='world name (default: build_objects.yaml)')
    parser.add_argument('--config', default='', help='build_objects.yaml')
    args = parser.parse_args()
    try:
        cfg = read_yaml(args.config or default_config('build_objects.yaml'))
        cfg['world'] = args.world or cfg['world']
        layout = load_layout(args.worlds_dir, cfg)
        if layout.errors:
            raise ObjectError('placement rules broken:\n  ' + '\n  '.join(layout.errors))
        with open(layout.world_path, encoding='utf-8') as handle:
            world = replace_objects_block(handle.read(), objects_block(layout, cfg))
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        known = isinstance(error, (ObjectError, TerrainError))
        print(f'FAIL: {"" if known else type(error).__name__ + ": "}{error}', file=sys.stderr)
        return 1
    model_dir = os.path.join(args.worlds_dir, 'models', OBJECTS_MODEL)
    os.makedirs(os.path.join(model_dir, 'meshes'), exist_ok=True)
    for name, part_meshes in layout.class_meshes.items():
        for part, mesh in part_meshes.items():
            file_name = mesh_file(name, part)
            with open(os.path.join(model_dir, 'meshes', file_name), 'w', encoding='utf-8') as f:
                f.write(obj_text(mesh, file_name[:-4]))
            print(f'wrote models/{OBJECTS_MODEL}/meshes/{file_name}')
    with open(layout.world_path, 'w', encoding='utf-8') as f:
        f.write(world)
    hazards = sum(1 for p in layout.placed if p.is_hazard)
    print(f'wrote {os.path.relpath(layout.world_path, args.worlds_dir)}: {hazards} hazards, '
          f'{len(layout.placed) - hazards} distractors')
    return 0


if __name__ == '__main__':
    sys.exit(main())
