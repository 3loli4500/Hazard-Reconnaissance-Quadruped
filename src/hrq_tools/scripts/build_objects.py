#!/usr/bin/env python3
"""
Build the hazard and distractor objects from hrq_worlds/config/hazards.yaml (SYS-SIM-03).

Writes into the hrq_worlds source folder:
  models/<objects_model>/meshes/<class>.obj   one generated mesh per class, at real size
  worlds/<world>.sdf                          the hrq:objects block: one static model per object,
                                              named after its id, resting on the terrain
Run it after import_terrain.py and build_zone_models.py whenever hazards.yaml changes, then
commit the files. A plain command-line tool, not a ROS node (D-028).
Usage:
  ros2 run hrq_tools build_objects.py --worlds-dir $PWD/src/hrq_worlds
  [--config <build_objects.yaml>]   (default: the installed hrq_tools/config/build_objects.yaml)

Exit code 0 = objects written; 1 = input rejected (nothing written).
"""

import argparse
import os
import sys

from ament_index_python.packages import get_package_share_directory
from hrq_tools.meshes import obj_text
from hrq_tools.object_layout import (load_layout, mesh_file, part_colour, read_yaml,
                                     ROCK_SHAPE)
from hrq_tools.objects import ObjectError
from hrq_tools.terrain import TerrainError
from hrq_tools.terrain_model import (object_sdf, plain_material,
                                     replace_objects_block, texture_material)
import yaml


def default_config(name: str) -> str:
    """Return the installed config file hrq_tools/config/<name>."""
    return os.path.join(get_package_share_directory('hrq_tools'), 'config', name)


def objects_block(layout, cfg) -> str:
    """Return the world text of every placed object."""
    parts = []
    for obj, placed in zip(layout.objects, layout.placed):
        spec = cfg['classes'][obj['class']]
        if spec['shape'] == ROCK_SHAPE:
            base = f"model://{cfg['rocks_model']}/"
            uri = f'{base}meshes/rock_{placed.variant}.obj'
            material = texture_material(base + 'materials/textures/rock_diffuse.jpg',
                                        base + 'materials/textures/rock_normal.jpg')
            scale = float(spec['size']['size_m']) * obj['scale']
            parts.append(object_sdf(placed, uri, scale, [('visual', uri, material, 0.0)]))
            continue
        base = f"model://{cfg['objects_model']}/meshes/"
        visuals = []
        for part in layout.class_meshes[obj['class']]:
            colour = part_colour(spec['colours'][placed.variant], part)
            see_through = 1.0 - colour[3] if len(colour) > 3 else 0.0
            visuals.append((part or 'visual', base + mesh_file(obj['class'], part),
                            plain_material(colour, cfg['roughness']), see_through))
        collision = visuals[0][1]
        parts.append(object_sdf(placed, collision, obj['scale'], visuals))
    return ''.join(parts)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--worlds-dir', required=True, help='hrq_worlds source folder')
    parser.add_argument('--config', default='', help='build_objects.yaml')
    args = parser.parse_args()
    try:
        cfg = read_yaml(args.config or default_config('build_objects.yaml'))
        layout = load_layout(args.worlds_dir, cfg)
        if layout.errors:
            raise ObjectError('placement rules broken:\n  ' + '\n  '.join(layout.errors))
        with open(layout.world_path, encoding='utf-8') as handle:
            world = replace_objects_block(handle.read(), objects_block(layout, cfg))
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        known = isinstance(error, (ObjectError, TerrainError))
        print(f'FAIL: {"" if known else type(error).__name__ + ": "}{error}', file=sys.stderr)
        return 1
    model_dir = os.path.join(args.worlds_dir, 'models', cfg['objects_model'])
    os.makedirs(os.path.join(model_dir, 'meshes'), exist_ok=True)
    for name, part_meshes in layout.class_meshes.items():
        for part, mesh in part_meshes.items():
            file_name = mesh_file(name, part)
            with open(os.path.join(model_dir, 'meshes', file_name), 'w', encoding='utf-8') as f:
                f.write(obj_text(mesh, file_name[:-4]))
            print(f'wrote models/{cfg["objects_model"]}/meshes/{file_name}')
    with open(layout.world_path, 'w', encoding='utf-8') as f:
        f.write(world)
    hazards = sum(1 for p in layout.placed if p.is_hazard)
    print(f'wrote {os.path.relpath(layout.world_path, args.worlds_dir)}: {hazards} hazards, '
          f'{len(layout.placed) - hazards} distractors')
    return 0


if __name__ == '__main__':
    sys.exit(main())
