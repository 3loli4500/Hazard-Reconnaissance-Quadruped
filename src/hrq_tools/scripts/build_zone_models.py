#!/usr/bin/env python3
"""
Build the terrain-zone models (rocks, steep embankment) from hrq_worlds/config/zones.yaml.

Writes into the hrq_worlds source folder (`worlds_dir`), placed on the terrain model's ground:
  models/<rocks_model>/      seeded rock meshes and one static model with every rock
  models/<embankment_model>/ the earth embankment of the steep zone
Rocks and the embankment rest on the heightmap (z from the terrain), rocks partly buried. Run it
after import_terrain.py whenever zones.yaml or the terrain changes, then commit the files.
Usage:
  ros2 run hrq_tools build_zone_models.py --ros-args --params-file \
    $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/build_zone_models.yaml \
    -p worlds_dir:=$PWD/src/hrq_worlds

Exit code 0 = models written; 1 = input rejected.
"""

import os
import sys

from hrq_tools.meshes import embankment, obj_text, rock
from hrq_tools.terrain import load_terrain, parse_offset, read_files, TerrainError
from hrq_tools.terrain_model import embankment_sdf, feature_config, rocks_sdf
from hrq_tools.zones import (embankment_placement, place_rocks, validate_zones, ZoneError)
import numpy as np
import rclpy
from rclpy.node import Node
import yaml


class BuildZoneModels(Node):
    """Writes the rock and embankment models once, then exits."""

    def __init__(self) -> None:
        super().__init__('build_zone_models')
        self.declare_parameter('worlds_dir', '')
        self.declare_parameter('zones_file', 'config/zones.yaml')
        self.declare_parameter('terrain_model', 'hrq_terrain')
        self.declare_parameter('rocks_model', 'hrq_rocks')
        self.declare_parameter('embankment_model', 'hrq_embankment')
        self.declare_parameter('rock_subdivisions', 2)
        self.declare_parameter('rock_roughness', 0.25)
        self.declare_parameter('rock_flatness', 0.6)
        self.declare_parameter('rock_albedo', 'materials/textures/rock_diffuse.jpg')
        self.declare_parameter('rock_normal', 'materials/textures/rock_normal.jpg')
        self.declare_parameter('ground_albedo', 'materials/textures/ground_diffuse.jpg')
        self.declare_parameter('ground_normal', 'materials/textures/ground_normal.jpg')
        self.declare_parameter('ground_texture_m', 4.0)
        self.p = {name: value.value for name, value in self._parameters.items()}

    def _write(self, rel: str, text: str) -> None:
        path = os.path.join(self.p['worlds_dir'], rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w', encoding='utf-8') as handle:
            handle.write(text)
        self.get_logger().info(f'wrote {rel}')

    def run(self) -> int:
        p, log = self.p, self.get_logger()
        root = p['worlds_dir']
        if not os.path.isdir(root):
            log.error('FAIL: set worlds_dir to the hrq_worlds source folder')
            return 1
        terrain_dir = os.path.join(root, 'models', p['terrain_model'])
        try:
            with open(os.path.join(root, p['zones_file']), encoding='utf-8') as handle:
                zones = validate_zones(yaml.safe_load(handle))
            terrain = load_terrain(terrain_dir)
            offset = parse_offset(read_files(terrain_dir)[terrain.world_file].decode('utf-8'))
            rocky = [z for z in zones if z['kind'] == 'rocky']
            steep = [z for z in zones if z['kind'] == 'steep']
            if len(rocky) != 1 or len(steep) != 1:
                raise ZoneError('need exactly one rocky and one steep zone')
            written = self._rocks(rocky[0], terrain, offset)
            self._embankment(steep[0], terrain, offset)
        except (OSError, TerrainError, ZoneError, yaml.YAMLError) as error:
            log.error(f'FAIL: {error}')
            return 1
        log.info(f'{written} rocks in zone {rocky[0]["name"]}; embankment in zone '
                 f'{steep[0]["name"]}')
        return 0

    def _rocks(self, zone, terrain, offset) -> int:
        p, spec = self.p, zone['rocks']
        name = p['rocks_model']
        mesh_rng = np.random.default_rng([int(spec['seed']), 1])
        heights = []
        for k in range(int(spec['variants'])):
            mesh = rock(mesh_rng, p['rock_subdivisions'], p['rock_roughness'],
                        p['rock_flatness'])
            heights.append(float(np.ptp(mesh.vertices[:, 2])))
            self._write(os.path.join('models', name, 'meshes', f'rock_{k}.obj'),
                        obj_text(mesh, f'rock_{k}'))
        instances = place_rocks(spec, [tuple(v) for v in zone['polygon']], terrain, offset,
                                heights)
        base = f'model://{name}/'
        self._write(os.path.join('models', name, 'model.sdf'), rocks_sdf(
            name, instances, base + 'meshes/rock_{variant}.obj', base + p['rock_albedo'],
            base + p['rock_normal']))
        self._write(os.path.join('models', name, 'model.config'), feature_config(
            name, f"Rocks of zone {zone['name']}: {len(instances)} seeded instances "
                  f"(seed {spec['seed']}). Texture: ambientCG Rock030 (CC0)."))
        return len(instances)

    def _embankment(self, zone, terrain, offset) -> None:
        p, bank = self.p, zone['embankment']
        name = p['embankment_model']
        z, depth = embankment_placement(bank, terrain, offset)
        mesh = embankment(bank['height_m'], bank['ramp_deg'], bank['back_deg'], bank['top_m'],
                          bank['width_m'], depth, p['ground_texture_m'])
        self._write(os.path.join('models', name, 'meshes', 'embankment.obj'),
                    obj_text(mesh, 'embankment'))
        ground = f"model://{p['terrain_model']}/"
        self._write(os.path.join('models', name, 'model.sdf'), embankment_sdf(
            name, (bank['x'], bank['y'], z, bank['yaw']), f'model://{name}/meshes/embankment.obj',
            ground + p['ground_albedo'], ground + p['ground_normal']))
        self._write(os.path.join('models', name, 'model.config'), feature_config(
            name, f"Artificial earth embankment of zone {zone['name']}: "
                  f"{bank['ramp_deg']:g} deg ramp, {bank['height_m']:g} m high (D-024)."))


def main() -> int:
    rclpy.init()
    node = BuildZoneModels()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
