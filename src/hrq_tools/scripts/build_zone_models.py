#!/usr/bin/env python3
"""Build the terrain-zone models (rocks, steep embankment) from a world's zones.yaml.

Writes into the hrq_worlds source folder (`worlds_dir`), placed on the terrain model's ground:
  models/<world>_rocks/       seeded rock meshes and one static model with every rock, scattered
                              evenly over the whole map, clear of the spawn and the embankment
  models/<world>_embankment/  the earth embankment of the steep zone
Rocks and the embankment rest on the heightmap (z from the terrain), rocks partly buried. Run it
after import_terrain.py whenever zones.yaml or the terrain changes, then commit the files.
Usage:
  ros2 run hrq_tools build_zone_models.py --ros-args --params-file \
    $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/build_zone_models.yaml \
    -p worlds_dir:=$PWD/src/hrq_worlds [-p world:=<name>]

Exit code 0 = models written; 1 = input rejected.
"""

import os
import sys

from hrq_tools.meshes import embankment, obj_text, rock
from hrq_tools.terrain import load_terrain, parse_offset, read_files, TerrainError
from hrq_tools.terrain_model import embankment_sdf, feature_config, rocks_sdf
from hrq_tools.world_files import WorldFiles
from hrq_tools.zones import (embankment_placement, embankment_polygon, place_rocks,
                             validate_zones, ZoneError)
import numpy as np
import rclpy
from rclpy.node import Node
import yaml


class BuildZoneModels(Node):
    """Writes the rock and embankment models once, then exits."""

    def __init__(self) -> None:
        super().__init__('build_zone_models')
        self.declare_parameter('worlds_dir', '')
        self.declare_parameter('world', 'hrq_terrain')
        self.declare_parameter('rock_subdivisions', 2)
        self.declare_parameter('rock_roughness', 0.25)
        self.declare_parameter('rock_flatness', 0.6)
        self.declare_parameter('rock_albedo', 'materials/textures/rock_diffuse.jpg')
        self.declare_parameter('rock_normal', 'materials/textures/rock_normal.jpg')
        self.declare_parameter('ground_albedo', 'materials/textures/ground_diffuse.jpg')
        self.declare_parameter('ground_normal', 'materials/textures/ground_normal.jpg')
        self.declare_parameter('ground_texture_m', 4.0)
        self.p = {name: value.value for name, value in self._parameters.items()}
        self.files = WorldFiles(self.p['worlds_dir'], self.p['world'])

    def _write(self, rel: str, text: str) -> None:
        """Write a file below worlds_dir."""
        path = os.path.join(self.p['worlds_dir'], rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w', encoding='utf-8') as handle:
            handle.write(text)
        self.get_logger().info(f'wrote {rel}')

    def run(self) -> int:
        """Build the models and return the exit code."""
        p, log = self.p, self.get_logger()
        root = p['worlds_dir']
        if not os.path.isdir(root):
            log.error('FAIL: set worlds_dir to the hrq_worlds source folder')
            return 1
        terrain_dir = self.files.model_dir(self.files.terrain_model)
        try:
            with open(self.files.zones, encoding='utf-8') as handle:
                data = yaml.safe_load(handle)
            zones, rock_spec = validate_zones(data), data['rocks']
            terrain = load_terrain(terrain_dir)
            offset = parse_offset(read_files(terrain_dir)[terrain.world_file].decode('utf-8'))
            with open(self.files.catalogue, encoding='utf-8') as handle:
                spawn = yaml.safe_load(handle)['spawn']
            steep = [z for z in zones if z['kind'] == 'steep']
            if len(steep) != 1:
                raise ZoneError('need exactly one steep zone')
            keep_out = [embankment_polygon(steep[0]['embankment'],
                                           rock_spec['embankment_clear_m'])]
            written = self._rocks(rock_spec, terrain, offset,
                                  (float(spawn['x']), float(spawn['y'])), keep_out)
            self._embankment(steep[0], terrain, offset)
        except (OSError, KeyError, TerrainError, ZoneError, yaml.YAMLError) as error:
            log.error(f'FAIL: {type(error).__name__}: {error}')
            return 1
        log.info(f'{written} rocks over the whole map; embankment in zone {steep[0]["name"]}')
        return 0

    def _rocks(self, spec, terrain, offset, spawn, keep_out) -> int:
        """Write the rock model; return the number of rocks."""
        p = self.p
        name = self.files.rocks_model
        mesh_rng = np.random.default_rng([int(spec['seed']), 1])
        heights = []
        for k in range(int(spec['variants'])):
            mesh = rock(mesh_rng, p['rock_subdivisions'], p['rock_roughness'],
                        p['rock_flatness'])
            heights.append(float(np.ptp(mesh.vertices[:, 2])))
            self._write(os.path.join('models', name, 'meshes', f'rock_{k}.obj'),
                        obj_text(mesh, f'rock_{k}'))
        instances = place_rocks(spec, terrain, offset, heights, spawn, keep_out)
        base = f'model://{name}/'
        self._write(os.path.join('models', name, 'model.sdf'), rocks_sdf(
            name, instances, base + 'meshes/rock_{variant}.obj', base + p['rock_albedo'],
            base + p['rock_normal']))
        self._write(os.path.join('models', name, 'model.config'), feature_config(
            name, f'Rocks scattered over the whole map: {len(instances)} seeded instances '
                  f"(seed {spec['seed']}). Texture: ambientCG Rock030 (CC0)."))
        return len(instances)

    def _embankment(self, zone, terrain, offset) -> None:
        """Write the embankment model."""
        p, bank = self.p, zone['embankment']
        name = self.files.embankment_model
        z, depth = embankment_placement(bank, terrain, offset)
        mesh = embankment(bank['height_m'], bank['ramp_deg'], bank['back_deg'], bank['top_m'],
                          bank['width_m'], depth, p['ground_texture_m'])
        self._write(os.path.join('models', name, 'meshes', 'embankment.obj'),
                    obj_text(mesh, 'embankment'))
        ground = f'model://{self.files.terrain_model}/'
        self._write(os.path.join('models', name, 'model.sdf'), embankment_sdf(
            name, (bank['x'], bank['y'], z, bank['yaw']), f'model://{name}/meshes/embankment.obj',
            ground + p['ground_albedo'], ground + p['ground_normal']))
        self._write(os.path.join('models', name, 'model.config'), feature_config(
            name, f"Artificial earth embankment of zone {zone['name']}: "
                  f"{bank['ramp_deg']:g} deg ramp, {bank['height_m']:g} m high (D-024)."))


def main() -> int:
    """Run the node once and return the exit code."""
    rclpy.init()
    node = BuildZoneModels()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
