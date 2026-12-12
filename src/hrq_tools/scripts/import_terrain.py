#!/usr/bin/env python3
"""
Import a generated terrain into hrq_worlds as a Gazebo model, world and catalogue entry.

Reads gazebo_terrain_generator output (`.zip` or folder) and writes, under `worlds_dir`
(the hrq_worlds source folder):
  models/<name>/model.sdf, model.config, materials/textures/height_map.png
  worlds/<name>.sdf           (the terrain plus the models listed in `includes`)
  config/worlds/<name>.yaml   (world file and spawn point for hrq_bringup)
Only the heightmap is used: never the satellite texture or buildings (D-019, D-020). The
ground texture files must already be in the model folder. With crop_size_m > 0 the importer cuts
a square around (crop_center_x, crop_center_y), resamples it to crop_pixels and makes its centre
the new world origin (ground z = 0 there); the geographic origin moves with it. Usage:
  ros2 run hrq_tools import_terrain.py --ros-args --params-file \
    $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/import_terrain.yaml \
    -p terrain:=$HOME/hrq_data/terrain_raw/<name>.zip -p worlds_dir:=$PWD/src/hrq_worlds

Exit code 0 = files written; 1 = input rejected.
"""

import hashlib
import os
import posixpath
import sys

from hrq_tools.terrain import (crop, flattest_spot, heightmap_png, load_terrain,
                               parse_heightmap, parse_offset, parse_spherical, read_files,
                               shift_spherical, TerrainError)
from hrq_tools.terrain_model import (catalogue_entry, model_config, model_sdf, TerrainModel,
                                     world_sdf)
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

HEIGHTMAP = 'materials/textures/height_map.png'


def _digest(path: str) -> str:
    """Return ' (sha256 <first 16 hex>...)' for a file, '' for a folder."""
    if not os.path.isfile(path):
        return ''
    with open(path, 'rb') as handle:
        return f' (sha256 {hashlib.sha256(handle.read()).hexdigest()[:16]}...)'


class ImportTerrain(Node):
    """Writes the model, world and catalogue entry once, then exits."""

    def __init__(self) -> None:
        super().__init__('import_terrain')
        self.declare_parameter('terrain', '')
        self.declare_parameter('worlds_dir', '')
        self.declare_parameter('name', 'hrq_terrain')
        self.declare_parameter('diffuse', 'materials/textures/ground_diffuse.jpg')
        self.declare_parameter('normal', 'materials/textures/ground_normal.jpg')
        self.declare_parameter('texture_size_m', 4.0)
        self.declare_parameter('step_size_s', 0.001)
        self.declare_parameter('spawn_radius_m', 10.0)
        self.declare_parameter('spawn_search_m', 180.0)
        self.declare_parameter('spawn_step_m', 5.0)
        self.declare_parameter('spawn_yaw', 0.0)
        self.declare_parameter('spawn_center_x', 0.0)
        self.declare_parameter('spawn_center_y', 0.0)
        self.declare_parameter('crop_size_m', 0.0)
        self.declare_parameter('crop_center_x', 0.0)
        self.declare_parameter('crop_center_y', 0.0)
        self.declare_parameter('crop_pixels', 257)
        self.declare_parameter('includes', Parameter.Type.STRING_ARRAY)
        self.p = {name: value.value for name, value in self._parameters.items()}

    def _write(self, rel: str, data) -> None:
        path = os.path.join(self.p['worlds_dir'], rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        mode = 'wb' if isinstance(data, bytes) else 'w'
        with open(path, mode) as handle:
            handle.write(data)
        self.get_logger().info(f'wrote {rel}')

    def run(self) -> int:
        p, log = self.p, self.get_logger()
        if not p['terrain'] or not os.path.isdir(p['worlds_dir']):
            log.error('FAIL: set terrain (generator zip or folder) and worlds_dir '
                      '(the hrq_worlds source folder)')
            return 1
        model_dir = os.path.join('models', p['name'])
        includes = [name for name in (p['includes'] or []) if name]
        for name in includes:
            if not os.path.isfile(os.path.join(p['worlds_dir'], 'models', name, 'model.sdf')):
                log.error(f'FAIL: included model missing: models/{name}/model.sdf '
                          '(run build_zone_models.py first)')
                return 1
        for texture in (p['diffuse'], p['normal']):
            if not os.path.isfile(os.path.join(p['worlds_dir'], model_dir, texture)):
                log.error(f'FAIL: ground texture missing: {model_dir}/{texture}')
                return 1
        try:
            terrain = load_terrain(p['terrain'])
            files = read_files(p['terrain'])
            world_xml = files[terrain.world_file].decode('utf-8')
            uri, size = parse_heightmap(world_xml)
            offset = parse_offset(world_xml)
            spherical = parse_spherical(world_xml)
            name = os.path.basename(p['terrain'].rstrip('/'))
            source = f"Source: {name}{_digest(p['terrain'])}"
            if p['crop_size_m'] > 0.0:
                part = crop(terrain, offset, p['crop_center_x'], p['crop_center_y'],
                            p['crop_size_m'], p['crop_pixels'])
                terrain, offset = part.terrain, part.offset
                size = (terrain.size_x, terrain.size_y, terrain.size_z)
                spherical = shift_spherical(spherical, *part.shift)
                image = heightmap_png(terrain)
                source += (f", {p['crop_size_m']:g} m square around ({p['crop_center_x']:g}, "
                           f"{p['crop_center_y']:g}) resampled to {p['crop_pixels']} px")
            else:
                image = files[posixpath.normpath(posixpath.join(
                    posixpath.dirname(terrain.world_file), uri))]
            spawn = flattest_spot(terrain, offset, p['spawn_radius_m'], p['spawn_search_m'],
                                  p['spawn_step_m'], p['spawn_center_x'], p['spawn_center_y'])
        except (OSError, TerrainError) as error:
            log.error(f'FAIL: {error}')
            return 1
        source += (f"; origin lat {spherical['latitude_deg']:.5f}, "
                   f"lon {spherical['longitude_deg']:.5f}; "
                   'elevation: SRTM (NASA/USGS) via Mapbox Terrain-DEM.')
        model = TerrainModel(p['name'], HEIGHTMAP, size, offset, p['diffuse'], p['normal'],
                             p['texture_size_m'], source)
        self._write(os.path.join(model_dir, HEIGHTMAP), image)
        self._write(os.path.join(model_dir, 'model.sdf'), model_sdf(model))
        self._write(os.path.join(model_dir, 'model.config'), model_config(model))
        self._write(os.path.join('worlds', f"{p['name']}.sdf"),
                    world_sdf(model, spherical, p['step_size_s'], includes))
        self._write(os.path.join('config', 'worlds', f"{p['name']}.yaml"),
                    catalogue_entry(model, spawn, p['spawn_yaw']))
        log.info(f'terrain {size[0]:.1f} x {size[1]:.1f} m, relief {size[2]:.1f} m, '
                 f'offset {offset}')
        log.info(f'spawn x {spawn[0]:g} y {spawn[1]:g}, ground z {spawn[3]:.3f} m, '
                 f'max slope within {p["spawn_radius_m"]:g} m {spawn[2]:.1f} deg')
        return 0


def main() -> int:
    rclpy.init()
    node = ImportTerrain()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
