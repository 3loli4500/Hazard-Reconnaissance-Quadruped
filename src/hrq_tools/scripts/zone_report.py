#!/usr/bin/env python3
"""
Report every terrain zone and check it against its criteria in zones.yaml (SYS-SIM-02).

Natural zones (flat, rolling): mean, p90 and max slope of the heightmap inside the polygon.
Steep zone: slope of the generated embankment's ramp faces. Rocks (scattered over the whole map,
D-032): their number and sizes, and that every coverage cell of the map holds enough of them.
Reads the installed (or source) hrq_worlds folder.
Usage:
  ros2 run hrq_tools zone_report.py --ros-args --params-file \
    $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/zone_report.yaml \
    -p worlds_dir:=$(ros2 pkg prefix hrq_worlds)/share/hrq_worlds

Exit code 0 = every zone passes; 1 otherwise.
"""

import os
import sys

from hrq_tools.meshes import parse_obj
from hrq_tools.terrain import (load_terrain, parse_offset, read_files, terrain_bounds,
                               TerrainError)
from hrq_tools.zones import (KINDS, rock_coverage, rock_poses, slope_stats, validate_zones,
                             zone_verdict, ZoneError)
import numpy as np
import rclpy
from rclpy.node import Node
import yaml


class ZoneReport(Node):
    """Measures each zone once and logs the verdict."""

    def __init__(self) -> None:
        super().__init__('zone_report')
        self.declare_parameter('worlds_dir', '')
        self.declare_parameter('zones_file', 'config/zones.yaml')
        self.declare_parameter('terrain_model', 'hrq_terrain')
        self.declare_parameter('rocks_model', 'hrq_rocks')
        self.declare_parameter('embankment_model', 'hrq_embankment')
        self.declare_parameter('max_walkable_face_deg', 60.0)
        self.p = {name: value.value for name, value in self._parameters.items()}

    def _read(self, *parts: str) -> str:
        with open(os.path.join(self.p['worlds_dir'], *parts), encoding='utf-8') as handle:
            return handle.read()

    def _rocks_ok(self, rocks, spec, bounds) -> bool:
        """Log and check the rock count, sizes and coverage of the map."""
        log = self.get_logger()
        sizes = np.array([size for _, _, size in rocks]) if rocks else np.zeros(0)
        counts = rock_coverage([(x, y) for x, y, _ in rocks], bounds, spec['coverage_cell_m'])
        covered = int((counts >= spec['min_per_cell']).sum())
        ok = len(rocks) >= int(spec['count']) and covered == counts.size
        size_text = f'{sizes.min():.2f} to {sizes.max():.2f} m' if len(sizes) else 'none'
        log.info(f"{'PASS' if ok else 'FAIL'} rocks: {len(rocks)} (needs {int(spec['count'])}), "
                 f'sizes {size_text}; {covered} of {counts.size} cells of '
                 f"{spec['coverage_cell_m']:g} m hold >= {spec['min_per_cell']} "
                 f'(fewest in a cell: {int(counts.min())}, most: {int(counts.max())})')
        return ok

    def run(self) -> int:
        p, log = self.p, self.get_logger()
        try:
            data = yaml.safe_load(self._read(p['zones_file']))
            zones, rock_spec = validate_zones(data), data['rocks']
            terrain_dir = os.path.join(p['worlds_dir'], 'models', p['terrain_model'])
            terrain = load_terrain(terrain_dir)
            offset = parse_offset(read_files(terrain_dir)[terrain.world_file].decode('utf-8'))
            rocks = rock_poses(self._read('models', p['rocks_model'], 'model.sdf'))
            bank = parse_obj(self._read('models', p['embankment_model'], 'meshes',
                                        'embankment.obj'))
        except (OSError, TerrainError, ZoneError, ValueError, yaml.YAMLError) as error:
            log.error(f'FAIL: {error}')
            return 1
        failed = []
        for zone in zones:
            try:
                measured = slope_stats(terrain, offset, [tuple(v) for v in zone['polygon']])
            except ZoneError as error:
                log.error(f"FAIL: zone {zone['name']}: {error}")
                return 1
            ground = (f"ground mean {measured['mean_deg']:.1f} / p90 {measured['p90_deg']:.1f}"
                      f" / max {measured['max_deg']:.1f} deg, area {measured['area_m2']:.0f} m2")
            if zone['kind'] == 'steep':
                slopes = bank.face_slopes_deg()
                walkable = slopes[slopes < p['max_walkable_face_deg']]
                measured['feature_slope_deg'] = float(walkable.max())
            ok, why = zone_verdict(zone, measured)
            log.info(f"{'PASS' if ok else 'FAIL'} {zone['name']} ({zone['kind']}"
                     f"{', artificial' if zone.get('embankment', {}).get('artificial') else ''}"
                     f'): {why}; {ground}')
            if not ok:
                failed.append(zone['name'])
        kinds = {zone['kind'] for zone in zones}
        missing = [k for k in KINDS if k not in kinds]
        if missing:
            failed.append('missing kinds: ' + ', '.join(missing))
        if not self._rocks_ok(rocks, rock_spec, terrain_bounds(terrain, offset)):
            failed.append('rocks')
        if failed:
            log.error('FAIL: ' + '; '.join(failed))
            return 1
        log.info(f'PASS: {len(zones)} zones ({", ".join(KINDS)}) and rocks over the whole map')
        return 0


def main() -> int:
    rclpy.init()
    node = ZoneReport()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
