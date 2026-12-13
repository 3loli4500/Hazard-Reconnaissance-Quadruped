#!/usr/bin/env python3
"""Report a generated terrain's size, elevation and slopes, and check it is usable (SYS-SIM-02).

Reads gazebo_terrain_generator output (`.zip` or folder). Usage:
  ros2 run hrq_tools terrain_report.py --ros-args --params-file \
    $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/terrain_report.yaml \
    -p terrain:=$HOME/hrq_data/terrain_raw/<name>.zip

Exit code 0 = 16-bit heightmap, extent in range and every slope class present; 1 otherwise.
"""

import sys

from hrq_tools.terrain import evaluate, load_terrain, SlopeClasses, summarize, TerrainError
import rclpy
from rclpy.node import Node

SHARES = ('flat', 'rolling', 'steep')


class TerrainReport(Node):
    """Loads a terrain once and logs its summary and verdict."""

    def __init__(self) -> None:
        super().__init__('terrain_report')
        self.declare_parameter('terrain', '')
        self.declare_parameter('flat_max_deg', 5.0)
        self.declare_parameter('rolling_max_deg', 15.0)
        self.declare_parameter('steep_min_deg', 20.0)
        self.declare_parameter('required_bit_depth', 16)
        self.declare_parameter('min_extent_m', 150.0)
        self.declare_parameter('max_extent_m', 300.0)
        for name in SHARES:
            self.declare_parameter(f'min_{name}_share', 0.0)
        self.p = {name: value.value for name, value in self._parameters.items()}

    def run(self) -> int:
        """Print the report and return the exit code."""
        p = self.p
        log = self.get_logger()
        if not p['terrain']:
            log.error('FAIL: set the terrain parameter to a generator .zip or folder')
            return 1
        try:
            terrain = load_terrain(p['terrain'])
        except (OSError, TerrainError) as error:
            log.error(f'FAIL: {error}')
            return 1
        classes = SlopeClasses(p['flat_max_deg'], p['rolling_max_deg'], p['steep_min_deg'])
        s = summarize(terrain, classes)
        log.info(f"{p['terrain']} ({terrain.world_file})")
        log.info(f"extent {s['size_x_m']:.1f} x {s['size_y_m']:.1f} m, "
                 f"{s['pixels_x']} x {s['pixels_y']} px, {s['spacing_m']:.2f} m/px, "
                 f"{s['bit_depth']}-bit")
        log.info(f"elevation {s['elevation_min_m']:.1f} to {s['elevation_max_m']:.1f} m "
                 f"(relief {s['elevation_max_m'] - s['elevation_min_m']:.1f} m)")
        log.info(f"slope median {s['slope_p50_deg']:.1f} deg, 90th percentile "
                 f"{s['slope_p90_deg']:.1f} deg, max {s['slope_max_deg']:.1f} deg")
        log.info(f"flat (< {classes.flat_max_deg:g} deg) {s['flat_share']:.1%}, rolling "
                 f'({classes.flat_max_deg:g} to {classes.rolling_max_deg:g} deg) '
                 f"{s['rolling_share']:.1%}, steep (> {classes.steep_min_deg:g} deg) "
                 f"{s['steep_share']:.1%}")
        passed, problems = evaluate(
            s, p['required_bit_depth'], p['min_extent_m'], p['max_extent_m'],
            {name: p[f'min_{name}_share'] for name in SHARES})
        if passed:
            log.info('PASS: terrain usable for the four zones (rocky zone added with models)')
        else:
            log.error('FAIL: ' + '; '.join(problems))
        return 0 if passed else 1


def main() -> int:
    """Run the node once and return the exit code."""
    rclpy.init()
    node = TerrainReport()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
