#!/usr/bin/env python3
"""Check that the robot stands on the terrain surface: not sunk, not floating, upright, settled.

Reads the robot's true pose from Gazebo (`gz model -m <model> -p`) a few times and compares the
base height with the heightmap under it (the terrain model folder in hrq_worlds). This proves
that collision matches the heightmap the camera sees (SYS-SIM-02). Usage:
  ros2 run hrq_tools ground_check.py --ros-args --params-file \
    $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/ground_check.yaml \
    -p model:=<robot model name> \
    -p terrain:=$(ros2 pkg prefix hrq_worlds)/share/hrq_worlds/models/hrq_terrain

Exit code 0 = pass, 1 = fail or no pose. Run it while the robot stands still.
"""

import subprocess
import sys
import time

from hrq_tools.sim_checks import ground_verdict, parse_gz_pose
from hrq_tools.terrain import height_at, load_terrain, parse_offset, read_files, TerrainError
import rclpy
from rclpy.node import Node


class GroundCheck(Node):
    """Samples the robot pose from Gazebo and logs the clearance verdict."""

    def __init__(self) -> None:
        super().__init__('ground_check')
        self.declare_parameter('model', '')
        self.declare_parameter('terrain', '')
        self.declare_parameter('samples', 5)
        self.declare_parameter('interval_s', 0.5)
        self.declare_parameter('gz_timeout_s', 10.0)
        self.declare_parameter('min_clearance_m', 0.10)
        self.declare_parameter('max_clearance_m', 0.60)
        self.declare_parameter('max_tilt_rad', 0.35)
        self.declare_parameter('max_z_change_m', 0.02)
        self.p = {name: value.value for name, value in self._parameters.items()}

    def _pose(self):
        out = subprocess.run(['gz', 'model', '-m', self.p['model'], '-p'], capture_output=True,
                             text=True, timeout=self.p['gz_timeout_s'], check=False)
        return parse_gz_pose(out.stdout)

    def run(self) -> int:
        """Watch the standing robot for a while and return the exit code."""
        p, log = self.p, self.get_logger()
        if not p['model'] or not p['terrain']:
            log.error('FAIL: set model (robot model name in Gazebo) and terrain (model folder)')
            return 1
        try:
            terrain = load_terrain(p['terrain'])
            offset = parse_offset(read_files(p['terrain'])[terrain.world_file].decode('utf-8'))
            poses, ground = [], []
            for i in range(p['samples']):
                if i:
                    time.sleep(p['interval_s'])
                pose = self._pose()
                poses.append(pose)
                ground.append(height_at(terrain, offset, pose[0], pose[1]))
        except (OSError, TerrainError, ValueError, subprocess.TimeoutExpired) as error:
            log.error(f'FAIL: {error}')
            return 1
        x, y, z = poses[-1][:3]
        log.info(f'robot at x {x:.2f} y {y:.2f} z {z:.3f}; ground {ground[-1]:.3f}; '
                 f'clearance {z - ground[-1]:.3f} m ({len(poses)} samples)')
        passed, problems = ground_verdict(poses, ground, p['min_clearance_m'],
                                          p['max_clearance_m'], p['max_tilt_rad'],
                                          p['max_z_change_m'])
        if passed:
            log.info('PASS: robot stands on the terrain surface')
        else:
            log.error('FAIL: ' + '; '.join(problems))
        return 0 if passed else 1


def main() -> int:
    """Run the node once and return the exit code."""
    rclpy.init()
    node = GroundCheck()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
