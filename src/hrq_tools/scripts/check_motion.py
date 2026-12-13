#!/usr/bin/env python3
"""Drive forward for a fixed time and check that odometry moved far enough.

Usage:
  ros2 run hrq_tools check_motion.py --ros-args \
    --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/check_motion.yaml \
    -p use_sim_time:=true [-p odom_topic:=/other/odom]

Exit code 0 = robot moved more than min_distance_m, 1 = it did not, or timed out.
"""

import sys
import time

from geometry_msgs.msg import Twist
from hrq_tools.motion_check import evaluate
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class CheckMotion(Node):
    """Publishes a forward velocity and records odometry before and after."""

    def __init__(self) -> None:
        super().__init__('check_motion')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('linear_speed', 0.3)
        self.declare_parameter('duration_s', 3.0)
        self.declare_parameter('settle_s', 1.0)
        self.declare_parameter('min_distance_m', 0.5)
        self.declare_parameter('odom_timeout_s', 60.0)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('min_subscribers', 1)
        self.p = {name: self.get_parameter(name).value for name in (
            'cmd_vel_topic', 'odom_topic', 'linear_speed', 'duration_s', 'settle_s',
            'min_distance_m', 'odom_timeout_s', 'rate_hz', 'min_subscribers')}
        self.pose = None
        self.pub = self.create_publisher(Twist, self.p['cmd_vel_topic'], 10)
        self.create_subscription(
            Odometry, self.p['odom_topic'], self._on_odom, qos_profile_sensor_data)

    def _on_odom(self, msg: Odometry) -> None:
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _spin_until(self, done, wall_timeout: float) -> bool:
        """Handle messages until done() is true; return False after the timeout."""
        deadline = time.monotonic() + wall_timeout
        while rclpy.ok() and not done():
            if time.monotonic() > deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def _drive(self, speed: float, duration: float) -> bool:
        """Send a forward speed for a while, in simulation time; return False when it stalls."""
        cmd = Twist()
        cmd.linear.x = speed
        period = 1.0 / self.p['rate_hz']
        start = self.get_clock().now()
        next_pub = 0.0
        deadline = time.monotonic() + self.p['odom_timeout_s']
        while rclpy.ok():
            elapsed = (self.get_clock().now() - start).nanoseconds * 1e-9
            if elapsed >= duration:
                return True
            if time.monotonic() > deadline:
                return False
            if time.monotonic() >= next_pub:
                self.pub.publish(cmd)
                next_pub = time.monotonic() + period
            rclpy.spin_once(self, timeout_sec=0.01)
        return False

    def run(self) -> int:
        """Drive, stop and compare the positions; return the exit code."""
        p = self.p
        log = self.get_logger()
        # A new publisher is matched 0.2 to 2 s after it starts; commands sent before that are
        # dropped, so wait until the expected number of subscribers (e.g. the filter) matched it.
        log.info(f"waiting for odometry on {p['odom_topic']}, a valid clock and "
                 f"{p['min_subscribers']} subscriber(s) on {p['cmd_vel_topic']}")
        ready = self._spin_until(
            lambda: (self.pose is not None and self.get_clock().now().nanoseconds > 0
                     and self.pub.get_subscription_count() >= p['min_subscribers']),
            p['odom_timeout_s'])
        if not ready:
            log.error('FAIL: no odometry, clock or command subscriber before timeout')
            return 1
        start = self.pose
        log.info(f"driving at {p['linear_speed']} m/s for {p['duration_s']} s "
                 f"on {p['cmd_vel_topic']}")
        driven = self._drive(p['linear_speed'], p['duration_s'])
        for _ in range(5):
            self.pub.publish(Twist())
        if not driven:
            log.error('FAIL: clock stopped while driving (simulation paused?)')
            return 1
        self._drive(0.0, p['settle_s'])
        end = self.pose
        passed, distance = evaluate(start, end, p['min_distance_m'])
        verdict = 'PASS' if passed else 'FAIL'
        log.info(f'{verdict}: start=({start[0]:.3f}, {start[1]:.3f}) '
                 f'end=({end[0]:.3f}, {end[1]:.3f}) distance={distance:.3f} m '
                 f"(needs > {p['min_distance_m']} m)")
        return 0 if passed else 1


def main() -> int:
    """Run the node once and return the exit code."""
    rclpy.init()
    node = CheckMotion()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
