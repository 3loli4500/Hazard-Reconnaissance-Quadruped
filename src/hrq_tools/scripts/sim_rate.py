#!/usr/bin/env python3
"""Measure the simulation's real-time factor from /clock and check it against a minimum.

Real-time factor = simulated seconds per wall-clock second (SYS-PRF-06: at least 0.5 with the
camera and all nodes running). Usage:
  ros2 run hrq_tools sim_rate.py --ros-args --params-file \
    $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/sim_rate.yaml

Exit code 0 = real-time factor >= min_rtf, 1 = lower or no clock.
"""

import sys
import time

from hrq_tools.sim_checks import real_time_factor
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


class SimRate(Node):
    """Records (wall time, sim time) pairs from the clock topic for a fixed wall-time window."""

    def __init__(self) -> None:
        super().__init__('sim_rate')
        self.declare_parameter('clock_topic', '/clock')
        self.declare_parameter('window_s', 20.0)
        self.declare_parameter('min_rtf', 0.5)
        self.declare_parameter('first_message_timeout_s', 10.0)
        self.p = {name: value.value for name, value in self._parameters.items()}
        self.samples = []

    def _on_clock(self, msg: Clock) -> None:
        self.samples.append((time.monotonic(), msg.clock.sec + msg.clock.nanosec * 1e-9))

    def run(self) -> int:
        """Compare simulation time with real time and return the exit code."""
        p, log = self.p, self.get_logger()
        self.create_subscription(Clock, p['clock_topic'], self._on_clock, qos_profile_sensor_data)
        deadline = time.monotonic() + p['first_message_timeout_s']
        while rclpy.ok() and not self.samples and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not self.samples:
            log.error(f"FAIL: no messages on {p['clock_topic']}")
            return 1
        self.samples.clear()
        end = time.monotonic() + p['window_s']
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
        rtf = real_time_factor(self.samples)
        passed = rtf >= p['min_rtf']
        sim = self.samples[-1][1] - self.samples[0][1] if len(self.samples) > 1 else 0.0
        log.info(f"{'PASS' if passed else 'FAIL'}: real-time factor {rtf:.3f} "
                 f"({sim:.1f} s simulated in {p['window_s']} s wall time; needs >= "
                 f"{p['min_rtf']})")
        return 0 if passed else 1


def main() -> int:
    """Run the node once and return the exit code."""
    rclpy.init()
    node = SimRate()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
