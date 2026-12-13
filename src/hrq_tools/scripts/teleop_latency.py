#!/usr/bin/env python3
"""Measure teleop latency end to end: injected /joy -> teleop -> safety filter -> cmd topic.

Run the teleop launch with enable_joy:=false (no real joystick driver) and the safety filter.
Each trial: (1) idle, then enable + full forward stick, time until a forward command appears
(SYS-PRF-04); (2) while driving, press the e-stop button, time until the command is zero
(SYS-PRF-05); (3) reset the e-stop and re-arm with a released stick.

  ros2 run hrq_tools teleop_latency.py --ros-args \
    --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/teleop_latency.yaml

Exit code 0 = every trial within both limits, 1 = otherwise.
"""

import sys
import time
from typing import Callable, List, Optional

from geometry_msgs.msg import Twist
from hrq_tools.latency import passes, summarize
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy


class TeleopLatency(Node):
    """Injects joystick messages and timestamps the resulting velocity commands."""

    def __init__(self) -> None:
        super().__init__('teleop_latency')
        names = {
            'joy_topic': '/joy', 'cmd_topic': '/cmd_vel', 'joy_buttons': 13, 'joy_axes': 6,
            'enable_button': 5, 'forward_axis': 1, 'estop_button': 1, 'reset_button': 9,
            'trials': 20, 'max_drive_latency_ms': 200.0, 'max_estop_latency_ms': 100.0,
            'moving_epsilon': 0.01, 'publish_rate_hz': 20.0, 'response_timeout_s': 2.0,
            'discovery_wait_s': 2.0,
        }
        for name, default in names.items():
            self.declare_parameter(name, default)
        self.p = {name: self.get_parameter(name).value for name in names}
        self.joy_pub = self.create_publisher(Joy, self.p['joy_topic'], 10)
        self.cmds: List[tuple] = []
        self.create_subscription(Twist, self.p['cmd_topic'], self._on_cmd, 10)

    def _on_cmd(self, msg: Twist) -> None:
        self.cmds.append((time.monotonic(), msg))

    def _joy(self, enable: bool = False, forward: float = 0.0, estop: bool = False,
             reset: bool = False) -> Joy:
        """Return a joystick message with the given stick and buttons."""
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = [0.0] * self.p['joy_axes']
        msg.buttons = [0] * self.p['joy_buttons']
        msg.axes[self.p['forward_axis']] = forward
        msg.buttons[self.p['enable_button']] = int(enable)
        msg.buttons[self.p['estop_button']] = int(estop)
        msg.buttons[self.p['reset_button']] = int(reset)
        return msg

    def _hold(self, joy: Joy, duration_s: float,
              until: Optional[Callable[[Twist], bool]] = None) -> Optional[float]:
        """Publish `joy` repeatedly; return seconds until a command satisfies `until`."""
        start = time.monotonic()
        first = len(self.cmds)
        period = 1.0 / self.p['publish_rate_hz']
        next_pub = start
        while rclpy.ok() and time.monotonic() - start < duration_s:
            now = time.monotonic()
            if now >= next_pub:
                joy.header.stamp = self.get_clock().now().to_msg()
                self.joy_pub.publish(joy)
                next_pub = now + period
            rclpy.spin_once(self, timeout_sec=0.001)
            if until is not None:
                for stamp, cmd in self.cmds[first:]:
                    if until(cmd):
                        return stamp - start
                first = len(self.cmds)
        return None

    def _moving(self, cmd: Twist) -> bool:
        return cmd.linear.x > self.p['moving_epsilon']

    def _stopped(self, cmd: Twist) -> bool:
        return abs(cmd.linear.x) <= self.p['moving_epsilon']

    def run(self) -> int:
        """Run all drive and e-stop trials and return the exit code."""
        p = self.p
        log = self.get_logger()
        self._hold(self._joy(), p['discovery_wait_s'])
        drive_ms: List[float] = []
        estop_ms: List[float] = []
        timeout = p['response_timeout_s']
        for trial in range(1, p['trials'] + 1):
            # Reset the e-stop and re-arm with a released stick, then go idle.
            self._hold(self._joy(reset=True), 0.2)
            self._hold(self._joy(enable=True), 0.3)
            self._hold(self._joy(), 0.8)
            # SYS-PRF-04: enable + full forward stick.
            t = self._hold(self._joy(enable=True, forward=1.0), timeout, self._moving)
            if t is None:
                log.error(f'trial {trial}: no forward command within {timeout} s')
            else:
                drive_ms.append(t * 1000.0)
            self._hold(self._joy(enable=True, forward=1.0), 0.3)
            # SYS-PRF-05: e-stop while driving.
            t = self._hold(self._joy(enable=True, forward=1.0, estop=True), timeout,
                           self._stopped)
            if t is None:
                log.error(f'trial {trial}: no stop within {timeout} s of the e-stop')
            else:
                estop_ms.append(t * 1000.0)
            self._hold(self._joy(), 0.2)
        self._hold(self._joy(reset=True), 0.2)

        ok = True
        for label, values, limit in (
                ('joystick -> velocity (SYS-PRF-04)', drive_ms, p['max_drive_latency_ms']),
                ('e-stop -> zero velocity (SYS-PRF-05)', estop_ms, p['max_estop_latency_ms'])):
            s = summarize(values)
            good = passes(values, p['trials'], limit)
            ok = ok and good
            log.info(f"{'PASS' if good else 'FAIL'}: {label}: {s['count']}/{p['trials']} trials, "
                     f"min {s['min']:.1f} ms, median {s['median']:.1f} ms, "
                     f"max {s['max']:.1f} ms (limit {limit:.0f} ms)")
        return 0 if ok else 1


def main() -> int:
    """Run the node once and return the exit code."""
    rclpy.init()
    node = TeleopLatency()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
