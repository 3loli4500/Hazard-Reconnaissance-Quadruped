#!/usr/bin/env python3
"""Measure a topic's message rate and check it against a minimum.

Subscribes without deserialising messages, so large images are counted accurately (the
Python `ros2 topic hz` undercounts them). Usage:
  ros2 run hrq_tools topic_rate.py --ros-args --params-file \
    $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/topic_rate.yaml \
    -p topic:=/camera/image_raw -p msg_type:=sensor_msgs/msg/Image -p min_rate_hz:=15.0

Exit code 0 = rate >= min_rate_hz, 1 = lower, no messages, or unknown type.
"""

import sys
import time

from hrq_tools.rate import average_rate, rate_ok
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message


class TopicRate(Node):
    """Counts message arrivals on one topic for a fixed wall-time window."""

    def __init__(self) -> None:
        super().__init__('topic_rate')
        self.declare_parameter('topic', '/camera/image_raw')
        self.declare_parameter('msg_type', 'sensor_msgs/msg/Image')
        self.declare_parameter('window_s', 10.0)
        self.declare_parameter('min_rate_hz', 15.0)
        self.declare_parameter('first_message_timeout_s', 10.0)
        self.declare_parameter('reliability', 'reliable')
        self.declare_parameter('qos_depth', 5)
        self.p = {name: self.get_parameter(name).value for name in (
            'topic', 'msg_type', 'window_s', 'min_rate_hz', 'first_message_timeout_s',
            'reliability', 'qos_depth')}
        self.stamps = []

    def _on_msg(self, _raw: bytes) -> None:
        self.stamps.append(time.monotonic())

    def run(self) -> int:
        """Count messages for the set time and return the exit code."""
        p = self.p
        log = self.get_logger()
        try:
            msg_class = get_message(p['msg_type'])
        except (AttributeError, ModuleNotFoundError, ValueError) as error:
            log.error(f"FAIL: unknown message type {p['msg_type']}: {error}")
            return 1
        if p['reliability'] not in ('reliable', 'best_effort'):
            log.error(f"FAIL: reliability must be reliable or best_effort, not {p['reliability']}")
            return 1
        qos = QoSProfile(
            depth=p['qos_depth'], history=HistoryPolicy.KEEP_LAST,
            reliability=(ReliabilityPolicy.RELIABLE if p['reliability'] == 'reliable'
                         else ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(msg_class, p['topic'], self._on_msg, qos, raw=True)
        deadline = time.monotonic() + p['first_message_timeout_s']
        while rclpy.ok() and not self.stamps and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not self.stamps:
            log.error(f"FAIL: no messages on {p['topic']}")
            return 1
        self.stamps.clear()
        end = time.monotonic() + p['window_s']
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
        rate = average_rate(self.stamps)
        passed = rate_ok(rate, p['min_rate_hz'])
        log.info(f"{'PASS' if passed else 'FAIL'}: {p['topic']} {rate:.2f} Hz over "
                 f"{p['window_s']} s, {len(self.stamps)} messages, {p['reliability']} "
                 f"(needs >= {p['min_rate_hz']} Hz)")
        return 0 if passed else 1


def main() -> int:
    """Run the node once and return the exit code."""
    rclpy.init()
    node = TopicRate()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
