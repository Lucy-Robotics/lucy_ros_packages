from __future__ import annotations

from collections.abc import Callable

from rclpy.node import Node
from rclpy.wait_for_message import wait_for_message
from std_msgs.msg import Int32


def make_wait_uptime(node: Node) -> Callable[[str, float], bool]:
    def wait_uptime(topic: str, timeout_sec: float) -> bool:
        ok, _msg = wait_for_message(Int32, node, topic, time_to_wait=timeout_sec)
        return bool(ok)

    return wait_uptime
