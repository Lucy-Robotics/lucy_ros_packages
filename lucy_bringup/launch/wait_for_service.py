#!/usr/bin/env python3
# Copyright 2026 Lucy Robotics Team
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

from __future__ import annotations

import sys
import time

READY = 0
TIMED_OUT = 2
INTERRUPTED = 130
POLL_S = 0.2


def wait_for_service(node, service: str, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while service not in dict(node.get_service_names_and_types()):
        if time.monotonic() >= deadline:
            return False
        time.sleep(POLL_S)
    return True


def main(argv: list[str]) -> int:
    import rclpy

    service, timeout_s = argv[1], float(argv[2])
    rclpy.init(args=[])
    try:
        node = rclpy.create_node("lucy_wait_for_service")
        if wait_for_service(node, service, timeout_s):
            node.get_logger().info(f"{service} is up")
            return READY
        node.get_logger().warning(f"{service} still missing after {timeout_s:g} s")
        return TIMED_OUT
    except KeyboardInterrupt:
        return INTERRUPTED
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main(sys.argv))
