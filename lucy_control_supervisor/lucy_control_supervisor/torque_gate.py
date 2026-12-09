# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import json

from lucy_control_supervisor.controllers_spawn import torque_command_values
from lucy_control_supervisor.controllers_spawn import torque_enable_controllers
from lucy_control_supervisor.stack_config import _StackConfig
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import String


class TorqueGate:
    # Latched JSON list of joint names the LCP keeps limp while Control Robot is ON.
    DISABLED_JOINTS_TOPIC = "/lucy/disabled_joints"

    def _on_active_client(self, msg: String) -> None:
        """Control Robot ON when the latched client id is non-empty."""
        self._torque_enabled = bool(msg.data)
        self._publish_torque_commands()

    def _on_disabled_joints(self, msg: String) -> None:
        """Keep the listed joints limp (torque 0) even with Control Robot ON."""
        try:
            names = json.loads(msg.data or "[]")
        except ValueError:
            self.get_logger().warning(
                f"ignoring malformed {self.DISABLED_JOINTS_TOPIC}: {msg.data!r}"
            )
            return
        if not isinstance(names, list) or not all(isinstance(n, str) for n in names):
            self.get_logger().warning(
                f"{self.DISABLED_JOINTS_TOPIC} must be a JSON list of joint names"
            )
            return
        self._disabled_joints = frozenset(names)
        self._publish_torque_commands()

    def _bind_torque_controllers(self, cfg: _StackConfig) -> None:
        """Create a commands publisher for each torque_enable forward controller."""
        if cfg.use_gazebo_sim:
            return
        for name, joints in torque_enable_controllers(cfg.controllers_yaml):
            with self._torque_lock:
                pub, _old = self._torque_pubs.get(name, (None, None))
                if pub is None:
                    pub = self.create_publisher(
                        Float64MultiArray, f"/{name}/commands", 10
                    )
                self._torque_pubs[name] = (pub, joints)

    def _publish_torque_commands(self) -> None:
        """Write 1.0 or 0.0 on every joint of each torque_enable controller."""
        with self._torque_lock:
            pubs = list(self._torque_pubs.values())
        for pub, joints in pubs:
            msg = Float64MultiArray()
            msg.data = torque_command_values(
                self._torque_enabled, joints, self._disabled_joints
            )
            pub.publish(msg)
