# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from lucy_control_supervisor.controllers_spawn import torque_command_values
from lucy_control_supervisor.controllers_spawn import torque_enable_controllers
from lucy_control_supervisor.stack_config import _StackConfig
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import String


class TorqueGate:

    def _on_active_client(self, msg: String) -> None:
        """Control Robot ON when the latched client id is non-empty."""
        self._torque_enabled = bool(msg.data)
        self._publish_torque_commands()

    def _bind_torque_controllers(self, cfg: _StackConfig) -> None:
        """Create a commands publisher for each torque_enable forward controller."""
        if cfg.use_gazebo_sim:
            return
        for name, count in torque_enable_controllers(cfg.controllers_yaml):
            with self._torque_lock:
                pub, _old = self._torque_pubs.get(name, (None, None))
                if pub is None:
                    pub = self.create_publisher(
                        Float64MultiArray, f"/{name}/commands", 10
                    )
                self._torque_pubs[name] = (pub, count)

    def _publish_torque_commands(self) -> None:
        """Write 1.0 or 0.0 on every joint of each torque_enable controller."""
        with self._torque_lock:
            pubs = list(self._torque_pubs.values())
        for pub, count in pubs:
            msg = Float64MultiArray()
            msg.data = torque_command_values(self._torque_enabled, count)
            pub.publish(msg)
