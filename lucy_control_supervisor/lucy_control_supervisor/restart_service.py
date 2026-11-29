# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from lucy_control_supervisor.run_context import _Waiter
from lucy_control_supervisor.state_machine import Event
import rclpy
from std_srvs.srv import Trigger


class RestartService:

    def _autostart(self) -> None:
        self._autostart_timer.cancel()
        self._machine.dispatch(Event.RESTART)

    def _on_restart(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        waiter = _Waiter()
        with self._trigger_lock:
            self._pending_waiter = waiter
            accepted = self._machine.dispatch(Event.RESTART)
            if not accepted:
                self._pending_waiter = None
            else:
                self._recover_count = 0
        if not accepted:
            response.success, response.message = False, "restart already in progress"
            self.get_logger().error(response.message)
            return response
        while not waiter.event.wait(0.25):
            if not rclpy.ok():
                response.success, response.message = False, "supervisor shutting down"
                return response
        response.success, response.message = waiter.ok, waiter.message
        return response
