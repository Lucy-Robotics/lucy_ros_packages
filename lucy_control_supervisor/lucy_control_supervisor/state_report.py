# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import json
import os
import time

from lucy_control_supervisor import state_file
from lucy_control_supervisor.state_machine import State
from std_msgs.msg import String


class StateReport:

    def _finish(self, state: State) -> None:
        ok, message = state is not State.FAULT, self._final_message(state)
        log = self.get_logger()
        if state is State.FAULT:
            log.error(message)
        elif state is State.AWAITING_CALIBRATION:
            log.warning(message)
        else:
            log.info(message)
        waiter, self._active_waiter = self._active_waiter, None
        if waiter is not None:
            waiter.ok, waiter.message = ok, message
            waiter.event.set()

    def _final_message(self, state: State) -> str:
        run = self._run
        if state is State.FAULT:
            return self._machine.reason
        if state is State.AWAITING_CALIBRATION:
            return run.calibration
        note = ""
        if run.cfg is not None and run.cfg.use_gazebo_sim:
            note = (
                " Gazebo: if URDF hardware topology changed, restart Gazebo "
                "(gz_ros2_control loads URDF at spawn)."
            )
        return f"control stack restarted.{note}"

    def _payload(self) -> dict:
        payload = self._machine.snapshot()
        if payload["state"] == State.AWAITING_CALIBRATION.value:
            payload["reason"] = self._run.calibration
        if self._degraded:
            payload["reason"] = self._degraded_reason
        payload.update(
            degraded=self._degraded,
            recover_attempt=self._recover_attempt,
            recover_at=self._recover_at,
            supervisor_pid=os.getpid(),
            cm_pid=self._runner.cm_pid(),
            active=self._run.n_active,
            stamp=time.time(),
        )
        return payload

    def _publish_state(self) -> None:
        payload = self._payload()
        state_file.write_state(self.state_file, payload)
        msg = String()
        msg.data = json.dumps(payload)
        try:
            self._state_pub.publish(msg)
        except Exception as exc:
            self.get_logger().debug(f"state publish failed: {exc}")
