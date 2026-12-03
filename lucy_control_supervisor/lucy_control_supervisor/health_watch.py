# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import time

from controller_manager_msgs.srv import ListControllers
from lucy_control_supervisor.run_context import _Ctx
from lucy_control_supervisor.state_machine import Event


class HealthWatch:

    def _schedule_recover(self, ctx: _Ctx) -> None:
        if not self.get_parameter("auto_recover").value:
            return
        limit = int(self.get_parameter("auto_recover_max").value)
        log = self.get_logger()
        if self._fault_foreign:
            log.warning(
                "auto_recover: not retrying, another stack owns the controller_manager"
            )
            return
        if self._recover_count >= limit:
            log.error(f"auto_recover: giving up after {self._recover_count} attempt(s)")
            return
        delay = self.RECOVER_BASE_S * 2**self._recover_count
        ctx.until = self._mono() + delay
        self._recover_attempt = self._recover_count + 1
        self._recover_at = time.time() + delay
        log.warning(
            f"auto_recover: attempt {self._recover_attempt}/{limit} in {delay:.0f}s"
        )

    def _on_fault(self, ctx: _Ctx, now: float):
        if not ctx.until or now < ctx.until:
            return None
        self._recover_count += 1
        return Event.RESTART, ""

    def _on_ready(self, ctx: _Ctx, now: float):
        if ctx.phase == "start":
            ctx.phase = "watch"
            ctx.ready_since = now
            ctx.next_call = now + self.DEGRADED_POLL_S
        if self._recover_count and now - ctx.ready_since >= self.RECOVER_RESET_S:
            self._recover_count = 0
        run = self._run
        cfg = run.cfg
        if cfg is None or cfg.use_gazebo_sim or cfg.gazebo_only or run.n_active <= 0:
            return None
        if ctx.pending is not None:
            if not ctx.pending.done():
                return None
            pending, ctx.pending = ctx.pending, None
            try:
                result = pending.result()
            except Exception:
                result = None
            if result is not None:
                self._set_degraded(result.controller, run.n_active)
        elif now >= ctx.next_call:
            ctx.next_call = now + self.DEGRADED_POLL_S
            ctx.pending = self._list_controllers_async()
        return None

    def _set_degraded(self, controllers, expected: int) -> None:
        inactive = [c.name for c in controllers if c.state != "active"]
        active = len(controllers) - len(inactive)
        degraded = active < expected
        reason = (
            f"{active}/{expected} controllers active: inactive {', '.join(inactive)}"
            if degraded
            else ""
        )
        if degraded == self._degraded and reason == self._degraded_reason:
            return
        self._degraded, self._degraded_reason = degraded, reason
        if degraded:
            self.get_logger().warning(reason)
        else:
            self.get_logger().info("controllers active again")
        self._publish_state()

    def _list_controllers_async(self):
        if not self._list_client.service_is_ready():
            return None
        return self._list_client.call_async(ListControllers.Request())
