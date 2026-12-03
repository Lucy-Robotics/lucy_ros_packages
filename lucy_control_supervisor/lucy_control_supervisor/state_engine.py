# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from lucy_control_supervisor.run_context import _Ctx
from lucy_control_supervisor.run_context import _Run
from lucy_control_supervisor.state_machine import Event
from lucy_control_supervisor.state_machine import State
from lucy_control_supervisor.state_machine import STEP_STATES

_TERMINAL_REPLY_STATES = (State.READY, State.AWAITING_CALIBRATION, State.FAULT)
_WATCHED_STATES = STEP_STATES | {State.READY, State.AWAITING_CALIBRATION}


class StateEngine:

    def _on_enter(self, state: State) -> None:
        try:
            self._enter(state)
        except Exception as exc:
            self.get_logger().error(f"state hook failed on {state.value}: {exc}")

    def _enter(self, state: State) -> None:
        m = self._machine
        ctx = _Ctx(state, m.seq)
        self._recover_attempt, self._recover_at = 0, None
        self._degraded, self._degraded_reason = False, ""
        if state is State.STOPPING:
            if not m.reason:
                self._run = _Run(skip_foreign=self._runner.cm_running())
                self._active_waiter, self._pending_waiter = self._pending_waiter, None
            ctx.future = self._executor.submit(self._runner.terminate_children)
        elif state is State.PREPARING:
            ctx.phase = "cfg"
            ctx.future = self._executor.submit(self._load_cfg)
        elif state is State.FAULT:
            self._schedule_recover(ctx)
        self._publish_state()
        if state in _TERMINAL_REPLY_STATES:
            self._finish(state)
        self._ctx = ctx

    def _tick(self) -> None:
        try:
            for _ in range(self.MAX_STEPS_PER_TICK):
                if not self._step():
                    break
        except Exception as exc:
            self.get_logger().error(f"supervisor tick failed: {exc}")

    def _step(self) -> bool:
        m = self._machine
        ctx = self._ctx
        if ctx is None or ctx.seq != m.seq:
            return False
        result = self._check_children() if ctx.state in _WATCHED_STATES else None
        handler = self._handlers.get(ctx.state)
        if result is None and handler is not None:
            try:
                result = handler(ctx, self._mono())
            except Exception as exc:
                result = (Event.STEP_FAILED, str(exc) or type(exc).__name__)
        if result is None:
            return False
        event, reason = result
        if event is Event.FOREIGN_CM:
            self._fault_foreign = True
        elif event in (Event.CHILD_DIED, Event.TIMEOUT, Event.STEP_FAILED):
            self._fault_foreign = False
        return m.dispatch(event, reason)

    def _check_children(self):
        dead = self._runner.dead_children()
        if not dead:
            return None
        child = dead[0]
        reason = f"{child.name} exited with code {child.code}"
        if child.last_line:
            reason += f": {child.last_line}"
        return Event.CHILD_DIED, reason
