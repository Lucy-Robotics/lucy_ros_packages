# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from lucy_control_supervisor.calibration_status import calibration_message
from lucy_control_supervisor.controllers_spawn import torque_publishers_matched
from lucy_control_supervisor.run_context import _Ctx
from lucy_control_supervisor.stack_plan import plan_for
from lucy_control_supervisor.stack_plan import terminal_for
from lucy_control_supervisor.stack_steps import StackRunner
from lucy_control_supervisor.state_machine import Event


class StartupSteps:

    def _on_stopping(self, ctx: _Ctx, now: float):
        if ctx.future is None or not ctx.future.done():
            return None
        exc = ctx.future.exception()
        if exc is not None:
            self.get_logger().error(f"stopping the children failed: {exc}")
        return Event.ALL_STOPPED, ""

    def _on_preparing(self, ctx: _Ctx, now: float):
        run = self._run
        if ctx.phase == "cfg":
            if not ctx.future.done():
                return None
            run.cfg, run.missing = ctx.future.result()
            ctx.phase, ctx.deadline = "inputs", now + self.READY_TIMEOUT_S
        if ctx.phase == "inputs":
            cfg = run.cfg
            inputs = (cfg.urdf_path, cfg.base_path, cfg.controllers_yaml)
            missing = [p for p in inputs if not p.exists()]
            if missing and now < ctx.deadline:
                return None
            if missing:
                return Event.STEP_FAILED, f"missing path: {missing[0]}"
            if cfg.use_gazebo_sim or cfg.gazebo_only or run.skip_foreign:
                ctx.phase = "xacro"
            else:
                ctx.phase, ctx.until = "settle", now + self.DISCOVERY_SETTLE_S
        if ctx.phase == "settle":
            if now < ctx.until:
                return None
            foreign = self._runner.foreign_controller_managers(
                self.CONTROLLER_MANAGER_NODE
            )
            if foreign:
                return Event.FOREIGN_CM, (
                    f"controller_manager already running ({', '.join(foreign)}) "
                    "and not owned by this supervisor. Two of them drive the "
                    "same joints, so refusing to start a second. Stop the "
                    "other Lucy stack, then retry."
                )
            ctx.phase = "xacro"
        if ctx.phase == "xacro":
            ctx.future = self._executor.submit(
                self._runner.expand_robot_description, run.cfg
            )
            ctx.phase = "xacro_wait"
        if ctx.phase == "xacro_wait":
            if not ctx.future.done():
                return None
            run.urdf_xml = ctx.future.result()
            cfg, uncalibrated = run.cfg, bool(run.missing)
            flags = (cfg.use_gazebo_sim, cfg.gazebo_only, cfg.use_mock_hardware)
            self._machine.set_plan(
                plan_for(*flags, uncalibrated, cfg.bridge_when_uncalibrated),
                terminal_for(*flags, uncalibrated),
            )
            if uncalibrated:
                run.calibration = calibration_message(cfg, run.missing)
            return Event.STEP_DONE, ""
        return None

    def _on_starting_rsp(self, ctx: _Ctx, now: float):
        run = self._run
        if ctx.phase == "start":
            self._runner.start_rsp(run.cfg, run.urdf_xml)
            ctx.phase, ctx.deadline = "wait", now + self.READY_TIMEOUT_S
        if self._runner.rsp_ready():
            return Event.STEP_DONE, ""
        if now >= ctx.deadline:
            return Event.TIMEOUT, (
                "robot_state_publisher did not publish /robot_description within "
                f"{self.READY_TIMEOUT_S:.0f}s"
            )
        return None

    def _on_starting_cm(self, ctx: _Ctx, now: float):
        if ctx.phase == "start":
            self._runner.start_cm(self._run.cfg)
            ctx.phase, ctx.deadline = "wait", now + self.READY_TIMEOUT_S
        if self._runner.cm_ready():
            return Event.STEP_DONE, ""
        if now >= ctx.deadline:
            return Event.TIMEOUT, (
                "controller_manager did not offer list_controllers within "
                f"{self.READY_TIMEOUT_S:.0f}s"
            )
        return None

    def _on_starting_bridges(self, ctx: _Ctx, now: float):
        run = self._run
        self._runner.start_bridges(run.cfg, run.urdf_xml)
        return Event.STEP_DONE, ""

    def _on_spawning(self, ctx: _Ctx, now: float):
        run = self._run
        if ctx.phase == "start":
            run.job = self._runner.start_spawn(run.cfg)
            n = max(len(run.job.names), 1)
            ctx.phase = "spawn"
            ctx.deadline = (
                now
                + self._runner.SPAWNER_TIMEOUT_S
                + self._runner.SPAWNER_PER_CONTROLLER_S * (n - 1)
                + self.SPAWN_MARGIN_S
            )
        if ctx.phase == "spawn":
            if not self._runner.spawn_done(run.job):
                if now >= ctx.deadline:
                    return Event.TIMEOUT, "spawner did not finish in time"
                return None
            names = run.job.result()
            if not names:
                return Event.STEP_DONE, ""
            run.n_active = len(names)
            self._bind_torque_controllers(run.cfg)
            ctx.phase, ctx.deadline = "torque", now + self.TORQUE_MATCH_TIMEOUT_S
        if ctx.phase == "torque":
            with self._torque_lock:
                matched = torque_publishers_matched(self._torque_pubs)
            if not matched and now < ctx.deadline:
                return None
            if not matched:
                self.get_logger().warning(
                    "torque_enable command publishers unmatched after "
                    f"{self.TORQUE_MATCH_TIMEOUT_S:.0f}s; publishing anyway"
                )
            self._publish_torque_commands()
            return Event.STEP_DONE, ""
        return None

    def _on_waiting_sim(self, ctx: _Ctx, now: float):
        if ctx.phase == "start":
            ctx.phase, ctx.deadline = "poll", now + self.SIM_CONTROLLERS_TIMEOUT_S
        if ctx.pending is not None:
            if not ctx.pending.done():
                pass
            else:
                pending, ctx.pending = ctx.pending, None
                try:
                    result = pending.result()
                except Exception:
                    result = None
                if result is not None and any(
                    c.state == "active" for c in result.controller
                ):
                    return Event.STEP_DONE, ""
        elif now >= ctx.next_call:
            ctx.next_call = now + self.SIM_POLL_PERIOD_S
            ctx.pending = self._list_controllers_async()
        if now >= ctx.deadline:
            return Event.TIMEOUT, (
                f"no active controller on {StackRunner.LIST_CONTROLLERS_SERVICE} "
                f"within {self.SIM_CONTROLLERS_TIMEOUT_S:.0f}s"
            )
        return None
