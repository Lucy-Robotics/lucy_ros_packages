# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from concurrent.futures import Future
from types import SimpleNamespace

from lucy_control_supervisor.state_machine import Event
from lucy_control_supervisor.state_machine import State
from mixin_fakes import done
from mixin_host import Host
from mixin_host import stack_config
import pytest


class Job:

    def __init__(self, names, finished=True):
        self.names = names
        self.finished = finished

    def result(self):
        return self.names


@pytest.fixture
def host(tmp_path):
    return Host(tmp_path / "state", cfg=stack_config(tmp_path))


def restart(host):
    host._machine.dispatch(Event.RESTART)
    host._tick()


def test_hardware_start_runs_every_step_in_order_and_ends_ready(host):
    host._runner.job = Job(["arm_controller"])
    restart(host)
    assert host.state is State.PREPARING
    host.advance(host.DISCOVERY_SETTLE_S)
    assert host.state is State.READY
    assert host._runner.calls == ["terminate", ("rsp", "<robot/>"), "cm", "bridges"]
    assert host._run.n_active == 1


def test_preparing_refuses_a_foreign_controller_manager(host):
    host._runner.foreign = ["/other/controller_manager"]
    restart(host)
    host.advance(host.DISCOVERY_SETTLE_S)
    assert host.state is State.FAULT
    assert "/other/controller_manager" in host._machine.reason
    assert host._fault_foreign


def test_preparing_skips_discovery_when_a_cm_of_ours_was_running(host):
    host._runner.cm_alive = True
    host._runner.foreign = ["/controller_manager"]
    host._runner.job = Job([])
    restart(host)
    assert host.state is State.READY


def test_preparing_waits_for_missing_inputs_then_fails(tmp_path):
    cfg = stack_config(tmp_path)
    cfg.urdf_path.unlink()
    host = Host(tmp_path / "state", cfg=cfg)
    restart(host)
    assert host.state is State.PREPARING
    host.advance(host.READY_TIMEOUT_S)
    assert host.state is State.FAULT
    assert "missing path" in host._machine.reason


def test_uncalibrated_hardware_awaits_calibration_after_the_model(tmp_path):
    host = Host(tmp_path / "state", cfg=stack_config(tmp_path), missing=["elbow"])
    restart(host)
    host.advance(host.DISCOVERY_SETTLE_S)
    assert host.state is State.AWAITING_CALIBRATION
    assert "elbow" in host._run.calibration
    assert host._runner.calls == ["terminate", ("rsp", "<robot/>")]


def test_step_timeouts_name_the_process_that_never_came_up(host):
    host._runner.rsp_up = False
    restart(host)
    host.advance(host.DISCOVERY_SETTLE_S)
    assert host.state is State.STARTING_RSP
    host.advance(host.READY_TIMEOUT_S)
    assert "robot_state_publisher" in host._machine.reason


def test_controller_manager_timeout_faults_the_stack(host):
    host._runner.cm_up = False
    restart(host)
    host.advance(host.DISCOVERY_SETTLE_S)
    host.advance(host.READY_TIMEOUT_S)
    assert host.state is State.FAULT
    assert "controller_manager" in host._machine.reason


def test_spawner_that_never_finishes_times_out(host):
    host._runner.job = Job(["a", "b"], finished=False)
    restart(host)
    host.advance(host.DISCOVERY_SETTLE_S)
    assert host.state is State.SPAWNING
    host.advance(10.0 + 1.0 + 1.0)
    assert host._machine.reason == "spawner did not finish in time"


def test_spawn_publishes_torque_even_when_no_subscriber_matched(host):
    host._run.cfg.controllers_yaml.write_text(
        "torque:\n  ros__parameters:\n    interface_name: torque_enable\n"
        "    joints: [a, b]\n"
    )
    host.create_publisher = lambda *_: SimpleNamespace(
        sent=[], publish=lambda m: None, get_subscription_count=lambda: 0
    )
    host._runner.job = Job(["torque"])
    restart(host)
    host.advance(host.DISCOVERY_SETTLE_S)
    assert host.state is State.SPAWNING
    host.advance(host.TORQUE_MATCH_TIMEOUT_S)
    assert host.state is State.READY
    assert host.logger.has("warning", "publishing anyway")


def test_stopping_failure_is_logged_and_still_moves_on(host):
    host._runner.terminate_children = lambda: 1 / 0
    host._runner.job = Job([])
    restart(host)
    assert host.logger.has("error", "stopping the children failed")
    assert host.state is State.PREPARING


def sim_host(tmp_path):
    return Host(tmp_path / "state", cfg=stack_config(tmp_path, gazebo_only=True))


def controllers(*states):
    return SimpleNamespace(controller=[SimpleNamespace(state=s) for s in states])


def test_sim_waits_for_an_active_gazebo_controller(tmp_path):
    host = sim_host(tmp_path)
    answers = iter([done(exc=RuntimeError()), done(controllers("active"))])
    host._list_controllers_async = lambda: next(answers)
    restart(host)
    assert host.state is State.WAITING_SIM_CONTROLLERS
    for _ in range(2):
        host.advance(host.SIM_POLL_PERIOD_S)
        assert host.state is State.WAITING_SIM_CONTROLLERS
    host.advance(host.SIM_POLL_PERIOD_S)
    assert host.state is State.READY


def test_sim_times_out_without_an_active_controller(tmp_path):
    host = sim_host(tmp_path)
    host._list_controllers_async = lambda: done(controllers("inactive"))
    restart(host)
    for _ in range(int(host.SIM_CONTROLLERS_TIMEOUT_S)):
        host.advance(1.0)
    assert host.state is State.FAULT
    assert "no active controller" in host._machine.reason


class HeldExecutor:

    def __init__(self):
        self.held = []

    def submit(self, fn, *args):
        future = Future()
        self.held.append((future, fn, args))
        return future

    def release(self):
        future, fn, args = self.held.pop(0)
        future.set_result(fn(*args))


def test_each_background_step_holds_its_state_until_the_work_finishes(host):
    host._executor = executor = HeldExecutor()
    host._runner.job = Job([])
    host._runner.cm_alive = True
    host._machine.dispatch(Event.RESTART)
    for expected in (State.STOPPING, State.PREPARING, State.PREPARING):
        host._tick()
        assert host.state is expected
        executor.release()
    host._tick()
    assert host.state is State.READY
