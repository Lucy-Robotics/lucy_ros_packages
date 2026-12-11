# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from types import SimpleNamespace

from lucy_control_supervisor.state_machine import Event
from lucy_control_supervisor.state_machine import State
from mixin_host import Host
from mixin_host import stack_config
import pytest


@pytest.fixture
def host(tmp_path):
    host = Host(tmp_path / "state", cfg=stack_config(tmp_path, use_mock_hardware=True))
    host._runner.job = SimpleNamespace(names=[], finished=True, result=lambda: [])
    return host


def start(host):
    host._machine.dispatch(Event.RESTART)
    host._tick()
    host.advance(host.DISCOVERY_SETTLE_S)


def dead(name, code, last_line=""):
    return SimpleNamespace(name=name, code=code, last_line=last_line)


def test_a_dead_child_while_ready_restarts_and_faults_with_its_last_line(host):
    start(host)
    assert host.state is State.READY
    host._runner.dead = [dead("ros2_control_node", 1, "segfault")]
    host._tick()
    assert host.state is State.FAULT
    assert host._machine.reason == "ros2_control_node exited with code 1: segfault"


def test_a_dead_child_without_output_names_only_its_code(host):
    start(host)
    host._runner.dead = [dead("rsp", -9)]
    host._tick()
    assert host._machine.reason == "rsp exited with code -9"


def test_a_step_that_raises_fails_the_stack_with_the_exception_text(host):
    host._runner.start_rsp = lambda *_: (_ for _ in ()).throw(OSError("no xacro"))
    start(host)
    assert host.state is State.FAULT
    assert host._machine.reason == "no xacro"


def test_a_step_that_raises_without_text_reports_the_exception_type(host):
    host._runner.start_rsp = lambda *_: (_ for _ in ()).throw(KeyError())
    start(host)
    assert host._machine.reason == "KeyError"


def test_a_failing_state_hook_is_logged_not_raised(host):
    host._publish_state = lambda: 1 / 0
    host._machine.dispatch(Event.RESTART)
    assert host.logger.has("error", "state hook failed on STOPPING")


def test_a_failing_tick_is_logged_not_raised(host):
    host._step = lambda: 1 / 0
    host._tick()
    assert host.logger.has("error", "supervisor tick failed")


def test_a_stale_context_does_not_step(host):
    start(host)
    host._ctx.seq -= 1
    assert host._step() is False


def test_a_restart_from_ready_clears_the_previous_run(host):
    start(host)
    host._run.n_active = 3
    host._machine.dispatch(Event.RESTART)
    assert host._run.n_active == 0
    assert host._run.cfg is None


def test_failure_after_a_foreign_cm_clears_the_foreign_flag(host):
    host._fault_foreign = True
    start(host)
    host._runner.dead = [dead("rsp", 1)]
    host._tick()
    assert host._fault_foreign is False


def test_every_entered_state_is_written_to_the_state_file(host):
    start(host)
    assert '"state": "READY"' in host.state_file.read_text()
    assert [m.data.count('"state"') for m in host.published] == [1] * len(
        host.published
    )
