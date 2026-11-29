import subprocess
import time

from lucy_control_supervisor.stack_steps import StackRunner
import pytest

from stack_harness import build_stack_harness
from stack_harness import FakePopen


@pytest.fixture
def harness(tmp_path, monkeypatch, make_node):
    return build_stack_harness(tmp_path, monkeypatch, make_node)


def test_bridges_stop_after_the_stack_so_torque_off_reaches_the_boards(harness):
    harness.runner.start_rsp(harness.cfg, "<robot/>")
    harness.runner.start_cm(harness.cfg)
    harness.runner.start_bridges(harness.cfg, "<robot/>")
    harness.events.clear()
    harness.runner.terminate_children()
    assert harness.events == [
        ("terminate", "ros2_control_node"),
        ("terminate", "robot_state_publisher"),
        ("sleep", StackRunner.BRIDGE_DRAIN_S),
        ("terminate", "bridge_exe"),
    ]
    assert harness.runner.children == []


def _wait_tail(child, n):
    deadline = time.time() + 2.0
    while len(child.tail) < n and time.time() < deadline:
        time.sleep(0.01)


def test_dead_children_reports_exit_code_and_last_log_line(harness):
    runner = harness.runner
    popen = FakePopen(["cm"], harness.events, code=None, output=b"hello\n\nboom: bad\n")
    child = runner.track("ros2_control_node", popen, "cm")
    _wait_tail(child, 2)
    assert runner.dead_children() == []
    assert runner.children_alive() == [child]
    popen.code = 3
    dead = runner.dead_children()
    assert [(d.name, d.kind, d.code, d.last_line) for d in dead] == [
        ("ros2_control_node", "cm", 3, "boom: bad")
    ]
    assert runner.children_alive() == []


def test_dead_children_ignores_children_being_stopped(harness):
    runner = harness.runner
    popen = FakePopen(["rsp"], harness.events, code=0)
    child = runner.track("rsp", popen, "rsp")
    child.stopping = True
    assert runner.dead_children() == []


def test_dead_children_reports_a_silent_child_with_an_empty_line(harness):
    runner = harness.runner
    runner.track("b", FakePopen(["b"], harness.events, code=1), "bridge")
    (dead,) = runner.dead_children()
    assert (dead.code, dead.last_line) == (1, "")


def test_terminated_children_are_not_reported_dead(harness):
    harness.runner.start_cm(harness.cfg)
    harness.runner.terminate_children()
    assert harness.runner.dead_children() == []


def test_spawn_job_hands_back_the_spawner_failure(harness):
    def run(cmd, **kw):
        return subprocess.CompletedProcess(cmd, 2, "", "nope")

    harness.runner._run = run
    job = harness.runner.start_spawn(harness.cfg)
    assert job.done.wait(2.0) and harness.runner.spawn_done(job)
    with pytest.raises(RuntimeError, match=r"failed \(exit 2\): nope"):
        job.result()
