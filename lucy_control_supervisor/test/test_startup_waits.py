"""Startup waits on the ROS graph rather than on fixed sleeps."""

import json
from pathlib import Path
import time

import pytest

from stack_harness import build_stack_harness
from stack_harness import starts

_PKG = Path(__file__).resolve().parents[1] / "lucy_control_supervisor"
SRC = "".join(
    (_PKG / name).read_text() for name in ("supervisor_node.py", "startup_steps.py")
)


def test_torque_commands_wait_for_dds_match_after_spawn():
    """Volatile ~/commands needs a subscriber before the latched Control Robot flag is sent."""
    assert "TORQUE_MATCH_TIMEOUT_S" in SRC
    assert "torque_publishers_matched" in SRC


def test_waits_are_bounded():
    assert "READY_TIMEOUT_S" in SRC


def test_discovery_settle_is_kept_as_a_deadline_not_a_sleep():
    assert "DISCOVERY_SETTLE_S" in SRC
    assert "sleep(" not in SRC


@pytest.fixture
def harness(tmp_path, monkeypatch, make_node):
    return build_stack_harness(tmp_path, monkeypatch, make_node)


def test_stack_starts_rsp_then_cm_then_bridges_then_spawn(harness):
    ok, msg = harness.node._restart_stack()
    assert ok, msg
    assert msg == "control stack restarted."
    steps = [e[0] if e[0] in ("xacro", "spawn") else e[1] for e in harness.events]
    assert steps == [
        "xacro",
        "robot_state_publisher",
        "ros2_control_node",
        "bridge_exe",
        "spawn",
    ]


def test_mock_hardware_skips_the_bridges(harness):
    harness.cfg.use_mock_hardware = True
    ok, _ = harness.node._restart_stack()
    assert ok
    assert "bridge_exe" not in starts(harness.events)
    assert starts(harness.events)[-1] == "ros2_control_node"
    assert harness.events[-1][0] == "spawn"


def test_spawn_waits_for_list_controllers(harness):
    ok, _ = harness.node._restart_stack()
    assert ok
    spawn = next(e for e in harness.events if e[0] == "spawn")
    assert spawn[1] == "/controller_manager/list_controllers"


def test_spawn_is_not_launched_before_list_controllers_is_available(harness):
    graph = harness.graph
    started = time.monotonic()

    def services():
        if graph.cm_started and time.monotonic() - started > 0.3:
            return [("/controller_manager/list_controllers", ["x"])]
        return [("/other/service", ["x"])]

    graph.get_service_names_and_types = services
    spawn_times = []
    run = harness.runner._run
    harness.runner._run = lambda cmd, **kw: (
        spawn_times.append(time.monotonic() - started),
        run(cmd, **kw),
    )[1]
    harness.h.node.READY_TIMEOUT_S = 5.0
    ok, _ = harness.node._restart_stack()
    assert ok
    assert spawn_times and spawn_times[-1] >= 0.3
    state = json.loads(harness.node.state_path.read_text())
    assert state["state"] == "READY" and state["active"] == 2


def test_state_file_carries_cm_pid_and_active_count_once_ready(harness):
    ok, _ = harness.node._restart_stack()
    assert ok
    state = json.loads(harness.node.state_path.read_text())
    assert state["cm_pid"] == harness.runner.cm_pid() and state["active"] == 2


def test_rsp_ready_follows_the_robot_description_publishers(harness):
    assert harness.runner.rsp_ready() is False
    harness.runner.start_rsp(harness.cfg, "<robot/>")
    assert harness.runner.rsp_ready() is True


def test_cm_ready_follows_list_controllers(harness):
    assert harness.runner.cm_ready() is False
    harness.runner.start_cm(harness.cfg)
    assert harness.runner.cm_ready() is True


def test_urdf_params_file_lives_until_the_child_is_reaped(harness):
    harness.runner.start_rsp(harness.cfg, "<robot/>")
    params = Path(harness.popens[0].cmd[-1])
    assert params.exists()
    assert harness.runner.rsp_ready()
    assert params.exists()
    harness.runner.terminate_children()
    assert not params.exists()


def test_foreign_controller_manager_refuses_to_start(harness):
    harness.graph.foreign = [("controller_manager", "/")]
    ok, msg = harness.node._restart_stack()
    assert not ok
    assert "/controller_manager" in msg
    assert starts(harness.events) == []
