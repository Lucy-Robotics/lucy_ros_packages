"""Startup waits on the ROS graph rather than on fixed sleeps."""

import io
from pathlib import Path
import subprocess
import time
import types
from types import SimpleNamespace

from lucy_control_supervisor import bridge_launch
from lucy_control_supervisor import controller_spawner
from lucy_control_supervisor import stack_steps
from lucy_control_supervisor.stack_config import _StackConfig
from lucy_control_supervisor.stack_steps import StackRunner
from lucy_control_supervisor.supervisor_node import ControlSupervisorNode
import pytest

SRC = (
    Path(__file__).resolve().parents[1]
    / "lucy_control_supervisor"
    / "supervisor_node.py"
).read_text()


def test_torque_commands_wait_for_dds_match_after_spawn():
    """Volatile ~/commands needs a subscriber before the latched Control Robot flag is sent."""
    assert "TORQUE_MATCH_TIMEOUT_S" in SRC
    assert "_publish_torque_after_match" in SRC
    assert "wait_for_torque_match" in SRC


def test_waits_are_bounded():
    assert "READY_TIMEOUT_S" in SRC


def test_discovery_settle_is_kept():
    """The absence of a foreign controller_manager cannot be waited for."""
    assert "DISCOVERY_SETTLE_S" in SRC


class FakePopen:
    def __init__(self, cmd, events, code=None, output=b""):
        self.cmd = cmd
        self.events = events
        self.pid = 1000 + len(events)
        self.stdout = io.BytesIO(output)
        self.code = code

    def poll(self):
        return self.code

    def terminate(self):
        self.events.append(("terminate", self.cmd[0]))
        self.code = 0

    def kill(self):
        self.code = -9


class FakeGraph:

    def __init__(self, events, appear_after=0.0):
        self.events = events
        self.appear_after = appear_after
        self.rsp_started = False
        self.cm_started = False
        self.foreign = []
        self.since = None

    def _ok(self, started):
        if not started:
            return False
        self.since = self.since or time.monotonic()
        return time.monotonic() - self.since >= self.appear_after

    def count_publishers(self, topic):
        return 1 if topic == "/robot_description" and self.rsp_started else 0

    def get_service_names_and_types(self):
        if self.cm_started:
            return [("/controller_manager/list_controllers", ["x"])]
        return [("/other/service", ["x"])]

    def get_node_names_and_namespaces(self):
        return self.foreign


@pytest.fixture
def harness(tmp_path, monkeypatch):
    events: list = []
    graph = FakeGraph(events)
    popens: list[FakePopen] = []

    def popen(cmd, **kw):
        p = FakePopen(cmd, events)
        popens.append(p)
        name = Path(cmd[0]).name
        events.append(("start", name))
        if name == "robot_state_publisher":
            graph.rsp_started = True
        elif name == "ros2_control_node":
            graph.cm_started = True
        return p

    def run(cmd, **kw):
        name = Path(cmd[0]).name
        if name == "spawner":
            services = [n for n, _ in graph.get_service_names_and_types()]
            events.append(("spawn", services[0], tuple(cmd[1:3])))
        else:
            events.append(("xacro", name))
        return subprocess.CompletedProcess(cmd, 0, "<robot/>", "")

    monkeypatch.setattr(stack_steps, "node_argv", lambda p, e: [e])
    monkeypatch.setattr(controller_spawner, "node_argv", lambda p, e: [e])
    monkeypatch.setattr(
        controller_spawner, "controllers_to_spawn", lambda *a, **k: ["jsb", "arm"]
    )
    monkeypatch.setattr(
        bridge_launch, "bridge_processes", lambda b, y, u: [("left", ["left"])]
    )
    monkeypatch.setattr(bridge_launch, "bridge_executable", lambda b: "bridge_exe")
    monkeypatch.setenv("LUCY_BRIDGE", "linux")
    runner = StackRunner(
        SimpleNamespace(
            info=lambda *_: None,
            debug=lambda *_: None,
            warning=print,
            error=print,
        ),
        popen=popen,
        run=run,
        graph=graph,
        sleep=lambda s: events.append(("sleep", s)),
    )
    for name in ("urdf", "base", "controllers"):
        (tmp_path / name).write_text("x")
    cfg = _StackConfig(
        urdf_path=tmp_path / "urdf",
        base_path=tmp_path / "base",
        controllers_yaml=tmp_path / "controllers",
        use_gazebo_sim=False,
        use_mock_hardware=False,
        gazebo_only=False,
        ros2_control_file="x.xacro",
        config_dir=tmp_path,
    )
    node = SimpleNamespace(
        _runner=runner,
        _restart_lock=False,
        _cfg=lambda: cfg,
        CONTROL_READY_FILE=tmp_path / "ready",
        READY_TIMEOUT_S=1.0,
        DISCOVERY_SETTLE_S=0.0,
        CONTROLLER_MANAGER_NODE="controller_manager",
        TORQUE_MATCH_TIMEOUT_S=0.1,
        get_logger=lambda: SimpleNamespace(
            info=lambda *_: None, warning=print, error=print
        ),
        get_node_names_and_namespaces=graph.get_node_names_and_namespaces,
        _bind_torque_controllers=lambda cfg: None,
        _publish_torque_after_match=lambda: None,
    )
    for name in (
        "_restart_stack",
        "_wait_for",
        "_start_rsp",
        "_start_cm",
        "_start_bridges",
        "_spawn_controllers",
        "_write_ready_marker",
        "_clear_ready_marker",
        "_terminate_children",
        "_foreign_controller_managers",
        "_hold_uncalibrated",
    ):
        setattr(
            node, name, types.MethodType(getattr(ControlSupervisorNode, name), node)
        )
    return SimpleNamespace(
        node=node, runner=runner, graph=graph, events=events, popens=popens, cfg=cfg
    )


def _starts(events):
    return [e[1] for e in events if e[0] == "start"]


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
    assert "bridge_exe" not in _starts(harness.events)
    assert _starts(harness.events)[-1] == "ros2_control_node"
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
    harness.node.READY_TIMEOUT_S = 5.0
    ok, _ = harness.node._restart_stack()
    assert ok
    assert spawn_times and spawn_times[-1] >= 0.3
    assert harness.node.CONTROL_READY_FILE.read_text().endswith(" 2\n")


def test_marker_is_written_when_cm_answers_then_after_spawn(harness):
    ok, _ = harness.node._restart_stack()
    assert ok
    pid = harness.runner.cm_pid()
    assert harness.node.CONTROL_READY_FILE.read_text() == f"{pid} 2\n"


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
    assert _starts(harness.events) == []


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
