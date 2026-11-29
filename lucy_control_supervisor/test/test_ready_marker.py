"""Ready marker and the single batched spawner call."""

from pathlib import Path
import subprocess
from types import SimpleNamespace

from lucy_control_supervisor import controller_spawner
from lucy_control_supervisor import stack_steps
from lucy_control_supervisor.stack_steps import StackRunner
from lucy_control_supervisor.supervisor_node import ControlSupervisorNode
import pytest


def _quiet():
    return SimpleNamespace(
        info=lambda *_: None,
        warning=print,
        error=print,
        debug=lambda *_: None,
    )


def _node(tmp_path: Path, children, **runner_kw):
    marker = tmp_path / "ready"
    runner = StackRunner(_quiet(), **runner_kw)
    runner.children.extend(children)
    runner.SPAWNER_TIMEOUT_S = 10.0
    runner.SPAWNER_PER_CONTROLLER_S = 5.0
    node = SimpleNamespace(
        _runner=runner,
        CONTROL_READY_FILE=marker,
        get_logger=_quiet,
        _bind_torque_controllers=lambda cfg: None,
        _publish_torque_after_match=lambda: None,
    )
    node._write_ready_marker = lambda n: ControlSupervisorNode._write_ready_marker(
        node, n
    )
    return node, marker


def _child(kind, pid):
    return SimpleNamespace(kind=kind, popen=SimpleNamespace(pid=pid))


def test_marker_holds_cm_pid_and_count(tmp_path):
    node, marker = _node(tmp_path, [_child("rsp", 1), _child("cm", 4242)])
    node._write_ready_marker(7)
    assert marker.read_text() == "4242 7\n"


def test_marker_is_a_noop_without_cm(tmp_path):
    node, marker = _node(tmp_path, [_child("rsp", 1)])
    node._write_ready_marker(7)
    assert not marker.exists()


def _spawn(tmp_path, monkeypatch, names, returncode, children, bound=None, marker=None):
    calls = []

    def run(cmd, **kw):
        calls.append((cmd, kw))
        return subprocess.CompletedProcess(cmd, returncode, "", "boom")

    node, _ = _node(tmp_path, children, run=run)
    if marker is not None:
        node.CONTROL_READY_FILE = marker
    marker = node.CONTROL_READY_FILE
    if bound is not None:
        node._bind_torque_controllers = bound.append
    monkeypatch.setattr(stack_steps, "node_argv", lambda p, e: [e])
    monkeypatch.setattr(controller_spawner, "node_argv", lambda p, e: [e])
    monkeypatch.setattr(
        controller_spawner, "controllers_to_spawn", lambda *a, **k: names
    )
    cfg = SimpleNamespace(controllers_yaml="x", use_gazebo_sim=False)
    ControlSupervisorNode._spawn_controllers(node, cfg)
    return node, marker, calls


def test_one_spawner_for_all_controllers_then_marker(tmp_path, monkeypatch):
    names = ["joint_state_broadcaster", "a", "b"]
    _, marker, calls = _spawn(tmp_path, monkeypatch, names, 0, [_child("cm", 99)])
    assert len(calls) == 1
    cmd, kw = calls[0]
    assert cmd[1:4] == names
    assert kw["timeout"] == 20.0
    assert marker.read_text() == "99 3\n"


def test_failed_spawner_raises_and_writes_no_marker(tmp_path, monkeypatch):
    marker = tmp_path / "ready"
    with pytest.raises(RuntimeError, match="boom"):
        _spawn(tmp_path, monkeypatch, ["x", "y"], 1, [_child("cm", 99)])
    assert not marker.exists()


def test_unwritable_marker_does_not_stop_torque_binding(tmp_path, monkeypatch):
    bound = []
    missing = tmp_path / "missing" / "ready"
    node, _, _ = _spawn(
        tmp_path, monkeypatch, ["a"], 0, [_child("cm", 99)], bound, marker=missing
    )
    assert len(bound) == 1
    assert not missing.exists()


class _Graph:
    def __init__(self, answers):
        self.answers = answers

    def get_service_names_and_types(self):
        if self.answers:
            return [("/controller_manager/list_controllers", ["x"])]
        return []


def _start_cm(tmp_path, monkeypatch, answers):
    warnings = []
    graph = _Graph(answers)
    node, marker = _node(
        tmp_path,
        [],
        popen=lambda cmd, **kw: SimpleNamespace(pid=555, stdout=None),
        graph=graph,
    )
    node.get_logger = lambda: SimpleNamespace(warning=warnings.append)
    node.READY_TIMEOUT_S = 0.2
    node._wait_for = lambda pred, timeout: ControlSupervisorNode._wait_for(
        node, pred, timeout
    )
    monkeypatch.setattr(stack_steps, "node_argv", lambda p, e: [e])
    monkeypatch.setattr(controller_spawner, "node_argv", lambda p, e: [e])
    monkeypatch.setattr(StackRunner, "pump", lambda self, child: None)
    ControlSupervisorNode._start_cm(node, SimpleNamespace(controllers_yaml="x"))
    return marker, warnings


def test_start_cm_writes_marker_once_list_controllers_answers(tmp_path, monkeypatch):
    marker, warnings = _start_cm(tmp_path, monkeypatch, True)
    assert marker.read_text() == "555 0\n"
    assert warnings == []


def test_start_cm_without_list_controllers_warns_and_writes_no_marker(
    tmp_path, monkeypatch
):
    marker, warnings = _start_cm(tmp_path, monkeypatch, False)
    assert not marker.exists()
    assert len(warnings) == 1
    assert "list_controllers" in warnings[0]
