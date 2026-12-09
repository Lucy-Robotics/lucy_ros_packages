import json
import subprocess
from types import SimpleNamespace

from fakes import FakeRunner
from fakes import make_cfg
from lucy_control_supervisor import controller_spawner
from lucy_control_supervisor.stack_steps import StackRunner


def _quiet():
    return SimpleNamespace(
        info=lambda *_: None, warning=print, error=print, debug=lambda *_: None
    )


def test_one_spawner_for_all_controllers(tmp_path, monkeypatch):
    calls = []

    def run(cmd, **kw):
        calls.append((cmd, kw))
        return subprocess.CompletedProcess(cmd, 0, "", "")

    runner = StackRunner(_quiet(), run=run)
    runner.SPAWNER_TIMEOUT_S = 10.0
    runner.SPAWNER_PER_CONTROLLER_S = 5.0
    names = ["joint_state_broadcaster", "a", "b"]
    monkeypatch.setattr(controller_spawner, "node_argv", lambda p, e: [e])
    monkeypatch.setattr(
        controller_spawner, "controllers_to_spawn", lambda *a, **k: names
    )
    job = runner.start_spawn(
        SimpleNamespace(controllers_yaml="x", use_gazebo_sim=False)
    )
    assert job.done.wait(2.0) and job.result() == names
    assert len(calls) == 1
    cmd, kw = calls[0]
    assert cmd[1:4] == names
    assert kw["timeout"] == 20.0


def test_state_file_counts_the_spawned_controllers(make_node, tmp_path):
    runner = FakeRunner()
    runner.names = ["joint_state_broadcaster", "a", "b"]
    h = make_node(runner)
    cfg = make_cfg(tmp_path)
    h.node._load_cfg = lambda: (cfg, [])
    assert h.restart()[0]
    state = json.loads(h.state_path.read_text())
    assert state["state"] == "READY" and state["active"] == 3


def test_failed_spawner_leaves_no_ready_state(make_node, tmp_path):
    runner = FakeRunner()
    runner.spawn_error = RuntimeError("boom")
    h = make_node(runner)
    cfg = make_cfg(tmp_path)
    h.node._load_cfg = lambda: (cfg, [])
    assert h.restart() == (False, "boom")
    assert json.loads(h.state_path.read_text())["state"] == "FAULT"


def test_unwritable_state_file_does_not_stop_torque_binding(make_node, tmp_path):
    runner = FakeRunner()
    runner.names = ["a"]
    h = make_node(runner)
    cfg = make_cfg(tmp_path)
    h.node._load_cfg = lambda: (cfg, [])
    bound = []
    h.node._bind_torque_controllers = bound.append
    h.node.state_file = tmp_path / "missing" / "state"
    assert h.restart()[0]
    assert len(bound) == 1
    assert not h.node.state_file.exists()
