# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

from lucy_control_supervisor import controller_spawner
from lucy_control_supervisor import node_exec
from lucy_control_supervisor import stack_steps
from lucy_control_supervisor.node_exec import die_with_parent
from lucy_control_supervisor.stack_config import _StackConfig
from lucy_control_supervisor.stack_steps import StackRunner
import pytest
from runner_fakes import RecordingLogger

CFG = _StackConfig(
    urdf_path=Path("robot.urdf"),
    base_path=Path("base"),
    controllers_yaml=Path("controllers.yaml"),
    use_gazebo_sim=True,
    use_mock_hardware=False,
    gazebo_only=False,
    ros2_control_file="r.xacro",
    generated_xacro_args=("ros2_control_dir:=/gen",),
)


def no_ament(*args):
    raise RuntimeError("xacro not found in lib")


def test_xacro_falls_back_to_the_one_on_path(monkeypatch):
    monkeypatch.setattr(stack_steps, "node_argv", no_ament)
    monkeypatch.setattr(stack_steps.shutil, "which", lambda name: "/usr/bin/xacro")
    cmd = StackRunner(RecordingLogger()).xacro_cmd(CFG)
    assert cmd[:2] == ["xacro", "robot.urdf"]
    assert "use_gazebo_sim:=true" in cmd
    assert cmd[-1] == "ros2_control_dir:=/gen"


def test_missing_xacro_is_an_error(monkeypatch):
    monkeypatch.setattr(stack_steps, "node_argv", no_ament)
    monkeypatch.setattr(stack_steps.shutil, "which", lambda name: None)
    with pytest.raises(RuntimeError, match="xacro not found"):
        StackRunner(RecordingLogger()).xacro_cmd(CFG)


def test_failed_expansion_reports_xacro_stderr(monkeypatch):
    monkeypatch.setattr(stack_steps, "node_argv", lambda *a: ["/x/xacro"])

    def run(cmd, **kwargs):
        return SimpleNamespace(returncode=2, stderr="bad macro", stdout="")

    with pytest.raises(RuntimeError, match="xacro failed: bad macro"):
        StackRunner(RecordingLogger(), run=run).expand_robot_description(CFG)


def test_expansion_returns_the_urdf(monkeypatch):
    monkeypatch.setattr(stack_steps, "node_argv", lambda *a: ["/x/xacro"])

    def run(cmd, **kwargs):
        assert cmd[0] == "/x/xacro"
        return SimpleNamespace(returncode=0, stderr="", stdout="<robot/>")

    runner = StackRunner(RecordingLogger(), run=run)
    assert runner.expand_robot_description(CFG) == "<robot/>"


def test_nothing_to_spawn_finishes_at_once(monkeypatch):
    monkeypatch.setattr(controller_spawner, "controllers_to_spawn", lambda *a, **k: [])
    runner = StackRunner(RecordingLogger())
    job = runner.start_spawn(CFG)
    assert job.done.is_set()
    assert job.result() == []
    assert runner._logger.at("warning") == [
        "no controllers to spawn in controllers.yaml"
    ]


def test_spawn_job_reraises_its_error():
    job = controller_spawner.SpawnJob(["a"])
    job.error = RuntimeError("spawner died")
    with pytest.raises(RuntimeError, match="spawner died"):
        job.result()


@pytest.mark.skipif(sys.platform != "linux", reason="prctl is linux only")
def test_child_started_with_die_with_parent_runs_normally():
    done = subprocess.run([sys.executable, "-c", "pass"], preexec_fn=die_with_parent)
    assert done.returncode == 0


def test_windows_runs_python_nodes_through_the_interpreter(monkeypatch, tmp_path):
    lib = tmp_path / "lib" / "pkg"
    lib.mkdir(parents=True)
    (lib / "node.py").write_text("")
    monkeypatch.setattr(
        "ament_index_python.packages.get_package_prefix", lambda p: str(tmp_path)
    )
    monkeypatch.setattr(node_exec, "os", SimpleNamespace(name="nt"))
    argv = node_exec.node_argv("pkg", "node")
    assert argv == [sys.executable, str(lib / "node.py")]
