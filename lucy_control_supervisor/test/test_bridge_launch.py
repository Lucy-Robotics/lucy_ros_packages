# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from pathlib import Path

from lucy_control_supervisor import bridge_launch
from lucy_control_supervisor.stack_config import _StackConfig
from lucy_control_supervisor.stack_steps import StackRunner
import pytest
from runner_fakes import FakePopen
from runner_fakes import RecordingLogger


def config(config_dir):
    return _StackConfig(
        urdf_path=Path("robot.urdf"),
        base_path=Path("base"),
        controllers_yaml=Path("controllers.yaml"),
        use_gazebo_sim=False,
        use_mock_hardware=False,
        gazebo_only=False,
        ros2_control_file="r.xacro",
        config_dir=config_dir,
    )


@pytest.fixture
def started(monkeypatch, tmp_path):
    launched = []

    def popen(argv, **kwargs):
        launched.append((argv, kwargs))
        return FakePopen(code=0)

    monkeypatch.setenv("LUCY_BRIDGE", "mcu_bridge")
    monkeypatch.setattr(
        bridge_launch,
        "bridge_processes",
        lambda bridge, yaml_path, urdf: [("left", ["--board", "left"])],
    )
    monkeypatch.setattr(bridge_launch, "bridge_executable", lambda b: "/bin/mcu")
    r = StackRunner(RecordingLogger(), popen=popen)
    r.TERMINATE_TIMEOUT_S = 0.0
    return r, launched, tmp_path


def test_bridge_runs_once_per_board_and_is_tracked(started):
    r, launched, tmp_path = started
    r.start_bridges(config(tmp_path), "<robot/>")
    assert [argv for argv, _ in launched] == [["/bin/mcu", "--board", "left"]]
    assert launched[0][1]["start_new_session"] is True
    assert [(c.name, c.kind) for c in r.children] == [("mcu_bridge_left", "bridge")]


def test_no_bridge_named_starts_nothing(started, monkeypatch):
    r, launched, tmp_path = started
    monkeypatch.delenv("LUCY_BRIDGE")
    r.start_bridges(config(tmp_path), "<robot/>")
    assert launched == []
    assert "LUCY_BRIDGE is unset" in r._logger.at("warning")[0]


def test_bridge_without_a_config_dir_is_refused(started):
    r, launched, _ = started
    r.start_bridges(config(None), "<robot/>")
    assert launched == []
    assert "no hardware config directory" in r._logger.at("error")[0]


def test_invalid_hardware_config_is_reported(started, monkeypatch):
    r, launched, tmp_path = started

    def invalid(*args):
        raise ValueError("board left has no serial_id")

    monkeypatch.setattr(bridge_launch, "bridge_processes", invalid)
    r.start_bridges(config(tmp_path), "<robot/>")
    assert launched == []
    assert r._logger.at("error") == ["LUCY_BRIDGE: board left has no serial_id"]


@pytest.mark.parametrize("bridge, hint", [("mcu_bridge", True), ("linux", False)])
def test_nothing_to_drive_warns_with_a_board_hint_for_mcu(
    started, monkeypatch, bridge, hint
):
    r, launched, tmp_path = started
    monkeypatch.setenv("LUCY_BRIDGE", bridge)
    monkeypatch.setattr(bridge_launch, "bridge_processes", lambda *a: [])
    r.start_bridges(config(tmp_path), "<robot/>")
    assert launched == []
    warning = r._logger.at("warning")[0]
    assert warning.startswith(f"{bridge}: nothing to drive")
    assert ("serial_id" in warning) is hint


def test_unbuilt_bridge_package_is_reported(started, monkeypatch):
    r, launched, tmp_path = started

    def missing(bridge):
        raise LookupError("mcu_bridge is not built")

    monkeypatch.setattr(bridge_launch, "bridge_executable", missing)
    r.start_bridges(config(tmp_path), "<robot/>")
    assert launched == []
    assert r._logger.at("error") == ["mcu_bridge is not built"]
