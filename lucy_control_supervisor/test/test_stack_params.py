# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from types import SimpleNamespace

from lucy_control_supervisor import stack_params
from lucy_control_supervisor.calibration_status import calibration_message
from lucy_control_supervisor.calibration_status import uncalibrated_actuators
from lucy_control_supervisor.stack_params import StackParams
from mixin_host import stack_config
import pytest

UNCALIBRATED = "actuators:\n  - {id: elbow}\n"


class Params(StackParams):

    def __init__(self, **values):
        self.values = {}
        self._declare_stack_parameters()
        self.values.update(values)

    def declare_parameter(self, name, default):
        self.values[name] = default

    def get_parameter(self, name):
        return SimpleNamespace(value=self.values[name])


@pytest.fixture
def hardware(tmp_path, monkeypatch):
    monkeypatch.delenv("LUCY_CONFIG_DIR", raising=False)
    monkeypatch.setenv("LUCY_CACHE_DIR", str(tmp_path / "cache"))
    config_dir = tmp_path / "hardware"
    config_dir.mkdir()
    (config_dir / "active.yaml").write_text(UNCALIBRATED, encoding="utf-8")
    return config_dir


def test_defaults_describe_a_real_robot_without_auto_recover():
    values = Params().values
    assert values["ros2_control_file"] == "inmoov_ros2_control.xacro"
    assert values["auto_recover"] is False
    assert values["auto_recover_max"] == 3
    assert values["autostart"] is True


def test_hardware_reports_the_actuators_without_limits(tmp_path, hardware):
    cfg, missing = Params(config_dir=str(hardware), urdf_path="r.urdf")._load_cfg()
    assert cfg.config_dir == hardware
    assert cfg.urdf_path.name == "r.urdf"
    assert missing == ["elbow"]


@pytest.mark.parametrize("mode", ["use_gazebo_sim", "gazebo_only", "use_mock_hardware"])
def test_simulated_stacks_never_wait_for_calibration(hardware, mode):
    _cfg, missing = Params(config_dir=str(hardware), **{mode: True})._load_cfg()
    assert missing == []


def test_the_cache_is_refreshed_only_when_the_package_is_known(
    tmp_path, hardware, monkeypatch
):
    calls = []
    monkeypatch.setattr(
        stack_params,
        "ensure_generated",
        lambda d, root: calls.append((d, root)) or SimpleNamespace(source_yaml=None),
    )
    Params(config_dir=str(hardware))._cfg()
    Params(config_dir=str(hardware), package_root=str(tmp_path / "pkg"))._cfg()
    assert calls == [(hardware, tmp_path / "pkg")]


def test_an_empty_ros2_control_file_falls_back_to_the_inmoov_one(hardware):
    cfg = Params(ros2_control_file="")._cfg()
    assert cfg.ros2_control_file == "inmoov_ros2_control.xacro"


def test_a_missing_or_broken_hardware_file_counts_as_uncalibrated(tmp_path):
    assert uncalibrated_actuators(None) == []
    active = tmp_path / "active.yaml"
    assert uncalibrated_actuators(active) != []
    active.write_text("[: broken", encoding="utf-8")
    assert uncalibrated_actuators(active) != []
    active.write_text("- a list\n", encoding="utf-8")
    assert uncalibrated_actuators(active) != []


def test_without_a_package_the_hardware_file_is_active_yaml(tmp_path, hardware):
    cfg = Params(config_dir=str(hardware))._cfg()
    assert cfg.source_yaml is None
    assert cfg.hardware_yaml == hardware / "active.yaml"
    assert Params(config_dir="")._cfg().hardware_yaml is None


def test_calibration_message_points_to_the_wizard_only_with_the_bridge(tmp_path):
    with_bridge = stack_config(tmp_path, bridge_when_uncalibrated=True)
    without = stack_config(tmp_path)
    assert calibration_message(with_bridge, ["a", "b"]).endswith(
        "(bridge started, torque off, for the calibration wizard)"
    )
    message = calibration_message(without, ["a", "b"])
    assert "no physical limits for a, b" in message
    assert message.endswith("(enter the limits in the panel's editor)")
