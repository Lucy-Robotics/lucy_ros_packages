# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from lucy_config_generator.stack_inputs import config_dir_or_env
from lucy_config_generator.stack_inputs import stack_inputs
import pytest

PACKAGE_CONTROLLERS = Path("/package/config/controllers.yaml")


@pytest.fixture
def hardware(tmp_path: Path) -> Path:
    config_dir = tmp_path / "hardware"
    config_dir.mkdir()
    (config_dir / "active.yaml").write_text(
        "generated_files:\n  ros2_control_xacro: arm_ros2_control.xacro\n",
        encoding="utf-8",
    )
    return config_dir


def generate(hardware: Path, *names: str) -> Path:
    out = hardware.parent / "generated"
    out.mkdir(exist_ok=True)
    for name in names:
        (out / name).write_text("x\n", encoding="utf-8")
    return out


def test_config_dir_parameter_wins_over_the_environment(monkeypatch, tmp_path):
    monkeypatch.setenv("LUCY_CONFIG_DIR", str(tmp_path / "env"))
    assert config_dir_or_env(str(tmp_path / "param")) == tmp_path / "param"
    assert config_dir_or_env("  ") == tmp_path / "env"


def test_no_config_dir_anywhere_is_none(monkeypatch):
    monkeypatch.delenv("LUCY_CONFIG_DIR", raising=False)
    assert config_dir_or_env("") is None


def test_unknown_config_dir_keeps_the_package_files():
    inputs = stack_inputs(None, PACKAGE_CONTROLLERS, "robot_ros2_control.xacro")
    assert inputs.controllers_yaml == PACKAGE_CONTROLLERS
    assert inputs.xacro_mappings() == ["ros2_control_file:=robot_ros2_control.xacro"]


def test_nothing_generated_yet_keeps_the_package_files(hardware):
    inputs = stack_inputs(hardware, PACKAGE_CONTROLLERS, "")
    assert inputs.controllers_yaml == PACKAGE_CONTROLLERS
    assert inputs.xacro_mappings() == []


def test_generated_files_replace_the_package_ones(hardware):
    out = generate(hardware, "arm_ros2_control.xacro", "controllers.yaml")
    inputs = stack_inputs(hardware, PACKAGE_CONTROLLERS, "robot_ros2_control.xacro")
    assert inputs.controllers_yaml == out / "controllers.yaml"
    assert inputs.xacro_mappings() == [
        f"ros2_control_dir:={out}",
        "ros2_control_file:=arm_ros2_control.xacro",
    ]


def test_generated_limits_alone_keep_the_package_ros2_control(hardware):
    out = generate(hardware, "joint_limits.yaml")
    inputs = stack_inputs(hardware, PACKAGE_CONTROLLERS, "robot_ros2_control.xacro")
    assert inputs.xacro_mappings() == [
        f"joint_limits_file:={out / 'joint_limits.yaml'}",
        "ros2_control_file:=robot_ros2_control.xacro",
    ]
