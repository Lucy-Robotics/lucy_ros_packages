# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path
from pathlib import PureWindowsPath

from lucy_config_generator.data_dir import generated_dir_for
from lucy_config_generator.generated_files import generated_files
from lucy_config_generator.generated_files import GeneratedFiles


def test_generated_files_point_into_the_cache(monkeypatch, tmp_path):
    monkeypatch.setenv("LUCY_CACHE_DIR", str(tmp_path / "cache"))
    config_dir = tmp_path / "r" / "hardware"
    config_dir.mkdir(parents=True)
    out = generated_dir_for(config_dir)
    files = generated_files(config_dir)
    assert files.ros2_control_dir == out
    assert files.controllers_yaml == out / "controllers.yaml"
    assert files.joint_limits is None
    assert files.xacro_args() == [f"ros2_control_dir:={out}"]


def test_generated_files_use_the_active_preset_names(monkeypatch, tmp_path):
    monkeypatch.setenv("LUCY_CACHE_DIR", str(tmp_path / "cache"))
    config_dir = tmp_path / "r" / "hardware"
    config_dir.mkdir(parents=True)
    (config_dir / "active.yaml").write_text(
        "generated_files:\n"
        "  ros2_control_xacro: so_arm101_ros2_control.xacro\n"
        "  controllers_yaml: arm_controllers.yaml\n",
        encoding="utf-8",
    )
    out = generated_dir_for(config_dir)
    out.mkdir(parents=True)
    (out / "joint_limits.yaml").write_text("x\n", encoding="utf-8")
    files = generated_files(config_dir)
    assert files.ros2_control_xacro == out / "so_arm101_ros2_control.xacro"
    assert files.controllers_yaml == out / "arm_controllers.yaml"
    assert files.xacro_args() == [
        f"ros2_control_dir:={out}",
        f"joint_limits_file:={(out / 'joint_limits.yaml').as_posix()}",
    ]


def test_joint_limits_arg_has_no_backslash_for_the_xacro_python_expression():
    files = GeneratedFiles(
        ros2_control_dir=Path("out"),
        ros2_control_file="x.xacro",
        controllers_yaml=Path("out/c.yaml"),
        joint_limits=PureWindowsPath(r"C:\Users\lucy\joint_limits.yaml"),
    )
    assert files.xacro_args()[1] == "joint_limits_file:=C:/Users/lucy/joint_limits.yaml"
