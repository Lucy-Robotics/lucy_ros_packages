# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from lucy_config_generator.data_dir import generated_dir_for
from lucy_config_generator.data_dir import generated_files
from lucy_config_generator.data_dir import hardware_dir
from lucy_config_generator.data_dir import lucy_data_dir
from lucy_config_generator.data_dir import prepare_config_dir
from lucy_config_generator.data_dir import resolve_config_dir
from lucy_config_generator.data_dir import seed_config_dir
import pytest


@pytest.fixture(autouse=True)
def clean_env(monkeypatch, tmp_path):
    for name in ("LUCY_DATA_DIR", "LUCY_CONFIG_DIR", "XDG_DATA_HOME"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setenv("HOME", str(tmp_path / "home"))


def test_data_dir_defaults_to_xdg_location(tmp_path):
    assert lucy_data_dir() == tmp_path / "home" / ".local" / "share" / "lucy"


def test_data_dir_follows_xdg_data_home(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_DATA_HOME", str(tmp_path / "xdg"))
    assert lucy_data_dir() == tmp_path / "xdg" / "lucy"


def test_relative_xdg_data_home_is_ignored(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_DATA_HOME", "relative/dir")
    assert lucy_data_dir() == tmp_path / "home" / ".local" / "share" / "lucy"


def test_lucy_data_dir_overrides_xdg(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_DATA_HOME", str(tmp_path / "xdg"))
    monkeypatch.setenv("LUCY_DATA_DIR", str(tmp_path / "data"))
    assert lucy_data_dir() == tmp_path / "data"
    assert hardware_dir("so_arm101_urdf") == (
        tmp_path / "data" / "robots" / "so_arm101_urdf" / "hardware"
    )


def test_config_dir_override_then_env_then_default(monkeypatch, tmp_path):
    monkeypatch.setenv("LUCY_DATA_DIR", str(tmp_path / "data"))
    assert resolve_config_dir("r") == hardware_dir("r")
    monkeypatch.setenv("LUCY_CONFIG_DIR", str(tmp_path / "env"))
    assert resolve_config_dir("r") == tmp_path / "env"
    assert resolve_config_dir("r", str(tmp_path / "arg")) == tmp_path / "arg"


def test_generated_dir_sits_next_to_hardware(tmp_path):
    assert (
        generated_dir_for(tmp_path / "r" / "hardware") == tmp_path / "r" / "generated"
    )


def package_defaults(tmp_path: Path) -> Path:
    package = tmp_path / "package" / "config" / "hardware"
    (package / "configs").mkdir(parents=True)
    (package / "configs" / "default.yaml").write_text("robot: r\n", encoding="utf-8")
    (package / "calibration_profile.yaml").write_text("joints: []\n", encoding="utf-8")
    return package


def test_seed_copies_the_default_preset_once(tmp_path):
    package = package_defaults(tmp_path)
    config_dir = tmp_path / "hardware"
    assert seed_config_dir(config_dir, package)
    assert (config_dir / "active.yaml").read_text(encoding="utf-8") == "robot: r\n"
    assert (config_dir / "configs" / "default.yaml").is_file()
    assert not (config_dir / "calibration_profile.yaml").exists()
    assert not list(config_dir.glob(".*.tmp"))

    (config_dir / "active.yaml").write_text("robot: edited\n", encoding="utf-8")
    assert not seed_config_dir(config_dir, package)
    assert (config_dir / "active.yaml").read_text(encoding="utf-8") == "robot: edited\n"


def test_seed_without_package_default_does_nothing(tmp_path):
    assert not seed_config_dir(tmp_path / "hardware", tmp_path / "nowhere")
    assert not (tmp_path / "hardware").exists()


def test_generated_files_are_none_until_generated(tmp_path):
    config_dir = tmp_path / "r" / "hardware"
    config_dir.mkdir(parents=True)
    files = generated_files(config_dir)
    assert files.ros2_control_dir is None
    assert files.controllers_yaml is None
    assert files.joint_limits is None
    assert files.xacro_args() == []


def test_generated_files_use_the_active_preset_names(tmp_path):
    config_dir = tmp_path / "r" / "hardware"
    config_dir.mkdir(parents=True)
    (config_dir / "active.yaml").write_text(
        "generated_files:\n"
        "  ros2_control_xacro: so_arm101_ros2_control.xacro\n"
        "  controllers_yaml: controllers.yaml\n",
        encoding="utf-8",
    )
    out = tmp_path / "r" / "generated"
    out.mkdir()
    for name in (
        "so_arm101_ros2_control.xacro",
        "controllers.yaml",
        "joint_limits.yaml",
    ):
        (out / name).write_text("x\n", encoding="utf-8")
    files = generated_files(config_dir)
    assert files.ros2_control_dir == out
    assert files.controllers_yaml == out / "controllers.yaml"
    assert files.xacro_args() == [
        f"ros2_control_dir:={out}",
        f"joint_limits_file:={out / 'joint_limits.yaml'}",
    ]


def test_prepare_resolves_then_seeds_the_config_dir(monkeypatch, tmp_path):
    package = package_defaults(tmp_path)
    monkeypatch.setenv("LUCY_DATA_DIR", str(tmp_path / "data"))
    config_dir = prepare_config_dir("r", package)
    assert config_dir == hardware_dir("r")
    assert (config_dir / "active.yaml").read_text(encoding="utf-8") == "robot: r\n"
