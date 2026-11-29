# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from lucy_config_generator.data_dir import firmware_dir_for
from lucy_config_generator.data_dir import generated_dir_for
from lucy_config_generator.data_dir import hardware_dir
from lucy_config_generator.data_dir import lucy_cache_dir
from lucy_config_generator.data_dir import lucy_data_dir
from lucy_config_generator.data_dir import resolve_config_dir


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


def test_cache_dir_follows_xdg_then_lucy_cache_dir(monkeypatch, tmp_path):
    assert lucy_cache_dir() == tmp_path / "home" / ".cache" / "lucy"
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path / "xdg"))
    assert lucy_cache_dir() == tmp_path / "xdg" / "lucy"
    monkeypatch.setenv("LUCY_CACHE_DIR", str(tmp_path / "cache"))
    assert lucy_cache_dir() == tmp_path / "cache"


def test_generated_dir_of_a_robot_is_in_the_cache(monkeypatch, tmp_path):
    monkeypatch.setenv("LUCY_DATA_DIR", str(tmp_path / "data"))
    monkeypatch.setenv("LUCY_CACHE_DIR", str(tmp_path / "cache"))
    cache = tmp_path / "cache" / "robots" / "r"
    assert generated_dir_for(hardware_dir("r")) == cache / "generated"
    assert firmware_dir_for(hardware_dir("r")) == cache / "firmware"


def test_other_config_dirs_get_their_own_generated_dir(monkeypatch, tmp_path):
    monkeypatch.setenv("LUCY_CACHE_DIR", str(tmp_path / "cache"))
    one = generated_dir_for(tmp_path / "a" / "hardware")
    two = generated_dir_for(tmp_path / "b" / "hardware")
    assert one.parent.parent == tmp_path / "cache" / "custom"
    assert one != two
    assert generated_dir_for(tmp_path / "a" / "hardware") == one
