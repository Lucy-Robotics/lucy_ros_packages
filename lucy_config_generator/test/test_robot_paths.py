# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from pathlib import Path

from lucy_config_generator.robot_paths import load_robot_launch_defaults
from lucy_config_generator.robot_paths import resolve_under_robot_root
import pytest


def write_launch_yaml(root: Path, text: str) -> None:
    (root / "config").mkdir(exist_ok=True)
    (root / "config" / "control.launch.yaml").write_text(text, encoding="utf-8")


def test_launch_defaults_keep_only_non_empty_known_strings(tmp_path):
    write_launch_yaml(
        tmp_path,
        "urdf_path: ' urdf/robot.xacro '\nbase_path: ''\nbridge: mcu_bridge\n"
        "other: x\n",
    )
    assert load_robot_launch_defaults(tmp_path) == {
        "urdf_path": "urdf/robot.xacro",
        "bridge": "mcu_bridge",
    }


@pytest.mark.parametrize("text", ["- a\n- b\n", "urdf_path: [\n", ""])
def test_unreadable_launch_defaults_fall_back_to_none(tmp_path, text):
    write_launch_yaml(tmp_path, text)
    assert load_robot_launch_defaults(tmp_path) == {}


def test_missing_launch_defaults_fall_back_to_none(tmp_path):
    assert load_robot_launch_defaults(tmp_path) == {}


def test_relative_paths_resolve_under_the_robot_root(tmp_path):
    assert resolve_under_robot_root(tmp_path, "a/../b") == (tmp_path / "b").resolve()
    elsewhere = tmp_path.parent / "elsewhere"
    assert resolve_under_robot_root(tmp_path, str(elsewhere)) == elsewhere.resolve()
