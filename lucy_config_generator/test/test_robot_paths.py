# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from pathlib import Path

from lucy_config_generator.robot_manifest import load_robot_manifest
from lucy_config_generator.robot_paths import resolve_under_robot_root
from lucy_config_generator.robot_paths import robot_description_paths
import pytest

MANIFEST = """
version: 1
urdf: description/urdf/arm.urdf.xacro
gazebo_urdf: description/urdf/arm.gazebo.urdf.xacro
base_path: description
bridge: Linux
bridge_when_uncalibrated: true
rviz_config: config/arm.rviz
gazebo:
  world: worlds/table.sdf
  entity: arm
  spawn_z: 0.25
  plugin_dirs: [lib/mock_sensor, '', 3]
"""


def write_config(root: Path, name: str, text: str) -> None:
    (root / "config").mkdir(exist_ok=True)
    (root / "config" / name).write_text(text, encoding="utf-8")


def test_manifest_resolves_every_path_under_the_robot_root(tmp_path):
    write_config(tmp_path, "robot.yaml", MANIFEST)
    manifest = load_robot_manifest(tmp_path)
    assert manifest.urdf == tmp_path / "description/urdf/arm.urdf.xacro"
    assert manifest.gazebo_urdf == tmp_path / "description/urdf/arm.gazebo.urdf.xacro"
    assert manifest.base_path == tmp_path / "description"
    assert manifest.rviz_config == tmp_path / "config/arm.rviz"
    assert manifest.gazebo.world == tmp_path / "worlds/table.sdf"


def test_manifest_reads_bridge_and_gazebo_settings(tmp_path):
    write_config(tmp_path, "robot.yaml", MANIFEST)
    manifest = load_robot_manifest(tmp_path)
    assert manifest.bridge == "linux"
    assert manifest.bridge_when_uncalibrated is True
    assert manifest.gazebo.entity == "arm"
    assert manifest.gazebo.spawn_z == 0.25
    assert manifest.gazebo.plugin_dirs == ("lib/mock_sensor",)


def test_manifest_wins_over_the_legacy_launch_yaml(tmp_path):
    write_config(tmp_path, "robot.yaml", MANIFEST)
    write_config(tmp_path, "control.launch.yaml", "urdf_path: other.xacro\n")
    assert load_robot_manifest(tmp_path).urdf.name == "arm.urdf.xacro"


def test_legacy_launch_yaml_maps_onto_the_manifest(tmp_path):
    write_config(
        tmp_path,
        "control.launch.yaml",
        "urdf_path: description/urdf/inmoov.urdf.xacro\nbase_path: description\n"
        "bridge: mcu_bridge\n",
    )
    manifest = load_robot_manifest(tmp_path)
    assert manifest.urdf.name == "inmoov.urdf.xacro"
    assert manifest.gazebo_urdf == manifest.urdf
    assert manifest.bridge == "mcu_bridge"
    assert manifest.bridge_when_uncalibrated is False


def test_missing_manifest_falls_back_to_the_default_layout(tmp_path):
    (tmp_path / "config").mkdir()
    (tmp_path / "config" / "b.rviz").touch()
    (tmp_path / "config" / "a.rviz").touch()
    manifest = load_robot_manifest(tmp_path)
    assert manifest.urdf == tmp_path / "description/urdf/robot.urdf.xacro"
    assert manifest.gazebo_urdf == manifest.urdf
    assert manifest.bridge == ""
    assert manifest.rviz_config == tmp_path / "config/a.rviz"
    assert manifest.gazebo.world == tmp_path / "worlds/default.sdf"
    assert manifest.gazebo.entity == tmp_path.name
    assert manifest.gazebo.spawn_z == 0.0
    assert manifest.gazebo.plugin_dirs == ()


@pytest.mark.parametrize("text", ["- a\n- b\n", "urdf: [\n", ""])
def test_unreadable_manifest_falls_back_to_the_default_layout(tmp_path, text):
    write_config(tmp_path, "robot.yaml", text)
    urdf, base = robot_description_paths(tmp_path)
    assert urdf == tmp_path / "description/urdf/robot.urdf.xacro"
    assert base == tmp_path / "description"


def test_description_paths_are_the_hardware_entry(tmp_path):
    write_config(tmp_path, "robot.yaml", MANIFEST)
    urdf, base = robot_description_paths(tmp_path)
    assert urdf.name == "arm.urdf.xacro"
    assert base.name == "description"


def test_relative_paths_resolve_under_the_robot_root(tmp_path):
    assert resolve_under_robot_root(tmp_path, "a/../b") == (tmp_path / "b").resolve()
    elsewhere = tmp_path.parent / "elsewhere"
    assert resolve_under_robot_root(tmp_path, str(elsewhere)) == elsewhere.resolve()
