# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from lucy_config_generator.robot_manifest import load_robot_manifest
from lucy_config_generator.robot_manifest import RobotManifest
from lucy_config_generator.seeding import prepare_config_dir
from lucy_robot_bringup.robot import default_robot_package
from lucy_robot_bringup.robot import robot_root


@dataclass(frozen=True)
class RobotSelection:
    package: str
    root: Path
    manifest: RobotManifest
    config_override: str

    def config_dir(self) -> Path:
        return prepare_config_dir(self.package, self.root, self.config_override)


def robot_arguments() -> list[DeclareLaunchArgument]:
    return [
        DeclareLaunchArgument(
            "robot_package",
            default_value=default_robot_package(),
            description="Robot package declared by config/robot.yaml",
        ),
        DeclareLaunchArgument(
            "config_dir",
            default_value="",
            description="Hardware config directory. Empty: the robot's default one",
        ),
    ]


def launch_value(context, name: str, fallback: object = "") -> str:
    value = LaunchConfiguration(name, default="").perform(context).strip()
    return value or str(fallback)


def select_robot(context) -> RobotSelection:
    package = launch_value(context, "robot_package")
    if not package:
        raise RuntimeError(
            "lucy_robot_bringup: no robot package found. Build one, or pass "
            "robot_package:=<pkg>."
        )
    root = robot_root(package)
    return RobotSelection(
        package=package,
        root=root,
        manifest=load_robot_manifest(root),
        config_override=launch_value(context, "config_dir"),
    )
