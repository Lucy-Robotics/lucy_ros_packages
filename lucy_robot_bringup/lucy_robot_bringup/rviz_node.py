# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from lucy_robot_bringup.selection import launch_value
from lucy_robot_bringup.selection import RobotSelection


def rviz_config_argument() -> DeclareLaunchArgument:
    return DeclareLaunchArgument(
        "rviz_config",
        default_value="",
        description="RViz display config. Empty: rviz_config from config/robot.yaml",
    )


def rviz_config(context, robot: RobotSelection) -> str:
    return launch_value(context, "rviz_config", robot.manifest.rviz_config or "")


def rviz_node(config: str, use_sim_time) -> Node:
    return Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["--display-config", config] if config else [],
        parameters=[{"use_sim_time": use_sim_time}],
    )
