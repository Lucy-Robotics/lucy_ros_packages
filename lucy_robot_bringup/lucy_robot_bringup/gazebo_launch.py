# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from lucy_config_generator.ensure import ensure_generated
from lucy_robot_bringup.gazebo_cameras import camera_compressors
from lucy_robot_bringup.gazebo_environment import gz_plugin_path
from lucy_robot_bringup.gazebo_environment import is_headless
from lucy_robot_bringup.gazebo_spawners import controller_spawners
from lucy_robot_bringup.gazebo_spawners import gz_bridge
from lucy_robot_bringup.gazebo_spawners import robot_spawner
from lucy_robot_bringup.gazebo_world import gazebo_actions
from lucy_robot_bringup.selection import launch_value
from lucy_robot_bringup.selection import RobotSelection
from lucy_robot_bringup.selection import select_robot

GAZEBO_BRIDGE_FILE = "gazebo_bridge.yaml"


def supervisor_node(context, robot: RobotSelection, config_dir, generated) -> Node:
    manifest = robot.manifest
    return Node(
        package="lucy_control_supervisor",
        executable="control_supervisor_node",
        name="lucy_control_supervisor",
        output="screen",
        parameters=[
            {
                "urdf_path": launch_value(context, "urdf_path", manifest.gazebo_urdf),
                "base_path": launch_value(
                    context, "base_path", manifest.base_path.as_posix()
                ),
                "controllers_yaml": launch_value(
                    context, "controllers_yaml", generated.controllers_yaml
                ),
                "use_gazebo_sim": True,
                "gazebo_only": True,
                "autostart": False,
                "ros2_control_file": launch_value(
                    context, "ros2_control_file", generated.ros2_control_file
                ),
                "config_dir": str(config_dir),
                "package_root": str(robot.root),
            }
        ],
    )


def gazebo_robot_actions(context, *args, **kwargs):
    robot = select_robot(context)
    manifest = robot.manifest
    config_dir = robot.config_dir()
    generated = ensure_generated(config_dir, robot.root)
    controllers_yaml = launch_value(
        context, "controllers_yaml", generated.controllers_yaml
    )
    plugin_path = gz_plugin_path(
        robot.package,
        manifest.gazebo.plugin_dirs,
        os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""),
    )
    return [
        SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH", get_package_share_directory(robot.package)
        ),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", plugin_path),
        supervisor_node(context, robot, config_dir, generated),
        *controller_spawners(Path(controllers_yaml)),
        *gazebo_actions(manifest.gazebo.world, is_headless(context)),
        robot_spawner(manifest.gazebo.entity, manifest.gazebo.spawn_z),
        gz_bridge(generated.ros2_control_dir / GAZEBO_BRIDGE_FILE),
        *camera_compressors(
            os.environ.get("ROS_DISTRO", "jazzy").lower(),
            config_dir / "active.yaml",
        ),
    ]
