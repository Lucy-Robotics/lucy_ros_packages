# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from lucy_robot_bringup.gazebo_environment import gpu_environment_actions
from lucy_robot_bringup.gazebo_launch import gazebo_robot_actions
from lucy_robot_bringup.selection import robot_arguments

OVERRIDES = {
    "urdf_path": "Gazebo robot xacro. Empty: gazebo_urdf from config/robot.yaml",
    "base_path": "Description root. Empty: base_path from config/robot.yaml",
    "controllers_yaml": "controller_manager YAML. Empty: generated in ~/.cache/lucy",
    "ros2_control_file": "ros2_control xacro basename in the generated directory",
}


def generate_launch_description():
    return LaunchDescription(
        [
            *robot_arguments(),
            *[
                DeclareLaunchArgument(name, default_value="", description=text)
                for name, text in OVERRIDES.items()
            ],
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Run Gazebo server only, without the GUI",
            ),
            OpaqueFunction(function=gpu_environment_actions),
            OpaqueFunction(function=gazebo_robot_actions),
        ]
    )
