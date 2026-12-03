# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from lucy_config_generator.generated_files import generated_files
from lucy_robot_bringup.selection import launch_value
from lucy_robot_bringup.selection import robot_arguments
from lucy_robot_bringup.selection import select_robot

OVERRIDES = {
    "urdf_path": "Top-level robot xacro. Empty: urdf from config/robot.yaml",
    "base_path": "Description root. Empty: base_path from config/robot.yaml",
    "controllers_yaml": "controller_manager YAML. Empty: generated in ~/.cache/lucy",
    "ros2_control_file": "ros2_control xacro basename in the generated directory",
}


def _supervisor(context, *args, **kwargs):
    robot = select_robot(context)
    manifest = robot.manifest
    config_dir = robot.config_dir()
    generated = generated_files(config_dir)
    supervisor_share = get_package_share_directory("lucy_control_supervisor")
    arguments = {
        "urdf_path": launch_value(context, "urdf_path", manifest.urdf),
        "base_path": launch_value(context, "base_path", manifest.base_path),
        "controllers_yaml": launch_value(
            context, "controllers_yaml", generated.controllers_yaml
        ),
        "use_gazebo_sim": "false",
        "use_mock_hardware": launch_value(context, "use_mock_hardware", "false"),
        "gazebo_only": "false",
        "autostart": "true",
        "ros2_control_file": launch_value(
            context, "ros2_control_file", generated.ros2_control_file
        ),
        "config_dir": str(config_dir),
        "package_root": str(robot.root),
        "bridge_when_uncalibrated": str(manifest.bridge_when_uncalibrated).lower(),
    }
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [supervisor_share, "/launch/control_supervisor.launch.py"]
            ),
            launch_arguments=arguments.items(),
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            *robot_arguments(),
            *[
                DeclareLaunchArgument(name, default_value="", description=text)
                for name, text in OVERRIDES.items()
            ],
            DeclareLaunchArgument(
                "use_mock_hardware",
                default_value="false",
                description="LucySystemHardware without micro-ROS publishing",
            ),
            OpaqueFunction(function=_supervisor),
        ]
    )
