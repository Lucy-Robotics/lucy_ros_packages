# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from lucy_robot_bringup.rviz_node import rviz_config
from lucy_robot_bringup.rviz_node import rviz_config_argument
from lucy_robot_bringup.rviz_node import rviz_node
from lucy_robot_bringup.selection import launch_value
from lucy_robot_bringup.selection import robot_arguments
from lucy_robot_bringup.selection import select_robot


def _preview(context, *args, **kwargs):
    robot = select_robot(context)
    urdf = launch_value(context, "urdf_path", robot.manifest.urdf)
    base = launch_value(context, "base_path", robot.manifest.base_path)
    description = ParameterValue(
        Command(["xacro ", urdf, " base_path:=", base]), value_type=str
    )
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": description}],
        ),
        rviz_node(rviz_config(context, robot), False),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            *robot_arguments(),
            DeclareLaunchArgument(
                "urdf_path",
                default_value="",
                description="Robot xacro. Empty: urdf from config/robot.yaml",
            ),
            DeclareLaunchArgument(
                "base_path",
                default_value="",
                description="Description root. Empty: base_path from config/robot.yaml",
            ),
            rviz_config_argument(),
            DeclareLaunchArgument(
                "jsp_gui",
                default_value="true",
                description="Spawn joint_state_publisher_gui sliders",
            ),
            Node(
                package="joint_state_publisher_gui",
                executable="joint_state_publisher_gui",
                name="joint_state_publisher_gui",
                output="screen",
                condition=IfCondition(LaunchConfiguration("jsp_gui")),
            ),
            OpaqueFunction(function=_preview),
        ]
    )
