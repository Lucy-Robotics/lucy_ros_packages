# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from lucy_robot_bringup.rviz_node import rviz_config
from lucy_robot_bringup.rviz_node import rviz_config_argument
from lucy_robot_bringup.rviz_node import rviz_node
from lucy_robot_bringup.selection import robot_arguments
from lucy_robot_bringup.selection import select_robot


def _rviz(context, *args, **kwargs):
    robot = select_robot(context)
    return [rviz_node(rviz_config(context, robot), LaunchConfiguration("use_sim_time"))]


def generate_launch_description():
    return LaunchDescription(
        [
            *robot_arguments(),
            rviz_config_argument(),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation time or real time",
            ),
            OpaqueFunction(function=_rviz),
        ]
    )
