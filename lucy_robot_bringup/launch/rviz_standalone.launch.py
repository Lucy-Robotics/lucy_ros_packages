# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from lucy_robot_bringup.rviz_node import rviz_config
from lucy_robot_bringup.rviz_node import rviz_config_argument
from lucy_robot_bringup.rviz_node import rviz_node
from lucy_robot_bringup.selection import robot_arguments
from lucy_robot_bringup.selection import select_robot


def _rviz(context, *args, **kwargs):
    return [rviz_node(rviz_config(context, select_robot(context)), False)]


def generate_launch_description():
    return LaunchDescription(
        [*robot_arguments(), rviz_config_argument(), OpaqueFunction(function=_rviz)]
    )
