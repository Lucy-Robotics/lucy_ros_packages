# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from launch.actions import TimerAction
from launch_ros.actions import Node
from lucy_control_supervisor.controllers_spawn import controllers_to_spawn

ROBOT_SPAWN_DELAY = 8.0
CONTROLLER_SPAWN_INTERVAL = 2.0


def robot_spawner(entity: str, spawn_z: float) -> TimerAction:
    return TimerAction(
        period=ROBOT_SPAWN_DELAY,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=[
                    "-name",
                    entity,
                    "-topic",
                    "robot_description",
                    "-z",
                    str(spawn_z),
                ],
                output="screen",
                parameters=[{"use_sim_time": True}],
            )
        ],
    )


def controller_spawner(name: str, delay: float):
    spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[name, "--switch-timeout", "10"],
        output="screen",
        parameters=[{"use_sim_time": True}],
    )
    if delay > 0.0:
        return TimerAction(period=delay, actions=[spawner])
    return spawner


def controller_spawners(controllers_yaml: Path) -> list:
    return [
        controller_spawner(name, index * CONTROLLER_SPAWN_INTERVAL)
        for index, name in enumerate(controllers_to_spawn(controllers_yaml))
    ]


def gz_bridge(bridge_config: Path) -> Node:
    return Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"use_sim_time": True, "config_file": str(bridge_config)}],
        remappings=[("/world/default/clock", "/clock")],
        output="screen",
    )
