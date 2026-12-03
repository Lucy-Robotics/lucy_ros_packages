# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

GUI_START_DELAY = 6.0


def gz_sim_launch_path() -> str:
    try:
        share = get_package_share_directory("ros_gz_sim")
    except Exception as e:
        raise RuntimeError(
            "ros_gz_sim is required for gazebo.launch.py "
            "(install ros-jazzy-ros-gz-sim or source the workspace)"
        ) from e
    return os.path.join(share, "launch", "gz_sim.launch.py")


def gz_args(world: Path, headless: bool, darwin: bool) -> str:
    if headless:
        return f"-s -r --headless-rendering {world}"
    if darwin:
        return f"-s -r {world}"
    return f"-r {world}"


def gazebo_actions(
    world: Path, headless: bool, darwin: bool = sys.platform == "darwin"
):
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_sim_launch_path()),
            launch_arguments={"gz_args": gz_args(world, headless, darwin)}.items(),
        )
    ]
    if darwin and not headless:
        actions.append(
            TimerAction(
                period=GUI_START_DELAY,
                actions=[
                    ExecuteProcess(
                        cmd=["gz", "sim", "-g"], name="gazebo_gui", output="screen"
                    )
                ],
            )
        )
    return actions
