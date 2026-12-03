# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path


@dataclass
class _StackConfig:
    urdf_path: Path
    base_path: Path
    controllers_yaml: Path
    use_gazebo_sim: bool
    use_mock_hardware: bool
    gazebo_only: bool
    ros2_control_file: str
    config_dir: Path | None = None
    generated_xacro_args: tuple[str, ...] = ()
    package_root: Path | None = None
    bridge_when_uncalibrated: bool = False
