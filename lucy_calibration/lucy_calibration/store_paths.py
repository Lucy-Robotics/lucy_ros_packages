# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from lucy_calibration.store import ConfigStore
from lucy_config_generator.seeding import prepare_config_dir


def open_robot_store(
    robot_package: str, robot_root: Path, config_dir: str
) -> ConfigStore:
    cfg_dir = prepare_config_dir(robot_package, robot_root, config_dir)
    return ConfigStore(cfg_dir, defaults_dir=robot_root / "config" / "hardware")
