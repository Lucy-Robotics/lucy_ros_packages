# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

"""Where a robot package keeps its description, from its ``config/robot.yaml``."""

from __future__ import annotations

from pathlib import Path

from .robot_manifest import load_robot_manifest
from .robot_manifest import resolve_under_robot_root

STOCK_LIMITS_REL = "config/hardware/urdf_limits_stock.yaml"

__all__ = [
    "STOCK_LIMITS_REL",
    "resolve_under_robot_root",
    "robot_description_paths",
    "stock_limits_file",
]


def robot_description_paths(robot_root: Path) -> tuple[Path, Path]:
    """Return ``(urdf_xacro, base_path)``: the hardware entry of a robot package."""
    manifest = load_robot_manifest(robot_root)
    return manifest.urdf, manifest.base_path


def stock_limits_file(robot_root: Path) -> Path:
    """Return the URDF joint limits a robot falls back to without calibration."""
    return robot_root / STOCK_LIMITS_REL
