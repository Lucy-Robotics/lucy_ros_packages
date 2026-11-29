# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

"""Where a robot package keeps its description, from ``config/control.launch.yaml``."""

from __future__ import annotations

from pathlib import Path

import yaml

# Historical InMoov/Thais layout used when control.launch.yaml is absent.
_DEFAULT_URDF_REL = "description/urdf/robot.urdf.xacro"
_DEFAULT_BASE_REL = "description"
STOCK_LIMITS_REL = "config/hardware/urdf_limits_stock.yaml"


def load_robot_launch_defaults(robot_root: Path) -> dict[str, str]:
    """Relative path defaults from ``config/control.launch.yaml`` when present."""
    config_path = robot_root / "config" / "control.launch.yaml"
    if not config_path.is_file():
        return {}
    try:
        data = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError):
        return {}
    if not isinstance(data, dict):
        return {}
    out: dict[str, str] = {}
    for key in ("urdf_path", "base_path", "bridge"):
        value = data.get(key)
        if isinstance(value, str) and value.strip():
            out[key] = value.strip()
    return out


def resolve_under_robot_root(robot_root: Path, rel_or_abs: str) -> Path:
    """Resolve a launch-default path against the robot package root."""
    p = Path(rel_or_abs)
    if p.is_absolute():
        return p.resolve()
    return (robot_root / p).resolve()


def robot_description_paths(robot_root: Path) -> tuple[Path, Path]:
    """Return ``(urdf_xacro, base_path)`` for a robot package."""
    defaults = load_robot_launch_defaults(robot_root)
    urdf = resolve_under_robot_root(
        robot_root, defaults.get("urdf_path", _DEFAULT_URDF_REL)
    )
    base = resolve_under_robot_root(
        robot_root, defaults.get("base_path", _DEFAULT_BASE_REL)
    )
    return urdf, base


def stock_limits_file(robot_root: Path) -> Path:
    """Return the URDF joint limits a robot falls back to without calibration."""
    return robot_root / STOCK_LIMITS_REL
