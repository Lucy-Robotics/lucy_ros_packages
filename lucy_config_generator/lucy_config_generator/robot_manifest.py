# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

MANIFEST_REL = "config/robot.yaml"
LEGACY_MANIFEST_REL = "config/control.launch.yaml"
DEFAULT_URDF_REL = "description/urdf/robot.urdf.xacro"
DEFAULT_BASE_REL = "description"
DEFAULT_WORLD_REL = "worlds/default.sdf"


@dataclass(frozen=True)
class GazeboSettings:
    world: Path
    entity: str
    spawn_z: float
    plugin_dirs: tuple[str, ...]


@dataclass(frozen=True)
class RobotManifest:
    root: Path
    urdf: Path
    gazebo_urdf: Path
    base_path: Path
    bridge: str
    bridge_when_uncalibrated: bool
    rviz_config: Path | None
    gazebo: GazeboSettings


def resolve_under_robot_root(robot_root: Path, rel_or_abs: str) -> Path:
    path = Path(rel_or_abs)
    if path.is_absolute():
        return path.resolve()
    return (robot_root / path).resolve()


def manifest_file(robot_root: Path) -> Path | None:
    for rel in (MANIFEST_REL, LEGACY_MANIFEST_REL):
        candidate = robot_root / rel
        if candidate.is_file():
            return candidate
    return None


def read_manifest_data(robot_root: Path) -> dict[str, Any]:
    path = manifest_file(robot_root)
    if path is None:
        return {}
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError):
        return {}
    if not isinstance(data, dict):
        return {}
    if path.name == Path(LEGACY_MANIFEST_REL).name:
        return _from_legacy(data)
    return data


def _from_legacy(data: dict[str, Any]) -> dict[str, Any]:
    renamed = {"urdf_path": "urdf", "base_path": "base_path", "bridge": "bridge"}
    return {new: data[old] for old, new in renamed.items() if old in data}


def _text(data: dict[str, Any], key: str) -> str:
    value = data.get(key)
    return value.strip() if isinstance(value, str) else ""


def _flag(data: dict[str, Any], key: str) -> bool:
    value = data.get(key)
    if isinstance(value, bool):
        return value
    return _text(data, key).lower() in ("true", "1", "yes")


def _number(data: dict[str, Any], key: str) -> float:
    value = data.get(key)
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value)
    return 0.0


def _first_rviz_config(robot_root: Path) -> Path | None:
    found = sorted((robot_root / "config").glob("*.rviz"))
    return found[0].resolve() if found else None


def _gazebo_settings(robot_root: Path, data: dict[str, Any]) -> GazeboSettings:
    section = data.get("gazebo")
    gazebo = section if isinstance(section, dict) else {}
    dirs = gazebo.get("plugin_dirs")
    plugin_dirs = (
        tuple(d.strip() for d in dirs if isinstance(d, str) and d.strip())
        if isinstance(dirs, list)
        else ()
    )
    return GazeboSettings(
        world=resolve_under_robot_root(
            robot_root, _text(gazebo, "world") or DEFAULT_WORLD_REL
        ),
        entity=_text(gazebo, "entity") or robot_root.name,
        spawn_z=_number(gazebo, "spawn_z"),
        plugin_dirs=plugin_dirs,
    )


def load_robot_manifest(robot_root: Path) -> RobotManifest:
    data = read_manifest_data(robot_root)
    urdf = resolve_under_robot_root(robot_root, _text(data, "urdf") or DEFAULT_URDF_REL)
    gazebo_urdf = _text(data, "gazebo_urdf")
    rviz_config = _text(data, "rviz_config")
    return RobotManifest(
        root=robot_root,
        urdf=urdf,
        gazebo_urdf=(
            resolve_under_robot_root(robot_root, gazebo_urdf) if gazebo_urdf else urdf
        ),
        base_path=resolve_under_robot_root(
            robot_root, _text(data, "base_path") or DEFAULT_BASE_REL
        ),
        bridge=_text(data, "bridge").lower(),
        bridge_when_uncalibrated=_flag(data, "bridge_when_uncalibrated"),
        rviz_config=(
            resolve_under_robot_root(robot_root, rviz_config)
            if rviz_config
            else _first_rviz_config(robot_root)
        ),
        gazebo=_gazebo_settings(robot_root, data),
    )
