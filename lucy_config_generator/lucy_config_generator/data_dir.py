# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only


from __future__ import annotations

import hashlib
import os
from pathlib import Path

DATA_DIR_ENV = "LUCY_DATA_DIR"
CACHE_DIR_ENV = "LUCY_CACHE_DIR"
CONFIG_DIR_ENV = "LUCY_CONFIG_DIR"
DEFINITION_FILE = "robot_definition.yaml"


def _xdg_dir(explicit_env: str, xdg_env: str, fallback: Path) -> Path:
    explicit = os.environ.get(explicit_env, "").strip()
    if explicit:
        return Path(explicit).expanduser()
    xdg = os.environ.get(xdg_env, "").strip()
    base = Path(xdg) if xdg and Path(xdg).is_absolute() else fallback
    return base / "lucy"


def lucy_data_dir() -> Path:
    return _xdg_dir(DATA_DIR_ENV, "XDG_DATA_HOME", Path.home() / ".local" / "share")


def lucy_cache_dir() -> Path:
    return _xdg_dir(CACHE_DIR_ENV, "XDG_CACHE_HOME", Path.home() / ".cache")


def hardware_dir(robot_package: str) -> Path:
    return lucy_data_dir() / "robots" / robot_package / "hardware"


def definition_file(package_root: Path) -> Path:
    return package_root / "config" / DEFINITION_FILE


def resolve_config_dir(robot_package: str, override: str = "") -> Path:
    chosen = override.strip() or os.environ.get(CONFIG_DIR_ENV, "").strip()
    return (
        Path(chosen).expanduser().resolve() if chosen else hardware_dir(robot_package)
    )


def generated_dir_for(config_dir: Path) -> Path:
    config_dir = Path(config_dir).expanduser().resolve()
    robots = (lucy_data_dir() / "robots").expanduser().resolve()
    if config_dir.name == "hardware" and config_dir.parent.parent == robots:
        return lucy_cache_dir() / "robots" / config_dir.parent.name / "generated"
    digest = hashlib.sha256(str(config_dir).encode("utf-8")).hexdigest()[:16]
    return lucy_cache_dir() / "custom" / digest / "generated"


def firmware_dir_for(config_dir: Path) -> Path:
    return generated_dir_for(config_dir).parent / "firmware"
