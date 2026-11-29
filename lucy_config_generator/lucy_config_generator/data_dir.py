# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import shutil
import tempfile

import yaml

from .schema import GENERATED_FILES_DEFAULTS
from .schema import resolve_generated_files

DATA_DIR_ENV = "LUCY_DATA_DIR"
CONFIG_DIR_ENV = "LUCY_CONFIG_DIR"
JOINT_LIMITS_FILE = "joint_limits.yaml"


def lucy_data_dir() -> Path:
    explicit = os.environ.get(DATA_DIR_ENV, "").strip()
    if explicit:
        return Path(explicit).expanduser()
    xdg = os.environ.get("XDG_DATA_HOME", "").strip()
    base = (
        Path(xdg)
        if xdg and Path(xdg).is_absolute()
        else Path.home() / ".local" / "share"
    )
    return base / "lucy"


def hardware_dir(robot_package: str) -> Path:
    return lucy_data_dir() / "robots" / robot_package / "hardware"


def resolve_config_dir(robot_package: str, override: str = "") -> Path:
    chosen = override.strip() or os.environ.get(CONFIG_DIR_ENV, "").strip()
    return (
        Path(chosen).expanduser().resolve() if chosen else hardware_dir(robot_package)
    )


def prepare_config_dir(
    robot_package: str, package_hardware_dir: Path, override: str = ""
) -> Path:
    config_dir = resolve_config_dir(robot_package, override)
    seed_config_dir(config_dir, package_hardware_dir)
    return config_dir


def generated_dir_for(config_dir: Path) -> Path:
    return config_dir.parent / "generated"


def seed_config_dir(config_dir: Path, package_hardware_dir: Path) -> bool:
    default = package_hardware_dir / "configs" / "default.yaml"
    if (config_dir / "active.yaml").is_file() or not default.is_file():
        return False
    (config_dir / "configs").mkdir(parents=True, exist_ok=True)
    if not (config_dir / "configs" / "default.yaml").exists():
        _atomic_copy(default, config_dir / "configs" / "default.yaml")
    _atomic_copy(default, config_dir / "active.yaml")
    return True


def _atomic_copy(source: Path, target: Path) -> None:
    fd, tmp = tempfile.mkstemp(
        dir=target.parent, prefix=f".{target.name}.", suffix=".tmp"
    )
    os.close(fd)
    try:
        shutil.copy2(source, tmp)
        os.replace(tmp, target)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise


def active_generated_files(config_dir: Path) -> dict[str, str]:
    try:
        data = yaml.safe_load((config_dir / "active.yaml").read_text(encoding="utf-8"))
        if isinstance(data, dict):
            return resolve_generated_files(data)
    except (OSError, ValueError, yaml.YAMLError):
        pass
    return dict(GENERATED_FILES_DEFAULTS)


@dataclass(frozen=True)
class GeneratedFiles:
    ros2_control_dir: Path | None
    ros2_control_file: str
    controllers_yaml: Path | None
    joint_limits: Path | None

    def xacro_args(self) -> list[str]:
        args = []
        if self.ros2_control_dir is not None:
            args.append(f"ros2_control_dir:={self.ros2_control_dir}")
        if self.joint_limits is not None:
            args.append(f"joint_limits_file:={self.joint_limits}")
        return args


def generated_files(
    config_dir: Path, names: dict[str, str] | None = None
) -> GeneratedFiles:
    names = names or active_generated_files(config_dir)
    out_dir = generated_dir_for(config_dir)

    def existing(name: str) -> Path | None:
        path = out_dir / name
        return path if path.is_file() else None

    xacro = existing(names["ros2_control_xacro"])
    return GeneratedFiles(
        ros2_control_dir=out_dir if xacro is not None else None,
        ros2_control_file=names["ros2_control_xacro"],
        controllers_yaml=existing(names["controllers_yaml"]),
        joint_limits=existing(JOINT_LIMITS_FILE),
    )
