# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only


from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

from .data_dir import generated_dir_for
from .schema import GENERATED_FILES_DEFAULTS
from .schema import resolve_generated_files

JOINT_LIMITS_FILE = "joint_limits.yaml"
SOURCE_FILE = "source.yaml"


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

    ros2_control_dir: Path
    ros2_control_file: str
    controllers_yaml: Path
    joint_limits: Path | None
    source_yaml: Path | None = None

    @property
    def ros2_control_xacro(self) -> Path:
        return self.ros2_control_dir / self.ros2_control_file

    def xacro_args(self) -> list[str]:
        args = [f"ros2_control_dir:={self.ros2_control_dir}"]
        if self.joint_limits is not None:
            args.append(f"joint_limits_file:={self.joint_limits.as_posix()}")
        return args


def generated_files(
    config_dir: Path, names: dict[str, str] | None = None
) -> GeneratedFiles:
    names = names or active_generated_files(config_dir)
    out_dir = generated_dir_for(config_dir)
    limits = out_dir / JOINT_LIMITS_FILE
    source = out_dir / SOURCE_FILE
    return GeneratedFiles(
        ros2_control_dir=out_dir,
        ros2_control_file=names["ros2_control_xacro"],
        controllers_yaml=out_dir / names["controllers_yaml"],
        joint_limits=limits if limits.is_file() else None,
        source_yaml=source if source.is_file() else None,
    )
