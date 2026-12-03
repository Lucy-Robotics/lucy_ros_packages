# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path

from .data_dir import CONFIG_DIR_ENV
from .generated_files import generated_files
from .generated_files import GeneratedFiles


@dataclass(frozen=True)
class StackInputs:
    controllers_yaml: Path
    ros2_control_file: str
    xacro_args: tuple[str, ...]

    @classmethod
    def generated(cls, files: GeneratedFiles) -> StackInputs:
        return cls(
            controllers_yaml=files.controllers_yaml,
            ros2_control_file=files.ros2_control_file,
            xacro_args=tuple(files.xacro_args()),
        )

    def xacro_mappings(self) -> list[str]:
        mappings = list(self.xacro_args)
        if self.ros2_control_file:
            mappings.append(f"ros2_control_file:={self.ros2_control_file}")
        return mappings


def config_dir_or_env(value: str) -> Path | None:
    chosen = str(value).strip() or os.environ.get(CONFIG_DIR_ENV, "").strip()
    return Path(chosen).expanduser().resolve() if chosen else None


def stack_inputs(
    config_dir: Path | None, controllers_yaml: Path, ros2_control_file: str
) -> StackInputs:
    if config_dir is None:
        return StackInputs(controllers_yaml, ros2_control_file, ())
    return StackInputs.generated(generated_files(config_dir))
