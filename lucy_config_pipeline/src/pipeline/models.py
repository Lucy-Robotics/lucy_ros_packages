from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from lucy_config_generator.data_dir import firmware_dir_for
from lucy_config_generator.data_dir import generated_dir_for


@dataclass(frozen=True)
class PipelinePaths:
    config_dir: Path
    urdf_xacro: Path
    base_path: Path
    robot_root: Path
    workspace_src: Path

    @property
    def generated_dir(self) -> Path:
        return generated_dir_for(self.config_dir)

    @property
    def firmware_dir(self) -> Path:
        return firmware_dir_for(self.config_dir)

    @property
    def defaults_dir(self) -> Path:
        return self.robot_root / "config" / "hardware"


@dataclass(frozen=True)
class FirmwarePaths:
    source_dir: Path
    build_dir: Path
    artifact_dir: Path | None = None
