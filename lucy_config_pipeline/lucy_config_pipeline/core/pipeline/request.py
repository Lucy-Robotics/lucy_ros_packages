from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field


@dataclass(frozen=True)
class PipelineRequest:
    mapping_file: str = ""
    boards_to_flash: tuple[str, ...] = ()
    dry_run: bool = False
    build_only: bool = False
    simulation_only: bool = False


@dataclass
class PipelineResult:
    success: bool = False
    message: str = ""
    config_name: str = ""
    boards_flashed: list[str] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)


class PipelineAbort(Exception):
    def __init__(self, message: str, errors: list[str]):
        super().__init__(message)
        self.message = message
        self.errors = errors
