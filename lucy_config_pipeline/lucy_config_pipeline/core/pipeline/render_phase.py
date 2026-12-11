from __future__ import annotations

from collections.abc import Callable
from pathlib import Path
import tempfile

from lucy_config_generator.ensure import ensure_generated
from lucy_config_generator.generated_files import JOINT_LIMITS_FILE
from lucy_config_generator.limits import generated_limit_mismatches
from lucy_config_generator.schema import resolve_generated_files

from .generate_phase import generate_to_dir
from .generate_phase import install_firmware_outputs
from .models import PipelinePaths
from .request import PipelineAbort
from .request import PipelineRequest
from ..error_format import format_error_lines


def render_outputs(
    request: PipelineRequest,
    paths: PipelinePaths,
    *,
    data: dict,
    config_yaml: str,
    boards_set: set[str] | None,
    progress: Callable[..., None],
) -> None:
    with tempfile.TemporaryDirectory(prefix="lucy_config_pipeline_") as tmp:
        out_dir = Path(tmp)

        # ros2_control + controllers are always regenerated, regardless of
        # simulation_only / build_only / dry_run
        progress(
            phase="generate",
            progress=0.3,
            detail=(
                "rendering simulation ros2_control"
                if request.simulation_only
                else "rendering ros2_control"
            ),
        )
        generate_to_dir(
            paths,
            out_dir=out_dir,
            config_yaml=config_yaml,
            boards_filter=None if request.simulation_only else boards_set,
            targets={"ros2_control", "controllers"},
            simulation_only=request.simulation_only,
        )
        if (
            (out_dir / JOINT_LIMITS_FILE).is_file()
            and "calibration" in data
            and not request.simulation_only
        ):
            names = resolve_generated_files(data)
            problems = generated_limit_mismatches(
                (out_dir / names["ros2_control_xacro"]).read_text(encoding="utf-8"),
                data,
            )
            if problems:
                raise PipelineAbort(
                    "generated limits do not match the preset",
                    format_error_lines(problems),
                )

        if not request.dry_run:
            progress(
                phase="generate",
                progress=0.5,
                detail="updating ~/.cache/lucy from active.yaml",
            )
            ensure_generated(paths.config_dir, paths.robot_root)

        if not request.simulation_only:
            progress(phase="generate", progress=0.7, detail="rendering firmware")
            generate_to_dir(
                paths,
                out_dir=out_dir,
                config_yaml=config_yaml,
                boards_filter=boards_set,
                targets={"firmware"},
                simulation_only=False,
            )
            if not request.dry_run:
                install_firmware_outputs(paths, out_dir, data)
