from __future__ import annotations

from collections.abc import Callable
from contextlib import ExitStack

from lucy_calibration.store import ConfigStore
from lucy_config_generator.uncalibrated import require_firmware_limits
from lucy_config_generator.uncalibrated import UncalibratedError

from .build import run_build_phase
from .flash import flash_picotool_timeout_seconds
from .flash import flash_uptime_wait_seconds
from .flash import flash_usb_wait_seconds
from .flash import run_flash_phase
from .models import PipelinePaths
from .render_phase import render_outputs
from .request import PipelineAbort
from .request import PipelineRequest
from .request import PipelineResult
from .selection import all_selected_serials_empty
from .selection import board_build_plan
from .selection import resolve_mapping_input
from .selection import select_boards_to_process
from .selection import skip_mcu_reason
from ..error_format import format_error_lines
from ..validation import urdf_crosscheck
from ..validation import validate_schema


def run_pipeline(
    request: PipelineRequest,
    *,
    paths: PipelinePaths,
    config_store: ConfigStore,
    progress: Callable[..., None],
    reload: Callable[[], tuple[bool, str]] | None,
    wait_uptime: Callable[[str, float], bool] | None,
    build_timeout_seconds: int,
    log_error: Callable[[str], None],
) -> PipelineResult:
    result = PipelineResult(config_name=config_store.get_active_name())
    mega_flash_locks = ExitStack()
    try:
        _run(
            request,
            result,
            paths=paths,
            config_store=config_store,
            progress=progress,
            reload=reload,
            wait_uptime=wait_uptime,
            build_timeout_seconds=build_timeout_seconds,
            log_error=log_error,
            locks=mega_flash_locks,
        )
    except PipelineAbort as abort:
        result.errors.extend(abort.errors)
        result.message = abort.message
    except Exception as e:  # pragma: no cover - top-level action guard
        lines = [line for line in str(e).splitlines() if line.strip()]
        raw = lines if lines else [str(e)]
        result.errors.extend(format_error_lines(raw))
        result.message = f"pipeline failed: {e}"
    finally:
        mega_flash_locks.close()
    return result


def _run(
    request: PipelineRequest,
    result: PipelineResult,
    *,
    paths: PipelinePaths,
    config_store: ConfigStore,
    progress: Callable[..., None],
    reload: Callable[[], tuple[bool, str]] | None,
    wait_uptime: Callable[[str, float], bool] | None,
    build_timeout_seconds: int,
    log_error: Callable[[str], None],
    locks: ExitStack,
) -> None:
    result.config_name, config_yaml = resolve_mapping_input(
        config_store, request.mapping_file
    )

    progress(phase="validate", progress=0.1, detail="schema validation")
    data = validate_schema(config_yaml)

    for path in (paths.urdf_xacro, paths.base_path):
        if not path.exists():
            raise FileNotFoundError(path)

    progress(phase="validate", progress=0.6, detail="urdf cross-check")
    report = urdf_crosscheck(data, paths.urdf_xacro, paths.base_path)
    if report.errors:
        raise PipelineAbort("validation failed", format_error_lines(report.errors))

    boards = select_boards_to_process(data, list(request.boards_to_flash))
    boards_set = set(boards) if boards else None

    if not request.simulation_only:
        try:
            require_firmware_limits(
                data, sorted(boards_set or (data.get("boards") or {}))
            )
        except UncalibratedError as exc:
            raise PipelineAbort(
                "calibration requise", format_error_lines([str(exc)])
            ) from exc

    render_outputs(
        request,
        paths,
        data=data,
        config_yaml=config_yaml,
        boards_set=boards_set,
        progress=progress,
    )

    plan_boards = [b for b, _ in board_build_plan(data, boards)]
    plan_set = set(plan_boards)
    skip_mcu = (
        not request.dry_run
        and not request.simulation_only
        and all_selected_serials_empty(data, boards)
    )

    build_failed_boards: list[str] = []
    if skip_mcu:
        progress(
            phase="build",
            progress=0.85,
            detail=f"skip build: {skip_mcu_reason(data, boards)}",
        )
        built_ok = set(plan_boards)
    elif not request.dry_run and not request.simulation_only:
        build_failed_boards = run_build_phase(
            data=data,
            selected_boards=boards,
            workspace_src=paths.workspace_src,
            artifact_dir=paths.firmware_dir,
            timeout_seconds=build_timeout_seconds,
            feedback=progress,
            log_error=log_error,
        )
        built_ok = {b for b in plan_boards if b not in set(build_failed_boards)}
    else:
        built_ok = {b for b in plan_boards if b not in set(build_failed_boards)}

    if not request.dry_run and request.build_only and build_failed_boards:
        raise PipelineAbort("build failed", _build_failed_lines(build_failed_boards))

    if (
        not request.dry_run
        and plan_set
        and not built_ok
        and not request.simulation_only
    ):
        raise PipelineAbort("build failed", _build_failed_lines(build_failed_boards))

    if build_failed_boards:
        result.errors.extend(_build_failed_lines(build_failed_boards))

    if skip_mcu:
        progress(
            phase="flash",
            progress=0.9,
            detail=f"skip flash: {skip_mcu_reason(data, boards)}",
        )
        result.boards_flashed = []
    elif not request.dry_run and not request.build_only and not request.simulation_only:
        flash_failed, flashed_ok = run_flash_phase(
            data=data,
            selected_boards=boards,
            boards_built_ok=built_ok,
            workspace_src=paths.workspace_src,
            artifact_dir=paths.firmware_dir,
            picotool_timeout_seconds=flash_picotool_timeout_seconds(),
            usb_wait_seconds=flash_usb_wait_seconds(),
            uptime_wait_seconds=flash_uptime_wait_seconds(),
            wait_uptime=wait_uptime,
            feedback=progress,
            log_error=log_error,
            locks=locks,
        )
        result.boards_flashed = flashed_ok
        if flash_failed:
            raise PipelineAbort(
                "flash failed",
                format_error_lines(
                    [f"flash failed for boards: {', '.join(sorted(flash_failed))}"]
                ),
            )
        if flashed_ok:
            config_store.record_flashed_preset(result.config_name)

    if not request.dry_run and reload is not None:
        ok, reload_msg = reload()
        if not ok:
            raise PipelineAbort(reload_msg, format_error_lines([reload_msg]))

    result.success = True
    if build_failed_boards:
        result.message = "pipeline completed with partial build failure"
    else:
        result.message = "pipeline completed"


def _build_failed_lines(build_failed_boards: list[str]) -> list[str]:
    return format_error_lines(
        [f"build failed for boards: {', '.join(sorted(build_failed_boards))}"]
    )
