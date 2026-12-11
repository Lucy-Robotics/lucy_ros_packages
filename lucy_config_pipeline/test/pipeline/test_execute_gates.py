# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from lucy_config_generator.uncalibrated import UncalibratedError
from lucy_config_pipeline.core.pipeline import execute
from lucy_config_pipeline.core.pipeline import render_phase
from lucy_config_pipeline.core.pipeline.models import PipelinePaths
from lucy_config_pipeline.core.pipeline.request import PipelineRequest
from lucy_config_pipeline.core.validation import ValidationReport
import pytest

DATA = {"boards": {"b1": {}}, "actuators": []}


def request(**flags) -> PipelineRequest:
    return PipelineRequest(**{"dry_run": True, **flags})


class Store:
    def get_active_name(self):
        return "default"


@pytest.fixture
def paths(tmp_path: Path) -> PipelinePaths:
    robot_root = tmp_path / "robot"
    (robot_root / "description").mkdir(parents=True)
    urdf = robot_root / "description" / "robot.urdf.xacro"
    urdf.write_text("<robot/>", encoding="utf-8")
    return PipelinePaths(
        config_dir=tmp_path / "hardware",
        urdf_xacro=urdf,
        base_path=robot_root / "description",
        robot_root=robot_root,
        workspace_src=tmp_path / "src",
    )


@pytest.fixture
def calls(monkeypatch):
    seen = {"generate": [], "ensure": [], "limits": []}
    monkeypatch.setattr(execute, "resolve_mapping_input", lambda s, m: ("p", "x: 1"))
    monkeypatch.setattr(execute, "validate_schema", lambda text: dict(DATA))
    monkeypatch.setattr(execute, "urdf_crosscheck", lambda *a: ValidationReport([], []))
    monkeypatch.setattr(
        render_phase,
        "generate_to_dir",
        lambda paths, **kw: seen["generate"].append(kw["targets"]),
    )
    monkeypatch.setattr(
        render_phase, "ensure_generated", lambda *a: seen["ensure"].append(a)
    )
    monkeypatch.setattr(
        execute,
        "require_firmware_limits",
        lambda data, boards: seen["limits"].append(boards),
    )
    monkeypatch.setattr(execute, "board_build_plan", lambda data, boards: [])
    return seen


def run(req: PipelineRequest, paths: PipelinePaths, reload=None):
    errors = []
    return (
        execute.run_pipeline(
            req,
            paths=paths,
            config_store=Store(),
            progress=lambda **_kw: None,
            reload=reload,
            wait_uptime=None,
            build_timeout_seconds=1,
            log_error=errors.append,
        ),
        errors,
    )


def test_missing_urdf_aborts_before_rendering(paths, calls):
    paths.urdf_xacro.unlink()
    result, _ = run(request(), paths)
    assert not result.success
    assert str(paths.urdf_xacro) in result.message
    assert calls["generate"] == []


def test_urdf_crosscheck_errors_abort_validation(paths, calls, monkeypatch):
    monkeypatch.setattr(
        execute, "urdf_crosscheck", lambda *a: ValidationReport(["no joint j9"], [])
    )
    result, _ = run(request(), paths)
    assert not result.success
    assert result.message == "validation failed"
    assert any("no joint j9" in e for e in result.errors)
    assert calls["generate"] == []


def test_uncalibrated_hardware_run_aborts_with_the_missing_joints(
    paths, calls, monkeypatch
):
    def refuse(data, boards):
        raise UncalibratedError("j1 has no physical limits")

    monkeypatch.setattr(execute, "require_firmware_limits", refuse)
    result, _ = run(request(), paths)
    assert not result.success
    assert result.message == "calibration requise"
    assert any("j1 has no physical limits" in e for e in result.errors)
    assert calls["generate"] == []


def test_hardware_run_checks_limits_of_every_board_when_none_selected(paths, calls):
    run(request(), paths)
    assert calls["limits"] == [["b1"]]


def test_simulation_run_skips_the_calibration_gate(paths, calls):
    result, _ = run(request(simulation_only=True), paths)
    assert calls["limits"] == []
    assert result.success
    assert calls["generate"] == [{"ros2_control", "controllers"}]


def test_dry_run_leaves_the_generated_cache_alone(paths, calls):
    result, _ = run(request(simulation_only=True), paths)
    assert result.success
    assert calls["ensure"] == []


def test_applied_run_refreshes_the_generated_cache_before_reload(paths, calls):
    order = []
    calls["ensure"].clear()
    result, _ = run(
        request(simulation_only=True, dry_run=False),
        paths,
        reload=lambda: order.append(list(calls["ensure"])) or (False, "offline"),
    )
    assert order == [[(paths.config_dir, paths.robot_root)]]
    assert not result.success
    assert result.message == "offline"
