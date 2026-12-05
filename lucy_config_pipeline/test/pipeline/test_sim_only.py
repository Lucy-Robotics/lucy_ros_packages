# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

"""ConfigurePipeline simulation_only branch and reload phase ."""

from __future__ import annotations

from pathlib import Path
from unittest.mock import MagicMock
from unittest.mock import patch

from lucy_config_pipeline.core.pipeline.execute import run_pipeline
from lucy_config_pipeline.core.pipeline.models import PipelinePaths
from lucy_config_pipeline.core.pipeline.request import PipelineRequest
import pytest
import yaml

_FIXTURE = (
    Path(__file__).resolve().parents[2]
    / ".."
    / "lucy_config_generator"
    / "test"
    / "fixtures"
    / "test_mapping.yaml"
)


@pytest.fixture
def pipeline_paths(tmp_path: Path) -> PipelinePaths:
    robot_root = tmp_path / "thais_urdf"
    (robot_root / "description" / "urdf").mkdir(parents=True)
    (robot_root / "description" / "ros2_control").mkdir(parents=True)
    (robot_root / "config").mkdir(parents=True)
    (robot_root / "config" / "hardware").mkdir(parents=True)
    urdf_xacro = robot_root / "description" / "urdf" / "inmoov.urdf.xacro"
    urdf_xacro.write_text(
        (_FIXTURE.parent / "test_robot.urdf.xacro").read_text(encoding="utf-8"),
        encoding="utf-8",
    )
    (robot_root / "config" / "controllers.yaml").write_text(
        "controller_manager:\n  ros__parameters:\n    update_rate: 100\n",
        encoding="utf-8",
    )
    return PipelinePaths(
        config_dir=robot_root / "config" / "hardware",
        urdf_xacro=urdf_xacro,
        base_path=robot_root / "description",
        robot_root=robot_root,
        workspace_src=tmp_path / "src",
    )


def test_simulation_only_skips_build_flash_and_calls_reload(
    pipeline_paths: PipelinePaths,
):
    data = yaml.safe_load(_FIXTURE.read_text(encoding="utf-8"))
    config_yaml = yaml.dump(data)

    store = MagicMock()
    store.get_active_name.return_value = "default"
    reload = MagicMock(return_value=(True, "ok"))
    request = PipelineRequest(simulation_only=True)

    with (
        patch(
            "lucy_config_pipeline.core.pipeline.execute.resolve_mapping_input",
            return_value=("default", config_yaml),
        ),
        patch(
            "lucy_config_pipeline.core.pipeline.execute.validate_schema",
            return_value=data,
        ),
        patch("lucy_config_pipeline.core.pipeline.execute.urdf_crosscheck") as cross,
        patch("lucy_config_pipeline.core.pipeline.generate_phase.generate") as gen,
        patch("lucy_config_pipeline.core.pipeline.render_phase.ensure_generated"),
        patch("lucy_config_pipeline.core.pipeline.execute.run_build_phase") as build,
        patch("lucy_config_pipeline.core.pipeline.execute.run_flash_phase") as flash,
    ):
        cross.return_value = MagicMock(errors=[])
        gen.side_effect = lambda **kwargs: _write_ros2_outputs(kwargs["output_dir"])

        result = run_pipeline(
            request,
            paths=pipeline_paths,
            config_store=store,
            progress=lambda **_kw: None,
            reload=reload,
            wait_uptime=None,
            build_timeout_seconds=1,
            log_error=print,
        )

    assert result.success is True
    build.assert_not_called()
    flash.assert_not_called()
    assert any(c.kwargs.get("simulation_only") is True for c in gen.call_args_list)
    reload.assert_called_once()


def _write_ros2_outputs(out_dir: Path) -> None:
    (out_dir / "inmoov_ros2_control.xacro").write_text("<robot/>", encoding="utf-8")
    (out_dir / "controllers.yaml").write_text(
        "controller_manager:\n  ros__parameters:\n    update_rate: 100\n",
        encoding="utf-8",
    )
