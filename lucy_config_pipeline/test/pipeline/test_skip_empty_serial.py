# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

"""Skip MCU build/flash when every selected board has an empty serial_id."""

from __future__ import annotations

from pathlib import Path
from unittest.mock import MagicMock
from unittest.mock import patch

from lucy_config_pipeline.core.pipeline.execute import run_pipeline
from lucy_config_pipeline.core.pipeline.models import PipelinePaths
from lucy_config_pipeline.core.pipeline.request import PipelineRequest
from lucy_config_pipeline.core.pipeline.selection import all_selected_serials_empty
from lucy_config_pipeline.core.pipeline.selection import skip_mcu_reason
import pytest
import yaml


def test_all_selected_serials_empty_true_when_blank():
    data = {
        "boards": {
            "rp2040_so_arm": {"serial_id": "", "firmware_target": "lucy_so_arm"},
        }
    }
    assert all_selected_serials_empty(data, None) is True
    assert all_selected_serials_empty(data, {"rp2040_so_arm"}) is True


def test_all_selected_serials_empty_false_when_any_set():
    data = {
        "boards": {
            "rp2040_left_arm": {"serial_id": "ABC", "firmware_target": "lucy_left_arm"},
            "rp2040_right_arm": {"serial_id": "", "firmware_target": "lucy_right_arm"},
        }
    }
    assert all_selected_serials_empty(data, None) is False
    assert all_selected_serials_empty(data, {"rp2040_right_arm"}) is True


def test_skip_reason_names_linux_host_boards():
    data = {"boards": {"linux_so_arm": {"serial_id": ""}}}
    assert skip_mcu_reason(data, None) == "Linux host firmware (linux_so_arm)"


def test_skip_reason_falls_back_to_empty_serials_for_mcu_boards():
    data = {"boards": {"rp2040_left_arm": {"serial_id": ""}}}
    assert skip_mcu_reason(data, None) == "all selected boards have empty serial_id"


def test_empty_serials_skip_build_flash_and_reload(
    pipeline_paths,
):
    fixture = (
        Path(__file__).resolve().parents[2]
        / ".."
        / "lucy_config_generator"
        / "test"
        / "fixtures"
        / "test_mapping.yaml"
    )
    data = yaml.safe_load(fixture.read_text(encoding="utf-8"))
    for board in data.get("boards", {}).values():
        if isinstance(board, dict):
            board["serial_id"] = ""
    config_yaml = yaml.dump(data)

    store = MagicMock()
    store.get_active_name.return_value = "default"
    reload = MagicMock(return_value=(True, "ok"))
    request = PipelineRequest(simulation_only=False)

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
        gen.side_effect = lambda **kwargs: _write_outputs(kwargs["output_dir"])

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
    reload.assert_called_once()


@pytest.fixture
def pipeline_paths(tmp_path: Path):
    robot_root = tmp_path / "so_arm101_urdf"
    (robot_root / "description" / "urdf").mkdir(parents=True)
    (robot_root / "description" / "ros2_control").mkdir(parents=True)
    (robot_root / "config" / "hardware").mkdir(parents=True)
    urdf_xacro = robot_root / "description" / "urdf" / "so_arm.urdf.xacro"
    urdf_xacro.write_text('<robot name="so_arm"/>\n', encoding="utf-8")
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


def _write_outputs(out_dir: Path) -> None:
    # Matches schema.py's "ros2_control_xacro" default, which this test's
    # shared test_mapping.yaml fixture (same as test_sim_only.py) doesn't
    # override — not derived from this test's own "so_arm101_urdf" robot_root.
    (out_dir / "inmoov_ros2_control.xacro").write_text("<robot/>", encoding="utf-8")
    (out_dir / "controllers.yaml").write_text(
        "controller_manager:\n  ros__parameters:\n    update_rate: 100\n",
        encoding="utf-8",
    )
