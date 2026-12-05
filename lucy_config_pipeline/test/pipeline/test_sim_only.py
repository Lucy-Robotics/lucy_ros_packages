# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

"""ConfigurePipeline simulation_only branch and reload phase (requires ROS env)."""

from __future__ import annotations

from pathlib import Path
from unittest.mock import MagicMock
from unittest.mock import patch

import pytest

pytest.importorskip("rclpy")

from lucy_config_pipeline.core.pipeline.models import PipelinePaths  # noqa: E402,I100
from lucy_config_pipeline.ros.action_server import PipelineActionServer  # noqa: E402
import rclpy  # noqa: E402
import yaml  # noqa: E402


@pytest.fixture
def rclpy_init_shutdown():
    rclpy.init()
    yield
    rclpy.shutdown()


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


@pytest.mark.skipif(
    not Path("/opt/ros/jazzy").exists(),
    reason="ROS 2 Jazzy overlay required for lucy_msgs/rclpy",
)
def test_simulation_only_skips_build_flash_and_calls_reload(
    pipeline_paths: PipelinePaths,
    rclpy_init_shutdown,
):
    data = yaml.safe_load(_FIXTURE.read_text(encoding="utf-8"))
    config_yaml = yaml.dump(data)

    store = MagicMock()
    store.get_active_name.return_value = "default"

    node = PipelineActionServer(paths=pipeline_paths, config_store=store)
    node._reload_client.wait_for_service = MagicMock(return_value=True)  # type: ignore

    future = MagicMock()
    future.done.return_value = True
    resp = MagicMock()
    resp.success = True
    resp.message = "ok"
    future.result.return_value = resp
    # The new wait path uses future.add_done_callback + threading.Event,
    # not rclpy.spin_until_future_complete. Make the callback fire immediately
    # so done_event is set before .wait() is reached.
    future.add_done_callback.side_effect = lambda cb: cb(future)
    node._reload_client.call_async = MagicMock(return_value=future)  # type: ignore[method-assign]

    goal_handle = MagicMock()
    goal_handle.request.mapping_file = ""
    goal_handle.request.boards_to_flash = []
    goal_handle.request.dry_run = False
    goal_handle.request.build_only = False
    goal_handle.request.simulation_only = True
    goal_handle.is_cancel_requested = False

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
        patch("lucy_config_pipeline.core.pipeline.execute.ensure_generated"),
        patch("lucy_config_pipeline.core.pipeline.execute.run_build_phase") as build,
        patch("lucy_config_pipeline.core.pipeline.execute.run_flash_phase") as flash,
    ):
        cross.return_value = MagicMock(errors=[])
        gen.side_effect = lambda **kwargs: _write_ros2_outputs(kwargs["output_dir"])

        result = node._execute(goal_handle)

    assert result.success is True
    build.assert_not_called()
    flash.assert_not_called()
    assert any(c.kwargs.get("simulation_only") is True for c in gen.call_args_list)
    node._reload_client.call_async.assert_called_once()


def _write_ros2_outputs(out_dir: Path) -> None:
    (out_dir / "inmoov_ros2_control.xacro").write_text("<robot/>", encoding="utf-8")
    (out_dir / "controllers.yaml").write_text(
        "controller_manager:\n  ros__parameters:\n    update_rate: 100\n",
        encoding="utf-8",
    )
