# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import json
from unittest.mock import MagicMock

from lucy_config_pipeline.core.pipeline.request import PipelineRequest
from lucy_config_pipeline.core.pipeline.request import PipelineResult
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("lucy_msgs")

from lucy_config_pipeline.ros.pipeline_msgs import feedback_publisher  # noqa: E402,I100
from lucy_config_pipeline.ros.pipeline_msgs import request_from_goal  # noqa: E402
from lucy_config_pipeline.ros.pipeline_msgs import result_to_msg  # noqa: E402
from lucy_config_pipeline.ros.reload_client import make_reload  # noqa: E402
from lucy_msgs.action import ConfigurePipeline  # noqa: E402


def test_goal_fields_become_the_pipeline_request():
    goal = ConfigurePipeline.Goal()
    goal.mapping_file = "m.yaml"
    goal.boards_to_flash = ["b1", "b2"]
    goal.dry_run = True
    goal.build_only = True
    goal.simulation_only = True
    assert request_from_goal(goal) == PipelineRequest(
        mapping_file="m.yaml",
        boards_to_flash=("b1", "b2"),
        dry_run=True,
        build_only=True,
        simulation_only=True,
    )


def test_pipeline_result_becomes_the_result_message():
    msg = result_to_msg(
        PipelineResult(
            success=True,
            message="done",
            config_name="default",
            boards_flashed=["b1"],
            errors=["e1"],
        )
    )
    assert msg.success is True
    assert msg.message == "done"
    assert msg.config_name == "default"
    assert list(msg.boards_flashed) == ["b1"]
    assert list(msg.errors) == ["e1"]


def test_progress_is_published_as_clamped_feedback_with_json_detail():
    goal_handle = MagicMock()
    feedback_publisher(goal_handle)(
        phase="flash", progress=1.234, detail="go", board="b1"
    )
    fb = goal_handle.publish_feedback.call_args.args[0]
    assert (fb.phase, fb.board, fb.progress) == ("flash", "b1", 1.0)
    assert json.loads(fb.detail) == {
        "phase": "flash",
        "board": "b1",
        "progress": 1.0,
        "message": "go",
    }


def _client(*, available=True, success=True, message="ok"):
    client = MagicMock()
    client.wait_for_service.return_value = available
    future = MagicMock()
    future.done.return_value = True
    future.add_done_callback.side_effect = lambda cb: cb(future)
    future.result.return_value = MagicMock(success=success, message=message)
    client.call_async.return_value = future
    return client


def _reload(client, cancelled=lambda: False, seen=None):
    return make_reload(
        client,
        service="/reload",
        timeout_seconds=0.0,
        restart_timeout_seconds=1.0,
        progress=lambda **kw: seen.append(kw) if seen is not None else None,
        cancelled=cancelled,
    )


def test_reload_reports_the_service_as_unavailable():
    assert _reload(_client(available=False))() == (
        False,
        "service /reload not available",
    )


def test_reload_publishes_start_and_end_progress_on_success():
    seen: list[dict] = []
    assert _reload(_client(), seen=seen)() == (True, "ok")
    assert [(s["phase"], s["progress"]) for s in seen] == [
        ("reload", 0.0),
        ("reload", 1.0),
    ]


def test_reload_failure_message_is_passed_through():
    assert _reload(_client(success=False, message="boom"))() == (False, "boom")


def test_reload_cancel_request_wins_over_the_response():
    assert _reload(_client(), cancelled=lambda: True)() == (
        False,
        "reload cancelled",
    )
