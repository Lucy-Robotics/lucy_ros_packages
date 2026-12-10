from __future__ import annotations

from collections.abc import Callable
import json

from lucy_msgs.action import ConfigurePipeline

from ..core.pipeline.request import PipelineRequest
from ..core.pipeline.request import PipelineResult


def request_from_goal(goal: ConfigurePipeline.Goal) -> PipelineRequest:
    return PipelineRequest(
        mapping_file=goal.mapping_file,
        boards_to_flash=tuple(goal.boards_to_flash),
        dry_run=goal.dry_run,
        build_only=goal.build_only,
        simulation_only=goal.simulation_only,
    )


def result_to_msg(result: PipelineResult) -> ConfigurePipeline.Result:
    msg = ConfigurePipeline.Result()
    msg.success = result.success
    msg.message = result.message
    msg.config_name = result.config_name
    msg.boards_flashed = list(result.boards_flashed)
    msg.errors = list(result.errors)
    return msg


def feedback_publisher(goal_handle) -> Callable[..., None]:
    def progress(*, phase: str, progress: float, detail: str, board: str = "") -> None:
        fb = ConfigurePipeline.Feedback()
        fb.phase = phase
        q = round(max(0.0, min(1.0, float(progress))), 2)
        fb.progress = q
        fb.detail = json.dumps(
            {"phase": phase, "board": board, "progress": q, "message": detail}
        )
        fb.board = board
        goal_handle.publish_feedback(fb)

    return progress
