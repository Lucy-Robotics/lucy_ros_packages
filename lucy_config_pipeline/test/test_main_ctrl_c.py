# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

pytest.importorskip("rclpy")

from lucy_config_pipeline.ros import main  # noqa: E402,I100


@pytest.fixture
def fakes(monkeypatch):
    mocks = SimpleNamespace(
        services_node=MagicMock(),
        action_node=MagicMock(),
        executor=MagicMock(),
        ok=MagicMock(return_value=True),
        shutdown=MagicMock(),
    )
    mocks.executor.spin.side_effect = KeyboardInterrupt
    for name in ("init", "create_node"):
        monkeypatch.setattr(main.rclpy, name, MagicMock())
    monkeypatch.setattr(main.rclpy, "ok", mocks.ok)
    monkeypatch.setattr(main.rclpy, "shutdown", mocks.shutdown)
    monkeypatch.setattr(
        main.rclpy.executors,
        "MultiThreadedExecutor",
        MagicMock(return_value=mocks.executor),
    )
    for name in ("_resolve_paths", "open_store"):
        monkeypatch.setattr(main, name, MagicMock())
    monkeypatch.setattr(
        main, "ConfigServicesNode", MagicMock(return_value=mocks.services_node)
    )
    monkeypatch.setattr(
        main, "PipelineActionServer", MagicMock(return_value=mocks.action_node)
    )
    return mocks


def test_ctrl_c_stops_the_config_pipeline_without_raising(fakes):
    main.main()

    fakes.executor.shutdown.assert_called_once_with()
    fakes.services_node.destroy_node.assert_called_once_with()
    fakes.action_node.destroy_node.assert_called_once_with()


def test_context_already_shut_down_by_ctrl_c_is_not_shut_down_again(fakes):
    fakes.ok.return_value = False

    main.main()

    fakes.shutdown.assert_not_called()


def test_external_shutdown_still_shuts_down_a_live_context(fakes):
    fakes.executor.spin.side_effect = main.rclpy.executors.ExternalShutdownException()

    main.main()

    fakes.shutdown.assert_called_once_with()
