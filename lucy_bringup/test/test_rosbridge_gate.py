# Copyright 2026 Lucy Robotics Team
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

from __future__ import annotations

import importlib.util
from pathlib import Path
import socket

import pytest

_LAUNCH = Path(__file__).resolve().parents[1] / "launch" / "web_ros_api.launch.py"
ADDRESS = "127.0.0.1"


@pytest.fixture(scope="module")
def mod():
    spec = importlib.util.spec_from_file_location(
        "lucy_bringup_web_ros_api_gate", _LAUNCH
    )
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
    except ModuleNotFoundError as exc:
        pytest.skip(f"ROS launch deps missing: {exc}")
    return module


@pytest.fixture
def context():
    from launch import LaunchContext

    with socket.socket() as sock:
        sock.bind((ADDRESS, 0))
        free_port = sock.getsockname()[1]
    launch_context = LaunchContext()
    launch_context.launch_configurations.update(
        rosbridge_port=str(free_port), rosbridge_address=ADDRESS
    )
    return launch_context


def _waiter_and_handler(entities):
    from launch.actions import ExecuteProcess
    from launch.actions import RegisterEventHandler

    waiter = next(e for e in entities if isinstance(e, ExecuteProcess))
    handler = next(e for e in entities if isinstance(e, RegisterEventHandler))
    return waiter, handler


def test_rosbridge_waits_for_the_config_get_waiter(mod):
    from launch.actions import IncludeLaunchDescription

    entities = mod.generate_launch_description().entities
    waiter, handler = _waiter_and_handler(entities)

    assert mod.CONFIG_GET_SERVICE in waiter.cmd[2][0].text
    assert handler.event_handler.matches(_exit_of(waiter))
    assert sum(isinstance(e, IncludeLaunchDescription) for e in entities) == 1


def test_any_waiter_exit_starts_rosbridge(mod, context):
    from launch.actions import IncludeLaunchDescription

    waiter, handler = _waiter_and_handler(mod.generate_launch_description().entities)

    actions = handler.event_handler.handle(_exit_of(waiter), context)

    assert isinstance(actions[-1], IncludeLaunchDescription)


def test_waiter_exit_picks_the_port_then_starts_rosbridge(mod, context):
    rosbridge = object()

    actions = mod._start_rosbridge_unless_shutting_down(context, rosbridge)
    for action in actions[:-1]:
        action.execute(context)

    assert actions[-1] is rosbridge
    assert context.launch_configurations["rosbridge_selected_port"]


def test_waiter_exit_during_shutdown_starts_nothing(mod, context):
    context._set_is_shutdown(True)

    assert mod._start_rosbridge_unless_shutting_down(context, object()) == []


def _exit_of(action):
    from launch.events.process import ProcessExited

    return ProcessExited(
        action=action,
        name="wait_for_config_get",
        cmd=["python"],
        cwd=None,
        env=None,
        pid=1,
        returncode=1,
    )
