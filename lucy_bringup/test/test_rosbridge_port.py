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

"""web_ros_api.launch.py starts rosbridge once /config/get is up, on the next free port."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import socket

import pytest

_LAUNCH = Path(__file__).resolve().parents[1] / "launch" / "web_ros_api.launch.py"
ADDRESS = "127.0.0.1"


@pytest.fixture(scope="module")
def mod():
    spec = importlib.util.spec_from_file_location("lucy_bringup_web_ros_api", _LAUNCH)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
    except ModuleNotFoundError as exc:
        pytest.skip(f"ROS launch deps missing: {exc}")
    return module


@pytest.fixture
def listening():
    """Listen on a free local port, as another rosbridge would."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.bind((ADDRESS, 0))
    sock.listen()
    yield sock.getsockname()[1]
    sock.close()


def _context(**configs):
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update(configs)
    return context


def _selected(mod, **configs):
    context = _context(**configs)
    for action in mod._select_rosbridge_port(context):
        action.execute(context)
    return context.launch_configurations["rosbridge_selected_port"]


def test_busy_port_moves_to_the_next_free_one(mod, listening):
    port = mod.free_rosbridge_port(ADDRESS, listening)
    assert port > listening
    assert mod.port_is_free(ADDRESS, port)


def test_free_port_is_kept(mod, listening):
    assert not mod.port_is_free(ADDRESS, listening)
    port = mod.free_rosbridge_port(ADDRESS, listening + 1)
    assert mod.free_rosbridge_port(ADDRESS, port) == port


def test_no_free_port_in_span_raises(mod, listening):
    with pytest.raises(RuntimeError, match="no free rosbridge port"):
        mod.free_rosbridge_port(ADDRESS, listening, span=1)


def test_launch_sets_the_port_rosbridge_gets(mod, listening):
    selected = _selected(mod, rosbridge_port=str(listening), rosbridge_address=ADDRESS)
    assert int(selected) > listening


@pytest.mark.parametrize("value", ["abc", "0", "70000", ""])
def test_invalid_rosbridge_port_raises(mod, value):
    with pytest.raises(RuntimeError, match="must be a port number"):
        _selected(mod, rosbridge_port=value)


def _waiter_and_handler(mod):
    from launch.actions import ExecuteProcess
    from launch.actions import RegisterEventHandler

    entities = mod.generate_launch_description().entities
    waiter = next(e for e in entities if isinstance(e, ExecuteProcess))
    handler = next(e for e in entities if isinstance(e, RegisterEventHandler))
    return entities, waiter, handler


def _exit_of(action):
    from launch.events.process import ProcessExited

    return ProcessExited(
        action=action,
        name="waiter",
        cmd=["python"],
        cwd=None,
        env=None,
        pid=1,
        returncode=1,
    )


def test_rosbridge_waits_for_the_config_get_waiter(mod):
    from launch.actions import IncludeLaunchDescription

    entities, waiter, handler = _waiter_and_handler(mod)

    assert mod.CONFIG_GET_SERVICE in waiter.cmd[2][0].text
    assert handler.event_handler.matches(_exit_of(waiter))
    assert sum(isinstance(e, IncludeLaunchDescription) for e in entities) == 1


def test_waiter_exit_picks_the_port_then_starts_rosbridge(mod, listening):
    from launch.actions import IncludeLaunchDescription

    _entities, waiter, handler = _waiter_and_handler(mod)
    context = _context(rosbridge_port=str(listening), rosbridge_address=ADDRESS)

    actions = handler.event_handler.handle(_exit_of(waiter), context)
    for action in actions[:-1]:
        action.execute(context)

    assert isinstance(actions[-1], IncludeLaunchDescription)
    assert int(context.launch_configurations["rosbridge_selected_port"]) > listening


def test_waiter_exit_during_shutdown_starts_nothing(mod):
    context = _context()
    context._set_is_shutdown(True)

    assert mod._start_rosbridge_unless_shutting_down(context, object()) == []
