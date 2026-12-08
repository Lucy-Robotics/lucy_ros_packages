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
import sys
from unittest.mock import MagicMock

import pytest

_WAITER = Path(__file__).resolve().parents[1] / "launch" / "wait_for_service.py"
SERVICE = "/config/get"


@pytest.fixture(scope="module")
def waiter():
    spec = importlib.util.spec_from_file_location(
        "lucy_bringup_wait_for_service", _WAITER
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Graph:
    def __init__(self, names_from_poll):
        self.names_from_poll = names_from_poll
        self.polls = 0
        self.logger = MagicMock()

    def get_service_names_and_types(self):
        names = self.names_from_poll(self.polls)
        self.polls += 1
        return [(name, ["lucy_msgs/srv/GetConfig"]) for name in names]

    def get_logger(self):
        return self.logger


class Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


@pytest.fixture
def clock(waiter, monkeypatch):
    fake = Clock()
    monkeypatch.setattr(waiter.time, "monotonic", fake.monotonic)
    monkeypatch.setattr(waiter.time, "sleep", fake.sleep)
    return fake


def test_waiter_returns_once_the_service_is_advertised(waiter, clock):
    graph = Graph(lambda poll: [SERVICE] if poll >= 3 else [])

    assert waiter.wait_for_service(graph, SERVICE, 10.0)
    assert graph.polls == 4


def test_waiter_gives_up_after_its_timeout(waiter, clock):
    graph = Graph(lambda poll: [])

    assert not waiter.wait_for_service(graph, SERVICE, 1.0)
    assert 1.0 <= clock.now < 1.0 + waiter.POLL_S * 2


def test_a_service_whose_name_only_starts_alike_does_not_count(waiter, clock):
    graph = Graph(lambda poll: ["/config/get_all", "/lucy/config/get"])

    assert not waiter.wait_for_service(graph, SERVICE, 0.0)


class Rclpy:
    def __init__(self, graph):
        self.graph = graph
        self.shut_down = False

    def init(self, args):
        pass

    def create_node(self, name):
        return self.graph

    def try_shutdown(self):
        self.shut_down = True


def _run(waiter, monkeypatch, graph):
    rclpy = Rclpy(graph)
    monkeypatch.setitem(sys.modules, "rclpy", rclpy)
    return waiter.main(["wait_for_service.py", SERVICE, "0"]), rclpy


def test_main_exits_ready_once_the_service_is_up(waiter, clock, monkeypatch):
    code, rclpy = _run(waiter, monkeypatch, Graph(lambda poll: [SERVICE]))

    assert code == waiter.READY
    assert rclpy.shut_down


def test_main_warns_and_exits_timed_out_when_the_service_never_comes(
    waiter, clock, monkeypatch
):
    graph = Graph(lambda poll: [])
    code, rclpy = _run(waiter, monkeypatch, graph)

    assert code == waiter.TIMED_OUT
    graph.logger.warning.assert_called_once()
    assert rclpy.shut_down


def test_main_exits_interrupted_on_ctrl_c(waiter, clock, monkeypatch):
    def interrupted(poll):
        raise KeyboardInterrupt

    code, rclpy = _run(waiter, monkeypatch, Graph(interrupted))

    assert code == waiter.INTERRUPTED
    assert rclpy.shut_down
