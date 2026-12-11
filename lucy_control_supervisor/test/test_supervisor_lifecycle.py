# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from types import SimpleNamespace

from fakes import FakeRunner
from lucy_control_supervisor import supervisor_node
from lucy_control_supervisor.supervisor_node import ControlSupervisorNode
import pytest
from rclpy.parameter import Parameter


def test_autostart_schedules_a_first_restart(ros, tmp_path):
    node = ControlSupervisorNode(
        runner=FakeRunner(),
        state_path=tmp_path / "state.json",
        parameter_overrides=[Parameter("autostart", Parameter.Type.BOOL, True)],
    )
    try:
        assert node._autostart_timer is not None
    finally:
        node.destroy_node()


def test_cleanup_files_removes_the_state_file(make_node):
    h = make_node(FakeRunner())
    assert h.state_path.exists()
    h.node.cleanup_files()
    assert not h.state_path.exists()


class Recorder:

    def __init__(self, interrupt):
        self.calls = []
        self.interrupt = interrupt

    def node(self):
        calls = self.calls
        return SimpleNamespace(
            _terminate_children=lambda: calls.append("terminate"),
            cleanup_files=lambda: calls.append("cleanup"),
            destroy_node=lambda: calls.append("destroy"),
        )

    def executor(self, num_threads):
        def spin():
            self.calls.append(f"spin x{num_threads}")
            raise self.interrupt()

        return SimpleNamespace(
            add_node=lambda node: self.calls.append("add"),
            spin=spin,
            shutdown=lambda: self.calls.append("executor shutdown"),
        )


def patch_main(monkeypatch, recorder, ok):
    rclpy = SimpleNamespace(
        init=lambda: recorder.calls.append("init"),
        ok=lambda: ok,
        shutdown=lambda: recorder.calls.append("rclpy shutdown"),
    )
    monkeypatch.setattr(supervisor_node, "rclpy", rclpy)
    monkeypatch.setattr(supervisor_node, "ControlSupervisorNode", recorder.node)
    monkeypatch.setattr(supervisor_node, "MultiThreadedExecutor", recorder.executor)


def test_ctrl_c_stops_the_children_and_removes_the_state_file(monkeypatch):
    recorder = Recorder(KeyboardInterrupt)
    patch_main(monkeypatch, recorder, ok=True)
    supervisor_node.main()
    assert recorder.calls == [
        "init",
        "add",
        "spin x4",
        "terminate",
        "cleanup",
        "executor shutdown",
        "destroy",
        "rclpy shutdown",
    ]


def test_a_crash_still_cleans_up_without_a_second_rclpy_shutdown(monkeypatch):
    recorder = Recorder(RuntimeError)
    patch_main(monkeypatch, recorder, ok=False)
    with pytest.raises(RuntimeError):
        supervisor_node.main()
    assert recorder.calls[-4:] == [
        "terminate",
        "cleanup",
        "executor shutdown",
        "destroy",
    ]
