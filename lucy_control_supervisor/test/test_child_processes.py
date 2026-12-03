# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from lucy_control_supervisor.child_processes import _ManagedProc
from lucy_control_supervisor.stack_steps import StackRunner
from runner_fakes import BrokenPopen
from runner_fakes import FakePopen
from runner_fakes import RecordingLogger


def runner():
    sleeps = []
    r = StackRunner(RecordingLogger(), sleep=sleeps.append)
    r.TERMINATE_TIMEOUT_S = 0.0
    return r, sleeps


def test_pump_logs_bridge_output_at_info_and_stack_output_at_debug():
    r, _ = runner()
    bridge = _ManagedProc("mcu", FakePopen(b"hello\n\nworld\n", code=0), "bridge")
    cm = _ManagedProc("cm", FakePopen(b"spin\n", code=0), "cm")
    r.pump(bridge)
    r.pump(cm)
    assert r._logger.at("info") == ["[mcu] hello", "[mcu] world"]
    assert r._logger.at("debug") == ["[cm] spin"]
    assert list(bridge.tail) == ["hello", "world"]


def test_pump_reports_a_crash_with_the_last_output_lines():
    r, _ = runner()
    child = _ManagedProc("cm", FakePopen(b"boot\npanic\n", code=3), "cm")
    r.pump(child)
    assert r._logger.at("error") == [
        "cm exited with code 3",
        "[cm] boot",
        "[cm] panic",
    ]


def test_pump_stays_quiet_when_the_child_was_asked_to_stop():
    r, _ = runner()
    child = _ManagedProc("cm", FakePopen(b"bye\n", code=1), "cm", stopping=True)
    r.pump(child)
    assert r._logger.at("error") == []


def test_pump_survives_a_closed_output_pipe():
    r, _ = runner()
    popen = FakePopen(code=0)
    popen.stdout.close()
    r.pump(_ManagedProc("cm", popen, "cm"))
    assert r._logger.lines == []


def test_child_ignoring_terminate_is_killed():
    r, _ = runner()
    stubborn = FakePopen(ignores_terminate=True)
    r.stop_children([_ManagedProc("cm", stubborn, "cm")])
    assert stubborn.calls == ["terminate", "kill"]
    assert r._logger.at("warning") == ["cm ignored terminate; killing"]


def test_stop_tolerates_children_that_already_vanished():
    r, _ = runner()
    gone = BrokenPopen()
    r.stop_children([_ManagedProc("cm", gone, "cm")])
    assert gone.calls == ["terminate", "kill"]


def test_stop_removes_the_child_files(tmp_path):
    r, _ = runner()
    params = tmp_path / "params.yaml"
    params.write_text("x: 1\n")
    child = _ManagedProc(
        "rsp", FakePopen(), "rsp", cleanup_paths=(str(params), str(tmp_path / "no"))
    )
    r.stop_children([child])
    assert not params.exists()
    assert child.stopping


def test_bridges_stop_after_the_stack_has_drained():
    r, sleeps = runner()
    order = []

    class Ordered(FakePopen):
        def __init__(self, name):
            super().__init__()
            self.name = name

        def terminate(self):
            order.append((self.name, list(sleeps)))
            super().terminate()

    r.children = [
        _ManagedProc("cm", Ordered("cm"), "cm"),
        _ManagedProc("mcu", Ordered("mcu"), "bridge"),
    ]
    r.terminate_children()
    assert order == [("cm", []), ("mcu", [r.BRIDGE_DRAIN_S])]
    assert r.children == []


def test_cm_pid_and_running_follow_the_controller_manager():
    r, _ = runner()
    assert r.cm_pid() is None
    cm = FakePopen(pid=77)
    r.children = [_ManagedProc("rsp", FakePopen(code=0), "rsp")]
    assert not r.cm_running()
    r.children.append(_ManagedProc("cm", cm, "cm"))
    assert r.cm_pid() == 77 and r.cm_running()
    assert [c.name for c in r.children_alive()] == ["cm"]
