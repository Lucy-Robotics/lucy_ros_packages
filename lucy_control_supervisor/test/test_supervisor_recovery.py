import json
import time

from engine_setup import active_controllers
from engine_setup import dead_child
from engine_setup import setup_node
from fakes import controllers
from fakes import FakeRunner
from fakes import future
from fakes import make_cfg


def test_cm_dying_in_ready_is_a_fault(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path)
    assert h.restart()[0]
    runner.dead = dead_child()
    assert h.tick_until(lambda: h.states[-1]["state"] == "FAULT")
    assert h.names()[-3:] == ["READY", "STOPPING", "FAULT"]
    assert h.states[-1]["reason"] == "ros2_control_node exited with code 3: boom"
    assert h.states[-1]["active"] == 2 and runner.calls[-1] == "terminate"


def test_cm_dying_in_ready_on_the_mock_path(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path, use_mock_hardware=True)
    assert h.restart()[0]
    runner.dead = dead_child(last_line="")
    assert h.tick_until(lambda: h.states[-1]["state"] == "FAULT")
    assert h.states[-1]["reason"] == "ros2_control_node exited with code 3"


def test_rsp_dying_in_awaiting_calibration_is_a_fault(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path, missing=["wrist"])
    ok, _msg = h.restart()
    assert ok and h.states[-1]["state"] == "AWAITING_CALIBRATION"
    runner.dead = dead_child("robot_state_publisher", 1, "no urdf")
    assert h.tick_until(lambda: h.states[-1]["state"] == "FAULT")
    assert h.states[-1]["reason"] == "robot_state_publisher exited with code 1: no urdf"


def test_sim_ready_is_watched_for_rsp(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path, use_gazebo_sim=True)
    active_controllers(h)
    assert h.restart()[0]
    runner.dead = dead_child("robot_state_publisher", 1, "")
    assert h.tick_until(lambda: h.states[-1]["state"] == "FAULT")


class _Offset:

    def __init__(self, node):
        self.jump = 0.0
        node._mono = lambda: time.monotonic() + self.jump


def _fault_of(h, runner, offset=None):
    runner.dead = dead_child()
    assert h.tick_until(lambda: h.states[-1]["state"] == "FAULT")
    runner.dead = []


def _recover_setup(make_node, tmp_path, **params):
    runner = FakeRunner()
    h = make_node(runner, **params)
    h.node._load_cfg = lambda: (make_cfg(tmp_path), [])
    return h, runner, _Offset(h.node)


def test_auto_recover_off_stays_in_fault(make_node, tmp_path):
    h, runner, clock = _recover_setup(make_node, tmp_path)
    assert h.restart()[0]
    _fault_of(h, runner)
    clock.jump += 1000
    h.tick_until(lambda: False, timeout=0.3)
    assert h.states[-1]["state"] == "FAULT"
    assert h.states[-1]["recover_attempt"] == 0 and h.states[-1]["recover_at"] is None


def test_auto_recover_backs_off_2_4_8_then_gives_up(make_node, tmp_path):
    h, runner, clock = _recover_setup(make_node, tmp_path, auto_recover=True)
    assert h.restart()[0]
    for k, delay in enumerate((2.0, 4.0, 8.0), start=1):
        _fault_of(h, runner)
        fault = h.states[-1]
        assert fault["recover_attempt"] == k
        assert 0 < fault["recover_at"] - time.time() <= delay
        clock.jump += delay - 0.5
        h.tick_until(lambda: False, timeout=0.2)
        assert h.states[-1]["state"] == "FAULT"
        clock.jump += 1.0
        assert h.tick_until(lambda: h.states[-1]["state"] == "READY")
        assert h.states[-1]["recover_attempt"] == 0
    _fault_of(h, runner)
    assert h.states[-1]["recover_attempt"] == 0 and h.states[-1]["recover_at"] is None
    clock.jump += 1000
    h.tick_until(lambda: False, timeout=0.3)
    assert h.states[-1]["state"] == "FAULT"


def test_counter_resets_after_60s_in_ready(make_node, tmp_path):
    h, runner, clock = _recover_setup(make_node, tmp_path, auto_recover=True)
    assert h.restart()[0]
    for _ in range(3):
        _fault_of(h, runner)
        clock.jump += 100
        assert h.tick_until(lambda: h.states[-1]["state"] == "READY")
    assert h.node._recover_count == 3
    clock.jump += 61
    h.tick_until(lambda: h.node._recover_count == 0)
    _fault_of(h, runner)
    assert h.states[-1]["recover_attempt"] == 1


def test_foreign_cm_is_never_recovered(make_node, tmp_path):
    h, runner, clock = _recover_setup(make_node, tmp_path, auto_recover=True)
    runner.foreign = ["/controller_manager"]
    ok, msg = h.restart()
    assert not ok and msg.startswith("controller_manager already running")
    assert h.states[-1]["recover_attempt"] == 0
    clock.jump += 1000
    h.tick_until(lambda: False, timeout=0.3)
    assert h.states[-1]["state"] == "FAULT"


def test_manual_trigger_during_backoff_works_and_resets(make_node, tmp_path):
    h, runner, clock = _recover_setup(make_node, tmp_path, auto_recover=True)
    assert h.restart()[0]
    _fault_of(h, runner)
    assert h.states[-1]["recover_attempt"] == 1
    assert h.node._recover_count == 0
    assert h.restart() == (True, "control stack restarted.")
    assert h.states[-1]["state"] == "READY" and h.node._recover_count == 0
    _fault_of(h, runner)
    assert h.states[-1]["recover_attempt"] == 1


def test_degraded_is_detected_and_cleared(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path, use_mock_hardware=True)
    h.node.DEGRADED_POLL_S = 0.0
    seen = {"result": controllers("active", "active")}
    h.node._list_controllers_async = lambda: future(seen["result"])
    assert h.restart()[0]
    h.tick_until(lambda: False, timeout=0.2)
    assert h.states[-1]["degraded"] is False
    n = len(h.states)
    seen["result"] = controllers("active", "inactive")
    assert h.tick_until(lambda: h.states[-1]["degraded"])
    last = h.states[-1]
    assert (
        last["state"] == "READY"
        and last["reason"] == "1/2 controllers active: inactive c1"
    )
    assert last["seq"] == h.states[n - 1]["seq"]
    assert json.loads(h.topic[-1]) == last
    count = len(h.states)
    h.tick_until(lambda: False, timeout=0.3)
    assert len(h.states) == count
    seen["result"] = controllers("active", "active")
    h.tick_until(lambda: not h.states[-1]["degraded"])
    assert not h.states[-1]["degraded"]
    assert h.states[-1]["reason"] == ""


def test_degraded_is_reset_when_leaving_ready(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path)
    h.node.DEGRADED_POLL_S = 0.0
    assert h.restart()[0]
    h.node._list_controllers_async = lambda: future(controllers("active", "inactive"))
    assert h.tick_until(lambda: h.states[-1]["degraded"])
    runner.dead = dead_child()
    assert h.tick_until(lambda: h.states[-1]["state"] == "FAULT")
    assert h.states[-1]["degraded"] is False
