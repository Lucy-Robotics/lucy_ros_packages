# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

import json
import threading
import time
from types import SimpleNamespace

from lucy_control_supervisor import restart_service
from lucy_control_supervisor.run_context import _Waiter
from lucy_control_supervisor.state_machine import Event
from lucy_control_supervisor.state_machine import State
from mixin_host import Host
from mixin_host import stack_config
import pytest
from std_msgs.msg import String
from std_srvs.srv import Trigger


@pytest.fixture
def host(tmp_path):
    host = Host(tmp_path / "state", cfg=stack_config(tmp_path, use_mock_hardware=True))
    host._runner.job = SimpleNamespace(names=[], finished=True, result=lambda: [])
    return host


def test_finish_wakes_the_waiting_restart_caller_with_the_outcome(host):
    host._active_waiter = waiter = _Waiter()
    host._machine.reason = "rsp died"
    host._finish(State.FAULT)
    assert waiter.event.is_set()
    assert (waiter.ok, waiter.message) == (False, "rsp died")
    assert host.logger.has("error", "rsp died")


def test_ready_message_warns_gazebo_users_to_restart_gazebo(tmp_path):
    host = Host(tmp_path / "state", cfg=stack_config(tmp_path, use_gazebo_sim=True))
    assert "restart Gazebo" in host._final_message(State.READY)
    host._run.cfg = None
    assert host._final_message(State.READY) == "control stack restarted."


def test_awaiting_calibration_reports_the_calibration_message(host):
    host._run.calibration = "calibration requise: elbow"
    host._finish(State.AWAITING_CALIBRATION)
    assert host.logger.has("warning", "calibration requise: elbow")
    host._machine.state = State.AWAITING_CALIBRATION
    assert host._payload()["reason"] == "calibration requise: elbow"


def test_payload_carries_the_process_ids_and_recovery_plan(host):
    host._recover_attempt, host._recover_at = 2, 123.0
    payload = host._payload()
    assert payload["cm_pid"] == 42
    assert (payload["recover_attempt"], payload["recover_at"]) == (2, 123.0)


def test_a_broken_publisher_does_not_stop_the_state_file(host):
    host._state_pub = SimpleNamespace(publish=lambda msg: 1 / 0)
    host._publish_state()
    assert json.loads(host.state_file.read_text())["state"] == "STOPPED"
    assert host.logger.has("debug", "state publish failed")


def test_restart_service_answers_once_the_stack_is_ready(host, monkeypatch):
    monkeypatch.setattr(restart_service.rclpy, "ok", lambda: True)
    host._recover_count = 2
    reply = {}
    caller = threading.Thread(
        target=lambda: reply.update(
            r=host._on_restart(Trigger.Request(), Trigger.Response())
        )
    )
    caller.start()
    while host._ctx is None:
        time.sleep(0.01)
    host._tick()
    host.advance(host.DISCOVERY_SETTLE_S)
    caller.join(timeout=2)
    assert reply["r"].success
    assert reply["r"].message == "control stack restarted."
    assert host._recover_count == 0


def test_restart_service_refuses_while_a_restart_runs(host):
    host._machine.dispatch(Event.RESTART)
    response = host._on_restart(Trigger.Request(), Trigger.Response())
    assert (response.success, response.message) == (
        False,
        "restart already in progress",
    )
    assert host._pending_waiter is None


def test_restart_service_gives_up_when_ros_shuts_down(host, monkeypatch):
    monkeypatch.setattr(restart_service.rclpy, "ok", lambda: False)
    monkeypatch.setattr(_Waiter, "__init__", _waiter_that_never_fires)
    response = host._on_restart(Trigger.Request(), Trigger.Response())
    assert response.message == "supervisor shutting down"


def _waiter_that_never_fires(self):
    self.event = SimpleNamespace(wait=lambda _timeout: False)


def test_autostart_cancels_its_timer_and_restarts(host):
    host._autostart_timer = SimpleNamespace(cancelled=False)
    host._autostart_timer.cancel = lambda: setattr(
        host._autostart_timer, "cancelled", True
    )
    host._autostart()
    assert host._autostart_timer.cancelled
    assert host.state is not State.STOPPED


def test_torque_follows_the_active_client_on_every_torque_controller(host):
    host._run.cfg.controllers_yaml.write_text(
        "torque:\n  ros__parameters:\n    interface_name: torque_enable\n"
        "    joints: [a, b]\nother:\n  ros__parameters: {}\n"
    )
    host._bind_torque_controllers(host._run.cfg)
    host._bind_torque_controllers(host._run.cfg)
    pub, joints = host._torque_pubs["torque"]
    assert (pub.topic, joints, list(host._torque_pubs)) == (
        "/torque/commands",
        ["a", "b"],
        ["torque"],
    )
    host._on_active_client(String(data="panel-1"))
    host._on_active_client(String(data=""))
    assert [list(m.data) for m in pub.sent] == [[1.0, 1.0], [0.0, 0.0]]


def test_torque_is_not_bound_in_gazebo(tmp_path):
    host = Host(tmp_path / "state", cfg=stack_config(tmp_path, use_gazebo_sim=True))
    host._bind_torque_controllers(host._run.cfg)
    assert host._torque_pubs == {}


def test_disabled_joints_stay_limp_with_control_robot_on(host):
    host._run.cfg.controllers_yaml.write_text(
        "torque:\n  ros__parameters:\n    interface_name: torque_enable\n"
        "    joints: [a, b]\n"
    )
    host._bind_torque_controllers(host._run.cfg)
    pub, _joints = host._torque_pubs["torque"]
    host._on_active_client(String(data="panel-1"))
    host._on_disabled_joints(String(data='["b"]'))
    host._on_disabled_joints(String(data="not json"))
    host._on_disabled_joints(String(data='{"b": 1}'))
    assert [list(m.data) for m in pub.sent] == [[1.0, 1.0], [1.0, 0.0]]
