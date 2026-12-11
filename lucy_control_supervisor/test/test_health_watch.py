# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from types import SimpleNamespace

from lucy_control_supervisor.state_machine import Event
from lucy_control_supervisor.state_machine import State
from mixin_fakes import done
from mixin_host import Host
from mixin_host import stack_config
import pytest


def controllers(**states):
    return SimpleNamespace(
        controller=[SimpleNamespace(name=n, state=s) for n, s in states.items()]
    )


@pytest.fixture
def host(tmp_path):
    host = Host(tmp_path / "state", cfg=stack_config(tmp_path, use_mock_hardware=True))
    host._runner.job = SimpleNamespace(
        names=["arm", "hand"], finished=True, result=lambda: ["arm", "hand"]
    )
    return host


def ready(host):
    host._machine.dispatch(Event.RESTART)
    host._tick()
    host.advance(host.DISCOVERY_SETTLE_S)
    assert host.state is State.READY


def fault(host, code=1):
    host._runner.dead = [SimpleNamespace(name="cm", code=code, last_line="")]
    host._tick()
    host._runner.dead = []


def test_ready_reports_degraded_when_a_controller_drops(host):
    ready(host)
    host._list_controllers_async = lambda: done(controllers(arm="active", hand="x"))
    host.advance(host.DEGRADED_POLL_S)
    host._tick()
    assert host._payload()["degraded"] is True
    assert host._payload()["reason"] == "1/2 controllers active: inactive hand"
    assert host.logger.has("warning", "inactive hand")


def test_ready_clears_degraded_when_controllers_come_back(host):
    ready(host)
    host._set_degraded(controllers(arm="active", hand="x").controller, 2)
    host._set_degraded(controllers(arm="active", hand="active").controller, 2)
    assert host._degraded is False
    assert host.logger.has("info", "controllers active again")


def test_same_degraded_status_is_not_republished(host):
    ready(host)
    host._set_degraded(controllers(arm="x").controller, 2)
    count = len(host.published)
    host._set_degraded(controllers(arm="x").controller, 2)
    assert len(host.published) == count


def test_ready_ignores_a_failed_or_pending_list_call(host):
    ready(host)
    host._list_controllers_async = lambda: done(exc=RuntimeError())
    host.advance(host.DEGRADED_POLL_S)
    host._tick()
    assert host._degraded is False


def test_list_controllers_waits_for_the_service(host):
    host._list_client = SimpleNamespace(service_is_ready=lambda: False)
    assert host._list_controllers_async() is None
    host._list_client = SimpleNamespace(
        service_is_ready=lambda: True, call_async=lambda req: ("sent", req)
    )
    assert host._list_controllers_async()[0] == "sent"


def test_fault_retries_with_exponential_backoff_when_auto_recover_is_on(host):
    host.params["auto_recover"] = True
    ready(host)
    fault(host)
    assert host._recover_attempt == 1
    host.advance(host.RECOVER_BASE_S)
    host.advance(host.DISCOVERY_SETTLE_S)
    assert host.state is State.READY
    fault(host)
    assert host._ctx.until == host.now + host.RECOVER_BASE_S * 2


def test_fault_gives_up_after_the_retry_limit(host):
    host.params.update(auto_recover=True, auto_recover_max=1)
    host._recover_count = 1
    ready(host)
    fault(host)
    host.advance(100.0)
    assert host.state is State.FAULT
    assert host.logger.has("error", "giving up after 1 attempt(s)")


def test_fault_does_not_retry_against_a_foreign_controller_manager(host):
    host.params["auto_recover"] = True
    host._fault_foreign = True
    host._schedule_recover(host._ctx or SimpleNamespace(until=0.0))
    assert host.logger.has("warning", "another stack owns")
    assert host._recover_attempt == 0


def test_fault_stays_put_without_auto_recover(host):
    ready(host)
    fault(host)
    host.advance(100.0)
    assert host.state is State.FAULT


def test_retry_counter_resets_after_staying_ready(host):
    ready(host)
    host._recover_count = 2
    host.advance(host.RECOVER_RESET_S)
    assert host._recover_count == 0
