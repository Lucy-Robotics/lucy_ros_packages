import json
import threading
import time

from engine_setup import setup_node
from fakes import FakeRunner
from std_msgs.msg import String


def test_state_file_content_and_topic_match_on_every_transition(make_node, tmp_path):
    h, _, _ = setup_node(make_node, tmp_path, use_mock_hardware=True)
    h.restart()
    keys = {
        "state",
        "index",
        "total",
        "label",
        "plan",
        "reason",
        "supervisor_pid",
        "cm_pid",
        "active",
        "seq",
        "stamp",
        "degraded",
        "recover_attempt",
        "recover_at",
    }
    assert all(set(s) == keys for s in h.states)
    assert [s["seq"] for s in h.states] == sorted(s["seq"] for s in h.states)
    assert [json.loads(t) for t in h.topic] == h.states
    by_name = {s["state"]: s for s in h.states}
    assert (by_name["STARTING_CM"]["index"], by_name["STARTING_CM"]["total"]) == (2, 3)
    assert by_name["STARTING_CM"]["label"] == "Starting controller manager"
    assert by_name["STOPPING"]["label"] == "Restarting…"
    assert by_name["PREPARING"]["index"] == 0
    assert not list(tmp_path.glob("state.json.*"))


def test_unwritable_state_file_does_not_stop_the_stack(make_node, tmp_path):
    h, _, _ = setup_node(make_node, tmp_path)
    h.node.state_file = tmp_path / "missing" / "state"
    assert h.restart() == (True, "control stack restarted.")


def test_cleanup_removes_the_state_file(make_node, tmp_path):
    h, _, _ = setup_node(make_node, tmp_path)
    assert h.restart()[0]
    assert h.state_path.exists()
    h.node.cleanup_files()
    assert not h.state_path.exists()


def test_trigger_during_a_transition_is_refused(make_node, tmp_path):
    from std_srvs.srv import Trigger

    h, runner, _ = setup_node(make_node, tmp_path)
    runner.xacro_gate = threading.Event()
    first = {}
    t = threading.Thread(
        target=lambda: first.update(
            r=h.node._on_restart(Trigger.Request(), Trigger.Response())
        ),
        daemon=True,
    )
    t.start()
    assert h.tick_until(lambda: h.names()[-1:] == ["PREPARING"])
    resp = h.node._on_restart(Trigger.Request(), Trigger.Response())
    assert (resp.success, resp.message) == (False, "restart already in progress")
    runner.xacro_gate.set()
    assert h.tick_until(lambda: not t.is_alive())
    assert (first["r"].success, first["r"].message) == (
        True,
        "control stack restarted.",
    )


def test_each_trigger_waits_for_its_own_run(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path)
    assert h.restart()[0]
    runner.xacro_error = RuntimeError("xacro failed: x")
    assert h.restart() == (False, "xacro failed: x")
    runner.xacro_error = None
    assert h.restart() == (True, "control stack restarted.")


def test_autostart_dispatches_restart_from_a_timer(ros, tmp_path):
    from lucy_control_supervisor.supervisor_node import ControlSupervisorNode
    import rclpy
    from rclpy.parameter import Parameter

    runner = FakeRunner()
    node = ControlSupervisorNode(
        runner=runner,
        state_path=tmp_path / "s.json",
        parameter_overrides=[Parameter("autostart", Parameter.Type.BOOL, True)],
    )
    try:
        assert node._machine.state.value == "STOPPED"
        assert runner.calls == []
        node._autostart()
        assert node._machine.state.value == "STOPPING"
        assert rclpy.ok()
    finally:
        node.destroy_node()


def test_active_client_is_processed_during_a_restart(make_node, tmp_path):
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy
    from std_srvs.srv import Trigger

    h, runner, _ = setup_node(make_node, tmp_path)
    runner.xacro_gate = threading.Event()
    helper = rclpy.create_node("active_client_helper")
    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    pub = helper.create_publisher(String, "/lucy/active_client", qos)
    client = helper.create_client(Trigger, "/lucy_control/restart")
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(h.node)
    executor.add_node(helper)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        assert client.wait_for_service(timeout_sec=5.0)
        reply = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 5.0
        while h.names()[-1:] != ["PREPARING"] and time.monotonic() < deadline:
            time.sleep(0.01)
        assert h.names()[-1] == "PREPARING" and not reply.done()
        pub.publish(String(data="client-1"))
        deadline = time.monotonic() + 5.0
        while not h.node._torque_enabled and time.monotonic() < deadline:
            time.sleep(0.01)
        assert h.node._torque_enabled, "/lucy/active_client blocked by the restart"
        assert not reply.done()
        runner.xacro_gate.set()
        deadline = time.monotonic() + 8.0
        while not reply.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert reply.done() and reply.result().success
        assert reply.result().message == "control stack restarted."
    finally:
        runner.xacro_gate.set()
        executor.shutdown()
        spin.join(2.0)
        helper.destroy_node()
