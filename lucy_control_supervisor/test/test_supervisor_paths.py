import json
import time

from engine_setup import active_controllers
from engine_setup import setup_node
from fakes import controllers
from fakes import future
from lucy_control_supervisor.state_machine import Event

GAZEBO_NOTE = (
    " Gazebo: if URDF hardware topology changed, restart Gazebo "
    "(gz_ros2_control loads URDF at spawn)."
)


def test_real_path(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path)
    assert h.restart() == (True, "control stack restarted.")
    assert h.names() == [
        "STOPPING",
        "PREPARING",
        "STARTING_RSP",
        "STARTING_CM",
        "STARTING_BRIDGES",
        "SPAWNING",
        "READY",
    ]
    assert runner.calls == [
        "terminate",
        "foreign_check",
        "xacro",
        "rsp",
        "cm",
        "bridges",
        "spawn",
    ]
    last = h.states[-1]
    assert (last["index"], last["total"], last["label"]) == (4, 4, "Ready")
    assert last["plan"] == [
        "Building robot model",
        "Starting controller manager",
        "Starting bridges",
        "Activating controllers",
    ]
    assert last["active"] == 2 and last["cm_pid"] == 4242


def test_mock_path(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path, use_mock_hardware=True)
    assert h.restart() == (True, "control stack restarted.")
    assert "bridges" not in runner.calls
    assert h.states[-1]["total"] == 3


def test_uncalibrated_path_with_and_without_bridge(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path, missing=["Wrist", "Jaw"])
    head = (
        "calibration requise: no physical limits for Wrist, Jaw; ros2_control stays "
        "off until a calibrated preset is activated"
    )
    assert h.restart() == (True, head + " (enter the limits in the panel's editor)")
    assert runner.calls == ["terminate", "foreign_check", "xacro", "rsp"]
    last = h.states[-1]
    assert last["state"] == "AWAITING_CALIBRATION" and last["reason"].startswith(head)

    h2, runner2, cfg = setup_node(make_node, tmp_path, missing=["Jaw"])
    cfg.bridge_when_uncalibrated = True
    ok, msg = h2.restart()
    assert ok and msg.endswith(
        " (bridge started, torque off, for the calibration wizard)"
    )
    assert runner2.calls[-2:] == ["rsp", "bridges"]


def test_sim_path_waits_for_an_active_controller(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path, use_gazebo_sim=True)
    active_controllers(h)
    assert h.restart() == (True, "control stack restarted." + GAZEBO_NOTE)
    assert h.names()[-3:] == ["STARTING_RSP", "WAITING_SIM_CONTROLLERS", "READY"]
    assert runner.calls == ["terminate", "xacro", "rsp"]
    assert h.states[-1]["total"] == 2
    assert h.states[-1]["cm_pid"] is None


def test_gazebo_only_path(make_node, tmp_path):
    h, runner, _ = setup_node(
        make_node, tmp_path, use_gazebo_sim=True, gazebo_only=True
    )
    active_controllers(h)
    assert h.restart() == (True, "control stack restarted." + GAZEBO_NOTE)
    assert runner.calls == ["terminate", "xacro"]
    assert h.states[-1]["total"] == 1


def test_sim_polls_list_controllers_at_most_once_a_second(make_node, tmp_path):
    h, _, _ = setup_node(make_node, tmp_path, use_gazebo_sim=True, gazebo_only=True)
    calls = []

    def none_active():
        calls.append(time.monotonic())
        return future(controllers("inactive"))

    h.node._list_controllers_async = none_active
    h.node._machine.dispatch(Event.RESTART)
    assert h.tick_until(lambda: h.names()[-1] == "WAITING_SIM_CONTROLLERS")
    h.tick_until(lambda: False, timeout=0.5)
    assert len(calls) == 1


def test_sim_timeout_is_a_fault(make_node, tmp_path):
    h, _, _ = setup_node(make_node, tmp_path, use_gazebo_sim=True, gazebo_only=True)
    h.node.SIM_CONTROLLERS_TIMEOUT_S = 0.1
    h.node._list_controllers_async = lambda: None
    ok, msg = h.restart()
    assert not ok
    assert msg == (
        "no active controller on /controller_manager/list_controllers within 0s"
    )
    assert h.states[-1]["state"] == "FAULT"


def test_foreign_controller_manager_is_a_fault_without_starting_anything(
    make_node, tmp_path
):
    h, runner, _ = setup_node(make_node, tmp_path)
    runner.foreign = ["/controller_manager"]
    ok, msg = h.restart()
    assert not ok
    assert msg == (
        "controller_manager already running (/controller_manager) and not owned by "
        "this supervisor. Two of them drive the same joints, so refusing to start a "
        "second. Stop the other Lucy stack, then retry."
    )
    assert h.names()[-2:] == ["PREPARING", "FAULT"]
    assert "rsp" not in runner.calls and "xacro" not in runner.calls
    assert h.states[-1]["reason"] == msg


def test_own_controller_manager_is_not_foreign_on_a_restart(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path)
    assert h.restart()[0]
    runner.foreign = ["/controller_manager"]
    runner.calls.clear()
    assert h.restart() == (True, "control stack restarted.")
    assert "foreign_check" not in runner.calls


def test_xacro_failure_message_is_kept(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path)
    runner.xacro_error = RuntimeError("xacro failed: bad macro")
    assert h.restart() == (False, "xacro failed: bad macro")
    assert h.states[-1]["state"] == "FAULT"


def test_cfg_failure_is_a_fault(make_node, tmp_path):
    h, _, _ = setup_node(make_node, tmp_path)

    def boom():
        raise ValueError("no config dir")

    h.node._load_cfg = boom
    assert h.restart() == (False, "no config dir")


def test_missing_input_path_after_the_wait(make_node, tmp_path):
    h, runner, cfg = setup_node(make_node, tmp_path)
    cfg.urdf_path.unlink()
    h.node.READY_TIMEOUT_S = 0.1
    assert h.restart() == (False, f"missing path: {cfg.urdf_path}")


def test_spawner_failure_faults(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path)
    runner.spawn_error = RuntimeError("spawner for jsb arm failed (exit 1): boom")
    assert h.restart() == (False, "spawner for jsb arm failed (exit 1): boom")
    assert h.names()[-2:] == ["STOPPING", "FAULT"]
    assert json.loads(h.state_path.read_text())["state"] == "FAULT"


def test_rsp_timeout_is_a_fault_with_the_reason(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path)
    runner.rsp_ok = False
    h.node.READY_TIMEOUT_S = 0.1
    ok, msg = h.restart()
    assert not ok
    assert msg == "robot_state_publisher did not publish /robot_description within 0s"
    assert h.names()[-3:] == ["STARTING_RSP", "STOPPING", "FAULT"]
    assert h.states[-1]["reason"] == msg
    assert "terminate" == runner.calls[-1]


def test_cm_timeout_never_reaches_spawning(make_node, tmp_path):
    h, runner, _ = setup_node(make_node, tmp_path)
    runner.cm_ok = False
    h.node.READY_TIMEOUT_S = 0.1
    ok, msg = h.restart()
    assert not ok and msg.startswith(
        "controller_manager did not offer list_controllers"
    )
    assert "SPAWNING" not in h.names() and h.states[-1]["state"] == "FAULT"


def test_a_child_dying_during_startup_is_a_fault(make_node, tmp_path):
    from types import SimpleNamespace

    h, runner, _ = setup_node(make_node, tmp_path)
    runner.cm_ok = False
    runner.dead = [SimpleNamespace(name="ros2_control_node", code=3, last_line="boom")]
    assert h.restart() == (False, "ros2_control_node exited with code 3: boom")
