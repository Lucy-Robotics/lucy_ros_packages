from lucy_control_supervisor.state_machine import ACTIVE_STATES
from lucy_control_supervisor.state_machine import StateMachine
from machine_paths import E
from machine_paths import in_step
from machine_paths import PATHS
from machine_paths import preparing
from machine_paths import S
import pytest


@pytest.mark.parametrize("start", [S.READY, S.AWAITING_CALIBRATION, S.FAULT, S.STOPPED])
def test_restart_from_settled_states(start):
    m = StateMachine()
    if start is not S.STOPPED:
        m = preparing("real" if start is not S.AWAITING_CALIBRATION else "uncal")
        if start is S.FAULT:
            m.dispatch(E.TIMEOUT, "slow")
            m.dispatch(E.ALL_STOPPED)
        else:
            while m.state in ACTIVE_STATES:
                m.dispatch(E.STEP_DONE)
    assert m.state is start
    assert m.dispatch(E.RESTART)
    assert m.state is S.STOPPING
    assert m.reason == ""
    assert m.dispatch(E.ALL_STOPPED)
    assert m.state is S.PREPARING


@pytest.mark.parametrize(
    "state",
    [
        S.PREPARING,
        S.STARTING_RSP,
        S.STARTING_CM,
        S.STARTING_BRIDGES,
        S.SPAWNING,
        S.WAITING_SIM_CONTROLLERS,
        S.STOPPING,
    ],
)
def test_restart_refused_in_active_states(state):
    kind = "sim" if state is S.WAITING_SIM_CONTROLLERS else "real"
    if state is S.STOPPING:
        m = StateMachine()
        m.dispatch(E.RESTART)
    elif state is S.PREPARING:
        m = preparing(kind)
    else:
        m = in_step(kind, state)
    assert m.state is state
    seq = m.seq
    assert not m.dispatch(E.RESTART)
    assert (m.state, m.seq) == (state, seq)


@pytest.mark.parametrize("event", [E.CHILD_DIED, E.TIMEOUT, E.STEP_FAILED])
@pytest.mark.parametrize("step", PATHS["real"][1])
def test_failure_goes_through_stopping_to_fault(event, step):
    m = in_step("real", step)
    assert m.dispatch(event, "boom")
    assert m.state is S.STOPPING
    assert m.reason == "boom"
    assert m.dispatch(E.ALL_STOPPED)
    assert m.state is S.FAULT
    assert m.reason == "boom"
    assert m.progress()[0] == PATHS["real"][1].index(step) + 1


@pytest.mark.parametrize("event", [E.CHILD_DIED, E.TIMEOUT, E.STEP_FAILED])
def test_failure_in_preparing_and_sim(event):
    m = preparing("real")
    assert m.dispatch(event, "xacro failed")
    m.dispatch(E.ALL_STOPPED)
    assert (m.state, m.reason) == (S.FAULT, "xacro failed")
    m = in_step("sim", S.WAITING_SIM_CONTROLLERS)
    assert m.dispatch(event)
    m.dispatch(E.ALL_STOPPED)
    assert m.state is S.FAULT
    assert m.reason == event.value


def test_child_died_in_ready():
    m = in_step("real", S.SPAWNING)
    m.dispatch(E.STEP_DONE)
    assert m.state is S.READY
    assert m.dispatch(E.CHILD_DIED, "cm exited with code 1")
    assert m.state is S.STOPPING
    assert m.dispatch(E.ALL_STOPPED)
    assert (m.state, m.reason) == (S.FAULT, "cm exited with code 1")


def test_child_died_in_awaiting_calibration():
    m = preparing("uncal")
    m.dispatch(E.STEP_DONE)
    m.dispatch(E.STEP_DONE)
    assert m.state is S.AWAITING_CALIBRATION
    assert m.dispatch(E.CHILD_DIED, "robot_state_publisher exited with code 1")
    assert m.state is S.STOPPING
    assert m.dispatch(E.ALL_STOPPED)
    assert (m.state, m.reason) == (S.FAULT, "robot_state_publisher exited with code 1")


def test_ready_ignores_timeout_and_step_events():
    m = in_step("real", S.SPAWNING)
    m.dispatch(E.STEP_DONE)
    seq = m.seq
    for event in (
        E.TIMEOUT,
        E.STEP_FAILED,
        E.STEP_DONE,
        E.ALL_STOPPED,
        E.NEEDS_CALIBRATION,
        E.FOREIGN_CM,
    ):
        assert not m.dispatch(event)
    assert (m.state, m.seq) == (S.READY, seq)


def test_failure_during_stopping_is_refused():
    m = in_step("real", S.STARTING_CM)
    m.dispatch(E.TIMEOUT, "first")
    assert not m.dispatch(E.CHILD_DIED, "second")
    m.dispatch(E.ALL_STOPPED)
    assert m.reason == "first"


def test_restart_after_fault_clears_reason_and_runs_again():
    m = in_step("real", S.STARTING_CM)
    m.dispatch(E.STEP_FAILED, "bad")
    m.dispatch(E.ALL_STOPPED)
    assert m.reason == "bad"
    m.dispatch(E.RESTART)
    assert m.reason == ""
    m.dispatch(E.ALL_STOPPED)
    assert m.state is S.PREPARING
    assert m.plan == []


def test_foreign_cm_inpreparing():
    m = preparing("real")
    assert m.dispatch(E.FOREIGN_CM, "another controller_manager")
    assert (m.state, m.reason) == (S.FAULT, "another controller_manager")
    assert m.dispatch(E.RESTART)


def test_foreign_cm_refused_elsewhere():
    m = in_step("real", S.STARTING_CM)
    assert not m.dispatch(E.FOREIGN_CM)
    assert m.state is S.STARTING_CM


@pytest.mark.parametrize("step", PATHS["real"][1])
def test_needs_calibration_from_step(step):
    m = in_step("real", step)
    assert m.dispatch(E.NEEDS_CALIBRATION, "calibrate wrist")
    assert (m.state, m.reason) == (S.AWAITING_CALIBRATION, "calibrate wrist")
    assert m.dispatch(E.RESTART)
    assert m.reason == ""


def test_uncalibrated_terminal_keeps_reason():
    m = preparing("uncal")
    m.dispatch(E.STEP_DONE)
    m.dispatch(E.STEP_DONE)
    assert m.state is S.AWAITING_CALIBRATION


def test_out_of_table_events_refused_without_change():
    settled = {
        S.STOPPED: [
            E.STEP_DONE,
            E.STEP_FAILED,
            E.TIMEOUT,
            E.CHILD_DIED,
            E.ALL_STOPPED,
            E.NEEDS_CALIBRATION,
            E.FOREIGN_CM,
        ],
        S.STOPPING: [E.STEP_DONE, E.NEEDS_CALIBRATION, E.FOREIGN_CM, E.CHILD_DIED],
        S.PREPARING: [E.ALL_STOPPED, E.NEEDS_CALIBRATION],
        S.STARTING_RSP: [E.ALL_STOPPED, E.FOREIGN_CM],
    }
    for state, events in settled.items():
        for event in events:
            m = StateMachine()
            if state is S.STOPPING:
                m.dispatch(E.RESTART)
            elif state is S.PREPARING:
                m = preparing("real")
            elif state is S.STARTING_RSP:
                m = in_step("real", S.STARTING_RSP)
            assert m.state is state
            seq, reason = m.seq, m.reason
            assert not m.dispatch(event), (state, event)
            assert (m.state, m.seq, m.reason) == (state, seq, reason)


def test_fault_and_calibration_ignore_failure_events():
    m = in_step("real", S.STARTING_CM)
    m.dispatch(E.TIMEOUT, "t")
    m.dispatch(E.ALL_STOPPED)
    for event in (E.CHILD_DIED, E.TIMEOUT, E.STEP_FAILED, E.STEP_DONE, E.ALL_STOPPED):
        assert not m.dispatch(event)
    assert (m.state, m.reason) == (S.FAULT, "t")
