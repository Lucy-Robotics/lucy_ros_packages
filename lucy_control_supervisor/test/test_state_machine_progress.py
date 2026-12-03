import itertools

from lucy_control_supervisor.stack_plan import plan_for
from lucy_control_supervisor.state_machine import ACTIVE_STATES
from lucy_control_supervisor.state_machine import Event
from lucy_control_supervisor.state_machine import State
from lucy_control_supervisor.state_machine import StateMachine
from machine_paths import E
from machine_paths import in_step
from machine_paths import MOCK
from machine_paths import PATHS
from machine_paths import preparing
from machine_paths import REAL
from machine_paths import S
import pytest


@pytest.mark.parametrize("kind", PATHS)
def test_progress_per_path(kind):
    _, plan, terminal = PATHS[kind]
    m = preparing(kind)
    assert m.progress() == (0, len(plan), "Preparing")
    for i, step in enumerate(plan, start=1):
        m.dispatch(E.STEP_DONE)
        index, total, label = m.progress()
        assert (index, total) == (i, len(plan))
        assert label
    m.dispatch(E.STEP_DONE)
    assert m.state is terminal
    assert m.progress()[:2] == (len(plan), len(plan))


def test_progress_labels():
    m = preparing("real")
    labels = []
    while m.state in ACTIVE_STATES:
        m.dispatch(E.STEP_DONE)
        labels.append(m.progress()[2])
    assert labels == [
        "Building robot model",
        "Starting controller manager",
        "Starting bridges",
        "Activating controllers",
        "Ready",
    ]
    m = in_step("sim", S.WAITING_SIM_CONTROLLERS)
    assert m.progress() == (2, 2, "Waiting for Gazebo controllers")


def test_progress_stopping_and_idle():
    m = StateMachine()
    assert m.progress() == (0, 0, "Stopped")
    m.dispatch(E.RESTART)
    assert m.progress() == (0, 0, "Restarting…")


def test_snapshot():
    m = in_step("mock", S.STARTING_CM)
    snap = m.snapshot()
    assert snap == {
        "state": "STARTING_CM",
        "index": 2,
        "total": 3,
        "label": "Starting controller manager",
        "plan": [
            "Building robot model",
            "Starting controller manager",
            "Activating controllers",
        ],
        "reason": "",
        "seq": m.seq,
    }
    m.dispatch(E.TIMEOUT, "late")
    m.dispatch(E.ALL_STOPPED)
    snap = m.snapshot()
    assert (snap["state"], snap["reason"], snap["index"]) == ("FAULT", "late", 2)


def test_seq_increments_on_accepted_transitions_only():
    m = StateMachine()
    seqs = [m.seq]
    for event in (E.RESTART, E.RESTART, E.ALL_STOPPED, E.STEP_DONE):
        before = m.seq
        ok = m.dispatch(event)
        assert m.seq == before + (1 if ok else 0)
        seqs.append(m.seq)
    assert seqs == [0, 1, 1, 2, 2]
    m.set_plan(plan_for(**REAL), S.READY)
    assert m.seq == 2
    for _ in itertools.count():
        before = m.seq
        if not m.dispatch(E.STEP_DONE):
            break
        assert m.seq == before + 1
    assert m.state is S.READY


def test_on_enter_called_with_each_entered_state():
    entered = []
    m = StateMachine(on_enter=entered.append)
    m.dispatch(E.RESTART)
    m.dispatch(E.ALL_STOPPED)
    m.dispatch(E.RESTART)
    m.set_plan(plan_for(**MOCK), S.READY)
    while m.state in ACTIVE_STATES:
        m.dispatch(E.STEP_DONE)
    m.dispatch(E.STEP_FAILED)
    m.dispatch(E.CHILD_DIED, "x")
    m.dispatch(E.ALL_STOPPED)
    assert entered == [
        S.STOPPING,
        S.PREPARING,
        S.STARTING_RSP,
        S.STARTING_CM,
        S.SPAWNING,
        S.READY,
        S.STOPPING,
        S.FAULT,
    ]


def test_on_enter_may_read_machine():
    seen = []
    holder = {}

    def on_enter(state):
        seen.append((state, holder["m"].state, holder["m"].snapshot()["seq"]))

    holder["m"] = StateMachine(on_enter=on_enter)
    holder["m"].dispatch(E.RESTART)
    assert seen == [(S.STOPPING, S.STOPPING, 1)]


def test_state_and_event_values_are_names():
    assert all(s.value == s.name == str(s.value) for s in State)
    assert all(e.value == e.name for e in Event)
    assert State.READY == "READY"
