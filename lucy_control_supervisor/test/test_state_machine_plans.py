from lucy_control_supervisor.stack_plan import plan_for
from lucy_control_supervisor.stack_plan import terminal_for
from lucy_control_supervisor.state_machine import ACTIVE_STATES
from lucy_control_supervisor.state_machine import StateMachine
from machine_paths import E
from machine_paths import PATHS
from machine_paths import preparing
from machine_paths import REAL
from machine_paths import S
from machine_paths import UNCAL
import pytest


def test_plan_for_paths():
    for flags, plan, terminal in PATHS.values():
        assert plan_for(**flags) == plan
        assert terminal_for(**flags) == terminal


def test_plan_precedence():
    assert plan_for(True, True, True, True) == [S.WAITING_SIM_CONTROLLERS]
    assert plan_for(True, False, True, True) == PATHS["sim"][1]
    assert plan_for(False, False, True, True) == PATHS["mock"][1]
    assert terminal_for(False, False, True, True) == S.READY


def test_plan_uncalibrated_with_bridge():
    plan = plan_for(**UNCAL, bridge_when_uncalibrated=True)
    assert plan == [S.STARTING_RSP, S.STARTING_BRIDGES]
    assert plan_for(**REAL, bridge_when_uncalibrated=True) == PATHS["real"][1]


@pytest.mark.parametrize("kind", PATHS)
def test_walk_each_path(kind):
    _, plan, terminal = PATHS[kind]
    m = preparing(kind)
    seen = [m.state]
    while m.state in ACTIVE_STATES:
        assert m.dispatch(E.STEP_DONE)
        seen.append(m.state)
    assert seen == [S.PREPARING, *plan, terminal]
    assert m.state is terminal
    assert m.reason == ""


def test_initial_state_and_unplanned_step_done():
    m = StateMachine()
    assert (m.state, m.seq, m.plan, m.reason) == (S.STOPPED, 0, [], "")
    assert not m.dispatch(E.STEP_DONE)
    m.dispatch(E.RESTART)
    m.dispatch(E.ALL_STOPPED)
    assert not m.dispatch(E.STEP_DONE)
    assert m.state is S.PREPARING


def test_set_plan_only_in_preparing_and_validated():
    m = StateMachine()
    assert not m.set_plan([S.STARTING_RSP])
    m.dispatch(E.RESTART)
    m.dispatch(E.ALL_STOPPED)
    assert not m.set_plan([])
    assert not m.set_plan([S.READY])
    assert not m.set_plan([S.STARTING_RSP], S.FAULT)
    assert m.set_plan([S.STARTING_RSP])
    assert m.seq == 2
