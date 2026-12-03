from __future__ import annotations

from enum import Enum
import threading
from typing import Callable, Optional


class State(str, Enum):

    STOPPED = "STOPPED"
    PREPARING = "PREPARING"
    STARTING_RSP = "STARTING_RSP"
    STARTING_CM = "STARTING_CM"
    STARTING_BRIDGES = "STARTING_BRIDGES"
    SPAWNING = "SPAWNING"
    WAITING_SIM_CONTROLLERS = "WAITING_SIM_CONTROLLERS"
    READY = "READY"
    AWAITING_CALIBRATION = "AWAITING_CALIBRATION"
    STOPPING = "STOPPING"
    FAULT = "FAULT"


class Event(str, Enum):

    RESTART = "RESTART"
    STEP_DONE = "STEP_DONE"
    STEP_FAILED = "STEP_FAILED"
    TIMEOUT = "TIMEOUT"
    CHILD_DIED = "CHILD_DIED"
    ALL_STOPPED = "ALL_STOPPED"
    NEEDS_CALIBRATION = "NEEDS_CALIBRATION"
    FOREIGN_CM = "FOREIGN_CM"


STEP_STATES = frozenset(
    {
        State.STARTING_RSP,
        State.STARTING_CM,
        State.STARTING_BRIDGES,
        State.SPAWNING,
        State.WAITING_SIM_CONTROLLERS,
    }
)
ACTIVE_STATES = frozenset({State.PREPARING, State.STOPPING}) | STEP_STATES
TERMINAL_STATES = frozenset(
    {State.READY, State.AWAITING_CALIBRATION, State.FAULT, State.STOPPED}
)
_RESTARTABLE = TERMINAL_STATES
_FAILURE_EVENTS = (Event.CHILD_DIED, Event.TIMEOUT, Event.STEP_FAILED)

LABELS = {
    State.STOPPED: "Stopped",
    State.PREPARING: "Preparing",
    State.STARTING_RSP: "Building robot model",
    State.STARTING_CM: "Starting controller manager",
    State.STARTING_BRIDGES: "Starting bridges",
    State.SPAWNING: "Activating controllers",
    State.WAITING_SIM_CONTROLLERS: "Waiting for Gazebo controllers",
    State.READY: "Ready",
    State.AWAITING_CALIBRATION: "Awaiting calibration",
    State.STOPPING: "Restarting…",
    State.FAULT: "Failed",
}

TRANSITIONS: dict[tuple[State, Event], State] = {
    **{(s, Event.RESTART): State.STOPPING for s in _RESTARTABLE},
    (State.PREPARING, Event.FOREIGN_CM): State.FAULT,
    **{(s, Event.NEEDS_CALIBRATION): State.AWAITING_CALIBRATION for s in STEP_STATES},
    (State.READY, Event.CHILD_DIED): State.STOPPING,
    (State.AWAITING_CALIBRATION, Event.CHILD_DIED): State.STOPPING,
    (State.STOPPING, Event.ALL_STOPPED): State.PREPARING,
}


def is_active(state: State) -> bool:
    return state in ACTIVE_STATES


class StateMachine:

    def __init__(self, on_enter: Optional[Callable[[State], None]] = None) -> None:
        self._lock = threading.RLock()
        self._on_enter = on_enter
        self.state = State.STOPPED
        self.reason = ""
        self.seq = 0
        self.plan: list[State] = []
        self._terminal = State.READY
        self._pending_fault = False
        self._failed_at: Optional[State] = None

    def set_plan(self, plan: list[State], terminal: State = State.READY) -> bool:
        if not plan or terminal not in (State.READY, State.AWAITING_CALIBRATION):
            return False
        if any(s not in STEP_STATES for s in plan):
            return False
        with self._lock:
            if self.state is not State.PREPARING:
                return False
            self.plan = list(plan)
            self._terminal = terminal
            return True

    def dispatch(self, event: Event, reason: str = "") -> bool:
        with self._lock:
            new = self._next_state(event)
            if new is None:
                return False
            self._apply(event, new, reason)
            self.state = new
            self.seq += 1
            if self._on_enter is not None:
                self._on_enter(new)
            return True

    def _next_state(self, event: Event) -> Optional[State]:
        state = self.state
        if event is Event.STEP_DONE:
            if state is State.PREPARING:
                return self.plan[0] if self.plan else None
            if state in STEP_STATES and state in self.plan:
                i = self.plan.index(state)
                return self.plan[i + 1] if i + 1 < len(self.plan) else self._terminal
            return None
        if event in _FAILURE_EVENTS and state in ACTIVE_STATES - {State.STOPPING}:
            return State.STOPPING
        if event is Event.ALL_STOPPED and state is State.STOPPING:
            return State.FAULT if self._pending_fault else State.PREPARING
        return TRANSITIONS.get((state, event))

    def _apply(self, event: Event, new: State, reason: str) -> None:
        if event is Event.RESTART:
            self.reason = ""
            self.plan = []
            self._pending_fault = False
            self._failed_at = None
        elif event in _FAILURE_EVENTS:
            self.reason = reason or event.value
            self._pending_fault = True
            self._failed_at = self.state
        elif event in (Event.FOREIGN_CM, Event.NEEDS_CALIBRATION):
            self.reason = reason or event.value
            self._failed_at = self.state if new is State.FAULT else None

    def progress(self) -> tuple[int, int, str]:
        with self._lock:
            return self._progress()

    def _progress(self) -> tuple[int, int, str]:
        total = len(self.plan)
        state = self.state
        label = LABELS[state]
        if state in self.plan:
            return self.plan.index(state) + 1, total, label
        if state in (State.READY, State.AWAITING_CALIBRATION):
            return total, total, label
        if state is State.FAULT and self._failed_at in self.plan:
            return self.plan.index(self._failed_at) + 1, total, label
        return 0, total, label

    def snapshot(self) -> dict:
        with self._lock:
            index, total, label = self._progress()
            return {
                "state": self.state.value,
                "index": index,
                "total": total,
                "label": label,
                "plan": [LABELS[s] for s in self.plan],
                "reason": self.reason,
                "seq": self.seq,
            }
