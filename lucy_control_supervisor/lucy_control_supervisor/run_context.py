# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from concurrent.futures import Future
from dataclasses import dataclass
from dataclasses import field
import threading
from typing import Optional

from lucy_control_supervisor.stack_config import _StackConfig
from lucy_control_supervisor.state_machine import State


@dataclass
class _Run:

    cfg: Optional[_StackConfig] = None
    urdf_xml: str = ""
    missing: list = field(default_factory=list)
    job: object = None
    n_active: int = 0
    calibration: str = ""
    skip_foreign: bool = False


@dataclass
class _Ctx:

    state: State
    seq: int
    phase: str = "start"
    deadline: float = 0.0
    until: float = 0.0
    future: Optional[Future] = None
    pending: object = None
    next_call: float = 0.0
    ready_since: float = 0.0


class _Waiter:

    def __init__(self) -> None:
        self.event = threading.Event()
        self.ok = False
        self.message = ""
