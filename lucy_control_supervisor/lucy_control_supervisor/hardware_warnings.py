# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import json
import threading
from typing import Callable

from lucy_control_supervisor.bridges import board_unreachable
from lucy_control_supervisor.bridges import pca_warning


class HardwareWarnings:
    """PCA9685s and Mega boards the bridges report as not answering."""

    def __init__(self, publish: Callable[[str, str], None]) -> None:
        self._publish = publish
        self._lock = threading.Lock()
        self._warnings: dict[str, set[str]] = {}
        self._bridge_boards: dict[str, str] = {}
        self._unreachable: dict[str, str] = {}

    def reset(self, bridge_boards: dict[str, str]) -> None:
        """Start over: new bridges report every PCA again, boards gone from the YAML drop out."""
        with self._lock:
            self._warnings.clear()
            self._unreachable.clear()
            self._bridge_boards = dict(bridge_boards)
        self.publish()

    def boards(self) -> set[str]:
        with self._lock:
            return set(self._bridge_boards)

    def note_bridge_line(self, bridge: str, text: str) -> None:
        reason = board_unreachable(text)
        if reason is not None:
            self.set_unreachable(bridge, reason)
            return
        warning = pca_warning(bridge.removeprefix("mcu_bridge_"), text)
        if warning is None:
            return
        message, active = warning
        with self._lock:
            board = self._warnings.setdefault(bridge, set())
            (board.add if active else board.discard)(message)
        self.publish()

    def set_unreachable(self, bridge: str, reason: str) -> None:
        with self._lock:
            board = self._bridge_boards.get(bridge)
            if board is None:
                return
            if reason:
                self._unreachable[board] = reason
            else:
                self._unreachable.pop(board, None)
        self.publish()

    def publish(self) -> None:
        # Under the lock, so pump threads cannot latch an older snapshot last.
        with self._lock:
            warnings = sorted(w for board in self._warnings.values() for w in board)
            self._publish(json.dumps(warnings), json.dumps(self._unreachable))
