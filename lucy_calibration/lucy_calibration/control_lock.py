# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from typing import Protocol


class ControlLock(Protocol):
    def acquire(self) -> bool: ...

    def release(self) -> bool: ...
