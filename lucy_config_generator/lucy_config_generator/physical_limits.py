# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only


from __future__ import annotations

from typing import Any

PHYSICAL_LIMIT_KEYS = ("offset", "limit_min", "limit_max", "default")


def has_physical_limits(actuator: dict[str, Any]) -> bool:
    return all(key in actuator for key in PHYSICAL_LIMIT_KEYS)
