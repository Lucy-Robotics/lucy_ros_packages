# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only


from __future__ import annotations

import copy
import math
from typing import Any
from typing import Collection
from typing import Sequence

from .physical_limits import has_physical_limits
from .physical_limits import PHYSICAL_LIMIT_KEYS
from .schema import _label
from .schema import BOARD_CLASS_BUS_SERVO_ONLY


class UncalibratedError(ValueError):
    pass


def missing_physical_limits(
    data: dict[str, Any], boards: Collection[str] | None = None
) -> list[str]:
    return [
        _label(actuator)
        for actuator in data.get("actuators") or []
        if isinstance(actuator, dict)
        and actuator.get("enabled", True)
        and (boards is None or actuator.get("board") in boards)
        and not has_physical_limits(actuator)
    ]


def _placeholder_limits(
    actuator: dict[str, Any], urdf_limits: dict[str, tuple[float, float]]
) -> dict[str, float]:
    lo, hi = urdf_limits.get(actuator.get("urdf_joint", ""), (-math.pi, math.pi))
    gain = float(actuator.get("direction", 1)) * float(actuator.get("scale", 1.0))
    a, b = sorted((lo / gain, hi / gain))
    return {
        "offset": 0.0,
        "limit_min": a,
        "limit_max": b,
        "default": min(max(0.0, a), b),
    }


def fill_uncalibrated(
    data: dict[str, Any], urdf_limits: dict[str, tuple[float, float]]
) -> dict[str, Any]:
    out = copy.deepcopy(data)
    for actuator in out.get("actuators") or []:
        if isinstance(actuator, dict) and not has_physical_limits(actuator):
            actuator.update(_placeholder_limits(actuator, urdf_limits))
    return out


def renderable(
    data: dict[str, Any],
    urdf_limits: dict[str, tuple[float, float]],
    targets: set[str],
    simulation_only: bool,
    firmware_boards: Sequence[str],
) -> dict[str, Any]:
    if targets & {"firmware", "all"} and not simulation_only:
        require_firmware_limits(data, firmware_boards)
    return fill_uncalibrated(data, urdf_limits)


def require_firmware_limits(data: dict[str, Any], board_ids: Sequence[str]) -> None:
    embeds_limits = {
        bid
        for bid in board_ids
        if (data.get("boards") or {}).get(bid, {}).get("board_class")
        != BOARD_CLASS_BUS_SERVO_ONLY
    }
    missing = missing_physical_limits(data, embeds_limits)
    if missing:
        raise UncalibratedError(
            "calibration requise: no "
            + "/".join(PHYSICAL_LIMIT_KEYS)
            + " for "
            + ", ".join(missing)
        )
