# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import re

from lucy_config_generator.errors import CalibrationError
from lucy_config_generator.physical_limits import has_physical_limits

# Generated values are written with six significant digits.
LIMIT_TOLERANCE_RAD = 1e-3


def servo_window_to_joint_limits(
    limit_min: float,
    limit_max: float,
    offset: float,
    direction: float,
    scale: float,
) -> tuple[float, float]:
    """Map a servo-frame travel window to URDF joint lower/upper (sorted)."""
    denom = direction * scale
    if denom == 0:
        raise CalibrationError("direction*scale must be non-zero")
    a = (limit_min - offset) * denom
    b = (limit_max - offset) * denom
    lo, hi = (a, b) if a <= b else (b, a)
    return round(lo, 6), round(hi, 6)


def urdf_limits_from_config(config: dict) -> dict[str, tuple[float, float]]:
    """Joint-space limits every mapped actuator's travel window implies."""
    limits: dict[str, tuple[float, float]] = {}
    for actuator in config.get("actuators") or []:
        joint = str(actuator.get("urdf_joint") or "").strip()
        if joint and has_physical_limits(actuator):
            limits[joint] = servo_window_to_joint_limits(
                float(actuator["limit_min"]),
                float(actuator["limit_max"]),
                float(actuator["offset"]),
                float(actuator.get("direction", 1)),
                float(actuator.get("scale", 1)),
            )
    return limits


def generated_limit_mismatches(xacro_text: str, config: dict) -> list[str]:
    """Describe where a generated ros2_control xacro disagrees with this config."""
    problems: list[str] = []
    for actuator in config.get("actuators") or []:
        joint = str(actuator.get("urdf_joint") or "").strip()
        if not joint or not has_physical_limits(actuator):
            continue
        section = re.search(
            rf'<joint name="{re.escape(joint)}">(.*?)</joint>', xacro_text, re.S
        )
        if section is None:
            problems.append(f"{joint}: not in the generated xacro")
            continue
        lower, upper = urdf_limits_from_config({"actuators": [actuator]})[joint]
        expected = {
            "offset": float(actuator["offset"]),
            "limit_min": float(actuator["limit_min"]),
            "limit_max": float(actuator["limit_max"]),
            "min": lower,
            "max": upper,
        }
        for name, wanted in expected.items():
            found = re.search(
                rf'<param name="{name}">([^<]+)</param>', section.group(1)
            )
            if found is None:
                problems.append(f"{joint}: no {name} param")
            elif abs(float(found.group(1)) - wanted) > LIMIT_TOLERANCE_RAD:
                problems.append(
                    f"{joint}: {name} is {found.group(1)}, expected {wanted:g}"
                )
    return problems
