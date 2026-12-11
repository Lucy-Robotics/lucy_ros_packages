# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from lucy_config_generator.uncalibrated import missing_physical_limits
from lucy_control_supervisor.stack_config import _StackConfig
import yaml

UNREADABLE_CONFIG = "(hardware config unreadable)"


def uncalibrated_actuators(hardware_yaml: Path | None) -> list[str]:
    if hardware_yaml is None:
        return []
    try:
        data = yaml.safe_load(hardware_yaml.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError):
        return [UNREADABLE_CONFIG]
    if not isinstance(data, dict):
        return [UNREADABLE_CONFIG]
    return missing_physical_limits(data)


def calibration_message(cfg: _StackConfig, missing: list[str]) -> str:
    head = (
        "calibration requise: no physical limits for "
        + ", ".join(missing)
        + "; ros2_control stays off until a calibrated preset is activated"
    )
    if cfg.bridge_when_uncalibrated:
        return head + " (bridge started, torque off, for the calibration wizard)"
    return head + " (enter the limits in the panel's editor)"
