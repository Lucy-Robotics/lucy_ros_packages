# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only


from __future__ import annotations

import math
from pathlib import Path

from lucy_config_generator.schema import validate_hardware_yaml
from lucy_config_generator.uncalibrated import fill_uncalibrated
from lucy_config_generator.uncalibrated import missing_physical_limits
from lucy_config_generator.uncalibrated import require_firmware_limits
from lucy_config_generator.uncalibrated import UncalibratedError
import pytest
import yaml

_FIXTURES = Path(__file__).resolve().parent / "fixtures"
_LIMITS = {"offset": 0.1, "limit_min": -1.0, "limit_max": 1.0, "default": 0.0}


def _robot(**limits) -> dict:
    return {
        "boards": {
            "pico": {"board_class": "internal_servo_only"},
            "bus": {"board_class": "bus_servo_only"},
        },
        "actuators": [
            {"id": "a", "urdf_joint": "A", "board": "pico", "direction": 1, **limits},
            {"id": "b", "urdf_joint": "B", "board": "bus", "direction": -1},
            {"id": "off", "urdf_joint": "C", "board": "pico", "enabled": False},
        ],
    }


def test_missing_limits_name_only_enabled_actuators():
    assert missing_physical_limits(_robot()) == ["a", "b"]
    assert missing_physical_limits(_robot(**_LIMITS)) == ["b"]


def test_placeholders_map_the_urdf_window_and_keep_calibrated_values():
    data = _robot()
    data["actuators"][0].update(_LIMITS)
    filled = fill_uncalibrated(data, {"A": (-2.0, 2.0), "B": (-0.5, 1.5)})
    assert filled["actuators"][0]["limit_min"] == -1.0
    b = filled["actuators"][1]
    assert (b["offset"], b["limit_min"], b["limit_max"]) == (0.0, -1.5, 0.5)
    assert b["default"] == 0.0
    assert "offset" not in data["actuators"][1]


def test_placeholders_without_urdf_limits_span_a_half_turn_each_way():
    filled = fill_uncalibrated(_robot(), {})
    a = filled["actuators"][0]
    assert (a["limit_min"], a["limit_max"]) == (-math.pi, math.pi)


def test_firmware_needs_calibration_except_on_bus_servo_boards():
    with pytest.raises(UncalibratedError, match="calibration requise.*a"):
        require_firmware_limits(_robot(), ["pico", "bus"])
    require_firmware_limits(_robot(), ["bus"])
    require_firmware_limits(_robot(**_LIMITS), ["pico", "bus"])


def test_schema_takes_limits_all_together_or_not_at_all():
    data = yaml.safe_load((_FIXTURES / "test_mapping.yaml").read_text(encoding="utf-8"))
    validate_hardware_yaml(data)
    for actuator in data["actuators"]:
        for key in _LIMITS:
            actuator.pop(key, None)
    validate_hardware_yaml(data)
    data["actuators"][0]["offset"] = 0.0
    with pytest.raises(ValueError, match="go together"):
        validate_hardware_yaml(data)
