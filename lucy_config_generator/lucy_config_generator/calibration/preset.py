# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

"""The persisted ``calibration:`` block that ties a preset to one arm's EEPROM."""

from __future__ import annotations


from lucy_config_generator.calibration.planning import _actuators_by_pin
from lucy_config_generator.limits import generated_limit_mismatches  # noqa: F401
from lucy_config_generator.limits import LIMIT_TOLERANCE_RAD  # noqa: F401
from lucy_config_generator.limits import urdf_limits_from_config  # noqa: F401
from lucy_config_generator.root_blocks import set_root_block


def homing_offsets_by_actuator(
    calibration: dict[str, dict], config: dict
) -> dict[str, int]:
    """Each actuator's ``homing_offset``, keyed by actuator id (records without one skipped)."""
    by_pin = _actuators_by_pin(config.get("actuators") or [])
    return {
        str(by_pin[int(record["id"])][0]["id"]): int(record["homing_offset"])
        for record in calibration.values()
        if "homing_offset" in record and int(record["id"]) in by_pin
    }


def set_calibration_block(
    text: str,
    *,
    calibrated_at: str,
    homing_offsets: dict[str, int],
    adapter_serial: str = "",
) -> str:
    """
    Add or replace the root ``calibration:`` block, leaving the rest of the text alone.

    Its presence is what ties a preset's limits to the EEPROM of one arm: activating
    the preset applies them to the URDF. ``adapter_serial`` is empty when calibrated
    outside the wizard, which has no way to know it.
    """
    return set_root_block(
        text,
        "calibration",
        {
            "adapter_serial": adapter_serial,
            "calibrated_at": calibrated_at,
            "homing_offsets": homing_offsets,
        },
    )
