# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from lucy_config_generator.calibration import ticks
from lucy_config_generator.limits import servo_window_to_joint_limits


def test_servo_window_to_joint_limits_sorts_a_reversed_direction():
    limits = servo_window_to_joint_limits(1.0, 2.0, 1.0, direction=-1, scale=2)
    assert limits == (-2.0, 0.0)


def test_calibration_ticks_reexports_servo_window_to_joint_limits():
    assert ticks.servo_window_to_joint_limits is servo_window_to_joint_limits
