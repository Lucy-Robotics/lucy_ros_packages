# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

import json

from lucy_control_supervisor.hardware_warnings import HardwareWarnings

LEFT = "mcu_bridge_mega_left"


def _warnings():
    latched = []
    hardware = HardwareWarnings(
        lambda w, u: latched.append((json.loads(w), json.loads(u)))
    )
    hardware.reset({LEFT: "left"})
    return hardware, latched


def test_a_pca_warning_lasts_until_the_pca_answers_again():
    hardware, latched = _warnings()
    hardware.note_bridge_line(LEFT, "PCA9685 0x40 not answering")
    assert latched[-1][0] == [
        "mega_left Mega: PCA9685 0x40 not answering, its servos cannot move"
    ]
    hardware.note_bridge_line(LEFT, "PCA9685 0x40 answering")
    assert latched[-1][0] == []


def test_an_unreachable_board_is_reported_until_it_answers():
    hardware, latched = _warnings()
    hardware.note_bridge_line(LEFT, "Board 1234 not found")
    assert latched[-1][1] == {"left": "not found on USB: check its cable and serial_id"}
    hardware.note_bridge_line(LEFT, "Board 1234 answering")
    assert latched[-1][1] == {}


def test_bridges_of_unknown_boards_are_ignored():
    hardware, latched = _warnings()
    hardware.set_unreachable("mcu_bridge_other", "gone")
    assert latched[-1] == ([], {})


def test_reset_drops_the_previous_stack_warnings():
    hardware, latched = _warnings()
    hardware.set_unreachable(LEFT, "gone")
    hardware.reset({})
    assert latched[-1] == ([], {})
    assert hardware.boards() == set()
