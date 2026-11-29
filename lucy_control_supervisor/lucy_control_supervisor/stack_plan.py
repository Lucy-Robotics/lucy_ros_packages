# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from lucy_control_supervisor.state_machine import State


def plan_for(
    use_gazebo_sim: bool,
    gazebo_only: bool,
    use_mock_hardware: bool,
    uncalibrated: bool,
    bridge_when_uncalibrated: bool = False,
) -> list[State]:
    if gazebo_only:
        return [State.WAITING_SIM_CONTROLLERS]
    if use_gazebo_sim:
        return [State.STARTING_RSP, State.WAITING_SIM_CONTROLLERS]
    if use_mock_hardware:
        return [State.STARTING_RSP, State.STARTING_CM, State.SPAWNING]
    if uncalibrated:
        plan = [State.STARTING_RSP]
        if bridge_when_uncalibrated:
            plan.append(State.STARTING_BRIDGES)
        return plan
    return [
        State.STARTING_RSP,
        State.STARTING_CM,
        State.STARTING_BRIDGES,
        State.SPAWNING,
    ]


def terminal_for(
    use_gazebo_sim: bool,
    gazebo_only: bool,
    use_mock_hardware: bool,
    uncalibrated: bool,
) -> State:
    if gazebo_only or use_gazebo_sim or use_mock_hardware or not uncalibrated:
        return State.READY
    return State.AWAITING_CALIBRATION
