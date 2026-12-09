# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import os
import subprocess
import sys

from lucy_config_generator.data_dir import CONFIG_DIR_ENV
from lucy_control_supervisor.bridges import board_entries
from lucy_control_supervisor.bridges import bridge_executable
from lucy_control_supervisor.bridges import BRIDGE_EXECUTABLES
from lucy_control_supervisor.bridges import bridge_processes
from lucy_control_supervisor.bridges import ros2_control_nodes
from lucy_control_supervisor.node_exec import die_with_parent
from lucy_control_supervisor.stack_config import _StackConfig


class BridgeLauncher:

    def start_bridges(self, cfg: _StackConfig, urdf_xml: str) -> None:
        log = self._logger
        bridge = os.environ.get("LUCY_BRIDGE", "").strip()
        if not bridge:
            log.warning(
                "real hardware without a bridge: LUCY_BRIDGE is unset, so no host firmware "
                "drives the robot. Set bridge: <"
                + "|".join(BRIDGE_EXECUTABLES)
                + "> in the robot package's config/control.launch.yaml"
            )
            return
        if cfg.config_dir is None:
            log.error(
                f"LUCY_BRIDGE: no hardware config directory: set {CONFIG_DIR_ENV} or the "
                "config_dir parameter (lucy.launch.py sets it)"
            )
            return
        hardware_yaml = cfg.config_dir / "active.yaml"
        try:
            processes = bridge_processes(bridge, hardware_yaml, urdf_xml)
        except ValueError as exc:
            log.error(f"LUCY_BRIDGE: {exc}")
            return
        nodes = ros2_control_nodes(urdf_xml)
        self._hardware.reset(
            {
                f"{bridge}_{node}": board
                for board, node, _, _ in board_entries(hardware_yaml)
                if bridge == "mcu_bridge" and node in nodes
            }
        )
        started = {f"{bridge}_{node}" for node, _ in processes}
        for name in self._hardware.boards() - started:
            self._hardware.set_unreachable(name, "no serial_id set for it")
        if not processes:
            log.warning(
                f"{bridge}: nothing to drive in this robot"
                + (
                    " (no board in hardware/active.yaml; with several boards, each "
                    "needs a serial_id)"
                    if bridge == "mcu_bridge"
                    else ""
                )
            )
            return
        try:
            executable = bridge_executable(bridge)
        except LookupError as exc:
            log.error(str(exc))
            for name in started:
                self._hardware.set_unreachable(name, f"its {bridge} is not built")
            return
        for node_name, args in processes:
            name = f"{bridge}_{node_name}"
            log.info(f"starting {bridge} {' '.join(args)}")
            try:
                popen = self._popen(
                    [executable, *args],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    env=os.environ.copy(),
                    start_new_session=True,
                    preexec_fn=die_with_parent if sys.platform == "linux" else None,
                )
            except OSError as e:
                self._hardware.set_unreachable(
                    name, f"its {bridge} failed to start ({e})"
                )
                continue
            self.track(name, popen, "bridge")
