# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import os
import subprocess
import sys

from lucy_config_generator.data_dir import CONFIG_DIR_ENV
from lucy_control_supervisor.bridges import bridge_executable
from lucy_control_supervisor.bridges import BRIDGE_EXECUTABLES
from lucy_control_supervisor.bridges import bridge_processes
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
        try:
            processes = bridge_processes(
                bridge, cfg.config_dir / "active.yaml", urdf_xml
            )
        except ValueError as exc:
            log.error(f"LUCY_BRIDGE: {exc}")
            return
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
            return
        for node_name, args in processes:
            log.info(f"starting {bridge} {' '.join(args)}")
            popen = self._popen(
                [executable, *args],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                env=os.environ.copy(),
                start_new_session=True,
                preexec_fn=die_with_parent if sys.platform == "linux" else None,
            )
            self.track(f"{bridge}_{node_name}", popen, "bridge")
