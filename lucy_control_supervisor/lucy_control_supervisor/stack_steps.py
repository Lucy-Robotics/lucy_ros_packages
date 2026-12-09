# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
import time
from typing import List

from lucy_control_supervisor.bridge_launch import BridgeLauncher
from lucy_control_supervisor.child_processes import _ManagedProc
from lucy_control_supervisor.child_processes import ChildProcesses
from lucy_control_supervisor.controller_spawner import ControllerSpawner
from lucy_control_supervisor.hardware_warnings import HardwareWarnings
from lucy_control_supervisor.node_exec import node_argv
from lucy_control_supervisor.stack_config import _StackConfig
import yaml


class StackRunner(ChildProcesses, BridgeLauncher, ControllerSpawner):
    ROBOT_DESCRIPTION_TOPIC = "/robot_description"
    LIST_CONTROLLERS_SERVICE = "/controller_manager/list_controllers"

    def __init__(
        self,
        logger,
        popen=subprocess.Popen,
        run=subprocess.run,
        graph=None,
        sleep=time.sleep,
        hardware: HardwareWarnings | None = None,
    ) -> None:
        self._logger = logger
        self._hardware = hardware or HardwareWarnings(
            lambda _warnings, _unreachable: None
        )
        self._popen = popen
        self._run = run
        self._graph = graph
        self._sleep = sleep
        self.children: List[_ManagedProc] = []

    def xacro_cmd(self, cfg: _StackConfig) -> list[str]:
        tail = [
            str(cfg.urdf_path),
            f"base_path:={cfg.base_path}",
            f"controller_config:={cfg.controllers_yaml}",
            f"use_gazebo_sim:={'true' if cfg.use_gazebo_sim else 'false'}",
            f"use_mock_hardware:={'true' if cfg.use_mock_hardware else 'false'}",
            f"ros2_control_file:={cfg.ros2_control_file}",
            *cfg.generated_xacro_args,
        ]
        try:
            return [*node_argv("xacro", "xacro"), *tail]
        except (RuntimeError, KeyError):
            pass
        if shutil.which("xacro"):
            return ["xacro", *tail]
        raise RuntimeError("xacro not found")

    def expand_robot_description(self, cfg: _StackConfig) -> str:
        cmd = self.xacro_cmd(cfg)
        r = self._run(cmd, capture_output=True, text=True, timeout=120, check=False)
        if r.returncode != 0:
            raise RuntimeError(f"xacro failed: {r.stderr or r.stdout}")
        return r.stdout

    def start_rsp(self, cfg: _StackConfig, urdf_xml: str) -> None:
        payload = {
            "robot_state_publisher": {
                "ros__parameters": {
                    "robot_description": urdf_xml,
                    "use_sim_time": bool(cfg.use_gazebo_sim),
                }
            }
        }
        with tempfile.NamedTemporaryFile(
            mode="w", suffix=".yaml", delete=False, encoding="utf-8"
        ) as f:
            yaml.safe_dump(payload, f, sort_keys=False)
            params_file = f.name
        cmd = [
            *node_argv("robot_state_publisher", "robot_state_publisher"),
            "--ros-args",
            "--params-file",
            params_file,
        ]
        popen = self._popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            env=os.environ.copy(),
        )
        self.track("robot_state_publisher", popen, "rsp", cleanup_paths=(params_file,))

    def rsp_ready(self) -> bool:
        return self._graph.count_publishers(self.ROBOT_DESCRIPTION_TOPIC) > 0

    def start_cm(self, cfg: _StackConfig) -> None:
        cmd = [
            *node_argv("controller_manager", "ros2_control_node"),
            "--ros-args",
            "--params-file",
            str(cfg.controllers_yaml),
            "-r",
            "~/robot_description:=/robot_description",
        ]
        popen = self._popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            env=os.environ.copy(),
        )
        self.track("ros2_control_node", popen, "cm")

    def service_available(self, service: str) -> bool:
        return any(
            name == service for name, _ in self._graph.get_service_names_and_types()
        )

    def cm_ready(self) -> bool:
        return self.service_available(self.LIST_CONTROLLERS_SERVICE)

    def foreign_controller_managers(self, node_name: str) -> List[str]:
        return [
            f"{namespace.rstrip('/')}/{name}"
            for name, namespace in self._graph.get_node_names_and_namespaces()
            if name == node_name
        ]
