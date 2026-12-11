# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from lucy_config_generator.ensure import ensure_generated
from lucy_config_generator.stack_inputs import config_dir_or_env
from lucy_config_generator.stack_inputs import stack_inputs
from lucy_control_supervisor.calibration_status import uncalibrated_actuators
from lucy_control_supervisor.stack_config import _StackConfig


class StackParams:

    def _declare_stack_parameters(self) -> None:
        self.declare_parameter("urdf_path", "")
        self.declare_parameter("base_path", "")
        self.declare_parameter("controllers_yaml", "")
        self.declare_parameter("use_gazebo_sim", False)
        self.declare_parameter("use_mock_hardware", False)
        self.declare_parameter("gazebo_only", False)
        self.declare_parameter("autostart", True)
        self.declare_parameter("ros2_control_file", "inmoov_ros2_control.xacro")
        self.declare_parameter("config_dir", "")
        self.declare_parameter("package_root", "")
        self.declare_parameter("bridge_when_uncalibrated", False)
        self.declare_parameter("auto_recover", False)
        self.declare_parameter("auto_recover_max", 3)

    def _cfg(self) -> _StackConfig:
        config_dir = config_dir_or_env(self.get_parameter("config_dir").value)
        root = str(self.get_parameter("package_root").value).strip()
        package_root = Path(root).resolve() if root else None
        source_yaml = None
        if config_dir is not None and package_root is not None:
            source_yaml = ensure_generated(config_dir, package_root).source_yaml
        inputs = stack_inputs(
            config_dir,
            Path(self.get_parameter("controllers_yaml").value).resolve(),
            str(
                self.get_parameter("ros2_control_file").value
                or "inmoov_ros2_control.xacro"
            ).strip(),
        )
        return _StackConfig(
            urdf_path=Path(self.get_parameter("urdf_path").value).resolve(),
            base_path=Path(self.get_parameter("base_path").value).resolve(),
            controllers_yaml=inputs.controllers_yaml,
            use_gazebo_sim=bool(self.get_parameter("use_gazebo_sim").value),
            use_mock_hardware=bool(self.get_parameter("use_mock_hardware").value),
            gazebo_only=bool(self.get_parameter("gazebo_only").value),
            ros2_control_file=inputs.ros2_control_file,
            config_dir=config_dir,
            generated_xacro_args=inputs.xacro_args,
            package_root=package_root,
            source_yaml=source_yaml,
            bridge_when_uncalibrated=bool(
                self.get_parameter("bridge_when_uncalibrated").value
            ),
        )

    def _load_cfg(self) -> tuple[_StackConfig, list[str]]:
        cfg = self._cfg()
        sim = cfg.use_gazebo_sim or cfg.gazebo_only
        missing = (
            []
            if sim or cfg.use_mock_hardware
            else uncalibrated_actuators(cfg.hardware_yaml)
        )
        return cfg, missing
