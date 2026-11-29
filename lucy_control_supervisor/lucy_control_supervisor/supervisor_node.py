# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

"""Manage RSP + ros2_control_node + spawners; restart on /lucy_control/restart."""

from __future__ import annotations

import os
from pathlib import Path
import tempfile
import time
from typing import List

from lucy_config_generator.ensure import ensure_generated
from lucy_config_generator.stack_inputs import config_dir_or_env
from lucy_config_generator.stack_inputs import stack_inputs
from lucy_config_generator.uncalibrated import missing_physical_limits
from lucy_control_supervisor.controllers_spawn import torque_command_values
from lucy_control_supervisor.controllers_spawn import torque_enable_controllers
from lucy_control_supervisor.controllers_spawn import wait_for_torque_match
from lucy_control_supervisor.stack_config import _StackConfig
from lucy_control_supervisor.stack_steps import StackRunner
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import Bool
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml


def _control_ready_file() -> Path:
    """Return where the supervisor records that the control stack is up.

    Lets the launcher's readiness probe be a file read rather than a graph query
    charged a Pixi activation and an rclpy node.
    """
    override = os.environ.get("LUCY_CONTROL_READY_FILE")
    if override:
        return Path(override)
    uid = getattr(os, "getuid", lambda: 0)()
    return Path(tempfile.gettempdir()) / f"lucy_control_ready.{uid}"


def uncalibrated_actuators(config_dir: Path | None) -> list[str]:
    if config_dir is None:
        return []
    try:
        data = yaml.safe_load((config_dir / "active.yaml").read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError):
        return []
    return missing_physical_limits(data) if isinstance(data, dict) else []


class ControlSupervisorNode(Node):
    RESTART_SERVICE = "/lucy_control/restart"
    GAZEBO_RUNNING_TOPIC = "/lucy/gazebo_running"
    # Latched by lucy_client_registry. Non-empty means Control Robot is ON.
    ACTIVE_CLIENT_TOPIC = "/lucy/active_client"
    READY_TIMEOUT_S = 60.0
    CONTROL_READY_FILE = _control_ready_file()
    DISCOVERY_SETTLE_S = 2.0
    CONTROLLER_MANAGER_NODE = "controller_manager"
    # ForwardCommandController ~/commands is volatile; wait for DDS match after spawn.
    TORQUE_MATCH_TIMEOUT_S = 2.0

    def __init__(self) -> None:
        super().__init__("lucy_control_supervisor")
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

        self._runner = StackRunner(self.get_logger(), graph=self)
        self._restart_lock = False
        self._srv = self.create_service(Trigger, self.RESTART_SERVICE, self._on_restart)
        # Latched publisher so any late subscriber (e.g. the LCP after rosbridge reconnects)
        # immediately sees whether Gazebo is part of the current launch.
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._gazebo_running_pub = self.create_publisher(
            Bool, self.GAZEBO_RUNNING_TOPIC, latched_qos
        )
        self._publish_gazebo_running()
        # name -> (publisher, joint count). Filled after the torque controllers spawn.
        self._torque_pubs: dict[str, tuple] = {}
        self._torque_enabled = False
        self.create_subscription(
            String, self.ACTIVE_CLIENT_TOPIC, self._on_active_client, latched_qos
        )
        if self.get_parameter("autostart").value:
            ok, msg = self._restart_stack()
            if not ok:
                self.get_logger().error(msg)

    def _publish_gazebo_running(self) -> None:
        msg = Bool()
        msg.data = bool(self.get_parameter("use_gazebo_sim").value)
        self._gazebo_running_pub.publish(msg)

    def destroy_node(self) -> bool:
        self._terminate_children()
        return super().destroy_node()

    def _cfg(self) -> _StackConfig:
        config_dir = config_dir_or_env(self.get_parameter("config_dir").value)
        root = str(self.get_parameter("package_root").value).strip()
        package_root = Path(root).resolve() if root else None
        if config_dir is not None and package_root is not None:
            ensure_generated(config_dir, package_root)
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
            bridge_when_uncalibrated=bool(
                self.get_parameter("bridge_when_uncalibrated").value
            ),
        )

    def _write_ready_marker(self, active: int) -> None:
        pid = self._runner.cm_pid()
        if pid is None:
            return
        try:
            self.CONTROL_READY_FILE.write_text(f"{pid} {active}\n")
        except OSError:
            pass

    def _clear_ready_marker(self) -> None:
        try:
            self.CONTROL_READY_FILE.unlink()
        except OSError:
            pass

    def _terminate_children(self) -> None:
        self._clear_ready_marker()
        self._runner.terminate_children()

    def _foreign_controller_managers(self) -> List[str]:
        """controller_manager nodes running that this supervisor did not start.

        Two of them command the same joints, so the robot follows whichever
        wrote last. Usually a stack left over from an earlier run.
        """
        if self._runner.cm_running():
            return []
        # Nothing of ours is running, so give discovery a moment to report
        # anyone else's before concluding the graph is clear.
        time.sleep(self.DISCOVERY_SETTLE_S)
        return self._runner.foreign_controller_managers(self.CONTROLLER_MANAGER_NODE)

    def _wait_for(self, predicate, timeout_s: float, poll_s: float = 0.1) -> bool:
        """Poll until `predicate` holds.

        Graph queries go straight to rcl, so this is safe from a service callback.
        """
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if predicate():
                return True
            time.sleep(poll_s)
        return predicate()

    def _start_rsp(self, cfg: _StackConfig, urdf_xml: str) -> None:
        self._runner.start_rsp(cfg, urdf_xml)
        ready = self._wait_for(self._runner.rsp_ready, self.READY_TIMEOUT_S)
        if not ready:
            self.get_logger().warning(
                "robot_state_publisher did not publish /robot_description within "
                f"{self.READY_TIMEOUT_S:.0f}s"
            )

    def _start_cm(self, cfg: _StackConfig) -> None:
        self._runner.start_cm(cfg)
        if self._wait_for(self._runner.cm_ready, self.READY_TIMEOUT_S):
            self._write_ready_marker(0)
        else:
            self.get_logger().warning(
                "controller_manager did not offer list_controllers within "
                f"{self.READY_TIMEOUT_S:.0f}s; spawners may block on the lock"
            )

    def _start_bridges(self, cfg: _StackConfig, urdf_xml: str) -> None:
        self._runner.start_bridges(cfg, urdf_xml)

    def _spawn_controllers(self, cfg: _StackConfig) -> None:
        job = self._runner.start_spawn(cfg)
        job.done.wait()
        names = job.result()
        if not names:
            return
        self._write_ready_marker(len(names))
        self._bind_torque_controllers(cfg)
        self._publish_torque_after_match()

    def _on_active_client(self, msg: String) -> None:
        """Control Robot ON when the latched client id is non-empty."""
        self._torque_enabled = bool(msg.data)
        self._publish_torque_commands()

    def _bind_torque_controllers(self, cfg: _StackConfig) -> None:
        """Create a commands publisher for each torque_enable forward controller."""
        if cfg.use_gazebo_sim:
            return
        for name, count in torque_enable_controllers(cfg.controllers_yaml):
            pub, _old = self._torque_pubs.get(name, (None, None))
            if pub is None:
                pub = self.create_publisher(Float64MultiArray, f"/{name}/commands", 10)
            self._torque_pubs[name] = (pub, count)

    def _publish_torque_after_match(self) -> None:
        """Publish stored Control Robot flag once torque command topics are matched."""
        if not self._torque_pubs:
            return
        matched = wait_for_torque_match(
            self._torque_pubs,
            self._wait_for,
            self.TORQUE_MATCH_TIMEOUT_S,
        )
        if not matched:
            self.get_logger().warning(
                "torque_enable command publishers unmatched after "
                f"{self.TORQUE_MATCH_TIMEOUT_S:.0f}s; publishing anyway"
            )
        self._publish_torque_commands()

    def _publish_torque_commands(self) -> None:
        """Write 1.0 or 0.0 on every joint of each torque_enable controller."""
        for pub, count in self._torque_pubs.values():
            msg = Float64MultiArray()
            msg.data = torque_command_values(self._torque_enabled, count)
            pub.publish(msg)

    def _restart_stack(self) -> tuple[bool, str]:
        if self._restart_lock:
            return False, "restart already in progress"
        self._restart_lock = True
        try:
            cfg = self._cfg()
            inputs = (cfg.urdf_path, cfg.base_path, cfg.controllers_yaml)
            self._wait_for(
                lambda: all(p.exists() for p in inputs), self.READY_TIMEOUT_S
            )
            for p in inputs:
                if not p.exists():
                    return False, f"missing path: {p}"

            if not cfg.use_gazebo_sim and not cfg.gazebo_only:
                foreign = self._foreign_controller_managers()
                if foreign:
                    return False, (
                        f"controller_manager already running ({', '.join(foreign)}) "
                        "and not owned by this supervisor. Two of them drive the "
                        "same joints, so refusing to start a second. Stop the "
                        "other Lucy stack, then retry."
                    )

            self._terminate_children()
            urdf_xml = self._runner.expand_robot_description(cfg)

            if not cfg.gazebo_only:
                self._start_rsp(cfg, urdf_xml)
                if not cfg.use_gazebo_sim:
                    missing = (
                        []
                        if cfg.use_mock_hardware
                        else uncalibrated_actuators(cfg.config_dir)
                    )
                    if missing:
                        return True, self._hold_uncalibrated(cfg, urdf_xml, missing)
                    self._start_cm(cfg)
                    if not cfg.use_mock_hardware:
                        self._start_bridges(cfg, urdf_xml)
                    self._spawn_controllers(cfg)

            note = ""
            if cfg.use_gazebo_sim:
                note = (
                    " Gazebo: if URDF hardware topology changed, restart Gazebo "
                    "(gz_ros2_control loads URDF at spawn)."
                )
            return True, f"control stack restarted.{note}"
        except Exception as e:
            return False, str(e)
        finally:
            self._restart_lock = False

    def _hold_uncalibrated(
        self, cfg: _StackConfig, urdf_xml: str, missing: list[str]
    ) -> str:
        head = (
            "calibration requise: no physical limits for "
            + ", ".join(missing)
            + "; ros2_control stays off until a calibrated preset is activated"
        )
        if cfg.bridge_when_uncalibrated:
            self._start_bridges(cfg, urdf_xml)
            head += " (bridge started, torque off, for the calibration wizard)"
        else:
            head += " (enter the limits in the panel's editor)"
        self.get_logger().warning(head)
        return head

    def _on_restart(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        ok, msg = self._restart_stack()
        response.success = ok
        response.message = msg
        if not ok:
            self.get_logger().error(msg)
        else:
            self.get_logger().info(msg)
        return response


def main() -> None:
    rclpy.init()
    node = ControlSupervisorNode()
    try:
        rclpy.spin(node)
    finally:
        # The children go with this process, so the marker must not outlive it.
        node._terminate_children()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
