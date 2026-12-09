# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import threading
import time
from typing import Optional

from controller_manager_msgs.srv import ListControllers
from lucy_control_supervisor import state_file
from lucy_control_supervisor.hardware_warnings import HardwareWarnings
from lucy_control_supervisor.health_watch import HealthWatch
from lucy_control_supervisor.restart_service import RestartService
from lucy_control_supervisor.run_context import _Ctx
from lucy_control_supervisor.run_context import _Run
from lucy_control_supervisor.run_context import _Waiter
from lucy_control_supervisor.stack_params import StackParams
from lucy_control_supervisor.stack_steps import StackRunner
from lucy_control_supervisor.startup_steps import StartupSteps
from lucy_control_supervisor.state_engine import StateEngine
from lucy_control_supervisor.state_machine import State
from lucy_control_supervisor.state_machine import StateMachine
from lucy_control_supervisor.state_report import StateReport
from lucy_control_supervisor.torque_gate import TorqueGate
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import Bool
from std_msgs.msg import String
from std_srvs.srv import Trigger


class ControlSupervisorNode(
    StackParams,
    StateEngine,
    StartupSteps,
    HealthWatch,
    TorqueGate,
    StateReport,
    RestartService,
    Node,
):
    RESTART_SERVICE = "/lucy_control/restart"
    GAZEBO_RUNNING_TOPIC = "/lucy/gazebo_running"
    STATE_TOPIC = "/lucy_control/state"
    # Latched JSON list of hardware problems the bridges report (e.g. a PCA9685 not answering).
    HARDWARE_WARNINGS_TOPIC = "/lucy/hardware_warnings"
    # Latched JSON {board_id: reason} of the Mega boards their bridge cannot reach.
    UNREACHABLE_BOARDS_TOPIC = "/lucy/unreachable_boards"
    # Latched by lucy_client_registry. Non-empty means Control Robot is ON.
    ACTIVE_CLIENT_TOPIC = "/lucy/active_client"
    TICK_PERIOD_S = 0.1
    READY_TIMEOUT_S = 60.0
    DISCOVERY_SETTLE_S = 2.0
    CONTROLLER_MANAGER_NODE = "controller_manager"
    # ForwardCommandController ~/commands is volatile; wait for DDS match after spawn.
    TORQUE_MATCH_TIMEOUT_S = 2.0
    SIM_CONTROLLERS_TIMEOUT_S = 60.0
    SIM_POLL_PERIOD_S = 1.0
    SPAWN_MARGIN_S = 10.0
    MAX_STEPS_PER_TICK = 8
    DEGRADED_POLL_S = 5.0
    RECOVER_BASE_S = 2.0
    RECOVER_RESET_S = 60.0

    def __init__(
        self,
        runner: StackRunner | None = None,
        state_path: Path | None = None,
        **node_kwargs,
    ) -> None:
        super().__init__("lucy_control_supervisor", **node_kwargs)
        self._declare_stack_parameters()

        self.state_file = (
            Path(state_path) if state_path else state_file.control_state_file()
        )
        self._hardware = HardwareWarnings(self._publish_hardware_warnings)
        self._runner = runner or StackRunner(
            self.get_logger(), graph=self, hardware=self._hardware
        )
        self._run = _Run()
        self._ctx: Optional[_Ctx] = None
        self._executor = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="supervisor-worker"
        )
        self._mono = time.monotonic
        self._recover_count = 0
        self._recover_attempt = 0
        self._recover_at: Optional[float] = None
        self._fault_foreign = False
        self._degraded = False
        self._degraded_reason = ""
        self._trigger_lock = threading.Lock()
        self._pending_waiter: Optional[_Waiter] = None
        self._active_waiter: Optional[_Waiter] = None
        self._torque_lock = threading.Lock()
        self._handlers = {
            State.STOPPING: self._on_stopping,
            State.PREPARING: self._on_preparing,
            State.STARTING_RSP: self._on_starting_rsp,
            State.STARTING_CM: self._on_starting_cm,
            State.STARTING_BRIDGES: self._on_starting_bridges,
            State.SPAWNING: self._on_spawning,
            State.WAITING_SIM_CONTROLLERS: self._on_waiting_sim,
            State.READY: self._on_ready,
            State.FAULT: self._on_fault,
        }
        self._machine = StateMachine(on_enter=self._on_enter)

        self._service_group = ReentrantCallbackGroup()
        self._tick_group = MutuallyExclusiveCallbackGroup()
        self._srv = self.create_service(
            Trigger,
            self.RESTART_SERVICE,
            self._on_restart,
            callback_group=self._service_group,
        )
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
        self._state_pub = self.create_publisher(String, self.STATE_TOPIC, latched_qos)
        self._publish_gazebo_running()
        self._hardware_warnings_pub = self.create_publisher(
            String, self.HARDWARE_WARNINGS_TOPIC, latched_qos
        )
        self._unreachable_pub = self.create_publisher(
            String, self.UNREACHABLE_BOARDS_TOPIC, latched_qos
        )
        self._hardware.publish()
        self._list_client = self.create_client(
            ListControllers,
            StackRunner.LIST_CONTROLLERS_SERVICE,
            callback_group=self._service_group,
        )
        # name -> (publisher, joint names). Filled after the torque controllers spawn.
        self._torque_pubs: dict[str, tuple] = {}
        self._torque_enabled = False
        self._disabled_joints: frozenset[str] = frozenset()
        self.create_subscription(
            String, self.ACTIVE_CLIENT_TOPIC, self._on_active_client, latched_qos
        )
        self.create_subscription(
            String, self.DISABLED_JOINTS_TOPIC, self._on_disabled_joints, latched_qos
        )
        self._publish_state()
        self._tick_timer = self.create_timer(
            self.TICK_PERIOD_S, self._tick, callback_group=self._tick_group
        )
        self._autostart_timer = None
        if self.get_parameter("autostart").value:
            self._autostart_timer = self.create_timer(
                self.TICK_PERIOD_S, self._autostart, callback_group=self._tick_group
            )

    def _publish_hardware_warnings(self, warnings: str, unreachable: str) -> None:
        self._hardware_warnings_pub.publish(String(data=warnings))
        self._unreachable_pub.publish(String(data=unreachable))

    def _publish_gazebo_running(self) -> None:
        msg = Bool()
        msg.data = bool(self.get_parameter("use_gazebo_sim").value)
        self._gazebo_running_pub.publish(msg)

    def destroy_node(self) -> bool:
        self._terminate_children()
        self._executor.shutdown(wait=False, cancel_futures=True)
        return super().destroy_node()

    def cleanup_files(self) -> None:
        state_file.remove_state(self.state_file)

    def _terminate_children(self) -> None:
        self._runner.terminate_children()


def main() -> None:
    rclpy.init()
    node = ControlSupervisorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._terminate_children()
        node.cleanup_files()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
