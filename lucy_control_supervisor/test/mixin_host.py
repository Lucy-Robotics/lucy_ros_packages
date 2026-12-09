# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

import threading
from types import SimpleNamespace

from lucy_control_supervisor.health_watch import HealthWatch
from lucy_control_supervisor.restart_service import RestartService
from lucy_control_supervisor.run_context import _Run
from lucy_control_supervisor.stack_config import _StackConfig
from lucy_control_supervisor.stack_params import StackParams
from lucy_control_supervisor.startup_steps import StartupSteps
from lucy_control_supervisor.state_engine import StateEngine
from lucy_control_supervisor.state_machine import State
from lucy_control_supervisor.state_machine import StateMachine
from lucy_control_supervisor.state_report import StateReport
from lucy_control_supervisor.torque_gate import TorqueGate
from mixin_fakes import InlineExecutor
from mixin_fakes import Logger
from mixin_fakes import Publisher
from mixin_fakes import Runner


def stack_config(tmp_path, **overrides):
    for name in ("robot.urdf", "base", "controllers.yaml"):
        (tmp_path / name).touch()
    values = {
        "urdf_path": tmp_path / "robot.urdf",
        "base_path": tmp_path / "base",
        "controllers_yaml": tmp_path / "controllers.yaml",
        "use_gazebo_sim": False,
        "use_mock_hardware": False,
        "gazebo_only": False,
        "ros2_control_file": "robot_ros2_control.xacro",
    }
    values.update(overrides)
    return _StackConfig(**values)


class Host(
    StateEngine,
    StartupSteps,
    HealthWatch,
    StateReport,
    RestartService,
    TorqueGate,
    StackParams,
):

    READY_TIMEOUT_S = 5.0
    DISCOVERY_SETTLE_S = 1.0
    TORQUE_MATCH_TIMEOUT_S = 2.0
    SIM_CONTROLLERS_TIMEOUT_S = 6.0
    SIM_POLL_PERIOD_S = 1.0
    SPAWN_MARGIN_S = 1.0
    MAX_STEPS_PER_TICK = 8
    DEGRADED_POLL_S = 5.0
    RECOVER_BASE_S = 2.0
    RECOVER_RESET_S = 60.0
    CONTROLLER_MANAGER_NODE = "/controller_manager"

    def __init__(self, state_file, cfg=None, missing=(), params=None):
        self.now = 0.0
        self.logger = Logger()
        self.params = {"auto_recover": False, "auto_recover_max": 3}
        self.params.update(params or {})
        self.state_file = state_file
        self.published = []
        self._state_pub = SimpleNamespace(publish=self.published.append)
        self._runner = Runner()
        self._executor = InlineExecutor()
        self._list_client = None
        self._run = _Run(cfg=cfg)
        self._ctx = None
        self._loaded = (cfg, list(missing))
        self._active_waiter = self._pending_waiter = None
        self._trigger_lock = threading.Lock()
        self._torque_lock = threading.Lock()
        self._torque_pubs = {}
        self._torque_enabled = False
        self._disabled_joints = frozenset()
        self._recover_count = 0
        self._recover_attempt, self._recover_at = 0, None
        self._degraded, self._degraded_reason = False, ""
        self._fault_foreign = False
        self._machine = StateMachine(on_enter=self._on_enter)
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

    def get_logger(self):
        return self.logger

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def create_publisher(self, _type, topic, _depth):
        pub = Publisher()
        pub.topic = topic
        return pub

    def _mono(self):
        return self.now

    def _load_cfg(self):
        return self._loaded

    def advance(self, seconds):
        self.now += seconds
        self._tick()

    @property
    def state(self):
        return self._machine.state
