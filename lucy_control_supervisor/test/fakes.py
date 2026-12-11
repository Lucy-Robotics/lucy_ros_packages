import threading
from types import SimpleNamespace

from lucy_control_supervisor.controller_spawner import SpawnJob
from lucy_control_supervisor.stack_config import _StackConfig


class FakeRunner:
    LIST_CONTROLLERS_SERVICE = "/controller_manager/list_controllers"
    SPAWNER_TIMEOUT_S = 60.0
    SPAWNER_PER_CONTROLLER_S = 30.0

    def __init__(self):
        self.calls: list[str] = []
        self.rsp_ok = True
        self.cm_ok = True
        self.foreign: list[str] = []
        self.dead: list = []
        self.names = ["jsb", "arm"]
        self.spawn_error: Exception | None = None
        self.xacro_error: Exception | None = None
        self.xacro_gate: threading.Event | None = None
        self.stop_gate: threading.Event | None = None
        self.spawn_hold = False
        self.cm_started = False
        self.children = []

    def expand_robot_description(self, cfg):
        self.calls.append("xacro")
        if self.xacro_gate is not None:
            self.xacro_gate.wait(5.0)
        if self.xacro_error is not None:
            raise self.xacro_error
        return "<robot/>"

    def start_rsp(self, cfg, urdf_xml):
        self.calls.append("rsp")

    def rsp_ready(self):
        return self.rsp_ok

    def start_cm(self, cfg):
        self.calls.append("cm")
        self.cm_started = True

    def cm_ready(self):
        return self.cm_ok

    def cm_pid(self):
        return 4242 if self.cm_started else None

    def cm_running(self):
        return self.cm_started

    def foreign_controller_managers(self, node_name):
        self.calls.append("foreign_check")
        return list(self.foreign)

    def start_bridges(self, cfg, urdf_xml):
        self.calls.append("bridges")

    def start_spawn(self, cfg):
        self.calls.append("spawn")
        job = SpawnJob(list(self.names))
        job.error = self.spawn_error
        if not self.spawn_hold:
            job.done.set()
        return job

    @staticmethod
    def spawn_done(job):
        return job.done.is_set()

    def dead_children(self):
        return list(self.dead)

    def terminate_children(self):
        self.calls.append("terminate")
        if self.stop_gate is not None:
            self.stop_gate.wait(5.0)
        self.cm_started = False


def make_cfg(tmp_path, **flags) -> _StackConfig:
    for name in ("urdf", "base", "controllers"):
        (tmp_path / name).write_text("x")
    values = {
        "urdf_path": tmp_path / "urdf",
        "base_path": tmp_path / "base",
        "controllers_yaml": tmp_path / "controllers",
        "use_gazebo_sim": False,
        "use_mock_hardware": False,
        "gazebo_only": False,
        "ros2_control_file": "x.xacro",
    }
    values.update(flags)
    return _StackConfig(**values)


def future(result=None):
    return SimpleNamespace(done=lambda: True, result=lambda: result)


def controllers(*states):
    return SimpleNamespace(
        controller=[
            SimpleNamespace(name=f"c{i}", state=s) for i, s in enumerate(states)
        ]
    )
