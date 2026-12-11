import io
from pathlib import Path
import subprocess
import time
from types import SimpleNamespace

from lucy_control_supervisor import bridge_launch
from lucy_control_supervisor import controller_spawner
from lucy_control_supervisor import stack_steps
from lucy_control_supervisor.stack_config import _StackConfig
from lucy_control_supervisor.stack_steps import StackRunner


class FakePopen:
    def __init__(self, cmd, events, code=None, output=b""):
        self.cmd = cmd
        self.events = events
        self.pid = 1000 + len(events)
        self.stdout = io.BytesIO(output)
        self.code = code

    def poll(self):
        return self.code

    def terminate(self):
        self.events.append(("terminate", self.cmd[0]))
        self.code = 0

    def kill(self):
        self.code = -9


class FakeGraph:

    def __init__(self, events, appear_after=0.0):
        self.events = events
        self.appear_after = appear_after
        self.rsp_started = False
        self.cm_started = False
        self.foreign = []
        self.since = None

    def _ok(self, started):
        if not started:
            return False
        self.since = self.since or time.monotonic()
        return time.monotonic() - self.since >= self.appear_after

    def count_publishers(self, topic):
        return 1 if topic == "/robot_description" and self.rsp_started else 0

    def get_service_names_and_types(self):
        if self.cm_started:
            return [("/controller_manager/list_controllers", ["x"])]
        return [("/other/service", ["x"])]

    def get_node_names_and_namespaces(self):
        return self.foreign


def build_stack_harness(tmp_path, monkeypatch, make_node):
    events: list = []
    graph = FakeGraph(events)
    popens: list[FakePopen] = []

    def popen(cmd, **kw):
        p = FakePopen(cmd, events)
        popens.append(p)
        name = Path(cmd[0]).name
        events.append(("start", name))
        if name == "robot_state_publisher":
            graph.rsp_started = True
        elif name == "ros2_control_node":
            graph.cm_started = True
        return p

    def run(cmd, **kw):
        name = Path(cmd[0]).name
        if name == "spawner":
            services = [n for n, _ in graph.get_service_names_and_types()]
            events.append(("spawn", services[0], tuple(cmd[1:3])))
        else:
            events.append(("xacro", name))
        return subprocess.CompletedProcess(cmd, 0, "<robot/>", "")

    monkeypatch.setattr(stack_steps, "node_argv", lambda p, e: [e])
    monkeypatch.setattr(controller_spawner, "node_argv", lambda p, e: [e])
    monkeypatch.setattr(
        controller_spawner, "controllers_to_spawn", lambda *a, **k: ["jsb", "arm"]
    )
    monkeypatch.setattr(
        bridge_launch, "bridge_processes", lambda b, y, u: [("left", ["left"])]
    )
    monkeypatch.setattr(bridge_launch, "bridge_executable", lambda b: "bridge_exe")
    monkeypatch.setenv("LUCY_BRIDGE", "linux")
    runner = StackRunner(
        SimpleNamespace(
            info=lambda *_: None,
            debug=lambda *_: None,
            warning=print,
            error=print,
        ),
        popen=popen,
        run=run,
        graph=graph,
        sleep=lambda s: events.append(("sleep", s)),
    )
    for name in ("urdf", "base", "controllers"):
        (tmp_path / name).write_text("x")
    cfg = _StackConfig(
        urdf_path=tmp_path / "urdf",
        base_path=tmp_path / "base",
        controllers_yaml=tmp_path / "controllers",
        use_gazebo_sim=False,
        use_mock_hardware=False,
        gazebo_only=False,
        ros2_control_file="x.xacro",
        config_dir=tmp_path,
    )
    h = make_node(runner)
    h.node._load_cfg = lambda: (cfg, [])
    h.node.READY_TIMEOUT_S = 1.0
    h.node.DISCOVERY_SETTLE_S = 0.0
    h.node.TORQUE_MATCH_TIMEOUT_S = 0.1
    h.node._bind_torque_controllers = lambda cfg: None
    node = SimpleNamespace(
        _restart_stack=h.restart,
        state_path=h.state_path,
        READY_TIMEOUT_S=1.0,
    )
    return SimpleNamespace(
        node=node,
        h=h,
        runner=runner,
        graph=graph,
        events=events,
        popens=popens,
        cfg=cfg,
    )


def starts(events):
    return [e[1] for e in events if e[0] == "start"]
