from pathlib import Path
import threading
import time

from lucy_control_supervisor.supervisor_node import ControlSupervisorNode
import pytest
import rclpy
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

TERMINAL = ("READY", "AWAITING_CALIBRATION", "FAULT")


@pytest.fixture(scope="session")
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class Harness:

    def __init__(self, node, tmp_path: Path):
        self.node = node
        self.state_path = node.state_file
        self.states: list[dict] = []
        self.topic: list[str] = []
        publish = node._publish_state

        class _Pub:
            def publish(_self, msg):
                self.topic.append(msg.data)

        node._state_pub = _Pub()

        def spy():
            publish()
            import json

            self.states.append(json.loads(self.state_path.read_text()))

        node._publish_state = spy

    def names(self) -> list[str]:
        return [s["state"] for s in self.states]

    def tick_until(self, predicate, timeout: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.node._tick()
            if predicate():
                return True
            time.sleep(0.005)
        return predicate()

    def restart(self, timeout: float = 5.0):
        out = {}

        def call():
            out["r"] = self.node._on_restart(Trigger.Request(), Trigger.Response())

        thread = threading.Thread(target=call, daemon=True)
        thread.start()
        assert self.tick_until(lambda: not thread.is_alive(), timeout), "no reply"
        return out["r"].success, out["r"].message


@pytest.fixture
def make_node(ros, tmp_path):
    made = []

    def factory(runner, **params):
        overrides = [Parameter("autostart", Parameter.Type.BOOL, False)]
        for name, value in params.items():
            kind = (
                Parameter.Type.BOOL
                if isinstance(value, bool)
                else Parameter.Type.STRING
            )
            overrides.append(Parameter(name, kind, value))
        node = ControlSupervisorNode(
            runner=runner,
            state_path=tmp_path / "state.json",
            parameter_overrides=overrides,
        )
        node.DISCOVERY_SETTLE_S = 0.02
        h = Harness(node, tmp_path)
        made.append(h)
        return h

    yield factory
    for h in made:
        h.node.destroy_node()
