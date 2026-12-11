from types import SimpleNamespace

from fakes import controllers
from fakes import FakeRunner
from fakes import future
from fakes import make_cfg


def setup_node(make_node, tmp_path, missing=(), runner=None, **flags):
    runner = runner or FakeRunner()
    h = make_node(runner)
    cfg = make_cfg(tmp_path, **flags)
    h.node._load_cfg = lambda: (cfg, list(missing))
    return h, runner, cfg


def active_controllers(h):
    h.node._list_controllers_async = lambda: future(controllers("inactive", "active"))


def dead_child(name="ros2_control_node", code=3, last_line="boom"):
    return [SimpleNamespace(name=name, code=code, last_line=last_line)]
