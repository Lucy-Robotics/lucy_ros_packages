# Copyright 2026 Lucy Robotics Team
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

_LAUNCH = Path(__file__).resolve().parents[1] / "launch" / "lucy.launch.py"


@pytest.fixture(scope="module")
def mod():
    spec = importlib.util.spec_from_file_location("lucy_launch_paths", _LAUNCH)
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
    except ModuleNotFoundError as exc:
        pytest.skip(f"ROS launch deps missing: {exc}")
    return module


@pytest.fixture
def robot(mod, tmp_path, monkeypatch):
    from lucy_config_generator.generated_files import GeneratedFiles

    root = tmp_path / "arm_urdf"
    (root / "config").mkdir(parents=True)
    (root / "config" / "robot_definition.yaml").write_text("robot_name: arm\n")
    seen = []

    def ensure(config_dir, robot_root):
        seen.append((config_dir, robot_root))
        out = config_dir.parent / "generated"
        return GeneratedFiles(out, "arm.xacro", out / "ctrl.yaml", None)

    monkeypatch.setattr(mod, "_robot_root", lambda _package: root)
    monkeypatch.setattr(mod, "ensure_generated", ensure)
    monkeypatch.delenv("LUCY_CONFIG_DIR", raising=False)
    return root, seen


def resolved(mod, **values):
    from launch import LaunchContext

    context = LaunchContext()
    base = {"robot_package": "arm_urdf", "config_dir": "", "mode": "mock"}
    base.update({"urdf_path": "", "base_path": "", "controllers_yaml": ""})
    context.launch_configurations.update({**base, **values})
    for action in mod._resolve_robot_paths(context):
        action.execute(context)
    return context.launch_configurations


def test_launch_points_the_stack_at_the_regenerated_cache(mod, robot, tmp_path):
    root, seen = robot
    config_dir = tmp_path / "user" / "hardware"
    cfg = resolved(mod, config_dir=str(config_dir))
    assert seen == [(config_dir, root)]
    assert (config_dir / "active.yaml").is_file()
    assert cfg["config_dir"] == str(config_dir)
    assert cfg["controllers_yaml"] == str(tmp_path / "user" / "generated" / "ctrl.yaml")
    assert "ros2_control_file:=arm.xacro" in cfg["generated_xacro_args"]
    assert cfg["urdf_path"].endswith("robot.urdf.xacro")


def test_sim_mode_uses_the_gazebo_entry_of_the_manifest(mod, robot, tmp_path):
    root, _ = robot
    (root / "config" / "robot.yaml").write_text(
        "urdf: description/urdf/arm.urdf.xacro\n"
        "gazebo_urdf: description/urdf/arm.gazebo.urdf.xacro\n"
    )
    hardware = resolved(mod, config_dir=str(tmp_path / "a"))
    sim = resolved(mod, config_dir=str(tmp_path / "b"), mode="sim")
    assert hardware["urdf_path"] == str(root / "description/urdf/arm.urdf.xacro")
    assert sim["urdf_path"] == str(root / "description/urdf/arm.gazebo.urdf.xacro")


def test_explicit_controllers_yaml_is_kept(mod, robot, tmp_path):
    cfg = resolved(
        mod, config_dir=str(tmp_path / "hw"), controllers_yaml="/mine/ctrl.yaml"
    )
    assert cfg["controllers_yaml"] == "/mine/ctrl.yaml"


def test_missing_robot_package_resolves_nothing(mod, robot):
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update({"robot_package": " "})
    assert mod._resolve_robot_paths(context) == []
    assert robot[1] == []
