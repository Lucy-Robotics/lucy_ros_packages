from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

from lucy_config_generator.calibration import generated_limit_mismatches
from lucy_config_generator.ensure import write_joint_limits
import pytest
import yaml

ACTUATOR = {
    "id": "rotation",
    "urdf_joint": "Rotation",
    "offset": 3.14159,
    "direction": 1,
    "scale": 1,
    "limit_min": 1.0,
    "limit_max": 5.0,
    "default": 3.14159,
}


@pytest.fixture
def robot(tmp_path: Path):
    out = tmp_path / "out"
    out.mkdir()
    return SimpleNamespace(root=tmp_path / "pkg", out=out)


def stock(robot):
    path = robot.root / "config" / "hardware" / "urdf_limits_stock.yaml"
    path.parent.mkdir(parents=True)
    path.write_text(
        "joints:\n  Rotation: [-1.9, 1.9]\n  Jaw: [-0.1, 1.7]\n", encoding="utf-8"
    )


def render(robot, data) -> tuple[list[str], dict]:
    limits = robot.out / "joint_limits.yaml"
    args = write_joint_limits(limits, robot.root, data)
    joints = (
        yaml.safe_load(limits.read_text(encoding="utf-8"))["joints"]
        if limits.is_file()
        else {}
    )
    return args, joints


def test_calibrated_preset_gets_its_own_limits(robot):
    stock(robot)
    args, joints = render(robot, {"calibration": {}, "actuators": [ACTUATOR]})
    assert args == [f"joint_limits_file:={robot.out / 'joint_limits.yaml'}"]
    assert joints == {"Rotation": [-2.14159, 1.85841], "Jaw": [-0.1, 1.7]}


def test_preset_without_calibration_keeps_the_stock_limits(robot):
    stock(robot)
    _args, joints = render(robot, {"actuators": [ACTUATOR]})
    assert joints == {"Rotation": [-1.9, 1.9], "Jaw": [-0.1, 1.7]}


def test_robot_without_stock_limits_passes_none(robot):
    args, joints = render(robot, {"calibration": {}, "actuators": [ACTUATOR]})
    assert args == []
    assert joints == {}


def xacro(limit_min=1.0, lower=-2.14159) -> str:
    return (
        '<joint name="Rotation"><param name="offset">3.14159</param>'
        f'<param name="limit_min">{limit_min}</param><param name="limit_max">5</param>'
        f'<command_interface name="position"><param name="min">{lower}</param>'
        '<param name="max">1.85841</param></command_interface></joint>'
    )


def test_generated_xacro_matching_the_preset_passes():
    assert generated_limit_mismatches(xacro(), {"actuators": [ACTUATOR]}) == []


def test_stale_generated_limits_are_caught():
    problems = generated_limit_mismatches(xacro(lower=-1.9), {"actuators": [ACTUATOR]})
    assert len(problems) == 1
    assert "Rotation: min" in problems[0]
