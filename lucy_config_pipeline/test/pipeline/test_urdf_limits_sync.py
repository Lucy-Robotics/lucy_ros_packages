"""Activating a preset moves the shared URDF limits to that preset's."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

from lucy_config_generator.calibration import generated_limit_mismatches
import pytest
from src.config_store import ConfigStore
from src.pipeline.generate_phase import limits_xacro_args
from src.pipeline.generate_phase import restore_urdf_limits
from src.pipeline.generate_phase import sync_urdf_limits
import yaml

ACTUATOR = {
    "id": "rotation",
    "urdf_joint": "Rotation",
    "offset": 3.14159,
    "direction": 1,
    "scale": 1,
    "limit_min": 1.0,
    "limit_max": 5.0,
}


@pytest.fixture
def server(tmp_path: Path):
    package = tmp_path / "package"
    package.mkdir()
    store = ConfigStore(tmp_path / "hardware", defaults_dir=package)
    store.ensure_layout()
    paths = SimpleNamespace(generated_dir=tmp_path / "generated")
    return SimpleNamespace(
        store=store, paths=paths, limits=tmp_path / "generated" / "joint_limits.yaml"
    )


def sync(server, data):
    return sync_urdf_limits(server.store, server.paths, data)


def stock(server):
    server.store.stock_urdf_limits_yaml.write_text(
        "joints:\n  Rotation: [-1.9, 1.9]\n  Jaw: [-0.1, 1.7]\n", encoding="utf-8"
    )


def written(server) -> dict:
    return yaml.safe_load(server.limits.read_text(encoding="utf-8"))["joints"]


def test_calibrated_preset_writes_its_own_limits(server):
    stock(server)
    assert sync(server, {"calibration": {}, "actuators": [ACTUATOR]}) == ""
    assert written(server) == {"Rotation": [-2.14159, 1.85841], "Jaw": [-0.1, 1.7]}


def test_preset_without_calibration_goes_back_to_stock(server):
    stock(server)
    sync(server, {"calibration": {}, "actuators": [ACTUATOR]})
    before = sync(server, {"actuators": [ACTUATOR]})
    assert "Rotation: [-2.14159, 1.85841]" in before
    assert written(server) == {"Rotation": [-1.9, 1.9], "Jaw": [-0.1, 1.7]}


def test_robot_without_stock_limits_is_left_alone(server):
    assert sync(server, {"calibration": {}, "actuators": [ACTUATOR]}) is None
    assert not server.limits.exists()
    assert limits_xacro_args(server.paths) == []


def test_xacro_reads_the_generated_limits_once_there_are_any(server):
    stock(server)
    sync(server, {"actuators": [ACTUATOR]})
    assert limits_xacro_args(server.paths) == [f"joint_limits_file:={server.limits}"]


def test_restore_puts_back_the_previous_limits_or_none(server):
    stock(server)
    first = sync(server, {"actuators": [ACTUATOR]})
    second = sync(server, {"calibration": {}, "actuators": [ACTUATOR]})
    restore_urdf_limits(server.paths, second)
    assert written(server)["Rotation"] == [-1.9, 1.9]
    restore_urdf_limits(server.paths, first)
    assert not server.limits.exists()


def test_so_arm101_stock_limits_are_readable():
    root = Path(__file__).resolve().parents[4] / "so_arm101_urdf"
    hardware = root / "config/hardware"
    if not (hardware / "urdf_limits_stock.yaml").is_file():
        pytest.skip("so_arm101_urdf is not next to this repository")
    _relative, limits = ConfigStore(hardware).read_stock_urdf_limits()
    assert {"Rotation", "Jaw"} <= set(limits)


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


def test_joint_missing_from_the_xacro_is_caught():
    problems = generated_limit_mismatches("<robot/>", {"actuators": [ACTUATOR]})
    assert "not in the generated xacro" in problems[0]
