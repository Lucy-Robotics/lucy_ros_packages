# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from pathlib import Path
import shutil

from lucy_config_generator.definition import seeded_text
from lucy_config_generator.physical_limits import PHYSICAL_LIMIT_KEYS
from lucy_control_supervisor.calibration_status import uncalibrated_actuators
from lucy_control_supervisor.stack_params import StackParams
import pytest
import yaml

FIXTURES = (
    Path(__file__).resolve().parents[2] / "lucy_config_generator" / "test" / "fixtures"
)


def definition(calibrated: bool, rate: int = 100) -> str:
    data = yaml.safe_load((FIXTURES / "test_mapping.yaml").read_text(encoding="utf-8"))
    for actuator in data["actuators"]:
        if not calibrated:
            for key in PHYSICAL_LIMIT_KEYS:
                actuator.pop(key, None)
    data["update_rate"] = rate
    return yaml.safe_dump(data, sort_keys=False)


class Params(StackParams):

    def __init__(self, config_dir: Path, package_root: Path):
        values = {
            "urdf_path": "robot.urdf.xacro",
            "base_path": "base",
            "controllers_yaml": "controllers.yaml",
            "use_gazebo_sim": False,
            "use_mock_hardware": False,
            "gazebo_only": False,
            "ros2_control_file": "",
            "config_dir": str(config_dir),
            "package_root": str(package_root),
            "bridge_when_uncalibrated": False,
        }
        self.get_parameter = lambda name: type("P", (), {"value": values[name]})


@pytest.fixture
def robot(tmp_path, monkeypatch):
    monkeypatch.setenv("LUCY_CACHE_DIR", str(tmp_path / "cache"))
    root = tmp_path / "pkg"
    (root / "description" / "urdf").mkdir(parents=True)
    shutil.copy(
        FIXTURES / "test_robot.urdf.xacro",
        root / "description" / "urdf" / "robot.urdf.xacro",
    )
    (root / "config").mkdir()
    config_dir = tmp_path / "hardware"
    config_dir.mkdir()
    return config_dir, root


def write_definition(root: Path, text: str) -> None:
    (root / "config" / "robot_definition.yaml").write_text(text, encoding="utf-8")


def test_a_fresh_install_is_uncalibrated_per_the_definition(robot):
    config_dir, root = robot
    write_definition(root, definition(calibrated=False))
    cfg, missing = Params(config_dir, root)._load_cfg()
    assert missing != []
    assert cfg.source_yaml is not None and cfg.source_yaml.is_file()
    assert cfg.hardware_yaml == cfg.source_yaml
    assert not (config_dir / "active.yaml").exists()
    assert uncalibrated_actuators(cfg.source_yaml) == missing


def test_a_stale_active_yaml_does_not_hide_the_definition_limits(robot):
    config_dir, root = robot
    write_definition(root, definition(calibrated=True))
    stale = seeded_text("pkg", definition(calibrated=True, rate=50))
    (config_dir / "active.yaml").write_text(stale, encoding="utf-8")
    write_definition(root, definition(calibrated=False))
    cfg, missing = Params(config_dir, root)._load_cfg()
    assert missing != []
    assert cfg.source_yaml != config_dir / "active.yaml"
    assert (config_dir / "active.yaml").read_text(encoding="utf-8") == stale
