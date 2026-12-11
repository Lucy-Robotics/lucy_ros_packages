from pathlib import Path
from types import SimpleNamespace

from lucy_config_generator.data_dir import generated_dir_for
from lucy_control_supervisor.calibration_status import uncalibrated_actuators
from lucy_control_supervisor.supervisor_node import ControlSupervisorNode
import pytest


def _node(tmp_path: Path, config_dir: str, package_root: str = ""):
    package = tmp_path / "package"
    params = {
        "urdf_path": str(package / "robot.urdf.xacro"),
        "base_path": str(package),
        "controllers_yaml": str(package / "controllers.yaml"),
        "use_gazebo_sim": False,
        "use_mock_hardware": True,
        "gazebo_only": False,
        "ros2_control_file": "robot_ros2_control.xacro",
        "config_dir": config_dir,
        "package_root": package_root,
        "bridge_when_uncalibrated": False,
    }
    return SimpleNamespace(
        get_parameter=lambda name: SimpleNamespace(value=params[name])
    )


@pytest.fixture
def hardware(tmp_path, monkeypatch):
    monkeypatch.delenv("LUCY_CONFIG_DIR", raising=False)
    monkeypatch.setenv("LUCY_CACHE_DIR", str(tmp_path / "cache"))
    config_dir = tmp_path / "data" / "hardware"
    config_dir.mkdir(parents=True)
    (config_dir / "active.yaml").write_text(
        "generated_files:\n  ros2_control_xacro: arm_ros2_control.xacro\n",
        encoding="utf-8",
    )
    return config_dir


def test_a_config_dir_runs_the_stack_on_the_cache(tmp_path, hardware):
    generated = generated_dir_for(hardware)
    generated.mkdir(parents=True)
    (generated / "joint_limits.yaml").write_text("x\n", encoding="utf-8")
    cfg = ControlSupervisorNode._cfg(_node(tmp_path, str(hardware)))
    assert cfg.config_dir == hardware
    assert cfg.controllers_yaml == generated / "controllers.yaml"
    assert cfg.ros2_control_file == "arm_ros2_control.xacro"
    assert cfg.generated_xacro_args == (
        f"ros2_control_dir:={generated}",
        f"joint_limits_file:={generated / 'joint_limits.yaml'}",
    )


def test_the_cache_is_refreshed_when_the_package_is_known(
    tmp_path, hardware, monkeypatch
):
    calls = []
    monkeypatch.setattr(
        "lucy_control_supervisor.stack_params.ensure_generated",
        lambda config_dir, root: calls.append((config_dir, root))
        or SimpleNamespace(source_yaml=None),
    )
    ControlSupervisorNode._cfg(_node(tmp_path, str(hardware)))
    assert calls == []
    ControlSupervisorNode._cfg(_node(tmp_path, str(hardware), str(tmp_path / "pkg")))
    assert calls == [(hardware, tmp_path / "pkg")]


def test_config_dir_falls_back_to_the_environment(tmp_path, hardware, monkeypatch):
    monkeypatch.setenv("LUCY_CONFIG_DIR", str(hardware))
    assert ControlSupervisorNode._cfg(_node(tmp_path, "")).config_dir == hardware


def test_no_config_dir_keeps_the_package_files(tmp_path, hardware):
    cfg = ControlSupervisorNode._cfg(_node(tmp_path, ""))
    assert cfg.config_dir is None
    assert cfg.controllers_yaml == tmp_path / "package" / "controllers.yaml"
    assert cfg.generated_xacro_args == ()


def test_uncalibrated_actuators_are_read_from_the_given_file(tmp_path, hardware):
    active = hardware / "active.yaml"
    active.write_text(
        "actuators:\n"
        "  - {id: a, offset: 0, limit_min: -1, limit_max: 1, default: 0}\n"
        "  - {id: b}\n"
        "  - {id: c, enabled: false}\n",
        encoding="utf-8",
    )
    assert uncalibrated_actuators(active) == ["b"]
    assert uncalibrated_actuators(None) == []
