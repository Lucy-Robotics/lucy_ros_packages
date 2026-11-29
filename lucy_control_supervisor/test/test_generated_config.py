from pathlib import Path
from types import SimpleNamespace

from lucy_control_supervisor.supervisor_node import ControlSupervisorNode
import pytest


def _node(tmp_path: Path, config_dir: str):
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
    }
    return SimpleNamespace(
        get_parameter=lambda name: SimpleNamespace(value=params[name])
    )


@pytest.fixture
def hardware(tmp_path, monkeypatch):
    monkeypatch.delenv("LUCY_CONFIG_DIR", raising=False)
    config_dir = tmp_path / "data" / "hardware"
    config_dir.mkdir(parents=True)
    (config_dir / "active.yaml").write_text(
        "generated_files:\n  ros2_control_xacro: arm_ros2_control.xacro\n",
        encoding="utf-8",
    )
    return config_dir


def test_package_files_until_anything_is_generated(tmp_path, hardware):
    cfg = ControlSupervisorNode._cfg(_node(tmp_path, str(hardware)))
    assert cfg.controllers_yaml == tmp_path / "package" / "controllers.yaml"
    assert cfg.ros2_control_file == "robot_ros2_control.xacro"
    assert cfg.generated_xacro_args == ()
    assert cfg.config_dir == hardware


def test_generated_files_replace_the_package_ones(tmp_path, hardware):
    generated = hardware.parent / "generated"
    generated.mkdir()
    for name in ("arm_ros2_control.xacro", "controllers.yaml", "joint_limits.yaml"):
        (generated / name).write_text("x\n", encoding="utf-8")
    cfg = ControlSupervisorNode._cfg(_node(tmp_path, str(hardware)))
    assert cfg.controllers_yaml == generated / "controllers.yaml"
    assert cfg.ros2_control_file == "arm_ros2_control.xacro"
    assert cfg.generated_xacro_args == (
        f"ros2_control_dir:={generated}",
        f"joint_limits_file:={generated / 'joint_limits.yaml'}",
    )


def test_config_dir_falls_back_to_the_environment(tmp_path, hardware, monkeypatch):
    monkeypatch.setenv("LUCY_CONFIG_DIR", str(hardware))
    assert ControlSupervisorNode._cfg(_node(tmp_path, "")).config_dir == hardware


def test_no_config_dir_keeps_the_package_files(tmp_path, hardware):
    cfg = ControlSupervisorNode._cfg(_node(tmp_path, ""))
    assert cfg.config_dir is None
    assert cfg.generated_xacro_args == ()
