import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from lucy_config_generator.generated_files import generated_files
from lucy_robot_bringup import selection
import pytest

LAUNCH_DIR = Path(__file__).resolve().parents[1] / "launch"


def _load(name: str):
    spec = importlib.util.spec_from_file_location(name, LAUNCH_DIR / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _run(name: str, **arguments) -> list:
    description = _load(name).generate_launch_description()
    context = LaunchContext()
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            value = arguments.get(entity.name, entity.default_value)
            context.launch_configurations[entity.name] = (
                value
                if isinstance(value, str)
                else "".join(s.perform(context) for s in value)
            )
    actions = []
    for entity in description.entities:
        if isinstance(entity, OpaqueFunction):
            actions += entity.execute(context) or []
    return actions


@pytest.fixture
def selected(demo_robot, tmp_path, monkeypatch):
    config_dir = tmp_path / "config"
    monkeypatch.setattr(selection, "robot_root", lambda _: demo_robot.root)
    monkeypatch.setattr(selection, "prepare_config_dir", lambda *a: config_dir)
    return demo_robot, config_dir


def test_control_forwards_manifest_hardware_entry_to_supervisor(selected):
    robot, config_dir = selected
    (include,) = _run("control.launch.py", robot_package="demo_robot")
    assert isinstance(include, IncludeLaunchDescription)
    arguments = dict(include.launch_arguments)
    assert arguments["urdf_path"] == str(robot.manifest.urdf)
    assert arguments["bridge_when_uncalibrated"] == "true"
    assert arguments["controllers_yaml"] == str(
        generated_files(config_dir).controllers_yaml
    )


def test_control_keeps_an_explicit_urdf_override(selected):
    (include,) = _run(
        "control.launch.py", robot_package="demo_robot", urdf_path="/x.xacro"
    )
    assert dict(include.launch_arguments)["urdf_path"] == "/x.xacro"


def test_rviz_uses_manifest_config(selected):
    robot, _ = selected
    (node,) = _run("rviz_standalone.launch.py", robot_package="demo_robot")
    assert node._Node__arguments == [
        "--display-config",
        str(robot.manifest.rviz_config),
    ]


def test_missing_robot_package_raises_a_clear_error(selected):
    with pytest.raises(RuntimeError, match="robot_package"):
        _run("rviz.launch.py", robot_package="")


def test_joint_preview_starts_state_publisher_and_rviz(selected):
    actions = _run("joint_preview.launch.py", robot_package="demo_robot")
    assert [a.node_executable for a in actions] == ["robot_state_publisher", "rviz2"]
