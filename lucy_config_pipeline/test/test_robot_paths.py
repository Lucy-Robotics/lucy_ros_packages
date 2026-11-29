from pathlib import Path

from lucy_config_generator.robot_paths import robot_description_paths


def test_control_launch_yaml_overrides_urdf(tmp_path: Path):
    (tmp_path / "config").mkdir()
    (tmp_path / "config" / "control.launch.yaml").write_text(
        "urdf_path: description/urdf/so_arm101.urdf.xacro\nbase_path: description\n",
        encoding="utf-8",
    )
    urdf, base = robot_description_paths(tmp_path)
    assert urdf.name == "so_arm101.urdf.xacro"
    assert base.name == "description"


def test_defaults_without_control_launch_yaml(tmp_path: Path):
    urdf, base = robot_description_paths(tmp_path)
    assert urdf.as_posix().endswith("robot.urdf.xacro")
    assert base.name == "description"
