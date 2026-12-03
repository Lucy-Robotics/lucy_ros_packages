from pathlib import Path

from launch.actions import TimerAction
from lucy_robot_bringup import gazebo_environment
from lucy_robot_bringup import gazebo_spawners
from lucy_robot_bringup.gazebo_cameras import camera_compressor
from lucy_robot_bringup.gazebo_cameras import compressor_name
from lucy_robot_bringup.gazebo_cameras import sim_camera_topics
from lucy_robot_bringup.gazebo_world import gz_args


def test_headless_gpu_env_uses_runtime_dir_and_local_gz_ip():
    env = gazebo_environment.gpu_environment(True, "", {})
    assert env["XDG_RUNTIME_DIR"] == gazebo_environment.HEADLESS_RUNTIME_DIR
    assert env["GZ_IP"] == "127.0.0.1"


def test_nvidia_gpu_env_selects_nvidia_vendor_and_keeps_gz_ip():
    env = gazebo_environment.gpu_environment(False, "nvidia", {"GZ_IP": "10.0.0.2"})
    assert env["__GLX_VENDOR_LIBRARY_NAME"] == "nvidia"
    assert "GZ_IP" not in env


def test_plugin_path_appends_robot_plugin_dirs_under_package_prefix(monkeypatch):
    libs = {"gz_ros2_control": "/opt/ros/lib", "demo": "/ws/install/demo/lib"}
    monkeypatch.setattr(gazebo_environment, "package_lib_dir", lambda p: libs[p])
    path = gazebo_environment.gz_plugin_path("demo", ("lib/mock_sensor",), "/x")
    assert path.split(":") == [
        "/x",
        "/opt/ros/lib",
        "/ws/install/demo/lib/mock_sensor",
    ]


def test_sim_cameras_keep_linked_and_bridged_external_ones(tmp_path):
    active = tmp_path / "active.yaml"
    active.write_text(
        "cameras:\n"
        "  - {topic: /a, compressed_topic: /a/c, link: head}\n"
        "  - {topic: /b, compressed_topic: /b/c, external: true}\n"
        "  - {topic: /d, compressed_topic: /d/c, external: true, sim_gz_topic: /g}\n"
        "  - {topic: /e, link: head}\n"
    )
    assert sim_camera_topics(active) == [("/a", "/a/c"), ("/d", "/d/c")]


def test_sim_cameras_empty_when_active_yaml_missing(tmp_path):
    assert sim_camera_topics(tmp_path / "active.yaml") == []


def test_compressor_name_is_a_valid_node_name():
    assert compressor_name("/head/image/compressed") == (
        "camera_compressor_head_image_compressed"
    )


def test_humble_compressor_passes_transports_as_arguments():
    node = camera_compressor("humble", "/a", "/a/c")
    assert "raw" in [str(a) for a in node._Node__arguments]


def test_gz_args_per_platform():
    world = Path("/w.sdf")
    assert gz_args(world, True, False) == "-s -r --headless-rendering /w.sdf"
    assert gz_args(world, False, True) == "-s -r /w.sdf"
    assert gz_args(world, False, False) == "-r /w.sdf"


def test_controller_spawners_are_staggered(monkeypatch):
    monkeypatch.setattr(
        gazebo_spawners, "controllers_to_spawn", lambda _: ["jsb", "arm", "hand"]
    )
    spawners = gazebo_spawners.controller_spawners(Path("c.yaml"))
    assert not isinstance(spawners[0], TimerAction)
    assert [float(s.period) for s in spawners[1:]] == [2.0, 4.0]
