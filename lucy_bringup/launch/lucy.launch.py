#!/usr/bin/env python3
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

"""
Single entry bringup for Lucy: web panel APIs, ros2_control stack, optional RViz / Gazebo.

Always starts ``web_ros_api`` (rosbridge + lucy_config_pipeline). Invalid argument
combinations raise a ``RuntimeError`` naming the fix before anything starts.

Arguments:
---------
- ``mode`` (default ``mock``): ``mock`` runs ros2_control on mock hardware (no robot,
  no simulator); ``sim`` runs the robot package in Gazebo through
  ``lucy_robot_bringup``; ``real`` drives the physical robot through the host firmware
  its robot package names with ``bridge:`` in
  ``config/robot.yaml`` (fork the package to drive it another way): ``linux``
  drives USB-serial Feetech servos from the host (``lucy_embedded_firmware_linux``, one per
  ros2_control node); ``mcu_bridge`` relays to the microcontroller boards of the active
  hardware YAML (``lucy_embedded_firmware_mcu_bridge``, one per board).
  ``lucy_control_supervisor`` starts them with ``ros2 run`` and restarts them with the stack.
- ``rviz`` (default ``false``): RViz2 with the robot package's config (sim time in ``sim``).
- ``headless`` (default ``false``, ``mode:=sim`` only): server-only gz-sim with EGL
  rendering, so camera sensors keep producing frames without an X server.
- ``domain_id`` (default ``$ROS_DOMAIN_ID``, else ``0``): ROS_DOMAIN_ID (0-101) of every
  process this launch starts. Run tools beside it (rqt, ``ros2 topic``, lucy-cli) with
  the same ``ROS_DOMAIN_ID`` to see the graph. One domain per robot on a shared network.
- ``robot_package``, ``config_dir``, ``urdf_path``, ``base_path``, ``controllers_yaml``:
  robot selection and path overrides (empty = robot package defaults).

Examples::

    ros2 launch lucy_bringup lucy.launch.py rviz:=true
    ros2 launch lucy_bringup lucy.launch.py mode:=sim headless:=true
    ros2 launch lucy_bringup lucy.launch.py mode:=real robot_package:=so_arm101_urdf
    ros2 launch lucy_bringup lucy.launch.py mode:=real robot_package:=inmoov_urdf domain_id:=3

"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.actions import SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.substitutions import EnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from lucy_config_generator.ensure import ensure_generated
from lucy_config_generator.robot_manifest import load_robot_manifest
from lucy_config_generator.seeding import prepare_config_dir
from lucy_config_generator.stack_inputs import StackInputs
from lucy_robot_bringup.robot import default_robot_package
from lucy_robot_bringup.robot import robot_root

MODES = ("mock", "sim", "real")
BRIDGES = ("linux", "mcu_bridge")
# Highest ROS_DOMAIN_ID that stays clear of ephemeral ports on every platform.
MAX_DOMAIN_ID = 101
_TRUE = ("true", "1", "yes")
_FALSE = ("false", "0", "no")


def _robot_root(robot_package: str) -> Path:
    return robot_root(robot_package)


def _resolve_robot_paths(context):
    """
    Fill urdf_path / base_path / controllers_yaml from the selected robot_package.

    Reads ``config/robot.yaml`` in the robot package: ``urdf`` for mock and real,
    ``gazebo_urdf`` for sim, both resolved against the package root.

    Explicit ``urdf_path`` / ``base_path`` / ``controllers_yaml`` overrides
    (non-empty) are left untouched.
    """
    robot_package = LaunchConfiguration("robot_package").perform(context).strip()
    if not robot_package:
        # _validate_lucy_launch already raised; nothing to resolve.
        return []
    package_root = _robot_root(robot_package)
    manifest = load_robot_manifest(package_root)
    sim = LaunchConfiguration("mode").perform(context) == "sim"
    urdf_path = manifest.gazebo_urdf if sim else manifest.urdf
    base_path = manifest.base_path

    config_dir = prepare_config_dir(
        robot_package,
        package_root,
        LaunchConfiguration("config_dir").perform(context),
    )
    inputs = StackInputs.generated(ensure_generated(config_dir, package_root))

    defaults = {
        "urdf_path": str(urdf_path),
        # Goes into a file:// URI in the xacro, so it must be posix.
        "base_path": base_path.as_posix(),
        "controllers_yaml": str(inputs.controllers_yaml),
    }
    actions = [
        SetLaunchConfiguration("config_dir", str(config_dir)),
        SetLaunchConfiguration(
            "generated_xacro_args",
            "".join(f" {arg}" for arg in inputs.xacro_mappings()),
        ),
    ]
    for key, default_value in defaults.items():
        if not LaunchConfiguration(key).perform(context).strip():
            actions.append(SetLaunchConfiguration(key, default_value))
    return actions


def _flag(context, name: str) -> bool:
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value in _TRUE:
        return True
    if value in _FALSE:
        return False
    raise RuntimeError(f"lucy.launch.py: {name}:={value!r} must be true or false.")


def launch_settings(context) -> dict:
    """
    Read and check the launch settings against mode.

    headless, domain_id and robot_package are checked against mode, and mode:=real
    reads the bridge its robot package names. ``mode`` itself is checked by its
    DeclareLaunchArgument choices.
    """
    mode = LaunchConfiguration("mode").perform(context)
    bridge_arg = LaunchConfiguration("bridge", default="").perform(context).strip()
    domain_id = LaunchConfiguration("domain_id").perform(context).strip()
    robot_package = LaunchConfiguration("robot_package").perform(context).strip()

    if bridge_arg:
        raise RuntimeError(
            f"lucy.launch.py: bridge:={bridge_arg} is no longer an argument: the robot "
            "package names its bridge in config/robot.yaml. Drop bridge:=."
        )
    if _flag(context, "headless") and mode != "sim":
        raise RuntimeError(
            f"lucy.launch.py: headless:=true only applies to mode:=sim (got mode:={mode})."
        )
    if not domain_id.isdigit() or int(domain_id) > MAX_DOMAIN_ID:
        raise RuntimeError(
            f"lucy.launch.py: domain_id:={domain_id!r} must be an integer "
            f"from 0 to {MAX_DOMAIN_ID}."
        )
    if not robot_package:
        raise RuntimeError(
            "lucy.launch.py: no robot-description package found in the workspace "
            "(expected one with config/robot.yaml + description/, e.g. "
            "inmoov_urdf). Clone/build a robot package, or pass one "
            "explicitly with robot_package:=<pkg>."
        )
    bridge = ""
    if mode == "real":
        bridge = load_robot_manifest(_robot_root(robot_package)).bridge
        if bridge not in BRIDGES:
            raise RuntimeError(
                f"lucy.launch.py: mode:=real needs {robot_package}/config/"
                "robot.yaml to name its bridge: linux (USB-serial servos "
                "driven from this host) or mcu_bridge (microcontroller boards)"
                + (f", not {bridge!r}." if bridge else ".")
            )
    return {
        "mode": mode,
        "bridge": bridge,
        "domain_id": str(int(domain_id)),
        "robot_package": robot_package,
    }


def _apply_launch_settings(context):
    """
    Validate the arguments, then derive what the rest of the launch reads.

    Internal configurations: ``use_gazebo`` / ``use_mock_hardware``.
    Environment, set before any process starts so every child inherits it:
    ``ROS_DOMAIN_ID``, and ``LUCY_BRIDGE`` for lucy_control_supervisor (it starts the
    bridge firmwares).
    """
    settings = launch_settings(context)
    mode = settings["mode"]
    bridge = settings["bridge"] or "none"
    return [
        SetLaunchConfiguration("use_gazebo", "true" if mode == "sim" else "false"),
        SetLaunchConfiguration(
            "use_mock_hardware", "true" if mode == "mock" else "false"
        ),
        SetEnvironmentVariable("ROS_DOMAIN_ID", settings["domain_id"]),
        SetEnvironmentVariable("LUCY_BRIDGE", settings["bridge"]),
        LogInfo(
            msg=(
                f"lucy.launch: robot_package={settings['robot_package']} mode={mode} "
                f"bridge={bridge} ROS_DOMAIN_ID={settings['domain_id']}"
            )
        ),
    ]


def generate_launch_description():
    """Generate launch description for Lucy robot system."""
    mode_arg = DeclareLaunchArgument(
        "mode",
        default_value="mock",
        choices=list(MODES),
        description=(
            "mock: mock hardware (no robot, no simulator); sim: Gazebo; "
            "real: physical robot through the bridge its robot package names"
        ),
    )

    domain_id_arg = DeclareLaunchArgument(
        "domain_id",
        default_value=EnvironmentVariable("ROS_DOMAIN_ID", default_value="0"),
        description=(
            f"ROS_DOMAIN_ID (0-{MAX_DOMAIN_ID}) for every process of this launch. "
            "Tools run beside it need the same ROS_DOMAIN_ID"
        ),
    )

    robot_package_arg = DeclareLaunchArgument(
        "robot_package",
        default_value=default_robot_package(),
        description=(
            "Robot package declared by config/robot.yaml, launched through "
            "lucy_robot_bringup. "
            "Defaults to the only installed robot package when just one is present, "
            "else inmoov_urdf."
        ),
    )

    config_dir_arg = DeclareLaunchArgument(
        "config_dir",
        default_value="",
        description=(
            "Hardware config directory (presets, active preset, calibration). Empty -> "
            "$LUCY_CONFIG_DIR, else ${LUCY_DATA_DIR:-${XDG_DATA_HOME:-~/.local/share}/lucy}"
            "/robots/<robot_package>/hardware, seeded from the package's default preset. "
            "Generated files go to ../generated next to it"
        ),
    )

    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="false",
        description="If true: RViz with the robot package config (sim time in mode:=sim)",
    )

    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description=(
            "mode:=sim only. Server-only gz-sim with EGL rendering "
            "(-s -r --headless-rendering); cameras still work without an X server."
        ),
    )

    urdf_path_arg = DeclareLaunchArgument(
        "urdf_path",
        default_value="",
        description=(
            "Top-level robot xacro. Empty -> value from "
            "<robot_package>/config/robot.yaml: urdf, or gazebo_urdf in sim mode"
        ),
    )
    base_path_arg = DeclareLaunchArgument(
        "base_path",
        default_value="",
        description="xacro base_path. Empty -> <robot_package>/description",
    )
    urdf_path = LaunchConfiguration("urdf_path")
    base_path = LaunchConfiguration("base_path")
    controllers_yaml_arg = DeclareLaunchArgument(
        "controllers_yaml",
        default_value="",
        description=(
            "controllers.yaml path. Empty -> the one generated from config_dir "
            "in ~/.cache/lucy"
        ),
    )

    apply_settings = OpaqueFunction(function=_apply_launch_settings)
    resolve_robot_paths = OpaqueFunction(function=_resolve_robot_paths)

    web_ros_api_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("lucy_bringup"),
                        "launch",
                        "web_ros_api.launch.py",
                    ]
                )
            ]
        ),
        launch_arguments=[
            ("robot_package", LaunchConfiguration("robot_package")),
            ("config_dir", LaunchConfiguration("config_dir")),
            ("mode", LaunchConfiguration("mode")),
        ],
    )

    controllers_yaml = LaunchConfiguration("controllers_yaml")

    # Set by _apply_launch_settings from mode:=.
    use_gazebo = LaunchConfiguration("use_gazebo")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")

    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                urdf_path,
                " base_path:=",
                base_path,
                " use_gazebo_sim:=",
                use_gazebo,
                " use_mock_hardware:=",
                use_mock_hardware,
                " controller_config:=",
                controllers_yaml,
                LaunchConfiguration("generated_xacro_args", default=""),
            ]
        ),
        value_type=str,
    )
    robot_description_dict = {"robot_description": robot_description}

    robot_state_publisher = Node(
        condition=IfCondition(use_gazebo),
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description_dict,
            {"use_sim_time": use_gazebo},
        ],
    )

    rviz = GroupAction(
        condition=IfCondition(LaunchConfiguration("rviz")),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [
                        PathJoinSubstitution(
                            [
                                FindPackageShare("lucy_robot_bringup"),
                                "launch",
                                "rviz.launch.py",
                            ]
                        )
                    ]
                ),
                launch_arguments=[
                    ("robot_package", LaunchConfiguration("robot_package")),
                    ("use_sim_time", use_gazebo),
                ],
            ),
        ],
    )

    gazebo = GroupAction(
        condition=IfCondition(use_gazebo),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [
                        PathJoinSubstitution(
                            [
                                FindPackageShare("lucy_robot_bringup"),
                                "launch",
                                "gazebo.launch.py",
                            ]
                        )
                    ]
                ),
                launch_arguments=[
                    ("robot_package", LaunchConfiguration("robot_package")),
                    ("config_dir", LaunchConfiguration("config_dir")),
                    ("urdf_path", LaunchConfiguration("urdf_path")),
                    ("base_path", LaunchConfiguration("base_path")),
                    ("controllers_yaml", controllers_yaml),
                    ("headless", LaunchConfiguration("headless")),
                ],
            ),
        ],
    )

    ros2_control_launch = GroupAction(
        condition=UnlessCondition(use_gazebo),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [
                        PathJoinSubstitution(
                            [
                                FindPackageShare("lucy_robot_bringup"),
                                "launch",
                                "control.launch.py",
                            ]
                        )
                    ]
                ),
                launch_arguments=[
                    ("robot_package", LaunchConfiguration("robot_package")),
                    ("config_dir", LaunchConfiguration("config_dir")),
                    ("urdf_path", LaunchConfiguration("urdf_path")),
                    ("base_path", LaunchConfiguration("base_path")),
                    ("controllers_yaml", controllers_yaml),
                    ("use_mock_hardware", use_mock_hardware),
                ],
            ),
        ],
    )

    return LaunchDescription(
        [
            mode_arg,
            domain_id_arg,
            robot_package_arg,
            config_dir_arg,
            rviz_arg,
            headless_arg,
            urdf_path_arg,
            base_path_arg,
            controllers_yaml_arg,
            # First: validates, then sets ROS_DOMAIN_ID / LUCY_BRIDGE before any process.
            apply_settings,
            resolve_robot_paths,
            SetEnvironmentVariable(
                "LUCY_CONFIG_DIR", LaunchConfiguration("config_dir")
            ),
            LogInfo(msg="========================================"),
            LogInfo(msg="Starting lucy_bringup lucy.launch.py"),
            LogInfo(msg="========================================"),
            web_ros_api_launch,
            robot_state_publisher,
            ros2_control_launch,
            rviz,
            gazebo,
            LogInfo(msg="========================================"),
        ]
    )
