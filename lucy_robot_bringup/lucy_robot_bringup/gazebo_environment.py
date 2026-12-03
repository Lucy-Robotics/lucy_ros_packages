# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch.actions import SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration

HEADLESS_RUNTIME_DIR = "/tmp/runtime-root"
NVIDIA_EGL_VENDOR = "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
NIX_MESA_EGL_VENDOR = "/run/opengl-driver/share/glvnd/egl_vendor.d/50_mesa.json"
NVIDIA_GPU_MODES = ("jetson", "nvidia")
TRUE_VALUES = ("true", "1", "yes")


def is_headless(context) -> bool:
    return LaunchConfiguration("headless").perform(context).lower().strip() in (
        TRUE_VALUES
    )


def gpu_environment(headless: bool, gpu_mode: str, environ: dict) -> dict[str, str]:
    env: dict[str, str] = {}
    nvidia = gpu_mode in NVIDIA_GPU_MODES
    if headless or nvidia:
        env["XDG_RUNTIME_DIR"] = HEADLESS_RUNTIME_DIR
    if nvidia:
        env["__EGL_VENDOR_LIBRARY_FILENAMES"] = NVIDIA_EGL_VENDOR
        env["__GLX_VENDOR_LIBRARY_NAME"] = "nvidia"
    elif os.path.isfile(NIX_MESA_EGL_VENDOR):
        env["__EGL_VENDOR_LIBRARY_FILENAMES"] = NIX_MESA_EGL_VENDOR
    if not environ.get("GZ_IP"):
        env["GZ_IP"] = "127.0.0.1"
    return env


def gpu_environment_actions(context, *args, **kwargs):
    env = gpu_environment(
        is_headless(context),
        os.environ.get("LUCY_GPU_MODE", "").lower(),
        dict(os.environ),
    )
    return [SetEnvironmentVariable(name=k, value=v) for k, v in env.items()]


def package_lib_dir(package: str) -> str:
    try:
        return os.path.join(get_package_prefix(package), "lib")
    except Exception:
        return ""


def gz_plugin_path(
    robot_package: str, plugin_dirs: tuple[str, ...], current: str
) -> str:
    robot_prefix = Path(package_lib_dir(robot_package)).parent
    robot_dirs = [str(robot_prefix / d) for d in plugin_dirs]
    parts = [current, package_lib_dir("gz_ros2_control"), *robot_dirs]
    return os.pathsep.join(p for p in parts if p)
