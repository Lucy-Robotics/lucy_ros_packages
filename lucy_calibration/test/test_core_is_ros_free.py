# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import ast
from pathlib import Path

import pytest

PACKAGE_DIR = Path(__file__).resolve().parents[1] / "lucy_calibration"
ROS_ONLY = {
    "rclpy",
    "lucy_msgs",
    "std_msgs",
    "rcl_interfaces",
    "control_msgs",
    "ament_index_python",
    "launch",
    "launch_ros",
}
PIPELINE = {"src", "lucy_config_pipeline"}
CORE_FILES = sorted(
    p
    for p in PACKAGE_DIR.rglob("*.py")
    if "ros" not in p.relative_to(PACKAGE_DIR).parts[:-1]
)


def _imported_roots(path: Path) -> set[str]:
    roots = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            roots.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            roots.add(node.module.split(".")[0])
    return roots


def _is_ros(root: str) -> bool:
    return root in ROS_ONLY or root.startswith("launch_")


def test_core_modules_are_found():
    assert CORE_FILES
    assert all("ros" not in p.relative_to(PACKAGE_DIR).parts for p in CORE_FILES)


@pytest.mark.parametrize(
    "path", CORE_FILES, ids=lambda p: str(p.relative_to(PACKAGE_DIR))
)
def test_core_module_imports_no_ros_package(path):
    offenders = sorted(r for r in _imported_roots(path) if _is_ros(r))
    assert not offenders, f"{path.name} imports ROS packages: {offenders}"


@pytest.mark.parametrize(
    "path", CORE_FILES, ids=lambda p: str(p.relative_to(PACKAGE_DIR))
)
def test_core_module_does_not_import_the_pipeline(path):
    offenders = sorted(_imported_roots(path) & PIPELINE)
    assert not offenders, f"{path.name} imports the pipeline: {offenders}"
