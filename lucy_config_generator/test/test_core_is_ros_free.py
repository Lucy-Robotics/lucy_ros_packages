# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import ast
from pathlib import Path

import pytest

PACKAGE_DIR = Path(__file__).resolve().parents[1] / "lucy_config_generator"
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
MODULES = sorted(PACKAGE_DIR.rglob("*.py"))


def _imported_roots(path: Path) -> set[str]:
    roots = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            roots.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            roots.add(node.module.split(".")[0])
    return roots


def _is_ros(root: str) -> bool:
    return root in ROS_ONLY or root.startswith("launch")


def test_generator_modules_are_found():
    assert MODULES


@pytest.mark.parametrize("path", MODULES, ids=lambda p: str(p.relative_to(PACKAGE_DIR)))
def test_generator_module_imports_no_ros_package(path):
    offenders = sorted(r for r in _imported_roots(path) if _is_ros(r))
    assert not offenders, f"{path.name} imports ROS packages: {offenders}"
