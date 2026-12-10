# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import ast
from pathlib import Path

import pytest

PACKAGE_DIR = Path(__file__).resolve().parents[1] / "lucy_config_pipeline"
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
CORE_FILES = sorted(
    p
    for p in PACKAGE_DIR.rglob("*.py")
    if "ros" not in p.relative_to(PACKAGE_DIR).parts[:-1]
)


def _imported_modules(path: Path) -> list[tuple[int, str]]:
    modules = []
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            modules.extend((0, alias.name) for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            base = node.module or ""
            modules.append((node.level, base))
            modules.extend(
                (node.level, f"{base}.{alias.name}" if base else alias.name)
                for alias in node.names
            )
    return modules


def _is_ros(root: str) -> bool:
    return root in ROS_ONLY or root.startswith("launch")


def _reaches_ros_edge(level: int, module: str) -> bool:
    parts = module.split(".")
    if level == 0:
        return parts[:2] == ["lucy_config_pipeline", "ros"]
    return parts[0] == "ros"


def test_core_modules_are_found():
    assert CORE_FILES
    assert all("ros" not in p.relative_to(PACKAGE_DIR).parts for p in CORE_FILES)


@pytest.mark.parametrize(
    "path", CORE_FILES, ids=lambda p: str(p.relative_to(PACKAGE_DIR))
)
def test_core_module_imports_no_ros_package(path):
    roots = {m.split(".")[0] for level, m in _imported_modules(path) if level == 0}
    offenders = sorted(r for r in roots if _is_ros(r))
    assert not offenders, f"{path.name} imports ROS packages: {offenders}"


@pytest.mark.parametrize(
    "path", CORE_FILES, ids=lambda p: str(p.relative_to(PACKAGE_DIR))
)
def test_core_module_does_not_import_the_ros_edge(path):
    offenders = sorted(
        m for lvl, m in _imported_modules(path) if _reaches_ros_edge(lvl, m)
    )
    assert not offenders, f"{path.name} imports the ros edge: {offenders}"
