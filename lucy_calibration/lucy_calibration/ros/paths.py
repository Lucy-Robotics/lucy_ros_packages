# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def infer_robot_source_root(robot_package: str, share_dir: Path) -> Path:
    cwd_candidate = Path.cwd() / "src" / robot_package
    if cwd_candidate.is_dir():
        return cwd_candidate

    for p in share_dir.parents:
        if p.name == "install":
            src_candidate = p.parent / "src" / robot_package
            if src_candidate.is_dir():
                return src_candidate
    return share_dir


def resolve_robot_root(robot_package: str) -> Path:
    share_dir = Path(get_package_share_directory(robot_package))
    return infer_robot_source_root(robot_package, share_dir)
