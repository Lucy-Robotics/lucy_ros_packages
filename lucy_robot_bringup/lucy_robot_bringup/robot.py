# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import get_packages_with_prefixes
from lucy_config_generator.robot_manifest import manifest_file

PREFERRED_ROBOT_PACKAGE = "inmoov_urdf"


def robot_source_root(package: str, share_dir: Path) -> Path:
    cwd_candidate = Path.cwd() / "src" / package
    if cwd_candidate.is_dir():
        return cwd_candidate
    for parent in share_dir.parents:
        if parent.name == "install":
            src_candidate = parent.parent / "src" / package
            if src_candidate.is_dir():
                return src_candidate
    return share_dir


def robot_root(package: str) -> Path:
    return robot_source_root(package, Path(get_package_share_directory(package)))


def is_robot_share(share: Path) -> bool:
    return manifest_file(share) is not None and (share / "description").is_dir()


def discover_robot_packages() -> list[str]:
    return sorted(
        package
        for package, prefix in get_packages_with_prefixes().items()
        if is_robot_share(Path(prefix) / "share" / package)
    )


def default_robot_package() -> str:
    packages = discover_robot_packages()
    if len(packages) == 1:
        return packages[0]
    if PREFERRED_ROBOT_PACKAGE in packages:
        return PREFERRED_ROBOT_PACKAGE
    return packages[0] if packages else ""
