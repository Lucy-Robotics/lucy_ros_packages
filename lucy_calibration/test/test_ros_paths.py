# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import pytest

pytest.importorskip("ament_index_python")

from lucy_calibration.ros import paths  # noqa: E402,I100


@pytest.fixture
def workspace(tmp_path, monkeypatch):
    robot = tmp_path / "ws" / "src" / "arm_urdf"
    robot.mkdir(parents=True)
    share = tmp_path / "ws" / "install" / "arm_urdf" / "share" / "arm_urdf"
    share.mkdir(parents=True)
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(paths, "get_package_share_directory", lambda name: str(share))
    return robot, share


def test_robot_root_is_the_source_package_next_to_the_install_tree(workspace):
    robot, _share = workspace
    assert paths.resolve_robot_root("arm_urdf") == robot


def test_robot_root_prefers_the_package_under_the_current_directory(
    tmp_path, workspace
):
    local = tmp_path / "src" / "arm_urdf"
    local.mkdir(parents=True)
    assert paths.resolve_robot_root("arm_urdf") == local


def test_robot_root_falls_back_to_the_share_dir_without_a_source_tree(
    tmp_path, monkeypatch
):
    share = tmp_path / "opt" / "share" / "arm_urdf"
    share.mkdir(parents=True)
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(paths, "get_package_share_directory", lambda name: str(share))
    assert paths.resolve_robot_root("arm_urdf") == share
