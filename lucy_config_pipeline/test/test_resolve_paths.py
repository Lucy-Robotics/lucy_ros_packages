# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import pytest

pytest.importorskip("rclpy")

from lucy_config_pipeline.ros import main  # noqa: E402,I100


@pytest.fixture
def workspace(tmp_path, monkeypatch):
    robot = tmp_path / "ws" / "src" / "arm_urdf"
    (robot / "config").mkdir(parents=True)
    (robot / "config" / "robot_definition.yaml").write_text(
        "robot_name: arm\n", encoding="utf-8"
    )
    share = tmp_path / "ws" / "install" / "arm_urdf" / "share" / "arm_urdf"
    share.mkdir(parents=True)
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(main, "get_package_share_directory", lambda name: str(share))
    monkeypatch.delenv("LUCY_CONFIG_DIR", raising=False)
    return robot


def test_pipeline_paths_use_the_seeded_user_config_dir(tmp_path, workspace):
    config_dir = tmp_path / "user" / "hardware"
    paths = main._resolve_paths("arm_urdf", str(config_dir))
    assert paths.config_dir == config_dir
    assert (config_dir / "active.yaml").is_file()
    assert paths.robot_root == workspace
    assert paths.workspace_src == tmp_path / "ws" / "src"
    assert paths.urdf_xacro.name == "robot.urdf.xacro"
    assert paths.defaults_dir == workspace / "config" / "hardware"


def test_robot_outside_a_workspace_is_refused(tmp_path):
    with pytest.raises(RuntimeError, match="cannot infer workspace src"):
        main._find_workspace_src(tmp_path / "loose" / "arm_urdf")
