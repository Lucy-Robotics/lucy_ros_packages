# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from lucy_calibration.store_paths import open_robot_store
import pytest


@pytest.fixture
def robot_root(tmp_path):
    root = tmp_path / "ws" / "src" / "arm_urdf"
    (root / "config").mkdir(parents=True)
    (root / "config" / "robot_definition.yaml").write_text(
        "robot_name: arm\n", encoding="utf-8"
    )
    return root


def test_store_opens_on_the_seeded_config_dir(tmp_path, robot_root):
    config_dir = tmp_path / "user" / "hardware"
    store = open_robot_store("arm_urdf", robot_root, str(config_dir))
    assert store.config_dir == config_dir
    assert (config_dir / "active.yaml").is_file()


def test_store_defaults_come_from_the_robot_package_hardware_config(
    tmp_path, robot_root
):
    store = open_robot_store("arm_urdf", robot_root, str(tmp_path / "hw"))
    assert store.defaults_dir == robot_root / "config" / "hardware"
