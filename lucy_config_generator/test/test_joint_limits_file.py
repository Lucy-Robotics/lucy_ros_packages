# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from pathlib import PureWindowsPath

from lucy_config_generator import ensure
from lucy_config_generator.ensure import read_stock_limits
from lucy_config_generator.ensure import write_joint_limits
from lucy_config_generator.robot_paths import STOCK_LIMITS_REL
import pytest
import yaml

ACTUATOR = {
    "urdf_joint": "Jaw",
    "limit_min": 0.5,
    "limit_max": 1.5,
    "offset": 1.0,
    "default": 1.0,
    "direction": 1,
    "scale": 1,
}


@pytest.fixture
def package(tmp_path):
    stock = tmp_path / STOCK_LIMITS_REL
    stock.parent.mkdir(parents=True)
    stock.write_text("joints:\n  Jaw: [-2, 2]\n  Neck: [-1, 1]\n")
    return tmp_path


def test_stock_limits_are_read_as_float_pairs(package):
    assert read_stock_limits(package / STOCK_LIMITS_REL) == {
        "Jaw": (-2.0, 2.0),
        "Neck": (-1.0, 1.0),
    }


@pytest.mark.parametrize("text", ["- 1\n", "joints: [1, 2]\n", "joints: {\n"])
def test_malformed_stock_limits_read_as_none(tmp_path, text):
    path = tmp_path / "limits.yaml"
    path.write_text(text)
    assert read_stock_limits(path) == {}


def test_uncalibrated_robot_gets_the_stock_limits(package, tmp_path):
    out = tmp_path / "joint_limits.yaml"
    assert write_joint_limits(out, package, {"actuators": [ACTUATOR]}) == [
        f"joint_limits_file:={out.as_posix()}"
    ]
    assert yaml.safe_load(out.read_text())["joints"] == {
        "Jaw": [-2.0, 2.0],
        "Neck": [-1.0, 1.0],
    }


def test_calibration_overrides_the_stock_limit_of_its_joints(package, tmp_path):
    out = tmp_path / "joint_limits.yaml"
    write_joint_limits(out, package, {"calibration": {}, "actuators": [ACTUATOR]})
    assert yaml.safe_load(out.read_text())["joints"] == {
        "Jaw": [-0.5, 0.5],
        "Neck": [-1.0, 1.0],
    }


def test_robot_without_stock_limits_drops_the_stale_file(tmp_path):
    out = tmp_path / "joint_limits.yaml"
    out.write_text("joints: {}\n")
    assert write_joint_limits(out, tmp_path / "pkg", {}) == []
    assert not out.exists()


def test_joint_limits_arg_has_no_backslash_for_the_xacro_python_expression(
    monkeypatch, package
):
    monkeypatch.setattr(ensure, "atomic_write_text", lambda path, text: None)
    out = PureWindowsPath(r"C:\Users\lucy\joint_limits.yaml")
    assert write_joint_limits(out, package, {"actuators": [ACTUATOR]}) == [
        "joint_limits_file:=C:/Users/lucy/joint_limits.yaml"
    ]
