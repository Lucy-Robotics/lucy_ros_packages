# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from pathlib import Path

from lucy_config_generator import generate as generate_module
from lucy_config_generator.schema import validate_hardware_yaml
import pytest
from test_generate import _mega_mapping as mega_mapping


def test_xacro_expansion_passes_the_controller_config_before_extra_args(monkeypatch):
    monkeypatch.setattr(
        generate_module.shutil, "which", lambda name: "/usr/bin/" + name
    )
    argv = generate_module._xacro_argv(
        Path("r.xacro"), Path("base"), Path("c.yaml"), ("a:=1",)
    )
    assert argv[-2:] == ["controller_config:=c.yaml", "a:=1"]


def test_schema_reports_a_non_numeric_mega_limit_once():
    data = mega_mapping()
    data["actuators"][0]["limit_max"] = "wide"
    with pytest.raises(ValueError) as caught:
        validate_hardware_yaml(data)
    assert "0..pi" not in str(caught.value)


def _stub_xacro_lookup(monkeypatch, on_path, module):
    monkeypatch.setattr(
        generate_module.shutil,
        "which",
        lambda name: "/usr/bin/" + name if name in on_path else None,
    )
    monkeypatch.setattr(
        generate_module.importlib.util,
        "find_spec",
        lambda name: object() if module and name == "xacro" else None,
    )


def _xacro_head(monkeypatch, on_path, module):
    _stub_xacro_lookup(monkeypatch, on_path, module)
    return generate_module._xacro_argv(Path("r.xacro"), Path("base"))[:-4]


def test_xacro_on_path_is_preferred_over_the_module_and_ros2(monkeypatch):
    head = _xacro_head(monkeypatch, {"xacro", "ros2"}, True)
    assert head == ["xacro"]


def test_xacro_module_is_preferred_over_ros2_when_not_on_path(monkeypatch):
    head = _xacro_head(monkeypatch, {"ros2"}, True)
    assert head == [generate_module.sys.executable, "-m", "xacro"]


def test_ros2_run_xacro_is_the_last_resort(monkeypatch):
    head = _xacro_head(monkeypatch, {"ros2"}, False)
    assert head == ["ros2", "run", "xacro", "xacro"]


def test_missing_xacro_everywhere_raises_with_the_three_options(monkeypatch):
    _stub_xacro_lookup(monkeypatch, set(), False)
    with pytest.raises(RuntimeError, match="xacro.*module.*ros2"):
        generate_module._xacro_argv(Path("r.xacro"), Path("base"))
