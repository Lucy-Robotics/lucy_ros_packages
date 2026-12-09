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
