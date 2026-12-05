# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from lucy_config_pipeline.core import validation
from lucy_config_pipeline.core.validation import urdf_crosscheck


def test_crosscheck_reads_joints_from_the_urdf_and_base_path(monkeypatch):
    seen = []

    def joints(urdf, base):
        seen.append((urdf, base))
        return {"j1", "j2", "passive"}

    monkeypatch.setattr(validation, "urdf_joint_names", joints)
    data = {
        "actuators": [
            {"id": "a1", "urdf_joint": "j1"},
            {"id": "a9", "urdf_joint": "j9"},
            {"id": "blank", "urdf_joint": " "},
        ],
        "urdf_passive_joints": ["passive"],
    }
    report = urdf_crosscheck(data, Path("r.urdf.xacro"), Path("desc"))
    assert seen == [(Path("r.urdf.xacro"), Path("desc"))]
    assert report.errors == ["actuator a9: urdf_joint 'j9' not in URDF"]
    assert report.warnings == ["URDF joint 'j2' is not mapped to any actuator"]
