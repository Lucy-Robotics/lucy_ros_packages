# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from lucy_config_pipeline.core.pipeline.generate_phase import install_firmware_outputs
from lucy_config_pipeline.core.pipeline.models import FirmwarePaths
from lucy_config_pipeline.core.pipeline.models import PipelinePaths
from lucy_config_pipeline.core.pipeline.selection import mega_artifact_dir
import pytest

MEGA = {"board_class": "i2c_pwm_only", "firmware_target": "arduino_mega"}
PICO = {"firmware_target": "lucy_left"}


@pytest.fixture
def paths(tmp_path: Path) -> PipelinePaths:
    (tmp_path / "src" / "fw").mkdir(parents=True)
    return PipelinePaths(
        config_dir=tmp_path / "cache" / "hardware",
        urdf_xacro=tmp_path / "robot.urdf.xacro",
        base_path=tmp_path,
        robot_root=tmp_path,
        workspace_src=tmp_path / "src",
    )


def rendered(tmp_path: Path, *names: str) -> Path:
    out = tmp_path / "out"
    out.mkdir()
    for name in names:
        (out / name).write_text(name, encoding="utf-8")
    return out


def test_mega_tables_go_to_the_firmware_cache(tmp_path, paths):
    out = rendered(tmp_path, "config_mega.rs", "config_pico.rs")
    data = {"firmware": {"source_dir": "fw"}, "boards": {"mega": MEGA, "pico": PICO}}
    install_firmware_outputs(paths, out, data)
    cache = paths.firmware_dir / "arduino_mega"
    assert (cache / "config_mega.rs").read_text(encoding="utf-8") == "config_mega.rs"
    assert not (cache / "config_pico.rs").exists()
    assert not (tmp_path / "src" / "fw" / "firmwares").exists()


def test_pico_c_tables_go_to_the_firmware_source_config(tmp_path, paths):
    out = rendered(tmp_path, "config_pico.c")
    data = {"firmware": {"source_dir": "fw"}, "boards": {"pico": PICO}}
    install_firmware_outputs(paths, out, data)
    target = tmp_path / "src" / "fw" / "config" / "config_pico.c"
    assert target.read_text(encoding="utf-8") == "config_pico.c"
    assert not (paths.firmware_dir / "arduino_mega").exists()


def test_mapping_without_firmware_source_installs_nothing(tmp_path, paths):
    out = rendered(tmp_path, "config_mega.rs", "config_pico.c")
    install_firmware_outputs(paths, out, {"boards": {"mega": MEGA}})
    assert not paths.firmware_dir.exists()
    assert not (tmp_path / "src" / "fw" / "config").exists()


def test_mega_artifacts_default_to_the_crate_target_without_a_cache(tmp_path):
    fw = FirmwarePaths(source_dir=tmp_path, build_dir=tmp_path / "build")
    assert mega_artifact_dir(fw) == (
        tmp_path / "firmwares" / "arduino_mega" / "target" / "lucy"
    )
    cached = FirmwarePaths(tmp_path, tmp_path / "build", artifact_dir=tmp_path / "c")
    assert mega_artifact_dir(cached) == tmp_path / "c" / "arduino_mega"
