# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from lucy_config_generator.data_dir import definition_file
from lucy_config_generator.data_dir import hardware_dir
from lucy_config_generator.root_blocks import read_root_block
from lucy_config_generator.seeding import definition_hash
from lucy_config_generator.seeding import DEFINITION_KEY
from lucy_config_generator.seeding import META_KEY
from lucy_config_generator.seeding import prepare_config_dir
from lucy_config_generator.seeding import seed_config_dir
import pytest


DEFINITION = """\
# wiring
robot: r
actuators:
  - id: a
    urdf_joint: A
"""


def package_root(tmp_path: Path, text: str = DEFINITION) -> Path:
    root = tmp_path / "package"
    (root / "config").mkdir(parents=True, exist_ok=True)
    definition_file(root).write_text(text, encoding="utf-8")
    return root


def test_seed_writes_the_definition_stamped_with_its_hash(tmp_path):
    root = package_root(tmp_path)
    config_dir = tmp_path / "hardware"
    assert seed_config_dir(config_dir, definition_file(root), "r")
    active = (config_dir / "active.yaml").read_text(encoding="utf-8")
    assert active.startswith(DEFINITION)
    assert read_root_block(active, DEFINITION_KEY) == {
        "package": "r",
        "hash": definition_hash(DEFINITION),
    }
    assert read_root_block(active, META_KEY) == {"name": "default"}
    default = (config_dir / "configs" / "default.yaml").read_text(encoding="utf-8")
    assert read_root_block(default, DEFINITION_KEY)["hash"] == definition_hash(
        DEFINITION
    )
    assert read_root_block(default, META_KEY) == {}
    assert not list(config_dir.glob(".*.tmp"))


def test_seed_keeps_a_calibrated_active_yaml_while_the_definition_holds(tmp_path):
    root = package_root(tmp_path)
    config_dir = tmp_path / "hardware"
    seed_config_dir(config_dir, definition_file(root), "r")
    active = config_dir / "active.yaml"
    edited = active.read_text(encoding="utf-8").replace(
        "urdf_joint: A", "urdf_joint: A\n    offset: 0.5"
    )
    active.write_text(edited, encoding="utf-8")
    assert not seed_config_dir(config_dir, definition_file(root), "r")
    assert active.read_text(encoding="utf-8") == edited
    assert not (config_dir / "backups").exists()


def test_comments_alone_do_not_change_the_definition(tmp_path):
    assert definition_hash(DEFINITION) == definition_hash("robot: r\n" + DEFINITION)
    assert definition_hash(DEFINITION) != definition_hash(DEFINITION.replace("A", "B"))


def test_a_changed_definition_reseeds_and_backs_up(tmp_path):
    config_dir = tmp_path / "hardware"
    seed_config_dir(config_dir, definition_file(package_root(tmp_path)), "r")
    old = (config_dir / "active.yaml").read_text(encoding="utf-8")

    changed = DEFINITION + "  - id: b\n    urdf_joint: B\n"
    root = package_root(tmp_path, changed)
    assert seed_config_dir(config_dir, definition_file(root), "r")
    active = (config_dir / "active.yaml").read_text(encoding="utf-8")
    assert active.startswith(changed)
    assert [
        p.read_text(encoding="utf-8") for p in (config_dir / "backups").iterdir()
    ] == [old]
    default = (config_dir / "configs" / "default.yaml").read_text(encoding="utf-8")
    assert default.startswith(changed)


def test_seed_restores_a_deleted_default_preset(tmp_path):
    root = package_root(tmp_path)
    config_dir = tmp_path / "hardware"
    seed_config_dir(config_dir, definition_file(root), "r")
    (config_dir / "configs" / "default.yaml").unlink()
    assert not seed_config_dir(config_dir, definition_file(root), "r")
    assert (config_dir / "configs" / "default.yaml").is_file()


def test_seed_without_a_definition_does_nothing(tmp_path):
    assert not seed_config_dir(tmp_path / "hardware", tmp_path / "nowhere.yaml", "r")
    assert not (tmp_path / "hardware").exists()


def test_prepare_resolves_then_seeds_the_config_dir(monkeypatch, tmp_path):
    root = package_root(tmp_path)
    monkeypatch.setenv("LUCY_DATA_DIR", str(tmp_path / "data"))
    config_dir = prepare_config_dir("r", root)
    assert config_dir == hardware_dir("r")
    assert (
        (config_dir / "active.yaml").read_text(encoding="utf-8").startswith(DEFINITION)
    )


def test_prepare_without_a_definition_nor_active_yaml_says_why(monkeypatch, tmp_path):
    monkeypatch.setenv("LUCY_DATA_DIR", str(tmp_path / "data"))
    with pytest.raises(FileNotFoundError, match="robot_definition.yaml"):
        prepare_config_dir("r", tmp_path / "empty_pkg")
