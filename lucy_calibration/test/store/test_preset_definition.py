# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from lucy_calibration.store import ConfigStore
from lucy_config_generator.definition import DEFINITION_KEY
from lucy_config_generator.definition import META_KEY
from lucy_config_generator.root_blocks import read_root_block
from lucy_config_generator.root_blocks import set_root_block
import pytest


def stamped(name: str, definition_hash: str) -> str:
    return set_root_block(
        f"robot_name: {name}\n", DEFINITION_KEY, {"hash": definition_hash}
    )


def store_with_default(tmp_path: Path, definition_hash: str) -> ConfigStore:
    store = ConfigStore(tmp_path / "hardware")
    store.ensure_layout()
    store.write_named_yaml("default", stamped("d", definition_hash))
    return store


def test_preset_made_for_another_definition_is_refused(tmp_path):
    store = store_with_default(tmp_path, "new")
    store.write_named_yaml("old", stamped("o", "old"))
    with pytest.raises(ValueError, match="another version of the robot"):
        store.activate("old")
    assert not store.active_yaml.exists()


def test_preset_made_for_the_current_definition_activates(tmp_path):
    store = store_with_default(tmp_path, "same")
    store.write_named_yaml("mine", stamped("m", "same"))
    store.activate("mine")
    assert store.get_active_name() == "mine"


def test_definition_hash_falls_back_to_the_active_preset(tmp_path):
    store = ConfigStore(tmp_path / "hardware")
    store.ensure_layout()
    store.write_named_yaml("default", "robot_name: d\n")
    assert store.current_definition_hash() == ""
    store.active_yaml.write_text(stamped("a", "live"), encoding="utf-8")
    assert store.current_definition_hash() == "live"


def test_recording_a_flash_without_an_active_preset_writes_nothing(tmp_path):
    store = ConfigStore(tmp_path / "hardware")
    store.ensure_layout()
    store.record_flashed_preset("default")
    assert not store.active_yaml.exists()
    assert store.get_flashed_name() == ""


def test_recording_a_flash_keeps_the_preset_body(tmp_path):
    store = store_with_default(tmp_path, "h")
    store.activate("default")
    store.record_flashed_preset("default")
    text = store.active_yaml.read_text(encoding="utf-8")
    assert "robot_name: d" in text
    assert read_root_block(text, META_KEY)["flashed_name"] == "default"
