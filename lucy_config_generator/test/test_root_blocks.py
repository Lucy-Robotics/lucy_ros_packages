# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only


from __future__ import annotations

from lucy_config_generator.root_blocks import read_root_block
from lucy_config_generator.root_blocks import set_root_block
from lucy_config_generator.root_blocks import strip_root_block
import yaml

_TEXT = """\
# wiring, keep me
version: 1
meta:
  name: old

  activated_at: T0
actuators:
  - id: a
"""


def test_set_replaces_the_block_and_keeps_the_rest():
    out = set_root_block(_TEXT, "meta", {"name": "new"})
    assert out.startswith("# wiring, keep me\nversion: 1\nactuators:\n  - id: a\n")
    assert out.count("meta:") == 1
    assert yaml.safe_load(out)["meta"] == {"name": "new"}


def test_strip_removes_only_that_block():
    out = strip_root_block(_TEXT, "meta")
    assert yaml.safe_load(out) == {"version": 1, "actuators": [{"id": "a"}]}
    assert strip_root_block(out, "meta") == out


def test_read_returns_the_block_or_nothing():
    assert read_root_block(_TEXT, "meta") == {"name": "old", "activated_at": "T0"}
    assert read_root_block(_TEXT, "definition") == {}


def test_a_key_starting_with_the_name_is_left_alone():
    text = "metadata:\n  a: 1\nmeta:\n  b: 2\n"
    assert yaml.safe_load(strip_root_block(text, "meta")) == {"metadata": {"a": 1}}
