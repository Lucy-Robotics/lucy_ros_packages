# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only


from __future__ import annotations

import re
from typing import Any

import yaml


def _block_pattern(key: str) -> re.Pattern[str]:
    return re.compile(rf"(?m)^{re.escape(key)}:[^\n]*\n(?:[ \t]+[^\n]*\n|[ \t]*\n)*")


def strip_root_block(text: str, key: str) -> str:
    if text and not text.endswith("\n"):
        text += "\n"
    return _block_pattern(key).sub("", text)


def set_root_block(text: str, key: str, value: dict[str, Any]) -> str:
    block = yaml.safe_dump({key: value}, sort_keys=False)
    return strip_root_block(text, key).rstrip("\n") + "\n\n" + block


def read_root_block(text: str, key: str) -> dict[str, Any]:
    match = _block_pattern(key).search(text if text.endswith("\n") else text + "\n")
    if match is None:
        return {}
    try:
        data = yaml.safe_load(match.group(0))
    except (ValueError, yaml.YAMLError):
        return {}
    block = data.get(key) if isinstance(data, dict) else None
    return block if isinstance(block, dict) else {}
