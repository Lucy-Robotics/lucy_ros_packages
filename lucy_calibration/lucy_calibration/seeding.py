# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only


from __future__ import annotations

from datetime import datetime
from datetime import timezone
import os
from pathlib import Path
from typing import Any

from lucy_config_generator.atomic_write import atomic_write_text
from lucy_config_generator.data_dir import definition_file
from lucy_config_generator.data_dir import resolve_config_dir
from lucy_config_generator.definition import definition_hash
from lucy_config_generator.definition import DEFINITION_KEY
from lucy_config_generator.definition import META_KEY
from lucy_config_generator.definition import seeded_text
from lucy_config_generator.root_blocks import read_root_block
from lucy_config_generator.root_blocks import set_root_block

DEFAULT_PRESET = "default"


def prepare_config_dir(
    robot_package: str, package_root: Path, override: str = ""
) -> Path:
    config_dir = resolve_config_dir(robot_package, override)
    definition = definition_file(package_root)
    seed_config_dir(config_dir, definition, robot_package)
    if not (config_dir / "active.yaml").is_file():
        raise FileNotFoundError(
            f"no {config_dir / 'active.yaml'} and no robot definition to seed it "
            f"from ({definition} is missing; rebuild {robot_package}?)"
        )
    return config_dir


META_FIELDS = ("name", "activated_at", "flashed_name", "flashed_at")


def with_meta(text: str, meta: dict[str, Any]) -> str:
    clean = {key: str(meta.get(key, "")).strip() for key in META_FIELDS}
    return set_root_block(text, META_KEY, {k: v for k, v in clean.items() if v})


def seed_config_dir(config_dir: Path, definition: Path, robot_package: str) -> bool:
    if not definition.is_file():
        return False
    text = definition.read_text(encoding="utf-8")
    definition_id = definition_hash(text)
    preset = seeded_text(robot_package, text)

    active = config_dir / "active.yaml"
    default = config_dir / "configs" / f"{DEFAULT_PRESET}.yaml"
    current = (
        read_root_block(active.read_text(encoding="utf-8"), DEFINITION_KEY)
        if active.is_file()
        else {}
    )
    up_to_date = current.get("hash") == definition_id
    if up_to_date and default.is_file():
        return False

    default.parent.mkdir(parents=True, exist_ok=True)
    atomic_write_text(default, preset)
    if up_to_date:
        return False
    if active.is_file():
        backups = config_dir / "backups"
        backups.mkdir(parents=True, exist_ok=True)
        ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        os.replace(active, backups / f"{ts}_before_definition_change.yaml")
    atomic_write_text(active, with_meta(preset, {"name": DEFAULT_PRESET}))
    return True
