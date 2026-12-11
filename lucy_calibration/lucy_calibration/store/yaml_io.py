"""Reading and writing the YAML/text files a config store is made of."""

from __future__ import annotations

from pathlib import Path

from lucy_config_generator.atomic_write import atomic_write_text
import yaml

__all__ = ["atomic_write_text", "read_mapping"]


def read_mapping(path: Path) -> dict:
    if not path.is_file():
        return {}
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError:
        return {}
    return data if isinstance(data, dict) else {}
