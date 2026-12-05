from __future__ import annotations

from datetime import datetime

from lucy_config_generator.root_blocks import read_root_block
from lucy_config_generator.seeding import META_KEY
from lucy_config_generator.seeding import with_meta

from .yaml_io import atomic_write_text


class ConfigStoreActiveMetaMixin:
    def read_active_meta(self) -> dict:
        if not self.active_yaml.is_file():
            return {}
        return read_root_block(self.active_yaml.read_text(encoding="utf-8"), META_KEY)

    def _write_active_meta(self, meta: dict) -> None:
        if not self.active_yaml.is_file():
            return
        text = self.active_yaml.read_text(encoding="utf-8")
        atomic_write_text(self.active_yaml, with_meta(text, meta))

    def _active_field(self, key: str) -> str:
        return str(self.read_active_meta().get(key, "")).strip()

    def get_active_name(self) -> str:
        return self._active_field("name") or "default"

    def get_flashed_name(self) -> str:
        return self._active_field("flashed_name")

    def get_flashed_at(self) -> str:
        return self._active_field("flashed_at")

    def _update_active_meta(self, **fields: str) -> None:
        meta = self.read_active_meta()
        meta.update(fields)
        self._write_active_meta(meta)

    def record_flashed_preset(self, config_name: str) -> None:
        self._update_active_meta(
            flashed_name=config_name, flashed_at=f"{datetime.utcnow().isoformat()}Z"
        )
