# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only


from __future__ import annotations

import json
import os
from pathlib import Path
import tempfile


def _default_path(env: str, stem: str) -> Path:
    override = os.environ.get(env)
    if override:
        return Path(override)
    uid = getattr(os, "getuid", lambda: 0)()
    return Path(tempfile.gettempdir()) / f"{stem}.{uid}"


def control_state_file() -> Path:
    return _default_path("LUCY_CONTROL_STATE_FILE", "lucy_control_state")


def write_state(path: Path, payload: dict) -> bool:
    path = Path(path)
    tmp = None
    try:
        fd, tmp = tempfile.mkstemp(
            dir=path.parent, prefix=path.name + ".", suffix=".tmp"
        )
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(payload, f)
        os.replace(tmp, path)
        return True
    except (OSError, TypeError, ValueError):
        if tmp is not None:
            try:
                os.unlink(tmp)
            except OSError:
                pass
        return False


def remove_state(path: Path) -> None:
    try:
        Path(path).unlink()
    except OSError:
        pass
