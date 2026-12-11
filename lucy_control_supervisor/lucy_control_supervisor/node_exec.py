# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import ctypes
import os
from pathlib import Path
import signal
import sys

_WINDOWS_EXEC_SUFFIXES = (".exe", ".bat", ".cmd")
_PR_SET_PDEATHSIG = 1


def die_with_parent() -> None:
    ctypes.CDLL(None).prctl(_PR_SET_PDEATHSIG, signal.SIGTERM)


def node_argv(package: str, executable: str) -> list[str]:
    from ament_index_python.packages import get_package_prefix

    lib_dir = Path(get_package_prefix(package)) / "lib" / package
    matches = sorted(
        (p for p in lib_dir.glob("*") if p.is_file() and p.stem == executable),
        key=lambda p: (
            0 if not p.suffix or p.suffix.lower() in _WINDOWS_EXEC_SUFFIXES else 1
        ),
    )
    if not matches:
        raise RuntimeError(f"{package}/{executable} not found in {lib_dir}")
    best = matches[0]
    if os.name == "nt" and best.suffix.lower() not in _WINDOWS_EXEC_SUFFIXES:
        return [sys.executable, str(best)]
    return [str(best)]
