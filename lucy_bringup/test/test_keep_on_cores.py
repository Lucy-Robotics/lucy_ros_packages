# Copyright 2026 Lucy Robotics Team
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

"""keep_on_cores.py runs a command, keeps it on the given cores and passes signals on."""

from __future__ import annotations

import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

_SCRIPT = Path(__file__).resolve().parents[1] / "launch" / "keep_on_cores.py"

pytestmark = pytest.mark.skipif(
    not hasattr(os, "sched_setaffinity"), reason="CPU affinity is Linux only"
)


def _wrapped(core: int, *command: str) -> subprocess.Popen:
    return subprocess.Popen([sys.executable, str(_SCRIPT), str(core), *command])


def _children(pid: int) -> list[int]:
    found = []
    for stat in Path("/proc").glob("[0-9]*/stat"):
        try:
            fields = stat.read_text().rsplit(")", 1)[1].split()
        except OSError:
            continue
        if int(fields[1]) == pid:
            found.append(int(stat.parent.name))
    return found


def _child_of(wrapper: subprocess.Popen) -> int:
    for _ in range(50):
        children = _children(wrapper.pid)
        if children:
            return children[0]
        time.sleep(0.1)
    raise AssertionError("the command never started")


def test_the_command_is_put_back_on_its_cores():
    core = min(os.sched_getaffinity(0))
    wrapper = _wrapped(core, "sleep", "30")
    child = _child_of(wrapper)
    os.sched_setaffinity(child, os.sched_getaffinity(0))
    time.sleep(2.5)
    assert os.sched_getaffinity(child) == {core}
    wrapper.send_signal(signal.SIGINT)
    wrapper.wait(timeout=10)


def test_a_stop_signal_reaches_the_command():
    wrapper = _wrapped(min(os.sched_getaffinity(0)), "sleep", "30")
    _child_of(wrapper)
    wrapper.send_signal(signal.SIGTERM)
    assert wrapper.wait(timeout=10) == 128 + signal.SIGTERM


def test_the_command_exit_code_is_returned():
    wrapper = _wrapped(
        min(os.sched_getaffinity(0)), sys.executable, "-c", "raise SystemExit(3)"
    )
    assert wrapper.wait(timeout=10) == 3
