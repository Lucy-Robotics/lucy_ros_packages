# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

import sys
import threading
from types import SimpleNamespace

from lucy_config_generator import file_lock
from lucy_config_generator.file_lock import locked_dir
import pytest


@pytest.mark.skipif(sys.platform == "win32", reason="flock path")
def test_second_holder_waits_until_the_first_releases(tmp_path):
    order = []
    first_in = threading.Event()
    release = threading.Event()

    def first():
        with locked_dir(tmp_path):
            order.append("first in")
            first_in.set()
            release.wait(5)
            order.append("first out")

    def second():
        first_in.wait(5)
        with locked_dir(tmp_path):
            order.append("second in")

    a = threading.Thread(target=first)
    b = threading.Thread(target=second)
    a.start()
    b.start()
    b.join(0.3)
    assert order == ["first in"]
    release.set()
    a.join(5)
    b.join(5)
    assert order == ["first in", "first out", "second in"]


def test_locked_dir_creates_the_missing_directory(tmp_path):
    target = tmp_path / "a" / "b"
    with locked_dir(target):
        assert (target / ".lock").is_file()


class FakeMsvcrt:
    LK_LOCK = 1
    LK_UNLCK = 0

    def __init__(self, failures):
        self.failures = failures
        self.calls = []

    def locking(self, fd, mode, size):
        self.calls.append((mode, size))
        if mode == self.LK_LOCK and self.failures:
            self.failures -= 1
            raise OSError("busy")


def test_windows_lock_retries_until_granted_then_unlocks(tmp_path, monkeypatch):
    fake = FakeMsvcrt(failures=2)
    monkeypatch.setitem(sys.modules, "msvcrt", fake)
    monkeypatch.setattr(file_lock, "os", SimpleNamespace(name="nt"))
    with locked_dir(tmp_path):
        assert fake.calls == [(1, 1), (1, 1), (1, 1)]
    assert fake.calls[-1] == (0, 1)
