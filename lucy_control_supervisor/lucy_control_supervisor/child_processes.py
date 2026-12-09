# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from dataclasses import field
import os
import subprocess
import threading
import time
from typing import List


@dataclass
class _ManagedProc:
    name: str
    popen: subprocess.Popen
    kind: str
    stopping: bool = False
    cleanup_paths: tuple = ()
    tail: deque = field(default_factory=lambda: deque(maxlen=50))


@dataclass
class DeadChild:

    name: str
    kind: str
    code: int
    last_line: str


class ChildProcesses:
    TERMINATE_TIMEOUT_S = 10.0
    BRIDGE_DRAIN_S = 0.2
    CHILD_LOG_TAIL = 50

    def cm_pid(self) -> int | None:
        cm = next((c for c in self.children if c.kind == "cm"), None)
        return None if cm is None else cm.popen.pid

    def cm_running(self) -> bool:
        return any(c.kind == "cm" and c.popen.poll() is None for c in self.children)

    def track(
        self,
        name: str,
        popen: subprocess.Popen,
        kind: str,
        cleanup_paths: tuple = (),
    ) -> _ManagedProc:
        child = _ManagedProc(
            name,
            popen,
            kind,
            cleanup_paths=cleanup_paths,
            tail=deque(maxlen=self.CHILD_LOG_TAIL),
        )
        self.children.append(child)
        threading.Thread(
            target=self.pump, args=(child,), name=f"pump-{name}", daemon=True
        ).start()
        return child

    def pump(self, child: _ManagedProc) -> None:
        popen, name = child.popen, child.name
        try:
            for line in iter(popen.stdout.readline, b""):
                text = line.decode("utf-8", "replace").rstrip()
                if not text:
                    continue
                child.tail.append(text)
                if child.kind == "bridge":
                    self._logger.info(f"[{name}] {text}")
                    self._hardware.note_bridge_line(name, text)
                else:
                    self._logger.debug(f"[{name}] {text}")
        except (OSError, ValueError):
            pass
        deadline = time.monotonic() + self.TERMINATE_TIMEOUT_S
        code = popen.poll()
        while code is None and time.monotonic() < deadline:
            time.sleep(0.1)
            code = popen.poll()
        if code and not child.stopping:
            self._logger.error(f"{name} exited with code {code}")
            if child.kind == "bridge":
                self._hardware.set_unreachable(
                    name, f"its mcu_bridge exited (code {code})"
                )
            for text in child.tail:
                self._logger.error(f"[{name}] {text}")

    def children_alive(self) -> List[_ManagedProc]:
        return [c for c in self.children if c.popen.poll() is None]

    def dead_children(self) -> List[DeadChild]:
        dead = []
        for child in self.children:
            if child.stopping:
                continue
            code = child.popen.poll()
            if code is None:
                continue
            last = child.tail[-1] if child.tail else ""
            dead.append(DeadChild(child.name, child.kind, code, last))
        return dead

    def terminate_children(self) -> None:
        stack = [c for c in self.children if c.kind != "bridge"]
        bridges = [c for c in self.children if c.kind == "bridge"]
        self.stop_children(stack)
        if bridges:
            self._sleep(self.BRIDGE_DRAIN_S)
            self.stop_children(bridges)
        self.children.clear()

    def stop_children(self, children: List[_ManagedProc]) -> None:
        for child in reversed(children):
            child.stopping = True
            if child.popen.poll() is None:
                try:
                    child.popen.terminate()
                except OSError:
                    pass
        deadline = time.monotonic() + self.TERMINATE_TIMEOUT_S
        for child in children:
            while child.popen.poll() is None and time.monotonic() < deadline:
                self._sleep(0.1)
        for child in children:
            if child.popen.poll() is None:
                self._logger.warning(f"{child.name} ignored terminate; killing")
                try:
                    child.popen.kill()
                except OSError:
                    pass
        for child in children:
            for path in child.cleanup_paths:
                try:
                    os.unlink(path)
                except OSError:
                    pass
