# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

import io


class RecordingLogger:

    def __init__(self):
        self.lines = []

    def __getattr__(self, level):
        return lambda msg: self.lines.append((level, msg))

    def at(self, level):
        return [msg for lv, msg in self.lines if lv == level]


class FakePopen:

    def __init__(self, output=b"", code=None, ignores_terminate=False, pid=4242):
        self.pid = pid
        self.stdout = io.BytesIO(output)
        self.code = code
        self.ignores_terminate = ignores_terminate
        self.calls = []

    def poll(self):
        return self.code

    def terminate(self):
        self.calls.append("terminate")
        if not self.ignores_terminate:
            self.code = -15

    def kill(self):
        self.calls.append("kill")
        self.code = -9


class BrokenPopen(FakePopen):

    def terminate(self):
        self.calls.append("terminate")
        raise OSError("gone")

    def kill(self):
        self.calls.append("kill")
        raise OSError("gone")
