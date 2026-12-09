# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from concurrent.futures import Future


class Logger:

    def __init__(self):
        self.lines = []

    def _log(self, level):
        return lambda msg: self.lines.append((level, msg))

    def __getattr__(self, level):
        return self._log(level)

    def has(self, level, text):
        return any(lv == level and text in msg for lv, msg in self.lines)


def done(value=None, exc=None):
    future = Future()
    if exc is not None:
        future.set_exception(exc)
    else:
        future.set_result(value)
    return future


class InlineExecutor:

    def submit(self, fn, *args):
        try:
            return done(fn(*args))
        except Exception as exc:
            return done(exc=exc)


class Runner:

    SPAWNER_TIMEOUT_S = 10.0
    SPAWNER_PER_CONTROLLER_S = 1.0

    def __init__(self):
        self.calls = []
        self.dead = []
        self.foreign = []
        self.rsp_up = True
        self.cm_up = True
        self.cm_alive = False
        self.job = None

    def cm_running(self):
        return self.cm_alive

    def cm_pid(self):
        return 42

    def dead_children(self):
        return self.dead

    def terminate_children(self):
        self.calls.append("terminate")

    def foreign_controller_managers(self, own):
        return self.foreign

    def expand_robot_description(self, cfg):
        return "<robot/>"

    def start_rsp(self, cfg, urdf):
        self.calls.append(("rsp", urdf))

    def rsp_ready(self):
        return self.rsp_up

    def start_cm(self, cfg):
        self.calls.append("cm")

    def cm_ready(self):
        return self.cm_up

    def start_bridges(self, cfg, urdf):
        self.calls.append("bridges")

    def start_spawn(self, cfg):
        return self.job

    def spawn_done(self, job):
        return job.finished


class Publisher:

    def __init__(self, subscribers=1):
        self.sent = []
        self.subscribers = subscribers

    def publish(self, msg):
        self.sent.append(msg)

    def get_subscription_count(self):
        return self.subscribers
