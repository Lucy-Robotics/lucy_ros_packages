# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

import os
import threading
from typing import List

from lucy_control_supervisor.controllers_spawn import controllers_to_spawn
from lucy_control_supervisor.node_exec import node_argv
from lucy_control_supervisor.stack_config import _StackConfig


class SpawnJob:

    def __init__(self, names: List[str]) -> None:
        self.names = names
        self.done = threading.Event()
        self.error: BaseException | None = None

    def result(self) -> List[str]:
        if self.error is not None:
            raise self.error
        return self.names


class ControllerSpawner:
    SPAWNER_TIMEOUT_S = 60.0
    SPAWNER_PER_CONTROLLER_S = 30.0

    def start_spawn(self, cfg: _StackConfig) -> SpawnJob:
        names = controllers_to_spawn(
            cfg.controllers_yaml,
            include_torque_enable=not cfg.use_gazebo_sim,
        )
        if not names:
            self._logger.warning(f"no controllers to spawn in {cfg.controllers_yaml}")
            job = SpawnJob([])
            job.done.set()
            return job
        cmd = [
            *node_argv("controller_manager", "spawner"),
            *names,
            "--switch-timeout",
            "10",
        ]
        self._logger.info(f"spawning controllers {' '.join(names)}")
        job = SpawnJob(names)
        timeout = self.SPAWNER_TIMEOUT_S + self.SPAWNER_PER_CONTROLLER_S * (
            len(names) - 1
        )

        def work() -> None:
            try:
                r = self._run(
                    cmd,
                    capture_output=True,
                    text=True,
                    timeout=timeout,
                    check=False,
                    env=os.environ.copy(),
                )
                if r.returncode != 0:
                    detail = (r.stderr or r.stdout or "").strip()
                    raise RuntimeError(
                        f"spawner for {' '.join(names)} failed (exit {r.returncode})"
                        + (f": {detail}" if detail else "")
                    )
            except BaseException as exc:
                job.error = exc
            finally:
                job.done.set()

        threading.Thread(target=work, name="spawner", daemon=True).start()
        return job

    @staticmethod
    def spawn_done(job: SpawnJob) -> bool:
        return job.done.is_set()
