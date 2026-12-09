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

"""Run a command and keep its threads on the given cores; Android resets them on app switches."""

import ctypes
import os
import signal
import subprocess
import sys
import threading

REPIN_PERIOD_S = 2.0
PR_SET_PDEATHSIG = 1


def _die_with_parent() -> None:
    ctypes.CDLL(None, use_errno=True).prctl(PR_SET_PDEATHSIG, signal.SIGTERM)


def repin(pid: int, cores: set[int]) -> None:
    try:
        tids = os.listdir(f"/proc/{pid}/task")
    except OSError:
        return
    for tid in tids:
        try:
            os.sched_setaffinity(int(tid), cores)
        except OSError:
            continue


def run(cores: set[int], command: list[str], period_s: float = REPIN_PERIOD_S) -> int:
    child = subprocess.Popen(command, preexec_fn=_die_with_parent)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda signum, _frame: child.send_signal(signum))
    stopped = threading.Event()

    def keep_pinned():
        repin(child.pid, cores)
        while not stopped.wait(period_s):
            repin(child.pid, cores)

    threading.Thread(target=keep_pinned, daemon=True).start()
    code = child.wait()
    stopped.set()
    return code if code >= 0 else 128 - code


def main(argv: list[str]) -> int:
    cores = {int(core) for core in argv[0].split(",")}
    return run(cores, argv[1:])


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
