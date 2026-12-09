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

"""Cores faster than the slowest cluster, on Android where Termux often lands on the slow one."""

import os
from pathlib import Path

CPU_ROOT = Path("/sys/devices/system/cpu")


def max_freq_khz(cpu_root: Path = CPU_ROOT) -> dict[int, int]:
    freqs = {}
    for path in cpu_root.glob("cpu[0-9]*/cpufreq/cpuinfo_max_freq"):
        try:
            freqs[int(path.parents[1].name[3:])] = int(path.read_text())
        except (OSError, ValueError):
            continue
    return freqs


def fast_cores(freqs: dict[int, int]) -> list[int]:
    if not freqs:
        return []
    slowest = min(freqs.values())
    return sorted(cpu for cpu, freq in freqs.items() if freq > slowest)


def android_fast_cores(
    environ=os.environ, cpu_root: Path = CPU_ROOT, allowed: set[int] | None = None
) -> list[int]:
    if not environ.get("ANDROID_ROOT"):
        return []
    cores = fast_cores(max_freq_khz(cpu_root))
    allowed = os.sched_getaffinity(0) if allowed is None else allowed
    return cores if set(cores) & allowed else []
