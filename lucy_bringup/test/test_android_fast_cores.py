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

"""On Android, rosbridge goes to every core faster than the slowest cluster."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

_MODULE = Path(__file__).resolve().parents[1] / "launch" / "android_fast_cores.py"
PIXEL_7_KHZ = {
    0: 1803000,
    1: 1803000,
    2: 1803000,
    3: 1803000,
    4: 2348000,
    5: 2348000,
    6: 2850000,
    7: 2850000,
}
ANDROID = {"ANDROID_ROOT": "/system"}


@pytest.fixture(scope="module")
def mod():
    spec = importlib.util.spec_from_file_location(
        "lucy_bringup_android_fast_cores", _MODULE
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def pixel_7_cpus(tmp_path):
    for cpu, khz in PIXEL_7_KHZ.items():
        freq = tmp_path / f"cpu{cpu}" / "cpufreq"
        freq.mkdir(parents=True)
        (freq / "cpuinfo_max_freq").write_text(f"{khz}\n")
    return tmp_path


def test_reads_the_max_frequency_of_each_core(mod, pixel_7_cpus):
    assert mod.max_freq_khz(pixel_7_cpus) == PIXEL_7_KHZ


def test_fast_cores_leave_out_the_slowest_cluster(mod):
    assert mod.fast_cores(PIXEL_7_KHZ) == [4, 5, 6, 7]


def test_identical_cores_have_no_fast_subset(mod):
    assert mod.fast_cores({0: 1800000, 1: 1800000}) == []


def test_android_gets_the_fast_cores(mod, pixel_7_cpus):
    assert mod.android_fast_cores(ANDROID, pixel_7_cpus, allowed=set(range(6))) == [
        4,
        5,
        6,
        7,
    ]


def test_other_systems_are_left_alone(mod, pixel_7_cpus):
    assert mod.android_fast_cores({}, pixel_7_cpus, allowed=set(range(8))) == []


def test_no_fast_cores_when_android_allows_only_slow_ones(mod, pixel_7_cpus):
    assert mod.android_fast_cores(ANDROID, pixel_7_cpus, allowed={0, 1, 2, 3}) == []
