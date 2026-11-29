# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only


from __future__ import annotations

from contextlib import contextmanager
import fcntl
import hashlib
import os
from pathlib import Path
import tempfile
from typing import Any
from typing import Iterator

import yaml

from .atomic_write import atomic_write_text
from .calibration.preset import urdf_limits_from_config
from .data_dir import generated_dir_for
from .generate import generate
from .generate import load_hardware_yaml
from .generated_files import generated_files
from .generated_files import GeneratedFiles
from .generated_files import JOINT_LIMITS_FILE
from .robot_paths import robot_description_paths
from .robot_paths import stock_limits_file
from .root_blocks import strip_root_block
from .schema import resolve_generated_files
from .seeding import META_KEY

STAMP_FILE = ".stamp"
GAZEBO_FILES = ("gazebo.xacro", "gazebo_bridge.yaml")
_TARGETS = {"ros2_control", "controllers", "gazebo"}


def read_stock_limits(path: Path) -> dict[str, tuple[float, float]]:
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError):
        return {}
    joints = data.get("joints") if isinstance(data, dict) else None
    if not isinstance(joints, dict):
        return {}
    return {str(j): (float(p[0]), float(p[1])) for j, p in joints.items()}


def joint_limits_text(
    stock: dict[str, tuple[float, float]], data: dict[str, Any]
) -> str:
    limits = dict(stock)
    if "calibration" in data:
        limits.update(urdf_limits_from_config(data))
    return yaml.safe_dump(
        {
            "joints": {
                joint: [float(f"{lo:g}"), float(f"{hi:g}")]
                for joint, (lo, hi) in limits.items()
            }
        },
        sort_keys=False,
        default_flow_style=None,
    )


def write_joint_limits(
    path: Path, package_root: Path, data: dict[str, Any]
) -> list[str]:
    stock = read_stock_limits(stock_limits_file(package_root))
    if not stock:
        path.unlink(missing_ok=True)
        return []
    atomic_write_text(path, joint_limits_text(stock, data))
    return [f"joint_limits_file:={path}"]


def _input_files(package_root: Path, base_path: Path) -> list[Path]:
    here = Path(__file__).resolve().parent
    files = sorted(base_path.rglob("*.xacro")) + sorted(base_path.rglob("*.urdf"))
    files += sorted((here / "templates").glob("*.j2"))
    files += [here / name for name in ("generate.py", "schema.py", "motors.yaml")]
    files.append(stock_limits_file(package_root))
    return [f for f in files if f.is_file()]


def generation_stamp(active_text: str, package_root: Path, base_path: Path) -> str:
    digest = hashlib.sha256(strip_root_block(active_text, META_KEY).encode("utf-8"))
    for path in _input_files(package_root, base_path):
        digest.update(path.name.encode("utf-8"))
        digest.update(path.read_bytes())
    return digest.hexdigest()


def _expected_outputs(out_dir: Path, names: dict[str, str]) -> list[Path]:
    return [
        out_dir / names["ros2_control_xacro"],
        out_dir / names["controllers_yaml"],
        *(out_dir / name for name in GAZEBO_FILES),
    ]


@contextmanager
def _locked(out_dir: Path) -> Iterator[None]:
    out_dir.mkdir(parents=True, exist_ok=True)
    with open(out_dir / ".lock", "w", encoding="utf-8") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(lock, fcntl.LOCK_UN)


def ensure_generated(config_dir: Path, package_root: Path) -> GeneratedFiles:
    active = config_dir / "active.yaml"
    active_text = active.read_text(encoding="utf-8")
    data = load_hardware_yaml(active)
    urdf_xacro, base_path = robot_description_paths(package_root)
    out_dir = generated_dir_for(config_dir)
    stamp = generation_stamp(active_text, package_root, base_path)
    names = resolve_generated_files(data)

    with _locked(out_dir):
        stamp_file = out_dir / STAMP_FILE
        current = (
            stamp_file.read_text(encoding="utf-8").strip()
            if stamp_file.is_file()
            else ""
        )
        outputs = _expected_outputs(out_dir, names)
        if current == stamp and all(p.is_file() for p in outputs):
            return generated_files(config_dir, names)

        stamp_file.unlink(missing_ok=True)
        limits_args = write_joint_limits(
            out_dir / JOINT_LIMITS_FILE, package_root, data
        )
        with tempfile.TemporaryDirectory(dir=out_dir, prefix=".gen.") as tmp:
            tmp_dir = Path(tmp)
            generate(
                input_yaml=active,
                urdf_xacro=urdf_xacro,
                base_path=base_path,
                output_dir=tmp_dir,
                targets=set(_TARGETS),
                boards_filter=None,
                xacro_args=limits_args,
            )
            for path in outputs:
                os.replace(tmp_dir / path.name, path)
        atomic_write_text(stamp_file, stamp + "\n")
    return generated_files(config_dir, names)
