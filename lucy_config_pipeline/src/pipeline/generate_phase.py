from __future__ import annotations

from pathlib import Path
import shutil

from lucy_config_generator.calibration import urdf_limits_from_config
from lucy_config_generator.generate import generate
from lucy_config_generator.generated_files import JOINT_LIMITS_FILE
from lucy_config_generator.schema import resolve_generated_files
import yaml

from .models import PipelinePaths
from .selection import is_mega_board
from .selection import mega_artifact_dir
from .selection import resolve_firmware_paths
from ..config_store import ConfigStore
from ..config_store.io import atomic_write_text


def generate_to_dir(
    paths: PipelinePaths,
    *,
    out_dir: Path,
    config_yaml: str,
    boards_filter: set[str] | None,
    targets: set[str],
    simulation_only: bool,
) -> None:
    (out_dir / "input.yaml").write_text(config_yaml, encoding="utf-8")
    generate(
        input_yaml=out_dir / "input.yaml",
        urdf_xacro=paths.urdf_xacro,
        base_path=paths.base_path,
        controller_config=paths.controller_config,
        output_dir=out_dir,
        targets=targets,
        boards_filter=boards_filter,
        simulation_only=simulation_only,
        xacro_args=limits_xacro_args(paths),
    )


def limits_file(paths: PipelinePaths) -> Path:
    return paths.generated_dir / JOINT_LIMITS_FILE


def limits_xacro_args(paths: PipelinePaths) -> list[str]:
    path = limits_file(paths)
    return [f"joint_limits_file:={path}"] if path.is_file() else []


def sync_urdf_limits(
    store: ConfigStore, paths: PipelinePaths, data: dict
) -> str | None:
    """
    Make the URDF's limits those of the preset being activated.

    URDF limits are shared by all presets, but a calibration belongs to one arm.
    A preset with no calibration goes back to the robot's stock limits. Robots
    with no stock limits file don't take part. Returns the previous limits text.
    """
    _relative, stock = store.read_stock_urdf_limits()
    if not stock:
        return None
    limits = dict(stock)
    if "calibration" in data:
        limits.update(urdf_limits_from_config(data))
    path = limits_file(paths)
    before = path.read_text(encoding="utf-8") if path.is_file() else ""
    after = yaml.safe_dump(
        {
            "joints": {
                joint: [float(f"{lo:g}"), float(f"{hi:g}")]
                for joint, (lo, hi) in limits.items()
            }
        },
        sort_keys=False,
        default_flow_style=None,
    )
    if after != before:
        path.parent.mkdir(parents=True, exist_ok=True)
        atomic_write_text(path, after)
    return before


def restore_urdf_limits(paths: PipelinePaths, before: str) -> None:
    if before:
        atomic_write_text(limits_file(paths), before)
    else:
        limits_file(paths).unlink(missing_ok=True)


def install_ros2_control_outputs(
    paths: PipelinePaths, out_dir: Path, data: dict
) -> None:
    names = resolve_generated_files(data)
    xacro_name = names["ros2_control_xacro"]
    ctrl_name = names["controllers_yaml"]
    paths.generated_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy2(out_dir / xacro_name, paths.generated_dir / xacro_name)
    shutil.copy2(out_dir / ctrl_name, paths.generated_dir / ctrl_name)


def install_firmware_outputs(paths: PipelinePaths, out_dir: Path, data: dict) -> None:
    if not str(data.get("firmware", {}).get("source_dir", "")).strip():
        return
    fw_cfg_dir = resolve_firmware_paths(data, paths.workspace_src).source_dir / "config"
    fw_cfg_dir.mkdir(parents=True, exist_ok=True)
    for cfile in out_dir.glob("config_*.c"):
        shutil.copy2(cfile, fw_cfg_dir / cfile.name)
    mega_dir = mega_artifact_dir(resolve_firmware_paths(data, paths.workspace_src))
    for board_id, board in (data.get("boards") or {}).items():
        generated = out_dir / f"config_{board_id}.rs"
        if is_mega_board(board) and generated.is_file():
            mega_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(generated, mega_dir / generated.name)
