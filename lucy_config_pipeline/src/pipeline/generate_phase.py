from __future__ import annotations

from pathlib import Path
import shutil

from lucy_config_generator.ensure import write_joint_limits
from lucy_config_generator.generate import generate
from lucy_config_generator.generated_files import JOINT_LIMITS_FILE
import yaml

from .models import PipelinePaths
from .selection import is_mega_board
from .selection import mega_artifact_dir
from .selection import resolve_firmware_paths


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
        output_dir=out_dir,
        targets=targets,
        boards_filter=boards_filter,
        simulation_only=simulation_only,
        xacro_args=write_joint_limits(
            out_dir / JOINT_LIMITS_FILE,
            paths.robot_root,
            yaml.safe_load(config_yaml) or {},
        ),
    )


def install_firmware_outputs(paths: PipelinePaths, out_dir: Path, data: dict) -> None:
    """
    Put generated board tables where the firmware build reads them.

    Mega tables go to the cache (the build points cargo at them). The C tables of
    the legacy pico SDK firmware still go into its ``config/`` directory.
    """
    if not str(data.get("firmware", {}).get("source_dir", "")).strip():
        return
    fw = resolve_firmware_paths(data, paths.workspace_src, paths.firmware_dir)
    tables = [
        f for pattern in ("config_*.c", "config_*.yaml") for f in out_dir.glob(pattern)
    ]
    if tables:
        fw_cfg_dir = fw.source_dir / "config"
        fw_cfg_dir.mkdir(parents=True, exist_ok=True)
        for cfile in tables:
            shutil.copy2(cfile, fw_cfg_dir / cfile.name)
    mega_dir = mega_artifact_dir(fw)
    for board_id, board in (data.get("boards") or {}).items():
        generated = out_dir / f"config_{board_id}.rs"
        if is_mega_board(board) and generated.is_file():
            mega_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(generated, mega_dir / generated.name)
