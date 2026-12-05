from __future__ import annotations

from pathlib import Path

from lucy_calibration.store import ConfigStore
from lucy_config_generator.schema import BOARD_CLASS_I2C_PWM_ONLY

from .models import FirmwarePaths


def resolve_mapping_input(store: ConfigStore, mapping_file: str) -> tuple[str, str]:
    if mapping_file:
        mapping_path = Path(mapping_file)
        if mapping_file.endswith(".yaml") and mapping_path.is_file():
            return mapping_path.stem, mapping_path.read_text(encoding="utf-8")
        return mapping_file, store.read_named_yaml(mapping_file)
    return store.get_active_name(), store.read_active_yaml()


def select_boards_to_process(data: dict, requested: list[str]) -> set[str] | None:
    if not requested:
        return None
    boards = {b for b in requested if b}
    known = set(data.get("boards", {}).keys())
    unknown = sorted(boards - known)
    if unknown:
        raise ValueError(f"unknown boards requested: {', '.join(unknown)}")
    return boards


def _inside(root: Path, relative: str, name: str) -> Path:
    root = root.resolve()
    path = (root / relative).resolve()
    if not path.is_relative_to(root):
        raise ValueError(f"{name} must stay inside {root}")
    return path


def resolve_firmware_paths(
    data: dict, workspace_src: Path, artifact_dir: Path | None = None
) -> FirmwarePaths:
    firmware = data.get("firmware", {})
    source_dir_raw = str(firmware.get("source_dir", "")).strip()
    if not source_dir_raw:
        raise ValueError("missing firmware.source_dir in mapping")

    build_dir_raw = str(firmware.get("build_dir", "")).strip() or "build"
    source_dir = _inside(workspace_src, source_dir_raw, "firmware.source_dir")
    build_dir = _inside(source_dir, build_dir_raw, "firmware.build_dir")
    return FirmwarePaths(
        source_dir=source_dir, build_dir=build_dir, artifact_dir=artifact_dir
    )


def is_mega_board(board: dict) -> bool:
    """Tell Arduino Megas (i2c_pwm_only), built with cargo and flashed with avrdude."""
    return board.get("board_class") == BOARD_CLASS_I2C_PWM_ONLY


def mega_crate_dir(paths: FirmwarePaths) -> Path:
    return paths.source_dir / "firmwares" / "arduino_mega"


def mega_artifact_dir(paths: FirmwarePaths) -> Path:
    if paths.artifact_dir is not None:
        return paths.artifact_dir / "arduino_mega"
    return mega_crate_dir(paths) / "target" / "lucy"


def board_build_plan(
    data: dict, selected_boards: set[str] | None
) -> list[tuple[str, str]]:
    boards_map = data.get("boards", {})
    board_ids = (
        sorted(selected_boards) if selected_boards else sorted(boards_map.keys())
    )
    plan: list[tuple[str, str]] = []
    for board in board_ids:
        firmware_target = str(
            boards_map.get(board, {}).get("firmware_target", "")
        ).strip()
        if not firmware_target:
            raise ValueError(f"missing firmware_target for board '{board}'")
        plan.append((board, firmware_target))
    return plan


def all_selected_serials_empty(data: dict, selected_boards: set[str] | None) -> bool:
    """
    Return True when every board in the flash/build set has an empty ``serial_id``.

    Used to skip MCU cmake/cargo build and picotool when nothing can be flashed
    (e.g. so101 host-linux path with ``serial_id: ''``).
    """
    boards_map = data.get("boards", {}) or {}
    board_ids = (
        sorted(selected_boards) if selected_boards else sorted(boards_map.keys())
    )
    if not board_ids:
        return True
    for board in board_ids:
        serial = str((boards_map.get(board) or {}).get("serial_id") or "").strip()
        if serial:
            return False
    return True


def skip_mcu_reason(data: dict, selected_boards: set[str] | None) -> str:
    """Say why build/flash are skipped: Linux host boards, else blank serial_ids."""
    board_ids = sorted(selected_boards or (data.get("boards") or {}).keys())
    if board_ids and all(b.startswith("linux_") for b in board_ids):
        return f"Linux host firmware ({', '.join(board_ids)})"
    return "all selected boards have empty serial_id"
