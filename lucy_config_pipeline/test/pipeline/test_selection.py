from pathlib import Path

from lucy_calibration.store import ConfigStore
from lucy_config_pipeline.core.pipeline.selection import all_selected_serials_empty
from lucy_config_pipeline.core.pipeline.selection import board_build_plan
from lucy_config_pipeline.core.pipeline.selection import is_mega_board
from lucy_config_pipeline.core.pipeline.selection import resolve_firmware_paths
from lucy_config_pipeline.core.pipeline.selection import resolve_mapping_input
from lucy_config_pipeline.core.pipeline.selection import select_boards_to_process
import pytest


def test_resolve_mapping_input_active_and_named(tmp_path: Path):
    store = ConfigStore(tmp_path / "hardware")
    store.ensure_layout()
    store.write_named_yaml("default", "version: 1\nrobot_name: t\n")
    store.write_named_yaml("alt", "version: 1\nrobot_name: alt\n")
    store.activate("default")

    name, txt = resolve_mapping_input(store, "")
    assert name == "default"
    assert "robot_name: t" in txt

    name, txt = resolve_mapping_input(store, "alt")
    assert name == "alt"
    assert "robot_name: alt" in txt


def test_resolve_mapping_input_from_yaml_path(tmp_path: Path):
    store = ConfigStore(tmp_path / "hardware")
    store.ensure_layout()

    p = tmp_path / "custom.yaml"
    p.write_text("version: 1\nrobot_name: custom\n", encoding="utf-8")

    name, txt = resolve_mapping_input(store, str(p))
    assert name == "custom"
    assert "robot_name: custom" in txt


def test_select_boards_to_process():
    data = {"boards": {"rp2040_left_arm": {}, "rp2040_right_arm": {}}}

    assert select_boards_to_process(data, []) is None
    assert select_boards_to_process(data, ["rp2040_left_arm"]) == {"rp2040_left_arm"}

    with pytest.raises(ValueError, match="unknown boards"):
        select_boards_to_process(data, ["rp2040_foo"])


def test_resolve_firmware_paths_relative(tmp_path: Path):
    data = {
        "firmware": {
            "source_dir": "micro_ros_raspberrypi_pico_sdk",
            "build_dir": "build",
        }
    }
    paths = resolve_firmware_paths(data, tmp_path)
    assert paths.source_dir == (tmp_path / "micro_ros_raspberrypi_pico_sdk").resolve()
    assert (
        paths.build_dir
        == (tmp_path / "micro_ros_raspberrypi_pico_sdk" / "build").resolve()
    )


def test_resolve_firmware_paths_requires_source_dir(tmp_path: Path):
    with pytest.raises(ValueError, match="missing firmware.source_dir"):
        resolve_firmware_paths({"firmware": {}}, tmp_path)


def test_board_build_plan_all_and_selected():
    data = {
        "boards": {
            "rp2040_left_arm": {"firmware_target": "pico_micro_ros_left_arm"},
            "rp2040_right_arm": {"firmware_target": "pico_micro_ros_right_arm"},
        }
    }

    all_plan = board_build_plan(data, None)
    assert all_plan == [
        ("rp2040_left_arm", "pico_micro_ros_left_arm"),
        ("rp2040_right_arm", "pico_micro_ros_right_arm"),
    ]

    selected_plan = board_build_plan(data, {"rp2040_right_arm"})
    assert selected_plan == [("rp2040_right_arm", "pico_micro_ros_right_arm")]


def test_board_build_plan_requires_firmware_target():
    data = {"boards": {"rp2040_right_arm": {}}}
    with pytest.raises(ValueError, match="missing firmware_target"):
        board_build_plan(data, {"rp2040_right_arm"})


def test_all_selected_serials_empty():
    data = {
        "boards": {
            "rp2040_so_arm": {"serial_id": "", "firmware_target": "lucy_so_arm"},
            "rp2040_left_arm": {"serial_id": "ABC", "firmware_target": "lucy_left"},
        }
    }
    assert all_selected_serials_empty(data, {"rp2040_so_arm"}) is True
    assert all_selected_serials_empty(data, None) is False
    assert all_selected_serials_empty(data, {"rp2040_left_arm"}) is False


@pytest.mark.parametrize(
    "firmware",
    [
        {"source_dir": "/etc"},
        {"source_dir": "../outside"},
        {"source_dir": "fw", "build_dir": "../../outside"},
        {"source_dir": "fw", "build_dir": "/tmp/build"},
    ],
)
def test_resolve_firmware_paths_stays_inside_the_workspace(
    tmp_path: Path, firmware: dict
):
    with pytest.raises(ValueError, match="must stay inside"):
        resolve_firmware_paths({"firmware": firmware}, tmp_path)


def test_mega_boards_are_built_and_flashed_by_the_pipeline():
    data = {
        "boards": {
            "mega_left": {
                "serial_id": "ABC",
                "board_class": "i2c_pwm_only",
                "firmware_target": "arduino_mega",
            },
            "rp2040_left_arm": {"serial_id": "", "firmware_target": "lucy_left"},
        }
    }
    assert board_build_plan(data, None) == [
        ("mega_left", "arduino_mega"),
        ("rp2040_left_arm", "lucy_left"),
    ]
    assert all_selected_serials_empty(data, None) is False
    assert is_mega_board(data["boards"]["mega_left"])
    assert not is_mega_board(data["boards"]["rp2040_left_arm"])
