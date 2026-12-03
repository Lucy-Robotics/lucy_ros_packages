from pathlib import Path

from lucy_config_generator.robot_manifest import load_robot_manifest
from lucy_robot_bringup.selection import RobotSelection
import pytest

FIXTURE_ROBOT = Path(__file__).parent / "fixtures" / "demo_robot"


@pytest.fixture
def demo_robot() -> RobotSelection:
    return RobotSelection(
        package="demo_robot",
        root=FIXTURE_ROBOT,
        manifest=load_robot_manifest(FIXTURE_ROBOT),
        config_override="",
    )
