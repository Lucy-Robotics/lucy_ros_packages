from pathlib import Path

from lucy_robot_bringup import robot


def test_source_root_prefers_workspace_src_next_to_install(tmp_path, monkeypatch):
    share = tmp_path / "install" / "demo" / "share" / "demo"
    src = tmp_path / "src" / "demo"
    share.mkdir(parents=True)
    src.mkdir(parents=True)
    monkeypatch.chdir(tmp_path / "install")
    assert robot.robot_source_root("demo", share) == src


def test_source_root_falls_back_to_share_without_sources(tmp_path, monkeypatch):
    share = tmp_path / "opt" / "share" / "demo"
    share.mkdir(parents=True)
    monkeypatch.chdir(tmp_path)
    assert robot.robot_source_root("demo", share) == share


def _robot_share(root: Path, manifest: str) -> Path:
    (root / "config").mkdir(parents=True)
    (root / "description").mkdir()
    (root / "config" / manifest).write_text("{}\n")
    return root


def test_robot_share_needs_manifest_and_description(tmp_path):
    assert robot.is_robot_share(_robot_share(tmp_path / "a", "robot.yaml"))
    assert robot.is_robot_share(_robot_share(tmp_path / "b", "control.launch.yaml"))
    (tmp_path / "c" / "description").mkdir(parents=True)
    assert not robot.is_robot_share(tmp_path / "c")


def test_discovery_lists_only_robot_packages(tmp_path, monkeypatch):
    _robot_share(tmp_path / "share" / "arm", "robot.yaml")
    (tmp_path / "share" / "tool").mkdir(parents=True)
    monkeypatch.setattr(
        robot,
        "get_packages_with_prefixes",
        lambda: {"arm": str(tmp_path), "tool": str(tmp_path)},
    )
    assert robot.discover_robot_packages() == ["arm"]


def test_default_robot_prefers_inmoov_among_several(monkeypatch):
    monkeypatch.setattr(
        robot, "discover_robot_packages", lambda: ["arm", "inmoov_urdf", "thais"]
    )
    assert robot.default_robot_package() == "inmoov_urdf"


def test_default_robot_is_first_or_empty(monkeypatch):
    monkeypatch.setattr(robot, "discover_robot_packages", lambda: ["b_arm", "c_arm"])
    assert robot.default_robot_package() == "b_arm"
    monkeypatch.setattr(robot, "discover_robot_packages", lambda: [])
    assert robot.default_robot_package() == ""
