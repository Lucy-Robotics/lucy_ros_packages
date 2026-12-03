import json

from lucy_control_supervisor import state_file


def test_default_paths_follow_the_environment(monkeypatch, tmp_path):
    monkeypatch.setenv("LUCY_CONTROL_STATE_FILE", str(tmp_path / "s"))
    assert state_file.control_state_file() == tmp_path / "s"


def test_default_paths_are_per_user_in_the_temp_dir(monkeypatch, tmp_path):
    monkeypatch.delenv("LUCY_CONTROL_STATE_FILE", raising=False)
    monkeypatch.setattr(state_file.tempfile, "gettempdir", lambda: str(tmp_path))
    monkeypatch.setattr(state_file.os, "getuid", lambda: 77, raising=False)
    assert state_file.control_state_file() == tmp_path / "lucy_control_state.77"


def test_write_state_replaces_atomically_and_leaves_no_temp_file(tmp_path):
    path = tmp_path / "state"
    assert state_file.write_state(path, {"state": "READY", "seq": 1})
    assert state_file.write_state(path, {"state": "FAULT", "seq": 2})
    assert json.loads(path.read_text()) == {"state": "FAULT", "seq": 2}
    assert [p.name for p in tmp_path.iterdir()] == ["state"]


def test_write_state_uses_os_replace(tmp_path, monkeypatch):
    calls = []
    real = state_file.os.replace
    monkeypatch.setattr(
        state_file.os, "replace", lambda a, b: (calls.append((a, b)), real(a, b))
    )
    state_file.write_state(tmp_path / "state", {})
    assert len(calls) == 1 and calls[0][1] == tmp_path / "state"


def test_write_state_survives_a_missing_directory(tmp_path):
    assert not state_file.write_state(tmp_path / "nope" / "state", {"a": 1})


def test_write_state_drops_its_temp_file_when_the_payload_is_not_json(tmp_path):
    assert not state_file.write_state(tmp_path / "state", {"bad": object()})
    assert list(tmp_path.iterdir()) == []


def test_write_state_survives_a_temp_file_it_cannot_remove(tmp_path, monkeypatch):
    monkeypatch.setattr(state_file.os, "unlink", lambda p: _oserror())
    assert not state_file.write_state(tmp_path / "state", {"bad": object()})


def _oserror():
    raise OSError("busy")


def test_remove_state_deletes_the_file_and_ignores_a_missing_one(tmp_path):
    path = tmp_path / "state"
    state_file.write_state(path, {})
    state_file.remove_state(path)
    state_file.remove_state(path)
    assert not path.exists()
