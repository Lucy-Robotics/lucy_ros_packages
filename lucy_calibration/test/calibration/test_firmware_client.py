"""The socket client, against a local server speaking the firmware's protocol."""

from __future__ import annotations

import json
import os
import socket
import tempfile
import threading

from lucy_calibration.firmware_client import FirmwareBackend
from lucy_calibration.firmware_client import FirmwareUnreachable
from lucy_calibration.firmware_client import records_argument
from lucy_calibration.firmware_client import socket_path
import pytest


def test_socket_path_follows_the_firmware(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    assert socket_path("so_arm") == tmp_path / "lucy" / "so_arm.sock"


def test_records_are_encoded_for_restore():
    records = [
        {"id": 1, "homing_offset": -250, "min_limit": 700, "max_limit": 3300},
        {"id": 2, "homing_offset": 0, "min_limit": 0, "max_limit": 4095},
    ]
    assert records_argument(records) == "1:-250:700:3300,2:0:0:4095"


@pytest.fixture
def short_runtime_dir(monkeypatch):
    with tempfile.TemporaryDirectory(dir="/tmp") as path:
        monkeypatch.setenv("XDG_RUNTIME_DIR", path)
        yield


@pytest.fixture
def firmware(short_runtime_dir):
    path = socket_path("node")
    path.parent.mkdir()
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(str(path))
    server.listen()
    seen: list[str] = []

    def serve():
        conn, _ = server.accept()
        with conn, conn.makefile("r") as lines:
            for line in lines:
                seen.append(line.strip())
                conn.sendall(json.dumps({"ok": True}).encode() + b"\n")

    threading.Thread(target=serve, daemon=True).start()
    yield seen
    server.close()


@pytest.mark.skipif(
    not hasattr(socket, "AF_UNIX"), reason="Windows Python has no Unix sockets"
)
def test_eeprom_requests_name_the_adapter(firmware):
    backend = FirmwareBackend("node")
    backend.status()
    backend.set_half_turn("ABC")
    backend.restore_homing(
        "ABC", [{"id": 1, "homing_offset": 5, "min_limit": 0, "max_limit": 4095}]
    )
    backend.close()
    assert firmware == ["status", "set_half_turn ABC", "restore_homing ABC 1:5:0:4095"]


def test_no_firmware_is_a_clean_error(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    with pytest.raises(FirmwareUnreachable):
        FirmwareBackend("absent").status()


def test_windows_without_unix_sockets_is_a_clean_error(monkeypatch):
    monkeypatch.delenv("XDG_RUNTIME_DIR", raising=False)
    monkeypatch.delattr(socket, "AF_UNIX", raising=False)
    monkeypatch.delattr(os, "geteuid", raising=False)
    with pytest.raises(FirmwareUnreachable):
        FirmwareBackend("node").status()
