"""Run native compatibility checks without touching real serial or USB devices."""
import os
from pathlib import Path
import platform
import select
import subprocess
import sys

import pytest

from collector.transports import serial
from tools.check_elf import READER, UVC, check, scan

VENDOR = Path(__file__).resolve().parents[1] / "vendor"
pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="Linux native packages")


def test_all_vendor_elf_requirements():
    paths = {path for path, arch in scan(VENDOR) if arch == "x86_64"}
    assert VENDOR / "serial_reader/bin/x86_64" / READER in paths
    for path in paths:
        check(path, "x86_64")
    for arch in ("x86_64", "aarch64"):
        check(VENDOR / "serial_reader/bin" / arch / READER, arch)
        check(VENDOR / "libuvc/lib" / arch / UVC, arch)
    assert (VENDOR / "libuvc" / UVC).read_bytes() == (VENDOR / "libuvc/lib/x86_64" / UVC).read_bytes()


@pytest.fixture
def port(monkeypatch):
    if platform.machine() not in ("x86_64", "aarch64"):
        pytest.skip("unsupported native reader architecture")
    monkeypatch.delenv("COLLECTOR_SERIAL_READER", raising=False)
    monkeypatch.setattr(serial, "_usb_serial_for_port", lambda _: "")
    master, slave = os.openpty()
    try:
        yield master, os.ttyname(slave)
    finally:
        os.close(slave)
        os.close(master)


def test_native_serial_handshake_and_io(port):
    master, name = port
    transport = serial.SerialTransport(name)
    try:
        assert transport.open()["reader_backend"] == transport.backend == "native_c"
        transport.reset_input()
        os.write(master, b"reply")
        assert transport.read(5, 1) == b"reply"
        assert transport.last_read_mono_ns and transport.last_read_wall_ns
        transport.write(b"command")
        assert select.select([master], [], [], 1)[0] and os.read(master, 7) == b"command"
    finally:
        transport.close()


@pytest.mark.parametrize("baud", ["12345", "115200bad", "0"])
def test_native_serial_rejects_unsupported_baud(port, baud):
    result = subprocess.run([serial._serial_reader_binary(), port[1], baud], capture_output=True, timeout=3)
    assert result.returncode and b"unsupported baud rate" in result.stderr
    assert result.stdout == b""


def test_reader_errors_do_not_change_backend(port, tmp_path, monkeypatch):
    transport = serial.SerialTransport(port[1])
    monkeypatch.setattr(serial, "__file__", str(tmp_path / "collector/transports/serial.py"))
    with pytest.raises(FileNotFoundError, match="native serial reader missing"):
        transport.open()
    binary = tmp_path / "vendor/serial_reader/bin" / platform.machine() / READER
    binary.parent.mkdir(parents=True)
    binary.write_text("#!/bin/sh\necho 'incompatible runtime' >&2\nexit 1\n")
    with pytest.raises(PermissionError, match="not executable"):
        transport.open()
    binary.chmod(0o755)
    with pytest.raises(OSError, match="incompatible runtime"):
        transport.open()
    assert transport._proc is None and transport._serial is None
    pytest.importorskip("serial")
    monkeypatch.setenv("COLLECTOR_SERIAL_READER", "pyserial")
    try:
        assert transport.open()["reader_backend"] == "pyserial"
    finally:
        transport.close()
