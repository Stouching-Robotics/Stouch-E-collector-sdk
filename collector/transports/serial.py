"""Linux x86_64/aarch64 use the timestamping C reader. pyserial is an explicit debug option."""
from __future__ import annotations

import os
from pathlib import Path
import platform
import select
import struct
import subprocess
import time
from typing import Any

from ..core.pipe_io import PipeWriter
from ..platforms.clock import monotonic_to_host_ns
from .base import Transport

_HDR_STRUCT = struct.Struct("<IIqq")
_MAGIC_DATA = 0x52445253   # "SRDR"
_MAGIC_RESET = 0x52535453  # "SRST"


def _serial_reader_binary() -> Path | None:
    if platform.system() != "Linux":
        return None
    if os.environ.get("COLLECTOR_SERIAL_READER", "").strip().lower() == "pyserial":
        return None
    arch = platform.machine().lower()
    arch = {"arm64": "aarch64", "amd64": "x86_64"}.get(arch, arch)
    if arch not in ("x86_64", "aarch64"):
        return None
    candidate = (
        Path(__file__).resolve().parents[2]
        / "vendor" / "serial_reader" / "bin" / arch / "collector-serial-reader"
    )
    if not candidate.is_file():
        raise FileNotFoundError(f"native serial reader missing: {candidate}")
    if not os.access(candidate, os.X_OK):
        raise PermissionError(f"native serial reader not executable: {candidate}")
    return candidate


def _usb_serial_for_port(port: str) -> str:
    try:
        target = str(Path(port).resolve())
    except OSError:
        target = port
    try:
        for entry in list_ports():
            device = entry.get("device") or ""
            try:
                resolved = str(Path(device).resolve())
            except OSError:
                resolved = device
            if device == port or resolved == target:
                serial_number = entry.get("serial_number")
                return str(serial_number).strip() if serial_number else ""
    except Exception:
        return ""
    return ""


def _read_exact_fd(fd: int, size: int, deadline: float | None = None) -> bytes:
    buf = bytearray()
    while len(buf) < size:
        if deadline is not None:
            remain = deadline - time.monotonic()
            if remain <= 0:
                break
            r, _, _ = select.select([fd], [], [], remain)
            if not r:
                break
        chunk = os.read(fd, size - len(buf))
        if not chunk:
            break
        buf.extend(chunk)
    return bytes(buf)


class SerialTransport(Transport):
    def __init__(self, port: str, baudrate: int = 115200):
        self.port, self.baudrate = port, baudrate
        self._serial: Any = None
        self._proc: subprocess.Popen | None = None
        self._stdout_fd: int = -1
        self._input: PipeWriter | None = None
        self._overflow = bytearray()
        self.last_read_mono_ns: int | None = None
        self.last_read_wall_ns: int | None = None
        self.backend: str = "pyserial"

    def open(self) -> dict[str, Any]:
        usb_serial = _usb_serial_for_port(self.port)
        binary = _serial_reader_binary()
        if binary is not None:
            try:
                popen_extra = ({"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP}
                               if os.name == "nt" else {"start_new_session": True})
                proc = subprocess.Popen(
                    [str(binary), self.port, str(int(self.baudrate))],
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    bufsize=0,
                    **popen_extra,
                )
            except OSError as exc:
                raise OSError(f"cannot start native serial reader {binary} for {self.port}: {exc}") from exc
            stdout_fd = proc.stdout.fileno()
            try:
                writer = PipeWriter(proc, f"serial reader {self.port}", 1.0)
                banner = _read_exact_fd(stdout_fd, 8, deadline=time.monotonic() + 2.0)
                if banner != b"SRDR_OK\n":
                    raise OSError(f"unexpected banner {banner!r}")
            except OSError as exc:
                proc.kill()
                _, err = proc.communicate(timeout=1.0)
                detail = err.decode("utf-8", "replace").strip() or str(exc)
                raise OSError(f"native serial reader failed for {self.port}: {detail}") from exc
            self._input = writer
            self._proc = proc
            self._stdout_fd = stdout_fd
            self._overflow.clear()
            self.last_read_mono_ns = None
            self.last_read_wall_ns = None
            self.backend = "native_c"
            return {
                "port": self.port,
                "baudrate": self.baudrate,
                "serial": usb_serial,
                "usb_serial": usb_serial,
                "reader_backend": "native_c",
            }

        import serial                       # imported late: only needed with hardware
        self._serial = serial.Serial(self.port, self.baudrate, timeout=0.05,
                                     write_timeout=1.0, exclusive=True)
        self.last_read_mono_ns = None
        self.last_read_wall_ns = None
        self.backend = "pyserial"
        return {"port": self.port, "baudrate": self.baudrate,
                "serial": usb_serial, "usb_serial": usb_serial,
                "reader_backend": "pyserial"}

    def _read_chunk(self, timeout: float) -> tuple[int, bytes, int, int] | None:
        if self._stdout_fd < 0:
            raise OSError("serial reader is closed")
        r, _, _ = select.select([self._stdout_fd], [], [], max(0.0, timeout))
        if not r:
            return None
        hdr = _read_exact_fd(self._stdout_fd, _HDR_STRUCT.size)
        if len(hdr) != _HDR_STRUCT.size:
            err = self._proc.stderr if self._proc is not None else None
            detail = err.read().decode("utf-8", "replace").strip() if err else ""
            raise OSError(f"serial reader closed on {self.port}: {detail or 'end of stream'}")
        magic, length, mono_ns, wall_ns = _HDR_STRUCT.unpack(hdr)
        if length > 65536:
            raise OSError(f"invalid serial reader chunk length {length}")
        payload = _read_exact_fd(self._stdout_fd, length) if length else b""
        if len(payload) != length:
            raise OSError(f"truncated serial reader chunk on {self.port}")
        return magic, payload, mono_ns, wall_ns

    def read(self, max_bytes: int, timeout: float) -> bytes:
        if self._proc is not None:
            if self._overflow:
                out = bytes(self._overflow[:max_bytes])
                del self._overflow[:max_bytes]
                return out
            deadline = time.monotonic() + max(0.0, timeout)
            while True:
                remain = max(0.0, deadline - time.monotonic())
                item = self._read_chunk(remain)
                if item is None:
                    return b""
                magic, payload, mono_ns, wall_ns = item
                if magic == _MAGIC_RESET:
                    continue
                if magic != _MAGIC_DATA:
                    raise OSError(f"invalid serial reader magic {magic:#x}")
                self.last_read_mono_ns = monotonic_to_host_ns(mono_ns)
                self.last_read_wall_ns = wall_ns
                if len(payload) <= max_bytes:
                    return payload
                self._overflow.extend(payload[max_bytes:])
                return payload[:max_bytes]

        if self._serial.timeout != timeout:
            self._serial.timeout = timeout
        first = self._serial.read(1)
        if not first:
            return b""
        waiting = min(self._serial.in_waiting, max_bytes - 1)
        return first + (self._serial.read(waiting) if waiting else b"")

    def write(self, data: bytes) -> None:
        raw = bytes(data)
        if self._proc is not None:
            self._input.write_all(b"W" + struct.pack("<I", len(raw)) + raw)
            return
        if self._serial.write(raw) != len(raw):
            raise OSError(f"short serial write on {self.port}")

    def reset_input(self) -> None:
        if self._proc is not None:
            self._overflow.clear()
            self._input.write_all(b"R")
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                item = self._read_chunk(max(0.0, deadline - time.monotonic()))
                if item is None:
                    break
                if item[0] == _MAGIC_RESET:
                    return
            raise TimeoutError(f"serial reader reset timed out on {self.port}")
        self._serial.reset_input_buffer()

    def close(self) -> None:
        if self._proc is not None:
            proc = self._proc
            self._proc = None
            self._stdout_fd = -1
            self._overflow.clear()
            try:
                if proc.stdin and not proc.stdin.closed:
                    try:
                        self._input.write_all(b"Q")
                    finally:
                        self._input.close()
            except (OSError, ValueError):
                pass
            finally:
                self._input = None
            try:
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                    proc.wait(timeout=1.0)
                except Exception:
                    pass
            for stream in (proc.stdout, proc.stderr):
                try:
                    if stream and not stream.closed:
                        stream.close()
                except Exception:
                    pass
            return
        if self._serial is not None:
            self._serial.close()
            self._serial = None


def list_ports() -> list[dict[str, Any]]:
    """All serial ports with USB identity, for discovery."""
    from serial.tools import list_ports as tool
    return [{"device": p.device, "vid": p.vid, "pid": p.pid, "serial_number": p.serial_number,
             "location": p.location, "description": p.description} for p in tool.comports()]
