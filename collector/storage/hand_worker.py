"""Isolated worker subprocess hosting one HandWriter on its own CPU core / GIL.

Moves glove/fingertip wire filtering, frame parsing, NumPy/PyArrow Parquet
compression, CSV writing, and periodic fsync completely off the parent
recording process's GIL.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import threading
import time

from ..core.pipe_io import PipeWriter

from .config import ReferenceConfig, TimeCompensation

INIT_MAGIC = 0x484E4449  # "HNDI"
MSG_MAGIC = 0x484E4431   # "HND1"
INIT_HEADER = struct.Struct("<II")
# magic(u32), op(u8), pad(3B), payload_len(u32), a(i64), b(i64), c(i64)
MSG_HEADER = struct.Struct("<IB3xIqqq")

OP_WIRE = 1
OP_PRIME = 2
OP_PACKET = 3
OP_SET_WINDOW = 4


def _read_exact(handle, size: int, allow_eof: bool = False) -> bytes | None:
    buf = bytearray()
    while len(buf) < size:
        part = handle.read(size - len(buf))
        if not part:
            if allow_eof and not buf:
                return None
            raise EOFError("truncated hand_worker stream")
        buf.extend(part)
    return bytes(buf)


@dataclass(frozen=True)
class _WorkerPacket:
    payload: bytes
    host_ns: int
    wall_ns: int


class HandProcess:
    """Drop-in subprocess proxy for HandWriter with identical ReferenceSink API."""

    def __init__(self, root, kind, side, identity, config, compensation, wall_time,
                 diagnostics_root=None, *, baseline=None, nominal_hz=None, write_timeout_s=5.0):
        self.root = Path(root)
        self.kind = kind
        self.side = side
        self.identity = dict(identity or {})
        self.config = config
        self.compensation = compensation
        self.wall_time = wall_time
        self.diagnostics = Path(diagnostics_root) if diagnostics_root is not None else None
        self.baseline = dict(baseline) if isinstance(baseline, dict) else None
        self.nominal_hz = nominal_hz
        self.write_timeout_s = write_timeout_s
        self.recording_window = None

        self.process: subprocess.Popen | None = None
        self.readers: list[threading.Thread] = []
        self.result: dict = {}
        self.tail: deque[str] = deque(maxlen=24)
        self.finished = False
        self._window_sent = False
        self._ready = threading.Event()
        self._last_comp_version = -1

    def prepare(self) -> None:
        if self.process is not None:
            return
        self.root.mkdir(parents=True, exist_ok=True)
        if self.diagnostics is not None:
            self.diagnostics.mkdir(parents=True, exist_ok=True)
        env = os.environ.copy()
        package = str(Path(__file__).resolve().parents[2])
        env["PYTHONPATH"] = package + os.pathsep + env.get("PYTHONPATH", "")
        args = [sys.executable, "-m", "collector.storage.hand_worker"]
        popen_extra = ({"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP}
                       if os.name == "nt" else {"start_new_session": True})
        self.process = subprocess.Popen(
            args,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=0,
            env=env,
            **popen_extra,
        )
        self.readers = [
            threading.Thread(target=self._read, args=(self.process.stdout, False), daemon=True),
            threading.Thread(target=self._read, args=(self.process.stderr, True), daemon=True),
        ]
        for reader in self.readers:
            reader.start()
        self._input = PipeWriter(self.process, f"hand_worker ({self.kind}/{self.side})", self.write_timeout_s)

        comp_ms, comp_ver = self.compensation.snapshot() if self.compensation is not None else (0.0, 0)
        self._last_comp_version = comp_ver
        init_payload = json.dumps({
            "root": str(self.root),
            "kind": self.kind,
            "side": self.side,
            "identity": self.identity,
            "config": self.config.as_dict(),
            "initial_compensation_ms": comp_ms,
            "diagnostics_root": str(self.diagnostics) if self.diagnostics is not None else None,
            "baseline": self.baseline,
            "nominal_hz": self.nominal_hz,
        }, default=str).encode("utf-8")
        try:
            self._send(INIT_HEADER.pack(INIT_MAGIC, len(init_payload)))
            self._send(init_payload)
            self.wait_ready(self.config.finish_timeout_s)
        except Exception:
            self.abort()
            raise

    def _read(self, handle, is_error: bool) -> None:
        try:
            while line := handle.readline():
                if is_error:
                    self.tail.append(line.decode(errors="replace").strip())
                else:
                    try:
                        msg = json.loads(line)
                        self.result = msg
                        if msg.get("ready"):
                            self._ready.set()
                    except ValueError:
                        pass
        finally:
            handle.close()

    def check(self) -> None:
        if self.process is None:
            return
        code = self.process.poll()
        if code is not None and not self.finished:
            if len(self.readers) > 1:
                self.readers[1].join(0.5)
            raise RuntimeError(f"hand_worker ({self.kind}/{self.side}) exited early ({code}): " + "; ".join(self.tail))

    def wait_ready(self, timeout: float = 30.0) -> None:
        deadline = time.monotonic() + timeout
        while not self._ready.wait(0.05):
            self.check()
            if time.monotonic() >= deadline:
                self.abort()
                raise TimeoutError(f"hand_worker ({self.kind}/{self.side}) preparation timed out")

    def _send(self, data: bytes) -> None:
        if not data:
            return
        if self.process is None:
            self.prepare()
        self._input.write_all(data, self.check)

    def wire(self, data: bytes, wall_ns: int, mono_ns: int) -> None:
        self._send(MSG_HEADER.pack(MSG_MAGIC, OP_WIRE, len(data), int(wall_ns), int(mono_ns), 0) + data)

    def prime(self, packet) -> None:
        wall_ns = int(self.wall_time(packet))
        payload = packet.payload
        self._send(MSG_HEADER.pack(MSG_MAGIC, OP_PRIME, len(payload), wall_ns, int(packet.host_ns), 0) + payload)

    def packet(self, packet) -> None:
        wall_ns = int(self.wall_time(packet))
        payload = packet.payload
        comp_us = -2**62
        if self.compensation is not None:
            comp_ms, comp_ver = self.compensation.snapshot()
            if comp_ver != self._last_comp_version:
                self._last_comp_version = comp_ver
                comp_us = round(comp_ms * 1000)
        self._send(MSG_HEADER.pack(MSG_MAGIC, OP_PACKET, len(payload), wall_ns, int(packet.host_ns), comp_us) + payload)

    def end_input(self) -> None:
        if self.process is None or self.finished:
            return
        try:
            if not self._window_sent and self.recording_window is not None:
                self._window_sent = True
                raw = json.dumps(self.recording_window).encode("utf-8")
                self._send(MSG_HEADER.pack(MSG_MAGIC, OP_SET_WINDOW, len(raw), 0, 0, 0) + raw)
        finally:
            self.finished = True
            self._input.close()

    def close(self, timeout: float | None = None) -> dict:
        if self.process is None:
            return {}
        wait_s = self.config.finish_timeout_s if timeout is None else timeout
        self.end_input()
        try:
            code = self.process.wait(timeout=wait_s)
        except subprocess.TimeoutExpired:
            self.abort()
            raise TimeoutError(f"hand_worker ({self.kind}/{self.side}) did not drain before deadline") from None
        for reader in self.readers:
            reader.join(2)
        if code != 0:
            raise RuntimeError(f"hand_worker ({self.kind}/{self.side}) failed ({code}): " + "; ".join(self.tail))
        if not self.result.get("closed"):
            raise RuntimeError(f"hand_worker ({self.kind}/{self.side}) exited without final metadata")
        return dict(self.result.get("metadata") or {})

    def abort(self) -> None:
        self.finished = True
        if self.process is None:
            return
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        try:
            self._input.close()
        except (OSError, ValueError):
            pass
        for reader in self.readers:
            reader.join(2)


def _worker_main() -> None:
    try:
        import pyarrow as _pa
        _pa.set_cpu_count(1)
        _pa.set_io_thread_count(1)
    except Exception:
        pass
    from .hands import HandWriter

    stdin = sys.stdin.buffer
    init_hdr = _read_exact(stdin, INIT_HEADER.size, allow_eof=False)
    magic, cfg_len = INIT_HEADER.unpack(init_hdr)
    if magic != INIT_MAGIC or cfg_len <= 0 or cfg_len > 16 * 1024 * 1024:
        raise ValueError("invalid hand_worker init header")
    cfg = json.loads(_read_exact(stdin, cfg_len).decode("utf-8"))

    comp = TimeCompensation(float(cfg.get("initial_compensation_ms", 0.0)))
    ref_cfg = ReferenceConfig.parse(cfg["config"])
    writer = HandWriter(
        cfg["root"],
        cfg["kind"],
        cfg["side"],
        cfg.get("identity") or {},
        ref_cfg,
        comp,
        lambda pkt: pkt.wall_ns,
        diagnostics_root=cfg.get("diagnostics_root"),
        baseline=cfg.get("baseline"),
        nominal_hz=cfg.get("nominal_hz"),
    )

    closed = False
    try:
        print(json.dumps({"ready": True}), flush=True)
        while True:
            hdr = _read_exact(stdin, MSG_HEADER.size, allow_eof=True)
            if hdr is None:
                break
            mmagic, op, length, a, b, c = MSG_HEADER.unpack(hdr)
            if mmagic != MSG_MAGIC or length > 16 * 1024 * 1024:
                raise ValueError("invalid hand_worker message header")
            payload = _read_exact(stdin, length) if length else b""
            if op == OP_WIRE:
                writer.wire(payload, a, b)
            elif op == OP_PRIME:
                writer.prime(_WorkerPacket(payload=payload, host_ns=b, wall_ns=a))
            elif op == OP_PACKET:
                if c != -2**62:
                    comp.set_ms(c / 1000.0)
                writer.packet(_WorkerPacket(payload=payload, host_ns=b, wall_ns=a))
            elif op == OP_SET_WINDOW:
                writer.recording_window = json.loads(payload.decode("utf-8"))
            else:
                raise ValueError(f"unknown hand_worker op {op}")
        closed = True
        metadata = writer.close()
    except BaseException:
        if not closed:
            try:
                writer.close()
            except Exception:
                pass
        raise

    print(json.dumps({"closed": True, "metadata": metadata}), flush=True)


if __name__ == "__main__":
    try:
        _worker_main()
    except Exception as exc:
        print(f"{type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
        raise SystemExit(1)
