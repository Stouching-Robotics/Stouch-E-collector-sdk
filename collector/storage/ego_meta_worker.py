"""Isolated pure-stdlib worker process for Ego H.264 SEI parsing and CSV export.

Runs on its own CPU core with an independent Python GIL (~10 MB RSS, ~120 ms
startup). The parent process extracts only the tiny (~1 KB) SEI NAL unit(s)
from each H.264 access unit and streams them over a bounded non-blocking pipe,
keeping 100 KB video slices off this IPC path.
"""
from __future__ import annotations

from collections import deque
from dataclasses import asdict
import csv
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import threading
import time

from ..core.pipe_io import PipeWriter
from .durability import close_all, flush_file

from ..devices.ego_yctc.sei import (
    ACC_SCALE,
    DEFAULT_ACC_FSR_G,
    DEFAULT_GYRO_FSR_DPS,
    GYRO_SCALE,
    IMU_ACC_FSR_SEL_G,
    IMU_FSR_UNKNOWN,
    IMU_GYRO_FSR_SEL_DPS,
    V3,
    normalize_imu_config,
    parse_annex_b,
)

INIT_MAGIC = 0x454D4931   # "EMI1"
FRAME_MAGIC = 0x454D5431  # "EMT1"
INIT_HEADER = struct.Struct("<II")
FRAME_HEADER = struct.Struct("<IIQQQQII")


def extract_sei_bytes(payload: bytes) -> bytes:
    """Extract only Annex-B SEI NAL unit(s) (type 6) with 3-byte start codes, zero-copying video slices."""
    n = len(payload)
    pos = payload.find(b"\x00\x00\x01")
    chunks: list[bytes] | None = None
    first_chunk: bytes | None = None
    while pos >= 0:
        nal_start = pos + 3
        if nal_start >= n:
            break
        nxt = payload.find(b"\x00\x00\x01", nal_start)
        if nxt < 0:
            nal_end = n
        else:
            nal_end = nxt - 1 if (nxt > nal_start and payload[nxt - 1] == 0) else nxt
        if nal_end - nal_start > 1 and (payload[nal_start] & 0x1F) == 6:
            piece = payload[pos:nal_end]
            if first_chunk is None:
                first_chunk = piece
            else:
                if chunks is None:
                    chunks = [first_chunk]
                chunks.append(piece)
        pos = nxt
    if chunks is not None:
        return b"".join(chunks)
    return first_chunk if first_chunk is not None else b""


def _read_exact(handle, size: int, allow_eof: bool = False) -> bytes | None:
    buf = bytearray()
    while len(buf) < size:
        part = handle.read(size - len(buf))
        if not part:
            if allow_eof and not buf:
                return None
            raise EOFError("truncated ego_meta_worker stream")
        buf.extend(part)
    return bytes(buf)


def _open_csv(path: Path, fields: list[str]):
    handle = path.open("x", newline="", buffering=262144)
    writer = csv.writer(handle)
    writer.writerow(fields)
    return handle, writer


class EgoMetaProcess:
    """Parent-side bounded non-blocking IPC handle to one ego_meta_worker subprocess."""

    def __init__(self, root: Path, *, diagnostics_root: Path | None = None,
                 imu_config: dict | None = None, trust_sei_fsr: bool = False,
                 periodic_fsync_s: float | None = None, write_timeout_s: float = 5.0):
        self.root = Path(root)
        self.write_timeout_s = write_timeout_s
        self.submitted = 0
        self.result: dict = {}
        self.tail: deque[str] = deque(maxlen=24)
        self.finished = False
        self._ready = threading.Event()
        self._last_sent_imu_cfg = normalize_imu_config(imu_config)
        self.root.mkdir(parents=True, exist_ok=True)
        if diagnostics_root is not None:
            Path(diagnostics_root).mkdir(parents=True, exist_ok=True)

        env = os.environ.copy()
        package = str(Path(__file__).resolve().parents[2])
        env["PYTHONPATH"] = package + os.pathsep + env.get("PYTHONPATH", "")
        args = [sys.executable, "-m", "collector.storage.ego_meta_worker"]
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
        self._input = PipeWriter(self.process, "ego_meta_worker", self.write_timeout_s)

        init_payload = json.dumps({
            "root": str(self.root),
            "diagnostics_root": str(diagnostics_root) if diagnostics_root is not None else None,
            "imu_config": self._last_sent_imu_cfg,
            "trust_sei_fsr": bool(trust_sei_fsr),
            "periodic_fsync_s": periodic_fsync_s,
        }).encode("utf-8")
        try:
            self._send(INIT_HEADER.pack(INIT_MAGIC, len(init_payload)))
            self._send(init_payload)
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
        code = self.process.poll()
        if code is not None and not self.finished:
            if len(self.readers) > 1:
                self.readers[1].join(0.5)
            raise RuntimeError(f"ego_meta_worker exited early ({code}): " + "; ".join(self.tail))

    def wait_ready(self, timeout: float = 15.0) -> None:
        deadline = time.monotonic() + timeout
        while not self._ready.wait(0.05):
            self.check()
            if time.monotonic() >= deadline:
                self.abort()
                raise TimeoutError("ego_meta_worker preparation timed out")

    def _send(self, data: bytes) -> None:
        if not data:
            return
        self._input.write_all(data, self.check)

    def write(self, index: int, packet_seq: int, payload_len: int, host_us: int,
              recv_ms: int, sei_bytes: bytes, pkt_imu: dict | None = None) -> None:
        cfg_bytes = b""
        if pkt_imu is not None and pkt_imu != self._last_sent_imu_cfg:
            self._last_sent_imu_cfg = dict(pkt_imu)
            cfg_bytes = json.dumps(pkt_imu).encode("utf-8")
        hdr = FRAME_HEADER.pack(
            FRAME_MAGIC,
            index,
            packet_seq,
            payload_len,
            host_us,
            recv_ms,
            len(sei_bytes),
            len(cfg_bytes),
        )
        self._send(hdr + sei_bytes + cfg_bytes)
        self.submitted += 1

    def end_input(self) -> None:
        if not self.finished:
            self.finished = True
            try:
                self._input.close()
            except (OSError, ValueError):
                pass

    def wait(self, timeout: float = 30.0) -> dict:
        self.end_input()
        try:
            code = self.process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            self.abort()
            raise TimeoutError("ego_meta_worker did not drain before deadline") from None
        for reader in self.readers:
            reader.join(2)
        if code != 0:
            raise RuntimeError(f"ego_meta_worker failed ({code}): " + "; ".join(self.tail))
        if not self.result.get("closed") or self.result.get("frames") != self.submitted:
            raise RuntimeError(
                f"ego_meta_worker count mismatch: submitted={self.submitted}, worker={self.result}"
            )
        return dict(self.result)

    def abort(self) -> None:
        self.finished = True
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
    from .video import FRAME_COLUMNS, IMU_COLUMNS, RAW_IMU_COLUMNS
    stdin = sys.stdin.buffer
    init_hdr = _read_exact(stdin, INIT_HEADER.size, allow_eof=False)
    magic, cfg_len = INIT_HEADER.unpack(init_hdr)
    if magic != INIT_MAGIC or cfg_len <= 0 or cfg_len > 1024 * 1024:
        raise ValueError("invalid ego_meta_worker init header")
    cfg = json.loads(_read_exact(stdin, cfg_len).decode("utf-8"))

    root = Path(cfg["root"])
    root.mkdir(parents=True, exist_ok=True)
    diagnostics_raw = cfg.get("diagnostics_root")
    diagnostics = Path(diagnostics_raw) if diagnostics_raw else None
    if diagnostics is not None:
        diagnostics.mkdir(parents=True, exist_ok=True)

    imu_config = normalize_imu_config(cfg.get("imu_config"))
    sei_v8_confirmed = bool(cfg.get("trust_sei_fsr", False))
    last_sei_imu_config = None
    acc_scale = imu_config["acc_scale"] if imu_config else ACC_SCALE
    gyro_scale = imu_config["gyro_scale"] if imu_config else GYRO_SCALE
    periodic_fsync_s = cfg.get("periodic_fsync_s")

    frame_handle, frames_csv = _open_csv(root / "frames.csv", FRAME_COLUMNS)
    imu_handle, _ = _open_csv(root / "imu.csv", IMU_COLUMNS)
    raw_imu_handle, _ = _open_csv(root / "imu_raw.csv", RAW_IMU_COLUMNS)
    sei_handle = (diagnostics / "sei.jsonl").open("x", buffering=262144) if diagnostics else None
    handles = [frame_handle, imu_handle, raw_imu_handle]
    if sei_handle is not None:
        handles.append(sei_handle)

    frames = invalid_sei = raw_imu_count = imu_count = gyro_count = acc_count = mag_count = 0
    last_fsync = time.monotonic()

    try:
        print(json.dumps({"ready": True}), flush=True)
        while True:
            hdr = _read_exact(stdin, FRAME_HEADER.size, allow_eof=True)
            if hdr is None:
                break
            fmagic, index, packet_seq, payload_len, host_us, recv_ms, sei_len, cfg_len = FRAME_HEADER.unpack(hdr)
            if fmagic != FRAME_MAGIC or sei_len > 4 * 1024 * 1024 or cfg_len > 65536:
                raise ValueError("invalid ego_meta_worker frame header")
            sei_bytes = _read_exact(stdin, sei_len) if sei_len else b""
            if cfg_len:
                pkt_imu = normalize_imu_config(json.loads(_read_exact(stdin, cfg_len).decode("utf-8")))
                if pkt_imu is not None:
                    imu_config = pkt_imu
                    acc_scale = pkt_imu["acc_scale"]
                    gyro_scale = pkt_imu["gyro_scale"]

            records = parse_annex_b(sei_bytes) if sei_bytes else []
            invalid_sei += int(len(records) != 1)
            first = records[0] if records else None
            if first is not None:
                frames_csv.writerow([
                    index, payload_len, first.user_data_seq, first.frame_meta_generation,
                    first.left_exposure_start_pts_us, first.right_exposure_start_pts_us,
                    first.left_exposure_time_us, first.right_exposure_time_us,
                    first.left_gpio_trigger_index, first.right_gpio_trigger_index,
                    first.left_valid_flags, first.right_valid_flags,
                    len(first.gyro), len(first.acc), len(first.mag), host_us,
                ])
            else:
                frames_csv.writerow([index, payload_len] + [""] * 13 + [host_us])

            for record_index, record in enumerate(records):
                if sei_handle is not None:
                    sei_handle.write(json.dumps({"frame_index": index, **asdict(record)}) + "\n")
                if (record.version == V3 and not record.gyro and not record.acc
                        and record.imu_acc_fsr_sel == IMU_FSR_UNKNOWN
                        and record.imu_gyro_fsr_sel == IMU_FSR_UNKNOWN):
                    sei_v8_confirmed = True
                g_scale = gyro_scale
                a_scale = acc_scale
                if imu_config is None and sei_v8_confirmed and record.version == V3:
                    acc_g = IMU_ACC_FSR_SEL_G.get(record.imu_acc_fsr_sel)
                    gyro_dps = IMU_GYRO_FSR_SEL_DPS.get(record.imu_gyro_fsr_sel)
                    if acc_g is not None or gyro_dps is not None:
                        sei_cfg = normalize_imu_config({
                            "accel_fsr_g": acc_g if acc_g is not None else DEFAULT_ACC_FSR_G,
                            "gyro_fsr_dps": gyro_dps if gyro_dps is not None else DEFAULT_GYRO_FSR_DPS,
                        }, source="sei_v3_fsr")
                        if sei_cfg is not None:
                            g_scale = sei_cfg["gyro_scale"]
                            a_scale = sei_cfg["acc_scale"]
                            last_sei_imu_config = sei_cfg

                raw_lines = []
                imu_lines = []
                raw_prefix = (
                    f"{index},{packet_seq},{record_index},{record.user_data_seq},"
                    f"{record.frame_meta_generation},{record.imu_generation},"
                )
                raw_suffix = (
                    f",{record.left_gpio_trigger_index},{record.right_gpio_trigger_index},"
                    f"{record.left_start_line_rx_pts_us},{record.right_start_line_rx_pts_us},"
                    f"{record.left_pwm_rise_pts_us},{record.right_video_frame_time_ref_pts_us},"
                    f"{record.left_exposure_start_pts_us},{record.right_exposure_start_pts_us}\r\n"
                )
                for sensor, samples, scale in (("gyro", record.gyro, g_scale), ("acc", record.acc, a_scale), ("mag", record.mag, None)):
                    if not samples:
                        continue
                    if sensor == "mag":
                        for sample_index, sample in enumerate(samples):
                            x, y, z = sample[:3]
                            temperature = sample[4]
                            stamp = sample[-1]
                            raw_lines.append(f"{raw_prefix}mag,{sample_index},{x},{y},{z},{temperature},{stamp}{raw_suffix}")
                        n_s = len(samples)
                        raw_imu_count += n_s
                        mag_count += n_s
                    else:
                        for sample_index, sample in enumerate(samples):
                            x, y, z, temperature, stamp = sample
                            raw_lines.append(f"{raw_prefix}{sensor},{sample_index},{x},{y},{z},{temperature},{stamp}{raw_suffix}")
                            imu_lines.append(f"{recv_ms},{index},{sensor},{stamp},{x},{y},{z},{temperature},{x*scale},{y*scale},{z*scale}\r\n")
                        n_s = len(samples)
                        raw_imu_count += n_s
                        imu_count += n_s
                        if sensor == "gyro":
                            gyro_count += n_s
                        else:
                            acc_count += n_s
                if raw_lines:
                    raw_imu_handle.write("".join(raw_lines))
                if imu_lines:
                    imu_handle.write("".join(imu_lines))

            frames += 1
            if frames == 1:
                last_fsync = time.monotonic()
            if periodic_fsync_s is not None and (time.monotonic() - last_fsync) >= periodic_fsync_s:
                last_fsync = time.monotonic()
                for h in handles:
                    flush_file(h)

        for h in handles:
            flush_file(h)
    finally:
        primary_error = sys.exc_info()[1]
        try:
            close_all(handles)
        except OSError:
            if primary_error is None:
                raise

    print(json.dumps({
        "closed": True,
        "frames": frames,
        "invalid_sei": invalid_sei,
        "raw_imu_count": raw_imu_count,
        "imu_count": imu_count,
        "gyro_count": gyro_count,
        "acc_count": acc_count,
        "mag_count": mag_count,
        "imu_config": imu_config,
        "last_sei_imu_config": last_sei_imu_config,
    }), flush=True)


if __name__ == "__main__":
    try:
        _worker_main()
    except Exception as exc:
        print(f"{type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
        raise SystemExit(1)
