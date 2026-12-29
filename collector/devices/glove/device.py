"""Tactile glove: free-running, no sync line. Only timestamps are recorded.

What is stored, byte-exact, in three streams:
  <name>/pressure   0x03 frames (60 Hz)
  <name>/imu        0x02 frames (about 59.96 Hz, an independent scheduler)
  <name>/aux        everything else: ping replies, status text, IMU calibration
                    status, parameter block, command acknowledgements

Time. ``device_ts`` is the frame header value: microseconds since the glove's
MCU powered up, 32 bits (wraps every 71.6 minutes), from an RC oscillator that
drifts by 1..2 %. For a pressure frame it is the start of the scan; for an IMU
frame it is the scheduler's planned tick, not the moment the sensors were read.
``host_ns`` is when the bytes were read from the port. Nothing is added to
either. The SDK SyncService maps the device clock onto the host clock using
periodic pings; each reply carries (t1 host, t2/t3 device)
and its packet's ``host_ns`` is t4.

The old board recorder added 100 ms to the receive time of pressure frames
when exporting. That number compensated the camera's receive latency on that
board, not anything in the glove; here it only appears in the manifest's
``compensation`` as a note.

Software synchronization adds sync_ns and frame associations through the shared
Session; it never rewrites host_ns, device_ts or the raw payload.

Loss. The firmware drops a data frame without consuming a sequence number when
its 3-deep send queue is full, so the wire counter only reveals loss between
glove and host. Loss inside the glove shows as a gap in the timestamps of
consecutive frames of one kind; both are counted and reported.
"""
from __future__ import annotations

from ...platforms.clock import host_time_ns

from collections import deque
import struct
import threading
import time
from typing import Any

from ...core.device import Device, DeviceSpec, PAIR_NONE, StreamSpec, SYNC_NONE
from ...core.packet import CaptureError, Packet
from ...core.registry import register
from ...transports.base import Transport
from . import protocol as P

ENCODING = "stouch_g_frame"
GAP_FACTOR = 1.5       # candidate threshold; confirmed against follow-up intervals to filter scheduling jitter
PAIR_GAP_FACTOR = 2.5  # single-interval hard gap bound (>2.5T is never single-frame jitter)
JITTER_MAX_FRAMES = 30 # allow firmware up to ~0.5 s (30 frames at 60 Hz) to gradually catch up phase jitter
JITTER_CONTINUE_OFFSET = 1.25  # pressure scans can briefly lag by a whole period
IMU_JITTER_OFFSET = 0.85
RATE_TOLERANCE = 0.03  # the glove's RC oscillator drifts 1..2 % (firmware clock.c)
COMPENSATION_NOTE = {
    "legacy_pressure_receive_delay_us": 100000,
    "applied": False,
    "meaning": "The old RV1126 recorder added 100 ms to the host receive time of glove "
               "pressure frames when exporting, to line them up with its delayed camera "
               "preview. It is a property of that camera path, not of the glove. Nothing "
               "is added here; measure the offset against exposure time before using any.",
}


class IntervalTracker:
    """Track one stream's period and freeze it while a late frame catches up."""

    def __init__(self, kind: int):
        pressure = kind == P.TYPE_PRESSURE
        self.nominal = P.PRESSURE_PERIOD_US if pressure else P.IMU_PERIOD_US
        self.offset = JITTER_CONTINUE_OFFSET if pressure else IMU_JITTER_OFFSET
        self.period = float(self.nominal)
        self.pending: tuple[int, int] | None = None  # first frame index and its interval
        self._elapsed_us = 0
        self._count = 0

    def observe(self, index: int, interval: int) -> tuple[int | None, list[tuple[int, int]]]:
        """Return the recovered interval and any gaps at their original frame indices."""
        recovered = None
        gaps = []
        if self.pending is not None:
            self._elapsed_us += interval
            self._count += 1
            if self._elapsed_us <= self.period * (self._count + 0.5):
                recovered = self.pending[1]
                self.pending = None
            elif (
                self._count >= JITTER_MAX_FRAMES
                or self._elapsed_us >= self.period * (self._count + self.offset)
            ):
                gaps.append(self.pending)
                self.pending = None
        elif 0.85 * self.nominal <= interval <= 1.15 * self.nominal:
            # Track oscillator drift only outside a catch-up window.
            updated = 0.9 * self.period + 0.1 * interval
            lo = self.nominal * (1.0 - RATE_TOLERANCE * 1.5)
            hi = self.nominal * (1.0 + RATE_TOLERANCE * 1.5)
            self.period = min(max(updated, lo), hi)

        if interval > self.nominal * PAIR_GAP_FACTOR:
            gaps.append((index, interval))
        elif interval > self.nominal * GAP_FACTOR and self.pending is None:
            self.pending = (index, interval)
            self._elapsed_us = interval
            self._count = 1
        return recovered, gaps


class Glove(Device):
    def __init__(self, name: str, *, port: str | None = None, baudrate: int = 115200,
                 side: str | None = None, probe_s: float = 1.5, ping_interval_s: float = 1.0,
                 settle_s: float = 0.2, fail_on_device_gaps: bool = True,
                 transport: Transport | None = None):
        if side not in (None, "left", "right"):
            raise ValueError("side must be left, right or omitted")
        if not 0.05 <= ping_interval_s <= 60:
            raise ValueError("ping_interval_s must be 0.05..60")
        if transport is None:
            if not port:
                raise ValueError("glove needs a serial port")
            from ...transports.serial import SerialTransport
            transport = SerialTransport(port, baudrate)
        self.name, self.side, self.probe_s = name, side, probe_s
        self.ping_interval_s, self.settle_s = ping_interval_s, settle_s
        self.fail_on_device_gaps = fail_on_device_gaps
        self.transport = transport
        self.pressure_stream, self.imu_stream, self.aux_stream = (
            f"{name}/pressure", f"{name}/imu", f"{name}/aux")
        self.spec = DeviceSpec(
            type="glove", standalone=True, sync=SYNC_NONE, max_count=2,
            streams=(
                StreamSpec(self.pressure_stream, ENCODING, nominal_hz=1e6 / P.PRESSURE_PERIOD_US,
                           pairing=PAIR_NONE, device_clock="stm32_us", seq_contiguous=False,
                           rate_tolerance=RATE_TOLERANCE),
                StreamSpec(self.imu_stream, ENCODING, nominal_hz=1e6 / P.IMU_PERIOD_US,
                           pairing=PAIR_NONE, device_clock="stm32_us", seq_contiguous=False,
                           rate_tolerance=RATE_TOLERANCE),
                StreamSpec(self.aux_stream, ENCODING, pairing=PAIR_NONE,
                           device_clock="stm32_us", seq_contiguous=False),
            ),
            notes={"compensation": COMPENSATION_NOTE,
                   "software_clock": {"kind": "ping"}})
        self._lock = threading.Lock()
        self._parser = P.FrameParser()
        self._pending: deque[Packet] = deque()
        self._open = self._started = self._stopped = False
        self._identity: dict[str, Any] = {}
        self._ledcal_protocol: str | None = None
        self._seq_mask = 0xFFFF
        self._seq = 0
        self._last_wire: int | None = None
        self._seen_first = False
        self._reported_skipped = self._reported_crc = 0
        self._initial_skipped = 0
        self._deliver_after = 0.0
        self._discarded_at_start = 0
        self._next_ping = 0.0
        self._force_read_pending = True
        self._ping_seq = 0
        self._pings_sent = self._pings_answered = 0
        self._kinds: dict[str, int] = {}
        self._wire_gaps = 0
        self._last_ts: dict[int, int] = {}
        self._last_host_ns: dict[int, int] = {}
        self._last_wall_ns: dict[int, int] = {}
        self._partial_stamp: tuple[int, int | None] | None = None
        self._device_gaps = {"pressure": 0, "imu": 0}
        self._device_jitter = {"pressure": 0, "imu": 0}
        self._missing_frames = {"pressure": 0, "imu": 0}
        self._intervals = {kind: IntervalTracker(kind) for kind in (P.TYPE_PRESSURE, P.TYPE_IMU)}
        self._pressure_sizes: dict[int, int] = {}
        self._imu_invalid_frames = 0

    # ---- lifecycle -----------------------------------------------------
    def prepare(self) -> dict[str, Any]:
        info = self.transport.open()
        self._open = True
        parser = P.FrameParser()
        challenge = struct.pack("<HQ", 0, host_time_ns() // 1000)
        deadline = time.monotonic() + self.probe_s
        version, answered, attempts, received = None, False, 0, 0
        while time.monotonic() < deadline and not answered:
            self.transport.write(P.ping_request(challenge))
            attempts += 1
            retry_at = min(deadline, time.monotonic() + 0.3)
            while time.monotonic() < retry_at and not answered:
                data = self.transport.read(4096, 0.05)
                received += len(data)
                for frame in parser.feed(data):
                    version = frame.version
                    if frame.kind == P.TYPE_DIAGNOSTIC and P.parse_led_event(frame.payload):
                        self._ledcal_protocol = "GLD1"
                    if frame.kind == P.TYPE_PING_ACK and frame.payload.startswith(challenge):
                        answered = True
        if version is None:
            hint = ("bytes arrive but no frame has a valid checksum: firmware older than "
                    "1.2.10 (18-byte header) is not supported" if received else
                    "nothing received: wrong port, device busy, or not a glove")
            raise CaptureError(f"{self.name}: no valid frame within {self.probe_s:g}s ({hint})")
        text = ".".join(str(v) for v in version)
        if P.is_fingertip_version(version):
            raise CaptureError(f"{self.name}: firmware {text} is a fingertip sleeve, not a glove; "
                               "use the fingertip device type")
        detected = P.side_from_version(version)
        if self.side and detected and detected != self.side:
            raise CaptureError(f"{self.name}: configured as {self.side} but firmware "
                               f"{text} reports {detected}")
        from ...core.compatibility import STATUS_UNSUPPORTED, evaluate_glove_compatibility
        compat = evaluate_glove_compatibility(version)
        if compat["status"] == STATUS_UNSUPPORTED:
            raise CaptureError(f"{self.name}: {compat['reason']}")
        self._seq_mask = (1 << P.sequence_bits(version)) - 1
        self._identity = {"firmware": text, "side": detected or self.side,
                          "side_source": "firmware" if detected else "profile",
                          "ping_supported": answered, "ping_attempts": attempts,
                          "ledcal_protocol": self._ledcal_protocol,
                          "compatibility": compat, **info}
        return dict(self._identity)

    def start(self) -> dict[str, Any]:
        if not self._open or self._started:
            raise CaptureError(f"{self.name}: prepare before start")
        self.transport.reset_input()
        self._parser = P.FrameParser()
        self._partial_stamp = None
        now = time.monotonic()
        # The glove keeps its newest frames queued while nobody reads; they come
        # out first and are older than what follows. Drop what arrives at once.
        self._deliver_after = now + self.settle_s
        self._next_ping = self._deliver_after
        self._started = True
        return {"settle_s": self.settle_s, "ping_interval_s": self.ping_interval_s}

    def stop(self) -> dict[str, Any]:
        with self._lock:
            self._stopped = True
            if self._open:
                self.transport.close()
                self._open = False
            pressure = self._intervals[P.TYPE_PRESSURE]
            if pressure.pending is not None:
                _, first_jump = pressure.pending
                pressure.pending = None
                self._count_gap("pressure", first_jump, pressure.period)
            return self.startup_report()

    def _count_gap(self, kind: str, jump: int, period: float) -> int:
        missing = max(1, round(jump / period) - 1)
        self._device_gaps[kind] += 1
        self._missing_frames[kind] += missing
        return missing

    # ---- data ----------------------------------------------------------
    def read(self, timeout: float) -> Packet:
        with self._lock:
            if self._pending:
                return self._pending.popleft()
            if self._stopped:
                raise EOFError(self.name)
            if not self._started:
                raise TimeoutError(self.name)
            now = time.monotonic()
            if self._force_read_pending and now >= self._deliver_after:
                self.transport.write(P.READ_FIT_COMMAND)
                self._force_read_pending = False
            if now >= self._next_ping:
                self._next_ping = now + self.ping_interval_s
                self._ping_seq = (self._ping_seq + 1) & 0xFFFF
                self.transport.write(P.ping_request(
                    struct.pack("<HQ", self._ping_seq, host_time_ns() // 1000)))
                self._pings_sent += 1
            data = self.transport.read(4096, timeout)
            host_ns = getattr(self.transport, 'last_read_mono_ns', None) or host_time_ns()
            if data:
                wall_ns = getattr(self.transport, 'last_read_wall_ns', None)
                had_partial = bool(self._parser.buffer)
                partial_stamp = self._partial_stamp if had_partial else None
                frames = self._parser.feed(data)
                if self._parser.buffer:
                    if not had_partial or frames:
                        self._partial_stamp = (host_ns, wall_ns)
                else:
                    self._partial_stamp = None
                if time.monotonic() < self._deliver_after:
                    self._discarded_at_start += len(frames)
                    self._reported_skipped = self._parser.skipped_bytes
                    self._reported_crc = self._parser.crc_errors
                elif frames:
                    prev_h_before = dict(self._last_host_ns)
                    prev_w_before = dict(self._last_wall_ns)
                    stamps = P.batch_frame_timestamps(
                        frames, host_ns, wall_ns, self._last_host_ns, self._last_wall_ns)
                    if partial_stamp is not None and len(frames) == 1:
                        f0 = frames[0]
                        p_h, p_w = partial_stamp
                        if 0 < host_ns - p_h < 40_000_000:
                            ph0 = prev_h_before.get(f0.kind)
                            pw0 = prev_w_before.get(f0.kind)
                            if (ph0 is None or p_h > ph0) and (p_w is None or pw0 is None or p_w > pw0):
                                stamps[0] = (p_h, p_w)
                                self._last_host_ns[f0.kind] = p_h
                                if p_w is not None:
                                    self._last_wall_ns[f0.kind] = p_w
                    for frame, (f_host_ns, f_wall_ns) in zip(frames, stamps):
                        self._pending.append(self._packet(frame, f_host_ns, f_wall_ns))
            if not self._pending:
                raise TimeoutError(self.name)
            return self._pending.popleft()

    def _packet(self, frame: P.Frame, host_ns: int, wall_ns: int | None = None) -> Packet:
        warnings: list[str] = []
        if not self._seen_first:
            self._seen_first = True
            self._initial_skipped = self._parser.skipped_bytes
        else:
            skipped = self._parser.skipped_bytes - self._reported_skipped
            crc = self._parser.crc_errors - self._reported_crc
            if skipped or crc:
                warnings.append(f"{skipped} bytes discarded on the wire before this frame "
                                f"({crc} CRC failures)")
        self._reported_skipped = self._parser.skipped_bytes
        self._reported_crc = self._parser.crc_errors
        wire = frame.seq_raw & self._seq_mask
        if self._last_wire is None:
            self._seq = wire
        else:
            step = (wire - self._last_wire) & self._seq_mask
            if step != 1:
                self._wire_gaps += 1
                warnings.append(f"wire sequence gap {self._last_wire} -> {wire}")
            self._seq += step or (self._seq_mask + 1)
        self._last_wire = wire
        kind = P.KIND_NAMES.get(frame.kind, f"type_{frame.kind}")
        self._kinds[kind] = self._kinds.get(kind, 0) + 1
        meta: dict[str, Any] = {"kind": kind, "wire_seq": frame.seq_raw}
        wall = wall_ns if wall_ns is not None else getattr(self.transport, 'last_read_wall_ns', None)
        if wall is not None:meta['host_wall_ns']=wall
        stream = self.aux_stream
        if frame.kind in (P.TYPE_PRESSURE, P.TYPE_IMU):
            stream = self.pressure_stream if frame.kind == P.TYPE_PRESSURE else self.imu_stream
            previous = self._last_ts.get(frame.kind)
            self._last_ts[frame.kind] = frame.timestamp_us
            if previous is not None:
                interval = (frame.timestamp_us - previous) & 0xFFFFFFFF
                meta["interval_us"] = interval
                tracker = self._intervals[frame.kind]
                recovered, gaps = tracker.observe(self._seq, interval)
                if recovered is not None:
                    self._device_jitter[kind] += 1
                    meta["jitter_compensated_us"] = recovered
                for _, jump in gaps:
                    missing = self._count_gap(kind, jump, tracker.period)
                    meta["missing_before"] = missing
                    if self.fail_on_device_gaps:
                        warnings.append(f"{kind} timestamps jump by {jump} us: about "
                                        f"{missing} frame(s) were not sent by the glove")
                if (frame.kind == P.TYPE_PRESSURE and self.fail_on_device_gaps
                        and tracker.pending is not None and tracker.pending[0] == self._seq):
                    meta["pending_integrity_warning"] = f"pressure timestamps jump by {interval} us"
            if frame.kind == P.TYPE_PRESSURE:
                size = len(frame.payload)
                self._pressure_sizes[size] = self._pressure_sizes.get(size, 0) + 1
                if size not in P.PRESSURE_PAYLOADS:
                    warnings.append(f"pressure payload of {size} bytes")
                elif size == 386:
                    meta["range_mask"] = int.from_bytes(frame.payload[384:], "little")
            else:
                mask = P.imu_valid_mask(frame.payload)
                if mask is None:
                    warnings.append(f"IMU payload of {len(frame.payload)} bytes")
                else:
                    meta["valid_mask"] = mask
                    if mask != (1 << P.IMU_COUNT) - 1:
                        self._imu_invalid_frames += 1
        elif frame.kind == P.TYPE_PING_ACK:
            ack = P.parse_ping_ack(frame.payload)
            if ack is None:
                warnings.append(f"ping reply of {len(frame.payload)} bytes")
            else:
                self._pings_answered += 1
                meta.update(ping_seq=ack.seq, t1_us=ack.t1_us, t2_us=ack.t2_us, t3_us=ack.t3_us)
        elif frame.kind == P.TYPE_DIAGNOSTIC:
            event = P.parse_led_event(frame.payload)
            if event is not None:
                self._ledcal_protocol = "GLD1"
                self._identity["ledcal_protocol"] = "GLD1"
                meta["ledcal"] = {"protocol": "GLD1", "event": event.event,
                                  "before_us": event.before_us, "after_us": event.after_us,
                                  "rgb": event.rgb, "side": event.side,
                                  "pwm_period_us": event.pwm_period_us, "dropped": event.dropped}
        if warnings:
            meta["integrity_warnings"] = warnings
        return Packet(stream=stream, seq=self._seq, host_ns=host_ns, payload=frame.raw,
                      encoding=ENCODING, device_ts=frame.timestamp_us,
                      device_clock="stm32_us", meta=meta)

    def startup_report(self) -> dict[str, Any]:
        return {**self._identity, "frames_by_kind": dict(self._kinds),
                "discarded_at_start": self._discarded_at_start,
                "initial_skipped_bytes": self._initial_skipped,
                "skipped_bytes": self._parser.skipped_bytes, "crc_errors": self._parser.crc_errors,
                "wire_sequence_gaps": self._wire_gaps,
                "device_gaps": dict(self._device_gaps),
                "device_jitter": dict(self._device_jitter),
                "frames_missing_in_device_gaps": dict(self._missing_frames),
                "pressure_payload_sizes": {str(k): v for k, v in self._pressure_sizes.items()},
                "imu_frames_with_invalid_sensors": self._imu_invalid_frames,
                "pings_sent": self._pings_sent, "pings_answered": self._pings_answered}

    def status(self) -> dict[str, Any]:
        return self.startup_report()


@register("glove")
def _create(name: str, **options: Any) -> Device:
    return Glove(name, **options)
