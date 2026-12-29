"""Fingertip sleeve with FSIN sync input.

Two streams, both holding complete wire frames byte for byte:

  <name>/frames   everything except sync pulse reports (pressure, IMU, status,
                  parameter replies)
  <name>/pulses   sync pulse reports; ``trigger_id`` is the pulse's position in
                  the current burst (1 = first pulse after the sync source
                  started). This stream must be silent before the source runs.

Pairing rule (docs/02 section 2.1): camera frame with trigger number P belongs
to pulse P of the burst; the pressure frame whose device timestamp equals that
pulse's edge time is the sample taken on the edge. Pairing itself is done
offline (pairing.py); capture only records and cross-checks.

Nothing is silently discarded: bytes that are not part of a valid frame, CRC
failures and wire sequence gaps are counted and reported.
"""
from __future__ import annotations

from ...platforms.clock import host_time_ns

from collections import deque
import os
import struct
import threading
import time
from typing import Any

from ...core.device import (Device, DeviceSpec, PAIR_NONE, PAIR_TRIGGER, StreamSpec, SYNC_HW)
from ...core.packet import CaptureError, Packet
from ...core.registry import register
from ...transports.base import Transport
from . import protocol as P

ENCODING = "stouch_c_frame"
WIRE_REORDER_WINDOW = 8


class _WireSeqTracker:
    """15-bit or 16-bit wire sequence tracker that tolerates small-window local reorders.

    STM32 firmware occasionally transmits an asynchronous ``parameter_ack`` frame
    ahead of already-numbered sensor frames (e.g. ``7416 -> 7419 -> 7417 -> 7418
    -> 7420``). Holding skipped sequence numbers in a small sliding window lets
    late-arriving frames resolve cleanly as ``reorders`` without raising false
    ``wire sequence gap`` errors or corrupting the unwrapped sequence counter,
    while any frame still missing after ``window`` newer frames is reported as a
    real gap.
    """

    def __init__(self, window: int = WIRE_REORDER_WINDOW, bits: int = 15):
        self.window = max(1, int(window))
        self.bits = int(bits)
        self._mask = (1 << self.bits) - 1
        self._half = 1 << (self.bits - 1)
        self._mod = 1 << self.bits
        self.high: int | None = None
        self.missing: dict[int, int] = {}   # unwrapped missing seq -> high at which gap opened
        self.gaps = 0
        self.reorders = 0

    def _emit_ranges(self, expired: list[int], warnings: list[str]) -> None:
        if not expired:
            return
        expired.sort()
        start = end = expired[0]
        for value in expired[1:]:
            if value == end + 1:
                end = value
            else:
                self.gaps += 1
                warnings.append(
                    f"wire sequence gap {(start - 1) & self._mask} -> {(end + 1) & self._mask}"
                )
                start = end = value
        self.gaps += 1
        warnings.append(
            f"wire sequence gap {(start - 1) & self._mask} -> {(end + 1) & self._mask}"
        )

    def _expire(self, warnings: list[str]) -> None:
        if not self.missing or self.high is None:
            return
        expired = [seq for seq, opened_at in self.missing.items()
                   if self.high - opened_at >= self.window]
        for seq in expired:
            del self.missing[seq]
        self._emit_ranges(expired, warnings)

    def flush_pending(self) -> list[str]:
        warnings: list[str] = []
        if self.missing:
            pending = list(self.missing.keys())
            self.missing.clear()
            self._emit_ranges(pending, warnings)
        return warnings

    def observe(self, wire: int) -> tuple[int, list[str], bool]:
        wire &= self._mask
        if self.high is None:
            self.high = wire
            return wire, [], False

        high_wire = self.high & self._mask
        delta = ((wire - high_wire + self._half) & self._mask) - self._half
        warnings: list[str] = []

        if delta == 1:
            self.high += 1
            self._expire(warnings)
            return self.high, warnings, False

        if 1 < delta <= self.window:
            prev_high = self.high
            self.high += delta
            for seq in range(prev_high + 1, self.high):
                self.missing[seq] = self.high
            self._expire(warnings)
            return self.high, warnings, False

        if -self.window <= delta <= 0:
            unwrapped = self.high + delta
            if unwrapped in self.missing:
                del self.missing[unwrapped]
                self.reorders += 1
                return unwrapped, [], True
            self.gaps += 1
            return unwrapped, [f"duplicate wire sequence {wire}"], False

        # Large forward jump beyond reorder window: flush older pending gaps and report immediately.
        step = ((wire - high_wire) & self._mask) or self._mod
        warnings.extend(self.flush_pending())
        self.gaps += 1
        warnings.append(f"wire sequence gap {high_wire} -> {wire}")
        self.high += step
        return self.high, warnings, False


class Fingertip(Device):
    def __init__(self, name: str, *, port: str | None = None, baudrate: int = 115200,
                 side: str | None = None, probe_s: float = 1.0, read_fit: bool = True,
                 transport: Transport | None = None, nominal_hz: float | None = None):
        if side not in (None, "left", "right"):
            raise ValueError("side must be left, right or omitted")
        if transport is None:
            if not port:
                raise ValueError("fingertip needs a serial port")
            from ...transports.serial import SerialTransport
            transport = SerialTransport(port, baudrate)
        self.name, self.side, self.probe_s, self.read_fit = name, side, probe_s, read_fit
        self.transport = transport
        self.frames_stream, self.pulses_stream = f"{name}/frames", f"{name}/pulses"
        self.spec = DeviceSpec(
            type="fingertip", standalone=True, sync=SYNC_HW, max_count=2,
            streams=(
                StreamSpec(self.frames_stream, ENCODING, pairing=PAIR_NONE,
                           device_clock="stm32_us", seq_contiguous=False),
                StreamSpec(self.pulses_stream, ENCODING, pairing=PAIR_TRIGGER,
                           device_clock="stm32_us", silent_without_pulses=True,
                           seq_contiguous=False),
            ))
        self._lock = threading.Lock()
        self._parser = P.FrameParser()
        self._pending: deque[Packet] = deque()
        self._open = self._started = self._stopped = False
        self._identity: dict[str, Any] = {}
        self._seq = 0                       # unwrapped wire counter
        self._seq_bits = 15
        self._wire_tracker = _WireSeqTracker(bits=self._seq_bits)
        self._seen_first = False
        self._initial_skipped = 0
        self._reported_skipped = self._reported_crc = 0
        self._burst_index: int | None = None
        self._last_count: int | None = None
        self._first_pulse: dict[str, Any] | None = None
        self._grid = P.FsinGridFilter(nominal_hz=nominal_hz)
        self._kinds: dict[str, int] = {}
        self._last_host_ns: dict[int, int] = {}
        self._last_wall_ns: dict[int, int] = {}
        self._wire_gaps = 0
        self._wire_reorders = 0

    def set_nominal_hz(self, nominal_hz: float | None) -> None:
        with self._lock:
            self._grid.set_nominal_hz(nominal_hz)

    # ---- lifecycle -----------------------------------------------------
    def prepare(self) -> dict[str, Any]:
        info = self.transport.open()
        self._open = True
        challenge = struct.pack("<HQ", 1, host_time_ns() // 1000)
        deadline = time.monotonic() + self.probe_s
        parser = P.FrameParser()
        reply = None
        attempts = 0
        while reply is None and time.monotonic() < deadline:
            self.transport.write(P.ping_request(challenge))
            attempts += 1
            retry_at = min(deadline, time.monotonic() + 0.3)
            while reply is None and time.monotonic() < retry_at:
                for frame in parser.feed(self.transport.read(4096, 0.05)):
                    if frame.kind == P.TYPE_PING_ACK and frame.payload.startswith(challenge):
                        reply = frame
                        break
        if reply is None:
            raise CaptureError(f"{self.name}: no ping reply within {self.probe_s:g}s "
                               "(wrong port, device busy, or not a fingertip)")
        detected = P.side_from_version(reply.version)
        if self.side and detected and detected != self.side:
            raise CaptureError(f"{self.name}: configured as {self.side} but firmware "
                               f"{reply.version_text} reports {detected}")
        from ...core.compatibility import STATUS_UNSUPPORTED, evaluate_fingertip_compatibility
        compat = evaluate_fingertip_compatibility(reply.version)
        if compat["status"] == STATUS_UNSUPPORTED:
            raise CaptureError(f"{self.name}: {compat['reason']}")
        self._seq_bits = P.sequence_bits(reply.version)
        self._wire_tracker = _WireSeqTracker(bits=self._seq_bits)
        self._identity = {"firmware": reply.version_text,
                          "timestamp_layout": P.timestamp_layout(reply.version),
                          "side": detected or self.side,
                          "side_source": "firmware" if detected else "profile",
                          "ping_attempts": attempts,
                          "compatibility": compat, **info}
        return dict(self._identity)

    def start(self) -> dict[str, Any]:
        if not self._open or self._started:
            raise CaptureError(f"{self.name}: prepare before start")
        self.transport.reset_input()
        self._parser = P.FrameParser()
        if self.read_fit:
            self.transport.write(P.READ_FIT_COMMAND)
        self._started = True
        return {"fit_block_requested": self.read_fit}

    def stop(self) -> dict[str, Any]:
        with self._lock:
            self._stopped = True
            self._wire_tracker.flush_pending()
            self._wire_gaps = self._wire_tracker.gaps
            self._wire_reorders = self._wire_tracker.reorders
            if self._open:
                self.transport.close()
                self._open = False
            return self.startup_report()

    # ---- data ----------------------------------------------------------
    def read(self, timeout: float) -> Packet:
        with self._lock:
            if self._pending:
                return self._pending.popleft()
            if self._stopped:
                raise EOFError(self.name)
            if not self._started:
                raise TimeoutError(self.name)
            data = self.transport.read(4096, timeout)
            host_ns = getattr(self.transport, 'last_read_mono_ns', None) or host_time_ns()
            if data:
                frames = self._parser.feed(data)
                wall_ns = getattr(self.transport, 'last_read_wall_ns', None)
                stamps = P.batch_frame_timestamps(
                    frames, host_ns, wall_ns, self._last_host_ns, self._last_wall_ns)
                for frame, (f_host_ns, f_wall_ns) in zip(frames, stamps):
                    self._pending.append(self._packet(frame, f_host_ns, f_wall_ns))
            if not self._pending:
                raise TimeoutError(self.name)
            return self._pending.popleft()

    def _packet(self, frame: P.Frame, host_ns: int, wall_ns: int | None = None) -> Packet:
        warnings: list[str] = []
        if not self._seen_first:
            # A partial frame at the very start is expected after flushing input.
            self._seen_first = True
            self._initial_skipped = self._parser.skipped_bytes
            self._reported_skipped = self._parser.skipped_bytes
            self._reported_crc = self._parser.crc_errors
            bits = P.sequence_bits(frame.version)
            if bits != self._seq_bits:
                self._seq_bits = bits
                self._wire_tracker = _WireSeqTracker(bits=self._seq_bits)
        else:
            skipped = self._parser.skipped_bytes - self._reported_skipped
            crc = self._parser.crc_errors - self._reported_crc
            if skipped or crc:
                warnings.append(f"{skipped} bytes discarded on the wire before this frame "
                                f"({crc} CRC failures)")
                self._reported_skipped = self._parser.skipped_bytes
                self._reported_crc = self._parser.crc_errors
        wire = frame.seq_raw & ((1 << self._seq_bits) - 1)
        packet_seq, wire_warnings, reordered = self._wire_tracker.observe(wire)
        self._seq = packet_seq
        self._wire_gaps = self._wire_tracker.gaps
        self._wire_reorders = self._wire_tracker.reorders
        if wire_warnings:
            warnings.extend(wire_warnings)
        name = P.KIND_NAMES.get(frame.kind, f"type_{frame.kind}")
        self._kinds[name] = self._kinds.get(name, 0) + 1
        meta: dict[str, Any] = {"kind": name, "wire_seq": frame.seq_raw}
        if reordered:
            meta["wire_reordered"] = True
        wall = wall_ns if wall_ns is not None else getattr(self.transport, 'last_read_wall_ns', None)
        if wall is not None:meta['host_wall_ns']=wall
        trigger = None
        stream = self.frames_stream
        if frame.kind == P.TYPE_SYNC_PULSE:
            stream = self.pulses_stream
            pulse = P.parse_pulse(frame.payload)
            if pulse is None:
                warnings.append(f"sync pulse report with unexpected length {len(frame.payload)}")
            else:
                meta.update(count=pulse.count, edge_us=pulse.edge_us, period_us=pulse.period_us)
                if pulse.edge_us != frame.timestamp_us:
                    meta["edge_differs_from_frame_timestamp"] = True
                is_first = self._last_count is None
                if is_first:
                    if pulse.period_us != 0:
                        warnings.append(
                            "first sync pulse report is not the start of a burst "
                            f"(period {pulse.period_us} us): earlier pulses were not seen")
                    self._first_pulse = {"count": pulse.count, "edge_us": pulse.edge_us,
                                         "period_us": pulse.period_us, "host_ns": host_ns}
                decision = self._grid.process(pulse.count, pulse.edge_us, pulse.period_us)
                self._last_count = pulse.count
                self._burst_index = self._grid.burst_index
                if decision["accepted"]:
                    trigger = decision["trigger_id"]
                    if decision["slots"] and decision["slots"] > 1:
                        meta["grid_slots"] = decision["slots"]
                        meta["grid_gap_us"] = decision["gap_us"]
                        if decision["resync"]:
                            meta["grid_resync"] = True
                elif not is_first and decision["reason"] != "not_burst_start":
                    meta["rejected_pulse"] = True
                    meta["reject_reason"] = decision["reason"]
                    meta["grid_gap_us"] = decision["gap_us"]
        if warnings:
            meta["integrity_warnings"] = warnings
        return Packet(stream=stream, seq=self._seq, host_ns=host_ns, payload=frame.raw,
                      encoding=ENCODING, device_ts=frame.timestamp_us, device_clock="stm32_us",
                      trigger_id=trigger, meta=meta)

    def startup_report(self) -> dict[str, Any]:
        return {**self._identity, "frames_by_kind": dict(self._kinds),
                "initial_skipped_bytes": self._initial_skipped,
                "skipped_bytes": self._parser.skipped_bytes,
                "crc_errors": self._parser.crc_errors,
                "wire_sequence_gaps": self._wire_gaps,
                "wire_reorders": self._wire_reorders,
                "first_pulse": self._first_pulse, "pulses_in_burst": self._burst_index,
                "raw_pulses": self._grid.raw_pulses,
                "accepted_pulses": self._grid.accepted_pulses,
                "rejected_pulses": self._grid.rejected_pulses,
                "missed_pulses": self._grid.missed_pulses,
                "resync_count": self._grid.resync_count,
                "nominal_period_us": self._grid.nominal_us}


@register("fingertip")
def _create(name: str, **options: Any) -> Device:
    return Fingertip(name, **options)
