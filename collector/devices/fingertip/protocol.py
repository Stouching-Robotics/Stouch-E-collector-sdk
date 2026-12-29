"""Wire format of the STM32 fingertip sleeve (five fingers, 160 pressure points,
one IMU, FSIN sync input).

    A5 5A | version(3) | type(1) | seq(2) | timestamp_us(4) | length(2) | payload | crc16

All integers little-endian; CRC16-CCITT-FALSE over everything before it.

    0x01 status text          0x04 ping reply            0x07 sync pulse report
    0x02 IMU (10 B, Q14)      0x05 fit parameter block
    0x03 pressure (240 B)     0x06 command acknowledgement

Sync pulse payload: count(4) | edge_us(4) [| period_us(4)]. ``edge_us`` is the
device time of the FSIN rising edge; ``period_us`` is 0 on the first pulse of a
burst.
"""
from __future__ import annotations

import binascii
from collections import OrderedDict, deque
from dataclasses import dataclass
import struct

MAGIC = b"\xA5\x5A"
HEADER_SIZE = 14
CRC_SIZE = 2
MAX_PAYLOAD = 1100
TYPE_STATUS, TYPE_IMU, TYPE_PRESSURE, TYPE_PING_ACK = 1, 2, 3, 4
TYPE_PARAMETER, TYPE_PARAMETER_ACK, TYPE_SYNC_PULSE = 5, 6, 7
KIND_NAMES = {1: "status", 2: "imu", 3: "pressure", 4: "ping_ack", 5: "parameter",
              6: "parameter_ack", 7: "sync_pulse"}
FINGER_COUNT = 5
PRESSURE_COUNT = 160
STRETCH_COUNT = 5
SAMPLE_COUNT_165 = PRESSURE_COUNT + STRETCH_COUNT
PRESSURE_PAYLOAD = 240                              # 160 x 12-bit packed (legacy)
PRESSURE_PAYLOAD_U16_160 = PRESSURE_COUNT * 2       # 320 B (160 x uint16 LE)
PRESSURE_PAYLOAD_U16_165 = SAMPLE_COUNT_165 * 2     # 330 B (160 pressure + 5 stretch uint16 LE)
PRESSURE_PAYLOAD_U16_185 = (PRESSURE_COUNT + 25) * 2  # 370 B (early 5x5 B-side debug)
_LEGACY_185_B_INDICES = (164, 168, 172, 176, 180)
PING_COMMAND = b"\x50"
READ_FIT_COMMAND = b"\xA5\x5A\x51\x02\x00\x00\x00\x00\x00\x00"

def unpack_force_k(payload: bytes) -> list[float] | None:
    """Read the five STPF sensitivities in protocol order, in ADC counts/N."""
    if payload[:4] != b"STPF" or len(payload) < 8:
        return None
    version, _, count, regions = payload[4:8]
    if version not in (3, 4) or count != FINGER_COUNT or regions != 1:
        return None
    # Version 3 includes a 16-byte parameter serial before the entries.
    offset = 24 if version == 3 else 8
    if len(payload) != offset + FINGER_COUNT * 5:
        return None

    sensitivities = [0.0] * FINGER_COUNT
    for index, k_q12, _ in struct.iter_unpack("<Bhh", payload[offset:]):
        if index >= FINGER_COUNT or k_q12 <= 0 or sensitivities[index]:
            return None
        sensitivities[index] = k_q12 * 2047.0 / 4096.0
    return sensitivities


def crc16(data: bytes | bytearray | memoryview) -> int:
    # CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF): bit-exact match to C binascii.crc_hqx.
    return binascii.crc_hqx(data, 0xFFFF)


@dataclass(frozen=True)
class Frame:
    version: tuple[int, int, int]
    kind: int
    seq_raw: int
    timestamp_us: int
    payload: bytes
    raw: bytes                       # the complete frame as it was on the wire

    @property
    def version_text(self) -> str:
        return ".".join(str(v) for v in self.version)


class FrameParser:
    """Incremental parser that never drops bytes silently: everything that is
    not part of a valid frame is counted."""

    def __init__(self):
        self.buffer = bytearray()
        self.skipped_bytes = 0
        self.crc_errors = 0

    def feed(self, data: bytes) -> list[Frame]:
        self.buffer.extend(data)
        frames: list[Frame] = []
        buffer = self.buffer
        while True:
            start = buffer.find(MAGIC)
            if start < 0:
                keep = 1 if buffer.endswith(b"\xA5") else 0
                self.skipped_bytes += len(buffer) - keep
                del buffer[:len(buffer) - keep]
                break
            if start:
                self.skipped_bytes += start
                del buffer[:start]
            if len(buffer) < HEADER_SIZE:
                break
            length = int.from_bytes(buffer[12:14], "little")
            if length > MAX_PAYLOAD:
                self.skipped_bytes += 2
                del buffer[:2]
                continue
            total = HEADER_SIZE + length + CRC_SIZE
            if len(buffer) < total:
                break
            raw = bytes(buffer[:total])
            if crc16(raw[:-2]) != int.from_bytes(raw[-2:], "little"):
                self.crc_errors += 1
                self.skipped_bytes += 2
                del buffer[:2]
                continue
            frames.append(Frame((raw[2], raw[3], raw[4]), raw[5],
                                int.from_bytes(raw[6:8], "little"),
                                int.from_bytes(raw[8:12], "little"), raw[14:-2], raw))
            del buffer[:total]
        return frames


def make_frame(kind: int, seq: int, timestamp_us: int, payload: bytes,
               version: tuple[int, int, int] = (0, 0, 151)) -> bytes:
    head = MAGIC + bytes(version) + bytes((kind,)) + struct.pack(
        "<HIH", seq & 0xFFFF, timestamp_us & 0xFFFFFFFF, len(payload))
    return head + payload + struct.pack("<H", crc16(head + payload))


_FRAME_HEAD = struct.Struct("<BBBBHIH")


def parse_frame(raw: bytes) -> Frame:
    n = len(raw)
    if n < HEADER_SIZE + CRC_SIZE or raw[0] != 0xA5 or raw[1] != 0x5A:
        raise ValueError("not exactly one valid frame")
    v0, v1, v2, kind, seq_raw, ts_us, length = _FRAME_HEAD.unpack_from(raw, 2)
    if length > MAX_PAYLOAD or HEADER_SIZE + length + CRC_SIZE != n:
        raise ValueError("not exactly one valid frame")
    if binascii.crc_hqx(memoryview(raw)[:-2], 0xFFFF) != (raw[-2] | (raw[-1] << 8)):
        raise ValueError("not exactly one valid frame")
    return Frame((v0, v1, v2), kind, seq_raw, ts_us, raw[14:-2], raw)


@dataclass(frozen=True)
class Pulse:
    count: int
    edge_us: int
    period_us: int | None


def parse_pulse(payload: bytes) -> Pulse | None:
    if len(payload) == 12:
        return Pulse(*struct.unpack("<III", payload))
    if len(payload) == 8:
        return Pulse(*struct.unpack("<II", payload), None)
    return None


def pulse_payload(count: int, edge_us: int, period_us: int) -> bytes:
    return struct.pack("<III", count & 0xFFFFFFFF, edge_us & 0xFFFFFFFF, period_us & 0xFFFFFFFF)


def unpack_12bit(values: bytes) -> list[int]:
    if len(values) != PRESSURE_PAYLOAD:
        raise ValueError(f"pressure payload must be {PRESSURE_PAYLOAD} bytes, got {len(values)}")
    out: list[int] = []
    for i in range(0, PRESSURE_PAYLOAD, 3):
        a, b, c = values[i:i + 3]
        out.extend((a | ((b & 0x0F) << 8), (b >> 4) | (c << 4)))
    return out


def pack_12bit(values: list[int]) -> bytes:
    if len(values) != PRESSURE_COUNT:
        raise ValueError("exactly 160 pressure samples are required")
    out = bytearray()
    for i in range(0, PRESSURE_COUNT, 2):
        a, b = values[i] & 0xFFF, values[i + 1] & 0xFFF
        out.extend((a & 0xFF, ((a >> 8) & 0x0F) | ((b & 0x0F) << 4), (b >> 4) & 0xFF))
    return bytes(out)


def pack_u16le(values: list[int]) -> bytes:
    """Pack pressure (+ optional stretch) samples as uint16 LE."""
    return struct.pack(f"<{len(values)}H", *(max(0, min(0xFFFF, int(v))) for v in values))


def unpack_u16le(payload: bytes) -> list[int]:
    if len(payload) % 2 != 0:
        raise ValueError(f"uint16 LE payload length must be even, got {len(payload)}")
    return list(struct.unpack(f"<{len(payload) // 2}H", payload))


def decode_matrix_frame(payload: bytes) -> tuple[list[int], list[int] | None, str]:
    """Decode a v17/stouch-c-toolkit 0x03 matrix frame into ``(a_160, b_5_or_None, format_tag)``."""
    n = len(payload)
    if n == PRESSURE_PAYLOAD_U16_165:
        vals = unpack_u16le(payload)
        return vals[:PRESSURE_COUNT], vals[PRESSURE_COUNT:SAMPLE_COUNT_165], "u16_165"
    if n == PRESSURE_PAYLOAD_U16_185:
        vals = unpack_u16le(payload)
        return vals[:PRESSURE_COUNT], [vals[i] for i in _LEGACY_185_B_INDICES], "u16_185"
    if n == PRESSURE_PAYLOAD_U16_160:
        return unpack_u16le(payload), None, "u16_160"
    if n == PRESSURE_PAYLOAD:
        return unpack_12bit(payload), None, "12bit_160"
    raise ValueError(f"unsupported 0x03 matrix payload length: {n}")


def _parse_version_tuple(version: tuple[int, int, int] | str) -> tuple[int, int, int] | None:
    if isinstance(version, str):
        try:
            parts = tuple(int(part) for part in version.split("."))
        except ValueError:
            return None
        return parts if len(parts) == 3 else None
    parts = tuple(version)
    return parts if len(parts) == 3 else None


def is_v17_protocol(version: tuple[int, int, int] | str) -> bool:
    """Return True for firmware generation 17+ (e.g. 0.2.171/172, 0.0.171/172)
    which uses the stouch-c-toolkit uint16 LE matrix payload and 16-bit sequence."""
    parsed = _parse_version_tuple(version)
    return parsed is not None and parsed[:2] in ((0, 0), (0, 2)) and (parsed[2] // 10) >= 17


def sequence_bits(version: tuple[int, int, int] | str) -> int:
    """v17 uses the full 16-bit wire sequence counter; earlier firmware uses 15 bits."""
    return 16 if is_v17_protocol(version) else 15


def unpack_pressure(payload: bytes, version: tuple[int, int, int] | str | None = None) -> list[int]:
    """Extract the 160 A-side pressure values, using the v17 matrix protocol for
    generation-17 firmware (discarding B-side stretch channels), supporting both
    320 B uint16 LE and 240 B 12-bit payloads on 0.0.15x, and 12-bit 240 B
    unpacking for earlier firmware."""
    if version is None or is_v17_protocol(version):
        return decode_matrix_frame(payload)[0]
    parsed = _parse_version_tuple(version)
    if (parsed is not None and parsed[:2] in ((0, 0), (0, 2))
            and (parsed[2] // 10) >= 15 and len(payload) == PRESSURE_PAYLOAD_U16_160):
        return unpack_u16le(payload)
    return unpack_12bit(payload)


def side_from_version(version: tuple[int, int, int]) -> str | None:
    """The firmware encodes the hand in the last digit of its patch number."""
    return {1: "left", 2: "right"}.get(version[2] % 10)


# What the frame-header timestamp of a pressure/IMU frame means, per firmware
# generation (from the board recorder, finger_pack.py / record_sync_legacy.py):
#   0.0.111/112  offset inside the current sync period  -> not usable for pairing here
#   0.0.121/122  device time of the sync edge the sample was taken on
#   0.0.131/132  absolute edge timestamps (v11 layout, 2 samples per edge)
#   0.0.151/152  the same, with a second sample 12..21 ms after each edge
#   0.0.171/172, 0.2.171/172  absolute edge timestamps (v17 stouch-c-toolkit protocol)
LAYOUT_ABSOLUTE, LAYOUT_CYCLE_OFFSET, LAYOUT_UNKNOWN = "absolute_edge", "cycle_offset", "unknown"
_LAYOUTS = {(0, 0, 111): LAYOUT_CYCLE_OFFSET, (0, 0, 112): LAYOUT_CYCLE_OFFSET,
            (0, 0, 121): LAYOUT_ABSOLUTE, (0, 0, 122): LAYOUT_ABSOLUTE,
            (0, 0, 131): LAYOUT_ABSOLUTE, (0, 0, 132): LAYOUT_ABSOLUTE,
            (0, 0, 151): LAYOUT_ABSOLUTE, (0, 0, 152): LAYOUT_ABSOLUTE,
            (0, 0, 171): LAYOUT_ABSOLUTE, (0, 0, 172): LAYOUT_ABSOLUTE,
            (0, 2, 171): LAYOUT_ABSOLUTE, (0, 2, 172): LAYOUT_ABSOLUTE}


def timestamp_layout(version: tuple[int, int, int] | str) -> str:
    parsed = _parse_version_tuple(version)
    if parsed is None:
        return LAYOUT_UNKNOWN
    if parsed in _LAYOUTS:
        return _LAYOUTS[parsed]
    if is_v17_protocol(parsed) and side_from_version(parsed) is not None:
        return LAYOUT_ABSOLUTE
    return LAYOUT_UNKNOWN


def ping_request(challenge: bytes) -> bytes:
    if len(challenge) != 10:
        raise ValueError("ping challenge is 10 bytes")
    return MAGIC + PING_COMMAND + challenge


# ---- FSIN pulse grid filter (spurious bounce rejection & gap compensation) ----

FSIN_GRID_ABS_TOLERANCE_US = 3000      # ±3 ms absolute window at 30 Hz (~9% of 33.33 ms)
FSIN_GRID_MAX_SLOTS = 5                # 1..5 slots: normal or up to 4 missed real edges
FSIN_GRID_MAX_RESYNC_PAD = 150         # cap wide-gap resync padding (~5 s at 30 Hz)
FSIN_MIN_VALID_PERIOD_US = 5000        # reject <5 ms (>200 Hz) edges during auto-lock


class FsinGridFilter:
    """Validate FSIN sync pulses against a fixed nominal-period grid.

    Spurious bounce edges on the 1.8 V SYNC line land off-grid (typically 0.1..28 ms
    from the last valid edge). Rejecting them without moving the grid anchor or
    shrinking the nominal period collapses a bounce burst cleanly so the next real
    FSIN edge lands on-grid and keeps logical trigger_id aligned 1:1 with the camera.
    Missing real edges (gap ≈ k * nominal_us, k >= 2) advance logical trigger_id by k.
    """

    def __init__(self, *, nominal_hz: float | None = None,
                 tolerance_us: int = FSIN_GRID_ABS_TOLERANCE_US,
                 max_slots: int = FSIN_GRID_MAX_SLOTS,
                 max_resync_pad: int = FSIN_GRID_MAX_RESYNC_PAD):
        self.nominal_us: float | None = (1e6 / float(nominal_hz)) if (nominal_hz and nominal_hz > 0) else None
        self.tolerance_us = int(tolerance_us)
        self.max_slots = int(max_slots)
        self.max_resync_pad = int(max_resync_pad)
        self.last_valid_edge_us: int | None = None
        self.burst_index: int | None = None
        self.raw_pulses = 0
        self.accepted_pulses = 0
        self.rejected_pulses = 0
        self.missed_pulses = 0
        self.resync_count = 0
        self.period_estimate_us: float | None = self.nominal_us

    def set_nominal_hz(self, nominal_hz: float | None) -> None:
        if nominal_hz and nominal_hz > 0 and self.raw_pulses == 0:
            self.nominal_us = 1e6 / float(nominal_hz)
            self.period_estimate_us = self.nominal_us

    def reset(self) -> None:
        self.last_valid_edge_us = None
        self.burst_index = None
        self.raw_pulses = 0
        self.accepted_pulses = 0
        self.rejected_pulses = 0
        self.missed_pulses = 0
        self.resync_count = 0
        self.period_estimate_us = self.nominal_us

    def process(self, count: int, edge_us: int, reported_period_us: int | None) -> dict[str, int | bool | str | None]:
        del count  # physical edge timing on the FSIN grid is authoritative; bounce edges inflate firmware count
        if self.raw_pulses == 0:
            self.raw_pulses = 1
            self.last_valid_edge_us = edge_us
            if reported_period_us in (0, None):
                self.burst_index = 1
                self.accepted_pulses = 1
                return {"accepted": True, "trigger_id": 1, "slots": 1,
                        "gap_us": 0, "reason": None, "resync": False}
            return {"accepted": False, "trigger_id": None, "slots": 0,
                    "gap_us": None, "reason": "not_burst_start", "resync": False}

        self.raw_pulses += 1
        if self.burst_index is None or self.last_valid_edge_us is None:
            return {"accepted": False, "trigger_id": None, "slots": 0,
                    "gap_us": None, "reason": "not_burst_start", "resync": False}

        gap = (edge_us - self.last_valid_edge_us) & 0xFFFFFFFF
        if gap == 0 or gap >= 0x80000000:
            self.rejected_pulses += 1
            return {"accepted": False, "trigger_id": None, "slots": 0,
                    "gap_us": gap, "reason": "duplicate_or_backwards", "resync": False}

        # Auto-lock nominal period from the first clean pulse interval when nominal_hz was not preset.
        if self.nominal_us is None:
            if gap < FSIN_MIN_VALID_PERIOD_US or (reported_period_us is not None and 0 <= reported_period_us < FSIN_MIN_VALID_PERIOD_US):
                self.rejected_pulses += 1
                return {"accepted": False, "trigger_id": None, "slots": 0,
                        "gap_us": gap, "reason": "off_grid", "resync": False}
            self.nominal_us = float(gap)
            self.period_estimate_us = float(gap)
            self.burst_index += 1
            self.accepted_pulses += 1
            self.last_valid_edge_us = edge_us
            return {"accepted": True, "trigger_id": self.burst_index, "slots": 1,
                    "gap_us": gap, "reason": None, "resync": False}

        nominal = self.nominal_us
        tol = min(float(self.tolerance_us), max(1000.0, nominal * 0.15))
        slots, err = 0, float(gap)
        for k in range(1, self.max_slots + 1):
            k_err = abs(gap - k * nominal)
            if k_err < err:
                slots, err = k, k_err
        if 1 <= slots <= self.max_slots and err <= tol:
            self.burst_index += slots
            self.accepted_pulses += 1
            if slots > 1:
                self.missed_pulses += slots - 1
            else:
                self.period_estimate_us = (
                    float(gap) if self.period_estimate_us is None
                    else 0.9 * self.period_estimate_us + 0.1 * float(gap)
                )
            self.last_valid_edge_us = edge_us
            return {"accepted": True, "trigger_id": self.burst_index, "slots": slots,
                    "gap_us": gap, "reason": "missed_edge" if slots > 1 else None, "resync": False}

        wide = int((gap + nominal / 2.0) // nominal)
        if wide > self.max_slots:
            pad = min(wide - 1, self.max_resync_pad)
            slots = pad + 1
            self.burst_index += slots
            self.accepted_pulses += 1
            self.missed_pulses += pad
            self.resync_count += 1
            self.last_valid_edge_us = edge_us
            return {"accepted": True, "trigger_id": self.burst_index, "slots": slots,
                    "gap_us": gap, "reason": "resync", "resync": True}

        self.rejected_pulses += 1
        return {"accepted": False, "trigger_id": None, "slots": 0,
                "gap_us": gap, "reason": "off_grid", "resync": False}


class FingertipWireFilter:
    """Filter abnormal off-grid FSIN bounce pulses and spurious samples out of
    the fingertip ``raw_stream.bin`` wire stream.

    - Clean recordings with zero bounce/missed pulses pass through byte-for-byte
      identical to the original transport stream.
    - When off-grid bounce pulses occur, the bounce ``0x07`` frame and its
      spurious ``0x02``/``0x03`` frames are removed, and subsequent frames have
      their 15-bit wire sequence (preserving bit 15), pulse ``count``, pulse
      ``period_us``, and CRC16 normalized so downstream parsers and offline QC
      see a contiguous, glitch-free wire stream.
    - When a real FSIN edge is genuinely missed (``slots > 1``), monotonic
      placeholder pulse and sample frames are synthesized to keep wire pulses
      1:1 aligned with the camera and Parquet rows.
    """

    def __init__(self, *, nominal_hz: float | None = None):
        self.parser = FrameParser()
        self.grid = FsinGridFilter(nominal_hz=nominal_hz)
        self.nominal_period_us: int = (
            round(1e6 / float(nominal_hz)) if (nominal_hz and nominal_hz > 0) else 33334
        )
        self.nominal_locked: bool = bool(nominal_hz and nominal_hz > 0)
        self.first_count: int | None = None
        self.pulses: OrderedDict[int, dict] = OrderedDict()
        self.edge_to_p: dict[int, int] = {}
        self.rejected_edges: OrderedDict[int, None] = OrderedDict()
        self.missed_triggers: set[int] = set()
        # p -> {'phase0': [(Frame, wall_ns)], 'phase1': OrderedDict[ts, [(Frame, wall_ns)]], 'extras': [(Frame, wall_ns)]}
        self.by_trigger: OrderedDict[int, dict] = OrderedDict()
        self.pending_ts: OrderedDict[int, list[tuple[Frame, int]]] = OrderedDict()
        self.unassigned: deque[tuple[int, list[tuple[Frame, int]]]] = deque()
        self.min_p: int | None = None
        self.max_p: int | None = None
        self.first_edge_us: int | None = None
        self.last_pulse_p: int | None = None
        self.latest_phase0_p: int | None = None
        self.last_emitted_p: int | None = None
        self.last_emitted_pulse: tuple[Frame, int, int, int] | None = None
        self.last_emitted_samples: list[tuple[int, list[tuple[Frame, int]]]] | None = None
        self.last_emitted_trigger: int | None = None
        self._dirty = False
        self._last_out_seq_low: int | None = None
        self.rejected_pulses = 0
        self.rejected_samples = 0
        self.missed_pulses = 0
        self.compensated_triggers = 0
        self.dropped_frames = 0

    def _encode_frame(self, frame: Frame, wall_ns: int, *, payload: bytes | None = None,
                      timestamp_us: int | None = None, force_rewrite: bool = False) -> tuple[bytes, int]:
        seq_mask = (1 << sequence_bits(frame.version)) - 1
        seq_low = frame.seq_raw & seq_mask
        high_bit = frame.seq_raw & (~seq_mask & 0xFFFF)
        if not self._dirty and not force_rewrite and payload is None and timestamp_us is None:
            self._last_out_seq_low = seq_low
            return frame.raw, wall_ns
        new_low = seq_low if self._last_out_seq_low is None else ((self._last_out_seq_low + 1) & seq_mask)
        self._last_out_seq_low = new_low
        raw = make_frame(
            frame.kind,
            high_bit | new_low,
            frame.timestamp_us if timestamp_us is None else (timestamp_us & 0xFFFFFFFF),
            frame.payload if payload is None else payload,
            version=frame.version,
        )
        return raw, wall_ns

    @staticmethod
    def _coalesce(items: list[tuple[bytes, int]]) -> list[tuple[bytes, int]]:
        if len(items) <= 1:
            return items
        out: list[tuple[bytes, int]] = []
        buf = bytearray(items[0][0])
        cur_wall = items[0][1]
        for raw, wall in items[1:]:
            if wall == cur_wall:
                buf.extend(raw)
            else:
                out.append((bytes(buf), cur_wall))
                buf = bytearray(raw)
                cur_wall = wall
        out.append((bytes(buf), cur_wall))
        return out

    def _find_phase1_trigger(self, ts: int, *, final: bool = False) -> tuple[int | None, bool]:
        max_phase1 = int(self.nominal_period_us * 1.1)
        for p, info in reversed(self.pulses.items()):
            edge = info["edge_us"]
            nxt = info["next_edge_us"]
            diff = (ts - edge) & 0xFFFFFFFF
            if nxt is not None:
                span = (nxt - edge) & 0xFFFFFFFF
                if 0 < diff < span:
                    if diff < max_phase1:
                        return p, False
                    return None, True
            elif final:
                if 0 < diff < self.nominal_period_us:
                    return p, False
        return None, False

    def _resolve(self, *, final: bool = False) -> None:
        if final:
            while self.pending_ts:
                ts, items = self.pending_ts.popitem(last=False)
                self.unassigned.append((ts, items))
        if not self.unassigned:
            return
        oldest_edge = next(iter(self.pulses.values()))["edge_us"] if self.pulses else None
        remaining: deque[tuple[int, list[tuple[Frame, int]]]] = deque()
        while self.unassigned:
            ts, items = self.unassigned.popleft()
            if ts in self.rejected_edges:
                self.rejected_samples += 1
                self.dropped_frames += len(items)
                self._dirty = True
                continue
            if ts in self.edge_to_p:
                p = self.edge_to_p[ts]
                if self.last_emitted_p is not None and p <= self.last_emitted_p:
                    self.rejected_samples += 1
                    self.dropped_frames += len(items)
                    self._dirty = True
                    continue
                slot = self.by_trigger.setdefault(p, {"phase0": [], "phase1": OrderedDict(), "extras": []})
                if not slot["phase0"]:
                    slot["phase0"] = items
                else:
                    self.rejected_samples += 1
                    self.dropped_frames += len(items)
                    self._dirty = True
                self.latest_phase0_p = p if self.latest_phase0_p is None else max(self.latest_phase0_p, p)
                continue
            p, rejected = self._find_phase1_trigger(ts, final=final)
            if rejected:
                self.rejected_samples += 1
                self.dropped_frames += len(items)
                self._dirty = True
                continue
            if p is not None:
                if self.last_emitted_p is not None and p <= self.last_emitted_p:
                    self.rejected_samples += 1
                    self.dropped_frames += len(items)
                    self._dirty = True
                    continue
                slot = self.by_trigger.setdefault(p, {"phase0": [], "phase1": OrderedDict(), "extras": []})
                slot["phase1"].setdefault(ts, []).extend(items)
                continue
            if final:
                # Trailing or pre-P1 sample with no matching pulse.
                if self.first_edge_us is not None and 0 < ((self.first_edge_us - ts) & 0xFFFFFFFF) < 2**31:
                    self.dropped_frames += len(items)
                    self._dirty = True
                else:
                    self.rejected_samples += 1
                    self.dropped_frames += len(items)
                    self._dirty = True
                continue
            if oldest_edge is not None and 0 < ((oldest_edge - ts) & 0xFFFFFFFF) < 2**31:
                self.rejected_samples += 1
                self.dropped_frames += len(items)
                self._dirty = True
                continue
            remaining.append((ts, items))
        self.unassigned = remaining

    def _emit_trigger(self, p: int) -> list[tuple[bytes, int]]:
        emitted: list[tuple[bytes, int]] = []
        slot = self.by_trigger.pop(p, None)
        p_info = self.pulses.get(p)
        self.missed_triggers.discard(p)

        if p_info is not None:
            p_frame, p_wall = p_info["pulse_item"]
            orig_pulse = parse_pulse(p_frame.payload)
            clean_count = p_info["clean_count"]
            clean_period = p_info["clean_period"]
            need_pulse_rewrite = (
                orig_pulse is not None
                and (orig_pulse.count != clean_count
                     or (orig_pulse.period_us is not None and orig_pulse.period_us != clean_period))
            )
            if need_pulse_rewrite:
                self._dirty = True
                new_payload = pulse_payload(clean_count, p_info["edge_us"], clean_period)
                emitted.append(self._encode_frame(p_frame, p_wall, payload=new_payload, force_rewrite=True))
            else:
                emitted.append(self._encode_frame(p_frame, p_wall))
            self.last_emitted_pulse = (p_frame, p_wall, p_info["edge_us"], clean_count)

            chosen: list[tuple[int, list[tuple[Frame, int]]]] = []
            if slot is not None and slot["phase0"]:
                for fr, w in slot["phase0"]:
                    emitted.append(self._encode_frame(fr, w))
                chosen.append((p_info["edge_us"], slot["phase0"]))
            if slot is not None and slot["phase1"]:
                edge = p_info["edge_us"]
                half = self.nominal_period_us // 2
                cands = list(slot["phase1"].items())
                best_ts, best_items = min(cands, key=lambda item: abs(((item[0] - edge) & 0xFFFFFFFF) - half))
                if len(cands) > 1:
                    self._dirty = True
                    for c_ts, c_items in cands:
                        if c_ts != best_ts:
                            self.rejected_samples += 1
                            self.dropped_frames += len(c_items)
                for fr, w in best_items:
                    emitted.append(self._encode_frame(fr, w))
                chosen.append((best_ts, best_items))
            if slot is not None and slot["extras"]:
                for fr, w in slot["extras"]:
                    emitted.append(self._encode_frame(fr, w))
            if chosen:
                self.last_emitted_samples = chosen
                self.last_emitted_trigger = p
            self.last_emitted_p = p
            return emitted

        # Missed real FSIN trigger: synthesize contiguous pulse + shifted sample frames.
        if slot is not None and slot["phase1"]:
            for c_items in slot["phase1"].values():
                self.rejected_samples += 1
                self.dropped_frames += len(c_items)
        self.last_emitted_p = p
        if self.last_emitted_pulse is not None and self.last_emitted_trigger is not None:
            self._dirty = True
            steps = p - self.last_emitted_trigger
            delta_us = steps * self.nominal_period_us
            lp_frame, lp_wall, lp_edge, lp_count = self.last_emitted_pulse
            new_edge = (lp_edge + delta_us) & 0xFFFFFFFF
            new_count = (lp_count + steps) & 0xFFFFFFFF
            new_wall = lp_wall + delta_us * 1000
            emitted.append(
                self._encode_frame(
                    lp_frame, new_wall,
                    payload=pulse_payload(new_count, new_edge, self.nominal_period_us),
                    timestamp_us=new_edge,
                    force_rewrite=True,
                )
            )
            if self.last_emitted_samples:
                for ts, items in self.last_emitted_samples:
                    new_ts = (ts + delta_us) & 0xFFFFFFFF
                    for fr, w in items:
                        emitted.append(
                            self._encode_frame(fr, w + delta_us * 1000, timestamp_us=new_ts, force_rewrite=True)
                        )
            self.compensated_triggers += 1
        return emitted

    def _drain_ready(self, *, final: bool = False) -> list[tuple[bytes, int]]:
        self._resolve(final=final)
        if self.min_p is None:
            return []
        if final:
            limit_p = self.max_p
        else:
            if self.latest_phase0_p is None or self.latest_phase0_p <= self.min_p:
                return []
            limit_p = self.latest_phase0_p - 1
        if limit_p is None:
            return []
        start_p = self.min_p if self.last_emitted_p is None else (self.last_emitted_p + 1)
        out: list[tuple[bytes, int]] = []
        for p in range(start_p, limit_p + 1):
            out.extend(self._emit_trigger(p))
        # Prune old pulse metadata to keep O(1) memory.
        keep_from = limit_p - 64
        while self.pulses:
            oldest_p, info = next(iter(self.pulses.items()))
            if oldest_p >= keep_from:
                break
            self.pulses.popitem(last=False)
            edge = info["edge_us"]
            if self.edge_to_p.get(edge) == oldest_p:
                del self.edge_to_p[edge]
        return out

    def feed(self, data: bytes, wall_ns: int) -> list[tuple[bytes, int]]:
        out: list[tuple[bytes, int]] = []
        for frame in self.parser.feed(data):
            if frame.kind == TYPE_SYNC_PULSE:
                pulse = parse_pulse(frame.payload)
                if pulse is None:
                    out.append(self._encode_frame(frame, wall_ns))
                    continue
                decision = self.grid.process(pulse.count, pulse.edge_us, pulse.period_us)
                if not decision["accepted"]:
                    if decision["reason"] == "not_burst_start":
                        # Burst start was missed; pass through verbatim rather than dropping everything.
                        out.append(self._encode_frame(frame, wall_ns))
                    else:
                        self.rejected_edges[pulse.edge_us] = None
                        if len(self.rejected_edges) > 512:
                            self.rejected_edges.popitem(last=False)
                        self.rejected_pulses += 1
                        self.dropped_frames += 1
                        self._dirty = True
                    continue
                p = int(decision["trigger_id"])
                slots = int(decision["slots"] or 1)
                gap_us = int(decision["gap_us"] or 0)
                if self.first_count is None:
                    self.first_count = pulse.count
                clean_count = (self.first_count + (p - 1)) & 0xFFFFFFFF
                clean_period = 0 if p == 1 else gap_us
                if not self.nominal_locked and slots == 1 and clean_period and 5000 <= clean_period <= 200000:
                    self.nominal_period_us = clean_period
                    self.nominal_locked = True
                if self.last_pulse_p is not None:
                    if self.last_pulse_p in self.pulses:
                        self.pulses[self.last_pulse_p]["next_edge_us"] = pulse.edge_us
                    if p > self.last_pulse_p + 1:
                        for mp in range(self.last_pulse_p + 1, p):
                            self.missed_triggers.add(mp)
                            self.missed_pulses += 1
                self.pulses[p] = {
                    "edge_us": pulse.edge_us,
                    "next_edge_us": None,
                    "pulse_item": (frame, wall_ns),
                    "clean_count": clean_count,
                    "clean_period": clean_period,
                }
                self.edge_to_p[pulse.edge_us] = p
                self.last_pulse_p = p
                if self.min_p is None:
                    self.min_p = p
                    self.first_edge_us = pulse.edge_us
                self.max_p = p if self.max_p is None else max(self.max_p, p)
                continue
            if frame.kind in (TYPE_IMU, TYPE_PRESSURE):
                bucket = self.pending_ts.setdefault(frame.timestamp_us, [])
                bucket.append((frame, wall_ns))
                while self.pending_ts:
                    ts, items = next(iter(self.pending_ts.items()))
                    kinds = {fr.kind for fr, _ in items}
                    if TYPE_IMU in kinds and TYPE_PRESSURE in kinds:
                        self.pending_ts.pop(ts)
                        self.unassigned.append((ts, items))
                    elif len(self.pending_ts) > 64:
                        self.pending_ts.pop(ts)
                        self.unassigned.append((ts, items))
                    else:
                        break
                continue
            # Non-sample, non-pulse frames (status, ping_ack, fit parameter block, parameter_ack)
            if self.last_pulse_p is None:
                out.append(self._encode_frame(frame, wall_ns))
            else:
                slot = self.by_trigger.setdefault(
                    self.last_pulse_p, {"phase0": [], "phase1": OrderedDict(), "extras": []}
                )
                slot["extras"].append((frame, wall_ns))
        out.extend(self._drain_ready(final=False))
        return self._coalesce(out)

    def flush(self) -> list[tuple[bytes, int]]:
        return self._coalesce(self._drain_ready(final=True))

    def stats(self) -> dict[str, int]:
        return {
            "raw_pulses": self.grid.raw_pulses,
            "accepted_pulses": self.grid.accepted_pulses,
            "rejected_pulses": self.rejected_pulses,
            "rejected_samples": self.rejected_samples,
            "missed_pulses": self.missed_pulses,
            "compensated_triggers": self.compensated_triggers,
            "dropped_frames": self.dropped_frames,
        }


def repair_fingertip_bin(finger_dir, *, nominal_hz: float | None = 30.0) -> dict[str, int | bool]:
    """Filter abnormal off-grid FSIN pulses out of an existing fingertip capture's
    ``raw_stream.bin`` and rebuild ``host_time.bin`` + metadata byte counts in-place."""
    import json
    import os
    from pathlib import Path

    root = Path(finger_dir)
    raw_path = root / "raw_stream.bin"
    time_path = root / "host_time.bin"
    if not raw_path.is_file():
        raise FileNotFoundError(raw_path)

    # Read original host_time.bin anchors (wall_us, byte_offset)
    anchors: list[tuple[int, int]] = []
    if time_path.is_file():
        tb = time_path.read_bytes()
        if len(tb) >= 16 and tb[:8] == b"RVGLVTIM":
            ver, width = struct.unpack_from("<II", tb, 8)
            rec_fmt = "<qQ" if width == 16 else "<qqq"
            rec_size = struct.calcsize(rec_fmt)
            for off in range(16, len(tb) - rec_size + 1, rec_size):
                vals = struct.unpack_from(rec_fmt, tb, off)
                anchors.append((vals[0], vals[-1]))

    wf = FingertipWireFilter(nominal_hz=nominal_hz)
    raw_tmp = root / "raw_stream.bin.repairtmp"
    time_tmp = root / "host_time.bin.repairtmp"
    new_bytes = 0
    new_anchors = 0
    orig_size = raw_path.stat().st_size

    with raw_path.open("rb") as src, raw_tmp.open("wb", buffering=262144) as dst_raw, \
            time_tmp.open("wb", buffering=262144) as dst_time:
        dst_time.write(b"RVGLVTIM" + struct.pack("<II", 1, 16))
        if anchors:
            for idx, (wall_us, start_off) in enumerate(anchors):
                end_off = anchors[idx + 1][1] if (idx + 1 < len(anchors)) else orig_size
                if end_off <= start_off:
                    continue
                src.seek(start_off)
                chunk = src.read(end_off - start_off)
                if not chunk:
                    continue
                for clean_bytes, w_ns in wf.feed(chunk, wall_us * 1000):
                    dst_time.write(struct.pack("<qQ", w_ns // 1000, new_bytes))
                    dst_raw.write(clean_bytes)
                    new_bytes += len(clean_bytes)
                    new_anchors += 1
        else:
            while True:
                chunk = src.read(65536)
                if not chunk:
                    break
                for clean_bytes, w_ns in wf.feed(chunk, 0):
                    dst_time.write(struct.pack("<qQ", w_ns // 1000, new_bytes))
                    dst_raw.write(clean_bytes)
                    new_bytes += len(clean_bytes)
                    new_anchors += 1
        for clean_bytes, w_ns in wf.flush():
            dst_time.write(struct.pack("<qQ", w_ns // 1000, new_bytes))
            dst_raw.write(clean_bytes)
            new_bytes += len(clean_bytes)
            new_anchors += 1
        dst_raw.flush()
        os.fsync(dst_raw.fileno())
        dst_time.flush()
        os.fsync(dst_time.fileno())

    os.replace(raw_tmp, raw_path)
    os.replace(time_tmp, time_path)

    stats = wf.stats()
    # Update meta.json and session.json raw byte counts cleanly.
    for jname in ("meta.json", "session.json"):
        jpath = root / jname
        if not jpath.is_file():
            continue
        doc = json.loads(jpath.read_text(encoding="utf-8"))
        if "raw_stream_bytes" in doc:
            doc["raw_stream_bytes"] = new_bytes
        if "raw_bytes" in doc:
            doc["raw_bytes"] = new_bytes
        if isinstance(doc.get("recording"), dict) and "raw_stream_bytes" in doc["recording"]:
            doc["recording"]["raw_stream_bytes"] = new_bytes
        doc["raw_wire_filter"] = stats
        tmp_j = root / (jname + ".repairtmp")
        tmp_j.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        os.replace(tmp_j, jpath)

    return {
        "modified": wf._dirty,
        "orig_bytes": orig_size,
        "new_bytes": new_bytes,
        "anchors": new_anchors,
        **stats,
    }


def batch_frame_timestamps(frames: list[Frame], host_ns: int, wall_ns: int | None,
                           prev_host: dict[int, int], prev_wall: dict[int, int],
                           kinds: tuple[int, ...] = (TYPE_IMU, TYPE_PRESSURE)) -> list[tuple[int, int | None]]:
    """Assign per-frame (host_ns, wall_ns) when a single OS read yields multiple frames.

    The newest frame of each kind gets the actual read timestamp; earlier frames
    queued in the kernel buffer are back-dated by their exact hardware
    device_timestamp_us offset (or proportionally interpolated if the previous
    read was also delayed so timestamps never step backward).
    """
    out: list[tuple[int, int | None]] = [(host_ns, wall_ns) for _ in frames]
    for kind in kinds:
        idxs = [i for i, f in enumerate(frames) if f.kind == kind]
        if not idxs:
            continue
        if len(idxs) > 1:
            newest_ts = frames[idxs[-1]].timestamp_us
            dts_ns: list[int] = []
            valid = True
            for i in idxs:
                dt_us = (newest_ts - frames[i].timestamp_us) & 0xFFFFFFFF
                if dt_us >= 1_000_000:
                    valid = False
                    break
                dts_ns.append(dt_us * 1000)
            if valid and dts_ns[0] > 0:
                def _spread(read_t: int, prev_t: int | None) -> list[int]:
                    cand = [read_t - d for d in dts_ns]
                    if prev_t is None or cand[0] > prev_t:
                        return cand
                    if read_t > prev_t + len(idxs):
                        span = read_t - prev_t
                        lead = dts_ns[0] / (len(idxs) - 1)
                        denom = dts_ns[0] + lead
                        return [prev_t + round(span * (denom - d) / denom) for d in dts_ns]
                    return [read_t for _ in dts_ns]
                h_vals = _spread(host_ns, prev_host.get(kind))
                w_vals = _spread(wall_ns, prev_wall.get(kind)) if wall_ns is not None else [None] * len(idxs)
                for pos, idx in enumerate(idxs):
                    out[idx] = (h_vals[pos], w_vals[pos])
        last_h, last_w = out[idxs[-1]]
        prev_host[kind] = last_h
        if last_w is not None:
            prev_wall[kind] = last_w
    return out
