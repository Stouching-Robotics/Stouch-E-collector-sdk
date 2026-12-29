"""Wire format of the tactile glove (256 pressure points, 16 IMUs, no sync input).

The frame shell is the same as the fingertip sleeve's:

    A5 5A | version(3) | type(1) | seq(2) | timestamp_us(4) | length(2) | payload | crc16

but the type table is NOT the same from 0x05 on, and the glove has no sync
pulse report:

    0x01 status text                    0x05 IMU calibration status (18 B, 0.5 Hz)
    0x02 IMU: mask(2) + 16 x wxyz Q14   0x06 fit parameter block (on request)
    0x03 pressure: 256 x 12 bit         0x07 command acknowledgement
         (384 B; 386 B with a range     0x08 diagnostics (local test firmware only)
         mask on firmware 2.0.6)
    0x04 ping reply: seq(2) t1(8) t2(4) t3(4)

Facts taken from the firmware source (2.0.6) and the vendor SDK; see
docs/08-手套协议与时间审计.md. Both devices enumerate as USB 0483:5740: a glove
is told from a fingertip by its version (fingertip 0.0.x, glove 1.2.x / 2.0.x).
Firmware 1.2.2 .. 1.2.9 used an 18-byte header and is not supported.
"""
from __future__ import annotations

from dataclasses import dataclass
import struct
from zlib import crc32

from ..fingertip.protocol import (Frame, FrameParser, MAGIC, PING_COMMAND, READ_FIT_COMMAND,  # noqa: F401
                                  batch_frame_timestamps, crc16, make_frame, parse_frame, ping_request)

TYPE_STATUS, TYPE_IMU, TYPE_PRESSURE, TYPE_PING_ACK = 1, 2, 3, 4
TYPE_CALIB_STATUS, TYPE_PARAMETER, TYPE_COMMAND_ACK, TYPE_DIAGNOSTIC = 5, 6, 7, 8
KIND_NAMES = {1: "status", 2: "imu", 3: "pressure", 4: "ping_ack", 5: "calib_status",
              6: "parameter", 7: "command_ack", 8: "diagnostic"}
IMU_COUNT = 16
IMU_PAYLOAD = 2 + IMU_COUNT * 8
PRESSURE_COUNT = 256
PRESSURE_PAYLOADS = (384, 386)          # 386 = 384 + range mask (firmware 2.0.6)
PING_ACK_PAYLOAD = 18

# Nominal scheduler periods in the firmware. The two schedulers are independent
# (their phase slides by 11 us per frame), so IMU and pressure are never paired
# by index, only by timestamp.
PRESSURE_PERIOD_US = 16667
IMU_PERIOD_US = 16678


@dataclass(frozen=True)
class PingAck:
    seq: int
    t1_us: int      # host send time, echoed
    t2_us: int      # device clock when the command was parsed (main loop, not USB receive)
    t3_us: int      # device clock when the reply was queued (not when it left)


def parse_ping_ack(payload: bytes) -> PingAck | None:
    if len(payload) != PING_ACK_PAYLOAD:
        return None
    return PingAck(*struct.unpack("<HQII", payload))


def ping_ack_payload(seq: int, t1_us: int, t2_us: int, t3_us: int) -> bytes:
    return struct.pack("<HQII", seq & 0xFFFF, t1_us, t2_us & 0xFFFFFFFF, t3_us & 0xFFFFFFFF)


def parse_force_read_ack(payload: bytes) -> tuple[int, int] | None:
    """Return the declared block length and CRC from a successful compact read."""
    if len(payload) != 8 or payload[:2] != b"\x02\x00":
        return None
    return struct.unpack_from("<HI", payload, 2)


def unpack_force_model(payload: bytes, ack: tuple[int, int]) -> dict | None:
    """Decode a verified six-region STPF v4 block in physical units."""
    length, checksum = ack
    if length != len(payload) or len(payload) != 38 or payload[:8] != b"STPF\x04\x00\x06\x01":
        return None
    if checksum and crc32(payload) != checksum:
        return None

    regions = ("finger_0", "finger_1", "finger_2", "finger_3", "finger_4", "palm")
    fits = {}
    scale = 2047.0 / 4096.0
    for index, k, b in struct.iter_unpack("<Bhh", payload[8:]):
        if index >= len(regions) or regions[index] in fits or k <= 0:
            return None
        fits[regions[index]] = {"k": k * scale, "b": b * scale}
    return {"fits": fits}


def imu_valid_mask(payload: bytes) -> int | None:
    return int.from_bytes(payload[:2], "little") if len(payload) == IMU_PAYLOAD else None


def unpack_pressure(payload: bytes) -> tuple[list[int], int | None]:
    """256 values and, when present, the range mask (bit i set: column i is in
    the 1 k range). Values are returned as sent; on firmware 2.0.6 they are
    baseline-relative (2048 + deviation), not raw ADC counts."""
    n = len(payload)
    if n not in PRESSURE_PAYLOADS:
        raise ValueError(f"pressure payload must be 384 or 386 bytes, got {n}")
    out: list[int] = [0] * 256
    j = 0
    for i in range(0, 384, 3):
        a = payload[i]
        b = payload[i + 1]
        c = payload[i + 2]
        out[j] = a | ((b & 0x0F) << 8)
        out[j + 1] = (b >> 4) | (c << 4)
        j += 2
    mask = (payload[384] | (payload[385] << 8)) if n == 386 else None
    return out, mask


def pack_pressure(values: list[int], range_mask: int | None = None) -> bytes:
    if len(values) != PRESSURE_COUNT:
        raise ValueError("exactly 256 pressure samples are required")
    out = bytearray()
    for i in range(0, PRESSURE_COUNT, 2):
        a, b = values[i] & 0xFFF, values[i + 1] & 0xFFF
        out.extend((a & 0xFF, ((a >> 8) & 0x0F) | ((b & 0x0F) << 4), (b >> 4) & 0xFF))
    if range_mask is not None:
        out.extend(range_mask.to_bytes(2, "little"))
    return bytes(out)


def is_fingertip_version(version: tuple[int, int, int]) -> bool:
    return version[:2] in ((0, 0), (0, 2))


def side_from_version(version: tuple[int, int, int]) -> str | None:
    """Patch byte = patch number x 10 + hand code (1 left, 2 right)."""
    return {1: "left", 2: "right"}.get(version[2] % 10)


def sequence_bits(version: tuple[int, int, int]) -> int:
    """The shared wire counter is 16 bits from 1.2.13 on; before that bit 15 is a flag."""
    return 16 if (version[0], version[1], version[2] // 10) >= (1, 2, 13) else 15


@dataclass(frozen=True)
class LedEvent:
    event: int
    before_us: int
    after_us: int
    rgb: int
    side: int
    pwm_period_us: int
    dropped: int


_LED_EVENT = struct.Struct("<4sIIIBBHI")


def parse_led_event(payload: bytes) -> LedEvent | None:
    if len(payload) != _LED_EVENT.size or payload[:4] != b"GLD1":
        return None
    return LedEvent(*_LED_EVENT.unpack(payload)[1:])
