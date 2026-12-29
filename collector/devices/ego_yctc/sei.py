"""YCTC H.264 SEI user-data parser (per-frame timing + IMU).

Adapted from the original project gripper_version1/devices/yctc_sei.py.
The original implementation follows the vendor YCTC v1/v2/v3 wire layouts.
No hardware access or third-party Python dependencies.


The camera embeds one ``YCTC`` v3 record in the SEI NAL that precedes every
picture.  The record carries the left/right exposure timestamps and a batch of
IMU samples; this is the same payload the vendor tool
``YCTC_SC233HGS_protocol/tools/video_user_data_dump.c`` parses.  The reference
recording format (``rv_collect_recording/1``) stores those values in
``frames.csv`` / ``imu_raw.csv`` / ``imu.csv``.

This module is pure Python (no camera access) so it can be unit tested on a
captured ``.h264`` file.  It mirrors the vendor parser's validation rules:

* Annex-B NAL split, SEI = NAL type 6 (H.264 only).
* SEI payload loop with 0xFF continuation for type/size.
* Emulation-prevention bytes removed before looking at the payload.
* ``YCTC`` record: magic + little-endian version/size, v1/v2/v3 layouts.
* IMU payload: 8-byte header then N x 18-byte samples (i16 xyz, i32 temp,
  u64 pts_us).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import struct

MAGIC = b"YCTC"


def has_idr(payload: bytes) -> bool:
    """Whether one original Annex-B access unit contains an IDR slice."""
    position = 0
    while True:
        position = payload.find(b"\x00\x00\x01", position)
        if position < 0 or position + 3 >= len(payload):
            return False
        if payload[position + 3] & 0x1F == 5:
            return True
        position += 3
V1 = 1
V2 = 2
V3 = 3

V1_SIZES = (32, 40, 48)
V2_HEADER_SIZE = 72
V3_HEADER_SIZE = 88
IMU_META_SIZE = 8
IMU_SAMPLE_SIZE = 18
MAG_META_SIZE = 8
MAG_SAMPLE_SIZE = 28
MAX_IMU_SAMPLES = 128
MAX_MAG_SAMPLES = 16

SENSOR_FLAG_PRESENT = 0x01
SENSOR_FLAG_TIMING_PTS_VALID = 0x02
SENSOR_FLAG_EXPOSURE_START_PTS_VALID = 0x04
SENSOR_FLAG_EXPOSURE_TIME_VALID = 0x08
SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID = 0x10
SENSOR_FLAG_MASK = 0x1F

# ICM-42688-P DS-000347 Rev. 1.2 nominal sensitivities (Table 1 & Table 2)
# and ZXCZ UVC SDK V8 SEI V3 register selectors (offset 66/67).
STANDARD_GRAVITY = 9.80665
DEG_TO_RAD = 3.141592653589793 / 180.0
IMU_FSR_UNKNOWN = 0xFF
DEFAULT_ACC_FSR_G = 4.0
DEFAULT_GYRO_FSR_DPS = 1000.0

IMU_ACC_FSR_SEL_G: dict[int, float] = {0: 16.0, 1: 8.0, 2: 4.0, 3: 2.0}
IMU_GYRO_FSR_SEL_DPS: dict[int, float] = {
    0: 2000.0,
    1: 1000.0,
    2: 500.0,
    3: 250.0,
    4: 125.0,
    5: 62.5,
    6: 31.25,
    7: 15.625,
}
IMU_ACC_LSB_PER_G: dict[float, float] = {
    16.0: 2048.0,
    8.0: 4096.0,
    4.0: 8192.0,
    2.0: 16384.0,
}
IMU_GYRO_LSB_PER_DPS: dict[float, float] = {
    2000.0: 16.4,
    1000.0: 32.8,
    500.0: 65.5,
    250.0: 131.0,
    125.0: 262.0,
    62.5: 524.3,
    31.25: 1048.6,
    15.625: 2097.2,
}


def acc_lsb_per_g(fsr_g: float) -> float:
    """Return ICM-42688-P nominal sensitivity (LSB/g) for accelerometer FSR."""
    key = float(fsr_g)
    if key <= 0:
        raise ValueError(f"Invalid accelerometer FSR: {fsr_g}")
    return IMU_ACC_LSB_PER_G.get(key, 32768.0 / key)


def gyro_lsb_per_dps(fsr_dps: float) -> float:
    """Return ICM-42688-P nominal sensitivity (LSB/(deg/s)) for gyroscope FSR."""
    key = float(fsr_dps)
    if key <= 0:
        raise ValueError(f"Invalid gyroscope FSR: {fsr_dps}")
    return IMU_GYRO_LSB_PER_DPS.get(key, 32768.0 / key)


def acc_scale_for_fsr(fsr_g: float) -> float:
    """Return m/s^2 per LSB for an ICM-42688-P accelerometer full-scale range (g)."""
    return STANDARD_GRAVITY / acc_lsb_per_g(fsr_g)


def gyro_scale_for_fsr(fsr_dps: float) -> float:
    """Return rad/s per LSB for an ICM-42688-P gyroscope full-scale range (dps)."""
    return DEG_TO_RAD / gyro_lsb_per_dps(fsr_dps)


def normalize_imu_config(raw: dict | None, *, source: str = "xu") -> dict | None:
    """Extract and normalize IMU full-scale ranges and ICM-42688-P scale factors.

    Accepts responses from V8 unified XU (``decoded.{accel_fsr_g,gyro_fsr_dps}``),
    V7/V8 compat XU (``parameters.{accel_fsr_mg,gyro_fsr_mdps}``), or an already
    normalized dict. Returns ``None`` if neither FSR field is present.
    """
    if not isinstance(raw, dict):
        return None
    accel_g = raw.get("accel_fsr_g")
    gyro_dps = raw.get("gyro_fsr_dps")
    accel_mg = raw.get("accel_fsr_mg")
    gyro_mdps = raw.get("gyro_fsr_mdps")

    decoded = raw.get("decoded")
    if isinstance(decoded, dict):
        if accel_g is None and decoded.get("accel_fsr_g") is not None:
            accel_g = decoded["accel_fsr_g"]
        if gyro_dps is None and decoded.get("gyro_fsr_dps") is not None:
            gyro_dps = decoded["gyro_fsr_dps"]

    params = raw.get("parameters")
    if isinstance(params, dict):
        if accel_mg is None and params.get("accel_fsr_mg") is not None:
            accel_mg = params["accel_fsr_mg"]
        if gyro_mdps is None and params.get("gyro_fsr_mdps") is not None:
            gyro_mdps = params["gyro_fsr_mdps"]

    if accel_g is None and accel_mg is not None:
        accel_g = float(accel_mg) / 1000.0
    if gyro_dps is None and gyro_mdps is not None:
        gyro_dps = float(gyro_mdps) / 1000.0

    if accel_g is None and gyro_dps is None:
        return None

    acc_val = float(accel_g) if accel_g is not None else DEFAULT_ACC_FSR_G
    gyro_val = float(gyro_dps) if gyro_dps is not None else DEFAULT_GYRO_FSR_DPS
    if acc_val <= 0 or gyro_val <= 0:
        return None

    return {
        "accel_fsr_g": acc_val,
        "gyro_fsr_dps": gyro_val,
        "accel_fsr_mg": int(round(acc_val * 1000.0)),
        "gyro_fsr_mdps": int(round(gyro_val * 1000.0)),
        "acc_lsb_per_g": acc_lsb_per_g(acc_val),
        "gyro_lsb_per_dps": gyro_lsb_per_dps(gyro_val),
        "acc_scale": acc_scale_for_fsr(acc_val),
        "gyro_scale": gyro_scale_for_fsr(gyro_val),
        "source": raw.get("source") or source,
    }


# ICM-42688-P default full-scale ranges (gyro ±1000 dps -> 32.8 LSB/(deg/s),
# acc ±4 g -> 8192 LSB/g) per ZXCZ_UVC_SDK_V8 VIDEO_SEI_USER_DATA_zh.md.
GYRO_SCALE = gyro_scale_for_fsr(DEFAULT_GYRO_FSR_DPS)
ACC_SCALE = acc_scale_for_fsr(DEFAULT_ACC_FSR_G)


@dataclass
class YctcUserData:
    """One camera frame's SEI record."""

    version: int = 0
    size: int = 0
    left_start_line_rx_pts_us: int = 0
    right_start_line_rx_pts_us: int = 0
    left_pwm_rise_pts_us: int = 0
    right_video_frame_time_ref_pts_us: int = 0
    left_exposure_time_us: int = 0
    right_exposure_time_us: int = 0
    left_gpio_trigger_index: int = 0
    right_gpio_trigger_index: int = 0
    left_exposure_start_pts_us: int = 0
    right_exposure_start_pts_us: int = 0
    user_data_seq: int = 0
    frame_meta_generation: int = 0
    left_valid_flags: int = 0
    right_valid_flags: int = 0
    left_vi_pipe: int = 0
    right_vi_pipe: int = 0
    imu_acc_fsr_sel: int = IMU_FSR_UNKNOWN
    imu_gyro_fsr_sel: int = IMU_FSR_UNKNOWN
    imu_generation: int = 0
    gyro: list[tuple[int, int, int, int, int]] = field(default_factory=list)
    acc: list[tuple[int, int, int, int, int]] = field(default_factory=list)
    mag: list[tuple[int, int, int, int, int, int]] = field(default_factory=list)
    _imu_sample_count_hint: int | None = field(default=None, repr=False, compare=False)

    @property
    def imu_sample_count(self) -> int:
        if self._imu_sample_count_hint is not None:
            return self._imu_sample_count_hint
        return len(self.gyro) + len(self.acc)

    @property
    def exposure_pts_us(self) -> int:
        return (
            self.left_exposure_start_pts_us
            or self.left_start_line_rx_pts_us
            or self.left_pwm_rise_pts_us
        )


def _u16(data: bytes, offset: int) -> int:
    return int.from_bytes(data[offset:offset + 2], "little")


def _u32(data: bytes, offset: int) -> int:
    return int.from_bytes(data[offset:offset + 4], "little")


def _u64(data: bytes, offset: int) -> int:
    return int.from_bytes(data[offset:offset + 8], "little")


def _i16(data: bytes, offset: int) -> int:
    return int.from_bytes(data[offset:offset + 2], "little", signed=True)


def _i32(data: bytes, offset: int) -> int:
    return int.from_bytes(data[offset:offset + 4], "little", signed=True)


def remove_emulation_prevention(data: bytes) -> bytes:
    """Drop 0x03 from every 00 00 03 escape sequence."""
    if b"\x00\x00\x03" not in data:
        return data
    return data.replace(b"\x00\x00\x03", b"\x00\x00")


def _validate_sensor_fields(
    flags: int,
    vi_pipe: int,
    start_line_rx_pts_us: int,
    timing_ref_pts_us: int,
    exposure_start_pts_us: int,
    exposure_time_us: int,
    gpio_trigger_index: int,
) -> bool:
    if flags & ~SENSOR_FLAG_MASK:
        return False
    if not flags & SENSOR_FLAG_PRESENT:
        return not any((
            vi_pipe, start_line_rx_pts_us, timing_ref_pts_us,
            exposure_start_pts_us, exposure_time_us, gpio_trigger_index,
        ))
    if not flags & SENSOR_FLAG_TIMING_PTS_VALID and (
        start_line_rx_pts_us or timing_ref_pts_us
    ):
        return False
    if flags & SENSOR_FLAG_TIMING_PTS_VALID and not (
        start_line_rx_pts_us or timing_ref_pts_us
    ):
        return False
    if bool(flags & SENSOR_FLAG_EXPOSURE_START_PTS_VALID) != bool(
        exposure_start_pts_us
    ):
        return False
    if bool(flags & SENSOR_FLAG_EXPOSURE_TIME_VALID) != bool(exposure_time_us):
        return False
    if not flags & SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID and gpio_trigger_index:
        return False
    return True


_IMU_META_STRUCT = struct.Struct("<IHH")
_IMU_SAMPLE_STRUCT = struct.Struct("<hhhiQ")


def _parse_imu_samples(
    payload: bytes,
) -> tuple[int, list[tuple[int, int, int, int, int]],
           list[tuple[int, int, int, int, int]]]:
    """Return (generation, gyro samples, acc samples) or raise ValueError."""
    if len(payload) < IMU_META_SIZE:
        raise ValueError("IMU payload too short")
    generation, gyro_count, acc_count = _IMU_META_STRUCT.unpack_from(payload, 0)
    if gyro_count > MAX_IMU_SAMPLES or acc_count > MAX_IMU_SAMPLES:
        raise ValueError("IMU sample count out of range")
    expected = IMU_META_SIZE + (gyro_count + acc_count) * IMU_SAMPLE_SIZE
    if expected != len(payload):
        raise ValueError("IMU payload length mismatch")
    samples = list(_IMU_SAMPLE_STRUCT.iter_unpack(memoryview(payload)[IMU_META_SIZE:]))
    return generation, samples[:gyro_count], samples[gyro_count:]


def _parse_mag_samples(payload: bytes) -> list[tuple[int, int, int, int, int, int]]:
    if len(payload) < MAG_META_SIZE or payload[6] or payload[7]:
        raise ValueError("MAG payload header invalid")
    count = _u16(payload, 4)
    expected = MAG_META_SIZE + count * MAG_SAMPLE_SIZE
    if expected != len(payload) or count > MAX_MAG_SAMPLES:
        raise ValueError("MAG payload length mismatch")
    samples = []
    offset = MAG_META_SIZE
    for _ in range(count):
        if payload[offset + 13:offset + 16] != b"\x00\x00\x00":
            raise ValueError("MAG sample reserved bytes not zero")
        samples.append((
            _i32(payload, offset),
            _i32(payload, offset + 4),
            _i32(payload, offset + 8),
            payload[offset + 12],
            _i32(payload, offset + 16),
            _u64(payload, offset + 20),
        ))
        offset += MAG_SAMPLE_SIZE
    return samples


def _parse_v1(data: bytes, pos: int, size: int) -> YctcUserData:
    record = YctcUserData(version=V1, size=size)
    record.left_start_line_rx_pts_us = _u64(data, pos + 8)
    record.right_start_line_rx_pts_us = _u64(data, pos + 16)
    record.left_exposure_time_us = _u32(data, pos + 24)
    record.right_exposure_time_us = _u32(data, pos + 28)
    record.left_gpio_trigger_index = _u32(data, pos + 32) if size >= 40 else 0
    record.right_gpio_trigger_index = (
        _u32(data, pos + 36) if size >= 48
        else record.left_gpio_trigger_index if size >= 40 else 0
    )
    record.left_valid_flags = SENSOR_FLAG_PRESENT
    if record.left_start_line_rx_pts_us:
        record.left_valid_flags |= SENSOR_FLAG_TIMING_PTS_VALID
    if record.left_exposure_time_us:
        record.left_valid_flags |= SENSOR_FLAG_EXPOSURE_TIME_VALID
    if record.left_gpio_trigger_index:
        record.left_valid_flags |= SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID
    if record.right_start_line_rx_pts_us or record.right_exposure_time_us:
        record.right_valid_flags = SENSOR_FLAG_PRESENT
        record.right_vi_pipe = 1
        if record.right_start_line_rx_pts_us:
            record.right_valid_flags |= SENSOR_FLAG_TIMING_PTS_VALID
        if record.right_exposure_time_us:
            record.right_valid_flags |= SENSOR_FLAG_EXPOSURE_TIME_VALID
        if record.right_gpio_trigger_index:
            record.right_valid_flags |= SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID
    return record


def _parse_v2_or_v3(
    data: bytes, pos: int, size: int, version: int, *, parse_samples: bool = True,
) -> YctcUserData:
    header_size = V2_HEADER_SIZE if version == V2 else V3_HEADER_SIZE
    if size < header_size or pos + size > len(data):
        raise ValueError("YCTC record truncated")
    imu_len = _u16(data, pos + 68)
    mag_len = _u16(data, pos + 70)
    if header_size + imu_len + mag_len != size:
        raise ValueError("YCTC record length mismatch")
    left_flags = data[pos + 64]
    right_flags = data[pos + 65]
    if version == V2:
        left_timing_ref = 0
        right_timing_ref = 0
        left_pwm = _u64(data, pos + 8)
        right_ref = _u64(data, pos + 16)
        left_start = _u64(data, pos + 8)
        right_start = _u64(data, pos + 16)
    else:
        left_start = _u64(data, pos + 8)
        right_start = _u64(data, pos + 16)
        left_pwm = _u64(data, pos + 72)
        right_ref = _u64(data, pos + 80)
        left_timing_ref = left_pwm
        right_timing_ref = right_ref
    left_exp_start = _u64(data, pos + 40)
    right_exp_start = _u64(data, pos + 48)
    left_exp_time = _u32(data, pos + 24)
    right_exp_time = _u32(data, pos + 28)
    left_trigger = _u32(data, pos + 32)
    right_trigger = _u32(data, pos + 36)
    left_pipe = data[pos + 66]
    right_pipe = data[pos + 67]
    if not left_flags & SENSOR_FLAG_PRESENT:
        raise ValueError("left sensor not present")
    # Per ZXCZ UVC SDK V8 §3: in version 3, offsets 66/67 carry IMU FSR selector
    # bytes (which may be 0xFF when imu_payload_len == 0) and are NOT constrained
    # by image path SENSOR_FLAG_PRESENT bits. Only version 2 stores VI pipes there.
    check_left_pipe = left_pipe if version == V2 else 0
    check_right_pipe = right_pipe if version == V2 else 0
    if not _validate_sensor_fields(
        left_flags, check_left_pipe, left_start, left_timing_ref,
        left_exp_start, left_exp_time, left_trigger,
    ):
        raise ValueError("left sensor fields invalid")
    if not _validate_sensor_fields(
        right_flags, check_right_pipe, right_start, right_timing_ref,
        right_exp_start, right_exp_time, right_trigger,
    ):
        raise ValueError("right sensor fields invalid")

    record = YctcUserData(version=version, size=size)
    record.left_start_line_rx_pts_us = left_start
    record.right_start_line_rx_pts_us = right_start
    record.left_pwm_rise_pts_us = left_pwm
    record.right_video_frame_time_ref_pts_us = right_ref
    record.left_exposure_time_us = left_exp_time
    record.right_exposure_time_us = right_exp_time
    record.left_gpio_trigger_index = left_trigger
    record.right_gpio_trigger_index = right_trigger
    record.left_exposure_start_pts_us = left_exp_start
    record.right_exposure_start_pts_us = right_exp_start
    record.user_data_seq = _u32(data, pos + 56)
    record.frame_meta_generation = _u32(data, pos + 60)
    record.left_valid_flags = left_flags
    record.right_valid_flags = right_flags
    record.left_vi_pipe = left_pipe
    record.right_vi_pipe = right_pipe
    if version == V3:
        record.imu_acc_fsr_sel = left_pipe
        record.imu_gyro_fsr_sel = right_pipe

    offset = pos + header_size
    if imu_len:
        if parse_samples:
            generation, gyro, acc = _parse_imu_samples(data[offset:offset + imu_len])
            record.imu_generation = generation
            record.gyro = gyro
            record.acc = acc
        else:
            if imu_len < IMU_META_SIZE:
                raise ValueError("IMU payload too short")
            generation, gyro_count, acc_count = _IMU_META_STRUCT.unpack_from(data, offset)
            if gyro_count > MAX_IMU_SAMPLES or acc_count > MAX_IMU_SAMPLES:
                raise ValueError("IMU sample count out of range")
            if IMU_META_SIZE + (gyro_count + acc_count) * IMU_SAMPLE_SIZE != imu_len:
                raise ValueError("IMU payload length mismatch")
            record.imu_generation = generation
            record._imu_sample_count_hint = gyro_count + acc_count
    offset += imu_len
    if mag_len and parse_samples:
        record.mag = _parse_mag_samples(data[offset:offset + mag_len])
    return record


def scan_user_data(payload: bytes, *, parse_samples: bool = True) -> list[YctcUserData]:
    """Find every valid ``YCTC`` record inside one SEI payload."""
    records: list[YctcUserData] = []
    pos = 0
    length = len(payload)
    while True:
        found = payload.find(MAGIC, pos)
        if found < 0 or found + 8 > length:
            break
        version = _u16(payload, found + 4)
        size = _u16(payload, found + 6)
        if size < 8 or found + size > length:
            pos = found + 4
            continue
        try:
            if version == V1 and size in V1_SIZES:
                record = _parse_v1(payload, found, size)
            elif version in (V2, V3):
                record = _parse_v2_or_v3(payload, found, size, version, parse_samples=parse_samples)
            else:
                record = None
        except (ValueError, IndexError):
            record = None
        if record is not None:
            records.append(record)
            pos = found + size
        else:
            pos = found + 4
    return records


def parse_h264_sei_nal(nal: bytes, *, parse_samples: bool = True) -> list[YctcUserData]:
    """Parse one H.264 SEI NAL unit (including the NAL header byte)."""
    if not nal or nal[0] & 0x1F != 6:
        return []
    rbsp = remove_emulation_prevention(nal[1:])
    records: list[YctcUserData] = []
    pos = 0
    length = len(rbsp)
    while pos < length:
        if rbsp[pos] == 0x80 and pos + 1 == length:
            break
        payload_type = 0
        while pos < length and rbsp[pos] == 0xFF:
            payload_type += 255
            pos += 1
        if pos >= length:
            break
        payload_type += rbsp[pos]
        pos += 1
        payload_size = 0
        while pos < length and rbsp[pos] == 0xFF:
            payload_size += 255
            pos += 1
        if pos >= length:
            break
        payload_size += rbsp[pos]
        pos += 1
        if pos + payload_size > length:
            break
        records.extend(scan_user_data(rbsp[pos:pos + payload_size], parse_samples=parse_samples))
        pos += payload_size
    return records


def _find_start_code(data: bytes, start: int) -> int:
    found = data.find(b"\x00\x00\x01", max(0, start))
    if found > max(0, start) and data[found - 1] == 0:
        return found - 1
    return found


@dataclass
class NalUnit:
    start_offset: int      # absolute offset of the 00 00 01 start code
    payload_offset: int    # absolute offset of the NAL header byte
    end_offset: int        # absolute offset just past the NAL
    data: bytes            # NAL bytes (header included, no start code)

    @property
    def nal_type(self) -> int:
        return self.data[0] & 0x1F if self.data else 0


class AnnexBStreamSplitter:
    """Incrementally split a live Annex-B byte stream into NAL units."""

    def __init__(self) -> None:
        self._buffer = bytearray()
        self._base = 0
        self._scan = 0

    def feed(self, data: bytes) -> list[NalUnit]:
        if not data:
            return []
        self._buffer += data
        units: list[NalUnit] = []
        while True:
            first = _find_start_code(self._buffer, self._scan)
            if first < 0:
                # Keep three bytes so a four-byte start code can straddle chunks.
                self._scan = max(0, len(self._buffer) - 3)
                break
            second = _find_start_code(self._buffer, first + (4 if self._buffer[first:first + 4] == b"\x00\x00\x00\x01" else 3))
            if second < 0:
                self._scan = first
                break
            start_code_len = 4 if self._buffer[first + 2] == 0 and (
                first + 3 < len(self._buffer) and self._buffer[first + 3] == 1
            ) else 3
            payload = first + start_code_len
            units.append(NalUnit(
                start_offset=self._base + first,
                payload_offset=self._base + payload,
                end_offset=self._base + second,
                data=bytes(self._buffer[payload:second]),
            ))
            self._base += second
            del self._buffer[:second]
            self._scan = 0
        return units

    def flush(self) -> list[NalUnit]:
        if not self._buffer:
            return []
        first = _find_start_code(self._buffer, 0)
        if first < 0:
            del self._buffer[:]
            return []
        start_code_len = 4 if self._buffer[first + 2] == 0 and (
            first + 3 < len(self._buffer) and self._buffer[first + 3] == 1
        ) else 3
        payload = first + start_code_len
        unit = NalUnit(
            start_offset=self._base + first,
            payload_offset=self._base + payload,
            end_offset=self._base + len(self._buffer),
            data=bytes(self._buffer[payload:]),
        )
        self._base += len(self._buffer)
        del self._buffer[:]
        self._scan = 0
        return [unit]


def parse_annex_b(data: bytes, *, parse_samples: bool = True) -> list[YctcUserData]:
    """Parse every SEI record from a complete Annex-B H.264 buffer without copying non-SEI slices."""
    records: list[YctcUserData] = []
    n = len(data)
    pos = data.find(b"\x00\x00\x01")
    while pos >= 0:
        nal_start = pos + 3
        if nal_start >= n:
            break
        nxt = data.find(b"\x00\x00\x01", nal_start)
        if nxt < 0:
            nal_end = n
        else:
            nal_end = nxt - 1 if (nxt > nal_start and data[nxt - 1] == 0) else nxt
        if nal_end - nal_start > 1 and (data[nal_start] & 0x1F) == 6:
            records.extend(parse_h264_sei_nal(data[nal_start:nal_end], parse_samples=parse_samples))
        pos = nxt
    return records


def iter_annex_b_sei(source):
    """Yield (NAL byte offset, YCTC record) from a binary H.264 file."""
    splitter = AnnexBStreamSplitter()
    for chunk in iter(lambda: source.read(1024 * 1024), b""):
        for unit in splitter.feed(chunk):
            for record in parse_h264_sei_nal(unit.data):
                yield unit.start_offset, record
    for unit in splitter.flush():
        for record in parse_h264_sei_nal(unit.data):
            yield unit.start_offset, record
