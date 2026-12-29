"""Selector 0x0F client. Transport is the existing Linux/Windows/pyusb backend.

Protocol reference: docs/UVC_UNIFIED_PROTOCOL_zh.md.
Use one client per device and serialize access across processes. The lock below
serializes exchanges and whole sessions within this client. Protocol constants
and TLVs are independent of the device C ABI.
"""

from dataclasses import dataclass
import math
import secrets
import struct
import threading
import time
import zlib

SELECTOR = 0x0F
FRAME_SIZE = 60
MAX_DATA = 8192
GET, SET, GET_CAPS, GET_STATUS, BEGIN, READ_CHUNK, WRITE_CHUNK, COMMIT, ABORT, EXECUTE = range(1, 11)
RESPONSE, MORE, STAGED, PERSIST = 1, 2, 4, 8
PROTOCOL, RECOVERY, CALIBRATION = 0, 1, 2
OUTPUT_MODE, EXPOSURE, GAIN, RC, TEMPERATURE, IMU, SYSTEM_TIME = range(6, 13)
USB_TIME_SYNC = 0x000D
SYNC_T2, SYNC_T3, SYNC_EPOCH, SYNC_REPLAYED = range(1, 5)
SYNC_CLOCK_SOURCE, SYNC_TICK_HZ, SYNC_TIMESTAMP_BITS = range(0x100, 0x103)
DEVICE_INFO, SN, FIRMWARE, HARDWARE = range(0x100, 0x104)
HW_CHIP_MODEL, HW_VERSION, HW_CHIP_UID, HW_CHIP_ID, HW_CUSTOM_CODE = range(1, 6)
(CAP_OPS, CAP_MAX_DATA, CAP_NATIVE_LEN, CAP_MIN, CAP_MAX, CAP_DEFAULT,
 CAP_STEP, CAP_REQUIREMENTS, CAP_MAX_FIELDS) = range(0xF000, 0xF009)
TOTAL, CRC32, DIRECTION, RECEIVED = range(0xF010, 0xF014)
APPLIED, PERSISTED, REENUMERATE, DETAIL = range(0xFF01, 0xFF05)
OBJECT_NAMES = {
    PROTOCOL: "PROTOCOL_INFO", RECOVERY: "RECOVERY", CALIBRATION: "CALIBRATION",
    OUTPUT_MODE: "OUTPUT_MODE", EXPOSURE: "EXPOSURE", GAIN: "SYSTEM_GAIN",
    RC: "ENCODER_RC", TEMPERATURE: "CPU_TEMPERATURE", IMU: "IMU_CONFIG",
    SYSTEM_TIME: "SYSTEM_TIME", USB_TIME_SYNC: "USB_TIME_SYNC",
    DEVICE_INFO: "DEVICE_INFO", SN: "DEVICE_SN", FIRMWARE: "FIRMWARE_INFO", HARDWARE: "HARDWARE_INFO",
}
OPCODE_NAMES = dict(enumerate(("GET", "SET", "GET_CAPS", "GET_STATUS", "BEGIN", "READ_CHUNK",
                             "WRITE_CHUNK", "COMMIT", "ABORT", "EXECUTE"), start=1))
STATUS_NAMES = {
    0: "OK", 1: "UNSUPPORTED", 2: "BAD_LENGTH", 3: "BAD_VALUE", 4: "BUSY",
    5: "BAD_STATE", 6: "BACKEND", 7: "STORAGE", 8: "CRC", 9: "VERSION",
    10: "REQUEST_ID", 11: "NO_DATA",
}
HEADER = struct.Struct("<2sBBHBBHHHHI")


class UnifiedXuError(RuntimeError):
    def __init__(self, message, response=None):
        super().__init__(message)
        self.response = response


def monotonic_time_ns():
    """Linux raw monotonic clock; QPC-backed perf_counter on Windows."""
    if hasattr(time, "CLOCK_MONOTONIC_RAW"):
        return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
    return time.perf_counter_ns()


@dataclass(frozen=True)
class TimeSyncSample:
    request_id: int
    t1_ns: int
    t2_us: int
    t3_us: int
    t4_ns: int
    clock_epoch: int

    @property
    def offset_us(self):
        """Device minus host. Subtract integers before converting to float."""
        return ((self.t2_us * 1000 - self.t1_ns) +
                (self.t3_us * 1000 - self.t4_ns)) / 2000

    @property
    def delay_us(self):
        return ((self.t4_ns - self.t1_ns) - (self.t3_us - self.t2_us) * 1000) / 1000


@dataclass(frozen=True)
class TimeMapping:
    clock_epoch: int
    device_reference_us: int
    host_reference_ns: int
    rate: float
    sample_count: int
    min_delay_us: float

    def map_to_host_ns(self, sei_pts_us, clock_epoch):
        if clock_epoch != self.clock_epoch:
            raise UnifiedXuError("clock epoch changed; discard the old time mapping")
        return self.host_reference_ns + round((sei_pts_us - self.device_reference_us) * self.rate * 1000)


def estimate_time_mapping(samples, fit_drift=False, max_samples=8):
    """Fit host = H0 + rate * (device - D0) using the lowest-delay samples.

    Drift fitting requires at least three selected samples spanning one second.
    Samples must belong to one connection and one device clock epoch.
    """
    samples = list(samples)
    if not samples or max_samples <= 0:
        raise UnifiedXuError("time mapping requires valid samples")
    epoch = samples[0].clock_epoch
    if not epoch or any(s.clock_epoch != epoch or s.delay_us < 0 or s.t4_ns < s.t1_ns or
                        s.t3_us < s.t2_us for s in samples):
        raise UnifiedXuError("invalid samples or mixed clock epochs")
    chosen = sorted(samples, key=lambda s: s.delay_us)[:max_samples]
    best = chosen[0]
    d0 = (best.t2_us + best.t3_us) // 2
    h0 = (best.t1_ns + best.t4_ns) // 2
    # Center integers first: PTS may already have a Unix-microsecond epoch.
    x = [(s.t2_us + s.t3_us - 2 * d0) / 2 for s in chosen]
    y = [(s.t1_ns + s.t4_ns - 2 * h0) / 2000 for s in chosen]
    x_mean, y_mean = math.fsum(x) / len(x), math.fsum(y) / len(y)
    rate = 1.0
    if fit_drift:
        if len(chosen) < 3 or max(x) - min(x) < 1000000:
            raise UnifiedXuError("drift fitting requires three samples spanning at least one second")
        rate = (math.fsum((dx - x_mean) * (dy - y_mean) for dx, dy in zip(x, y)) /
                math.fsum((dx - x_mean) ** 2 for dx in x))
        if not math.isfinite(rate) or rate <= 0:
            raise UnifiedXuError("invalid fitted clock rate")
    return TimeMapping(epoch, d0, h0 + round((y_mean - rate * x_mean) * 1000),
                       rate, len(chosen), best.delay_us)


def tlv(field, value):
    value = bytes(value)
    return struct.pack("<HH", field, len(value)) + value


def u32(field, value):
    return tlv(field, struct.pack("<I", value))


def parse_tlvs(payload):
    fields = {}
    pos = 0
    while pos < len(payload):
        if len(payload) - pos < 4:
            raise UnifiedXuError("truncated TLV header")
        field, size = struct.unpack_from("<HH", payload, pos)
        pos += 4
        if size > len(payload) - pos or field in fields:
            raise UnifiedXuError("truncated or duplicate TLV field")
        fields[field] = payload[pos:pos + size]
        pos += size
    return fields


def parse_frame(wire):
    if len(wire) != FRAME_SIZE:
        raise UnifiedXuError("unified XU response must contain 60 bytes")
    magic, version, opcode, obj, target, flags, rid, status, sid, size, offset = HEADER.unpack_from(wire)
    if magic != b"XU" or version != 1 or not flags & RESPONSE or flags & ~15 or size > 40:
        raise UnifiedXuError("invalid unified XU response header")
    if any(wire[20 + size:]):
        raise UnifiedXuError("nonzero response padding")
    return dict(opcode=opcode, object=obj, target=target, flags=flags, request_id=rid,
                status=status, session_id=sid, offset=offset, payload=wire[20:20 + size])


class UnifiedXuClient:
    def __init__(self, backend, unit=0x0A, clock_ns=None):
        self.backend = backend
        self.unit = unit
        self._request_id = secrets.randbelow(65535) + 1
        self._lock = threading.RLock()
        self._clock_ns = clock_ns or monotonic_time_ns
        self._time_sync_prepared = False

    def probe(self):
        length = self.backend.query(self.unit, SELECTOR, 0x85, 2)
        info = self.backend.query(self.unit, SELECTOR, 0x86, 1)
        if length != b"\x3c\x00" or info != b"\x03":
            raise UnifiedXuError("device does not support unified XU v1")
        self._time_sync_prepared = True

    def command(self, opcode, obj, payload=b"", target=0, session=0, flags=0, offset=0):
        if opcode == EXECUTE and obj == USB_TIME_SYNC:
            raise UnifiedXuError("use sample_time_sync() to capture t1/t4 without replay retries")
        if len(payload) > 40:
            raise UnifiedXuError("payload exceeds one frame; use a write session")
        with self._lock:
            # A fresh client can randomly collide with a cached request ID.
            # REQUEST_ID is a refusal with no business side effects.
            for _ in range(9):
                self._request_id = self._request_id % 65535 + 1
                rid = self._request_id
                wire = HEADER.pack(b"XU", 1, opcode, obj, target, flags, rid, 0,
                                   session, len(payload), offset) + payload.ljust(40, b"\0")
                response = None
                for attempt in range(2):
                    try:
                        self.backend.query(self.unit, SELECTOR, 0x01, FRAME_SIZE, payload=wire)
                        response = parse_frame(self.backend.query(self.unit, SELECTOR, 0x81, FRAME_SIZE))
                        break
                    except (OSError, TimeoutError):
                        if attempt:
                            raise
                        # Retry the identical request ID and bytes. The device
                        # replays the cached result instead of applying twice.
                if (response["request_id"], response["opcode"], response["object"], response["target"]) != (
                        rid, opcode, obj, target):
                    raise UnifiedXuError("response belongs to another request; serialize device access", response)
                if response["status"] == 10:
                    continue
                if response["status"]:
                    try:
                        fields = parse_tlvs(response["payload"])
                        response["result"] = json_fields(fields)
                    except UnifiedXuError:
                        pass
                    raise UnifiedXuError("unified XU {}".format(
                        STATUS_NAMES.get(response["status"], response["status"])), response)
                return response
        raise UnifiedXuError("cannot allocate an unused request ID")

    def sample_time_sync(self):
        """One exchange, no retries. Failure requires a new ID and a new t1.

        The caller must also serialize this device across processes and discard
        mappings after reconnect/PTS reset. This does not change device time.
        """
        with self._lock:
            # Resolve lazy Linux/KS target selection and USB interface claiming
            # before t1, otherwise first-use setup biases the forward delay.
            if not self._time_sync_prepared:
                self.probe()
            self._request_id = self._request_id % 65535 + 1
            rid = self._request_id
            wire = HEADER.pack(b"XU", 1, EXECUTE, USB_TIME_SYNC, 0, 0, rid, 0, 0, 0, 0) + bytes(40)
            t1 = self._clock_ns()
            try:
                self.backend.query(self.unit, SELECTOR, 0x01, FRAME_SIZE, payload=wire)
                raw = self.backend.query(self.unit, SELECTOR, 0x81, FRAME_SIZE)
            except (OSError, TimeoutError):
                raise
            except Exception as exc:
                # KS/pyusb adapters wrap their native exceptions in UvcXuError.
                raise UnifiedXuError("time-sync transport failed: {}".format(exc)) from exc
            t4 = self._clock_ns()
            response = parse_frame(raw)
            if (response["request_id"], response["opcode"], response["object"], response["target"],
                    response["flags"], response["session_id"], response["offset"]) != (
                    rid, EXECUTE, USB_TIME_SYNC, 0, RESPONSE, 0, 0):
                raise UnifiedXuError("invalid time-sync response or another request", response)
            if response["status"]:
                raise UnifiedXuError("time-sync {}".format(
                    STATUS_NAMES.get(response["status"], response["status"])), response)
            fields = parse_tlvs(response["payload"])
            if SYNC_REPLAYED in fields:
                raise UnifiedXuError("replayed time-sync response; start a new sample", response)
            if any(len(fields.get(key, b"")) != 8 for key in (SYNC_T2, SYNC_T3, SYNC_EPOCH)):
                raise UnifiedXuError("invalid time-sync timestamp fields", response)
            t2, t3, epoch = (struct.unpack("<Q", fields[key])[0] for key in (SYNC_T2, SYNC_T3, SYNC_EPOCH))
            sample = TimeSyncSample(rid, t1, t2, t3, t4, epoch)
            if not epoch or t4 < t1 or t3 < t2 or sample.delay_us < 0:
                raise UnifiedXuError("invalid time-sync sample or clock discontinuity", response)
            return sample

    def collect_time_sync(self, count=30):
        """Collect fresh samples; transport/replay failures get new request IDs.

        A changed clock epoch discards the previous batch. Total attempts are
        bounded to three times count so an unavailable device fails promptly.
        """
        if not isinstance(count, int) or not 1 <= count <= 1000:
            raise UnifiedXuError("time-sync sample count must be in 1..1000")
        samples = []
        last_error = None
        with self._lock:
            for _ in range(count * 3):
                try:
                    sample = self.sample_time_sync()
                except (OSError, TimeoutError, UnifiedXuError) as exc:
                    if isinstance(exc, UnifiedXuError) and exc.response and exc.response["status"] not in (0, 5, 10):
                        raise
                    last_error = exc
                    continue
                if samples and sample.clock_epoch != samples[0].clock_epoch:
                    samples.clear()
                samples.append(sample)
                if len(samples) == count:
                    return samples
        raise UnifiedXuError("could not collect enough stable time-sync samples") from last_error

    def _collect(self, obj, response, target=0):
        if not response["flags"] & MORE:
            return response["payload"]
        session = response["session_id"]
        if not session:
            raise UnifiedXuError("fragmented response has no session")
        try:
            status = parse_tlvs(self.command(GET_STATUS, obj, target=target, session=session)["payload"])
            total = struct.unpack("<I", status[TOTAL])[0]
            crc = struct.unpack("<I", status[CRC32])[0]
            if not 0 < total <= MAX_DATA:
                raise UnifiedXuError("invalid snapshot length")
            data = bytearray(response["payload"])
            while len(data) < total:
                chunk = self.command(READ_CHUNK, obj, target=target, session=session, offset=len(data))
                n = len(chunk["payload"])
                if chunk["offset"] != len(data) or n != min(40, total - len(data)):
                    raise UnifiedXuError("invalid snapshot chunk")
                data += chunk["payload"]
            if len(data) != total or zlib.crc32(data) != crc:
                raise UnifiedXuError("snapshot length/CRC mismatch")
            return bytes(data)
        finally:
            self._release(obj, session, target)

    def _release(self, obj, session, target=0):
        try:
            self.command(ABORT, obj, target=target, session=session)
        except (UnifiedXuError, OSError):
            # Preserve the original execution/CRC/transport failure. Some
            # failed durable writes have already consumed their session.
            pass

    def get(self, obj, target=0, capability=False):
        with self._lock:
            response = self.command(GET_CAPS if capability else GET, obj, target=target)
            return parse_tlvs(self._collect(obj, response, target))

    def read_blob(self, obj=CALIBRATION, target=0):
        with self._lock:
            begin = self.command(BEGIN, obj, target=target)
            response = dict(begin, flags=RESPONSE | MORE, payload=b"")
            return self._collect(obj, response, target)

    def set(self, obj, fields, target=0, persist=True):
        payload = b"".join(tlv(key, value) for key, value in fields.items())
        parse_tlvs(payload)
        if not payload or len(payload) > MAX_DATA:
            raise UnifiedXuError("invalid write size")
        with self._lock:
            if len(payload) <= 40:
                response = self.command(SET, obj, payload, target=target, flags=STAGED)
            else:
                begin = tlv(DIRECTION, b"\x01") + u32(TOTAL, len(payload)) + u32(CRC32, zlib.crc32(payload))
                response = self.command(BEGIN, obj, begin, target=target)
            session = response["session_id"]
            try:
                if len(payload) > 40:
                    for offset in range(0, len(payload), 40):
                        self.command(WRITE_CHUNK, obj, payload[offset:offset + 40], target=target,
                                     session=session, offset=offset)
                result = self.command(COMMIT, obj, target=target, session=session,
                                      flags=PERSIST if persist else 0)
                session = 0
                return parse_tlvs(result["payload"])
            finally:
                if session:
                    self._release(obj, session, target)

    def write_calibration(self, blob, authorize):
        """authorize(session, nonce, info) supplies the existing unlock token.

        No secret is built into this client. info is the current CALIBRATION
        summary. The legacy authorization policy is preserved.
        """
        if not 68 <= len(blob) <= MAX_DATA or blob[:4] != b"ZXCZ":
            raise UnifiedXuError("invalid calibration blob")
        if zlib.crc32(blob[:-4]) != struct.unpack_from("<I", blob, len(blob) - 4)[0]:
            raise UnifiedXuError("calibration embedded CRC mismatch")
        schema = struct.unpack_from("<H", blob, 4)[0]
        with self._lock:
            info = self.get(CALIBRATION)
            begin = (tlv(DIRECTION, b"\x01") + u32(TOTAL, len(blob)) + u32(CRC32, zlib.crc32(blob)) +
                     tlv(1, struct.pack("<H", schema)))
            response = self.command(BEGIN, CALIBRATION, begin)
            session = response["session_id"]
            try:
                state = parse_tlvs(self.command(GET_STATUS, CALIBRATION)["payload"])
                nonce = struct.unpack_from("<I", state[2], 4)[0]
                token = authorize(session, nonce, info)
                self.command(EXECUTE, CALIBRATION, tlv(1, b"\x06") + u32(2, nonce) + u32(3, token),
                             session=session)
                for offset in range(0, len(blob), 40):
                    self.command(WRITE_CHUNK, CALIBRATION, blob[offset:offset + 40],
                                 session=session, offset=offset)
                self.command(COMMIT, CALIBRATION, session=session)
                result = self.command(EXECUTE, CALIBRATION, tlv(1, b"\x03"), session=session)
                session = 0
                return parse_tlvs(result["payload"])
            finally:
                if session:
                    self._release(CALIBRATION, session)

    def get_sn(self):
        return self.get(SN)[1].decode("ascii")

    def set_sn(self, value):
        encoded = value.encode("ascii")
        if not 1 <= len(encoded) <= 32 or any(c not in b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789._-"
                                             for c in encoded):
            raise UnifiedXuError("SN must contain 1..32 letters, digits, dot, underscore or hyphen")
        return self.set(SN, {1: encoded}, persist=True)


def json_fields(fields, strings=False):
    """Render TLVs; strings is True for all values or a collection of text field IDs."""
    result = {}
    for key, value in fields.items():
        if strings is True or (strings and key in strings):
            decoded = value.decode("utf-8", errors="replace")
        elif len(value) in (1, 2, 4, 8):
            decoded = int.from_bytes(value, "little")
        else:
            decoded = value.hex()
        result["0x{:04x}".format(key)] = decoded
    return result
