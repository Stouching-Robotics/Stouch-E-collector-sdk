"""Regression tests for GIL hot-path optimizations and failure-path cleanup."""
from __future__ import annotations

import binascii
import struct
from pathlib import Path

from collector.core.device import Device, DeviceSpec, StreamSpec, SYNC_NONE
from collector.core.packet import Packet
from collector.devices.ego_yctc import sei
from collector.devices.fingertip import protocol as F
from collector.devices.glove import protocol as G
from collector.storage.hands import HandWriter
from collector.storage.reference import ReferenceSink


def test_crc16_matches_bit_exact_ccitt_false():
    # Classic test vector "123456789" -> 0x29B1 for CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF)
    assert F.crc16(b"123456789") == 0x29B1
    frame = F.make_frame(F.TYPE_PRESSURE, 42, 123456, bytes(330), version=(0, 2, 171))
    parsed = F.parse_frame(frame)
    assert parsed.kind == F.TYPE_PRESSURE
    assert parsed.seq_raw == 42
    assert parsed.timestamp_us == 123456
    assert len(parsed.payload) == 330
    assert F.crc16(frame[:-2]) == binascii.crc_hqx(frame[:-2], 0xFFFF)


def test_glove_unpack_pressure_roundtrip():
    values = [(i * 17) & 0xFFF for i in range(256)]
    packed = G.pack_pressure(values, range_mask=0xA55A)
    out, mask = G.unpack_pressure(packed)
    assert out == values
    assert mask == 0xA55A


def test_parse_annex_b_handles_epb_and_skips_non_sei_slices():
    # Build a minimal V3 YCTC SEI NAL containing 0x00 0x00 0x03 emulation prevention bytes
    # plus a large non-SEI IDR slice (NAL type 5).
    header = bytearray(sei.V3_HEADER_SIZE)
    header[0:4] = b"YCTC"
    struct.pack_into("<HH", header, 4, sei.V3, sei.V3_HEADER_SIZE + 8 + 18)
    struct.pack_into("<Q", header, 8, 1000)       # left_start_line_rx_pts_us
    struct.pack_into("<Q", header, 40, 2000)      # left_exposure_start_pts_us
    struct.pack_into("<I", header, 24, 500)       # left_exposure_time_us
    struct.pack_into("<I", header, 32, 7)         # left_gpio_trigger_index
    struct.pack_into("<I", header, 56, 99)        # user_data_seq
    header[64] = (
        sei.SENSOR_FLAG_PRESENT
        | sei.SENSOR_FLAG_TIMING_PTS_VALID
        | sei.SENSOR_FLAG_EXPOSURE_START_PTS_VALID
        | sei.SENSOR_FLAG_EXPOSURE_TIME_VALID
        | sei.SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID
    )
    header[66] = 2  # acc FSR sel
    header[67] = 1  # gyro FSR sel
    struct.pack_into("<HH", header, 68, 8 + 18, 0)  # imu_len=26, mag_len=0
    struct.pack_into("<Q", header, 72, 1000)      # left_pwm_rise_pts_us
    imu_blob = struct.pack("<IHH", 3, 1, 0) + struct.pack("<hhhiQ", -10, 20, -30, 400, 50000)
    yctc = bytes(header) + imu_blob
    # Wrap as SEI payload type 5 (user_data_unregistered)
    sei_rbsp = bytes([5]) + bytes([len(yctc)]) + yctc + b"\x80"
    # Insert EPB 0x03 after every 0x00 0x00
    escaped = sei_rbsp.replace(b"\x00\x00", b"\x00\x00\x03")
    au = b"\x00\x00\x00\x01\x06" + escaped + b"\x00\x00\x00\x01\x65" + (b"\xAA" * 65536)
    recs = sei.parse_annex_b(au)
    assert len(recs) == 1
    assert recs[0].left_gpio_trigger_index == 7
    assert recs[0].gyro == [(-10, 20, -30, 400, 50000)]


def test_reference_finish_cleans_up_video_and_taps_even_when_errors_prepopulated(tmp_path):
    """Reproduces Take 018 leak: session appends to reference.errors before calling finish()."""
    class DummyTransport:
        def read(self, *a, **kw):
            return b""

    class DummyDevice(Device):
        def __init__(self, name):
            self.name = name
            self.transport = DummyTransport()
            self.spec = DeviceSpec(
                type="glove", standalone=True, sync=SYNC_NONE, max_count=2,
                streams=(StreamSpec(f"{name}/imu", "stouch_g_frame", nominal_hz=60.0),),
            )
        def prepare(self): return {"side": "left"}
        def start(self): return {}
        def read(self, timeout): raise TimeoutError()
        def stop(self): return {}

    dev = DummyDevice("glove_left")
    orig_transport = dev.transport
    sink = ReferenceSink(
        tmp_path / "ref", [dev],
        {"started_wall_ns": 1_000_000_000, "started_monotonic_ns": 1_000_000_000},
        {"format": "reference", "video": False},
        native_root=tmp_path / "native",
    )
    assert dev.transport is not orig_transport  # wrapped by TransportTap

    # Simulate an active video writer + buffered window packet + pre-existing error (Take 018 pattern)
    closed_flags = {"end_input": False, "close": False}

    class FakeVideo:
        stream = "ego/stereo"
        recording_window = None
        process = None
        _mpp_bridge = None
        def end_input(self): closed_flags["end_input"] = True
        def close(self, timeout):
            closed_flags["close"] = True
            return {"closed": True}

    sink.video["ego/stereo"] = FakeVideo()
    sink.errors.append("capture failed; see manifest errors")

    # Even if window.finish() is active and has held state, finish() must NOT throw and skip cleanup.
    sink.window.active = True
    sink.window.sw_streams["glove_left/imu"]["buffer"].append(
        (100, Packet("glove_left/imu", 0, 100, b"x", "stouch_g_frame"), 1)
    )
    sink.queue.hold_nowait(1)

    res = sink.finish()
    assert res["status"] == "failed"
    assert closed_flags["end_input"] is True
    assert closed_flags["close"] is True
    assert dev.transport is orig_transport  # TransportTap restored!


def test_isolated_ego_meta_worker_matches_in_process_csv_bit_exact(tmp_path):
    """EgoMetaProcess (separate process) produces identical CSVs and metadata to in-process VideoWriter."""
    from collector.storage.config import ReferenceConfig
    from collector.storage.video import VideoWriter

    header = bytearray(sei.V3_HEADER_SIZE)
    header[0:4] = b"YCTC"
    struct.pack_into("<HH", header, 4, sei.V3, sei.V3_HEADER_SIZE + 8 + 36)
    struct.pack_into("<Q", header, 8, 1000)
    struct.pack_into("<Q", header, 40, 2000)
    struct.pack_into("<I", header, 24, 500)
    struct.pack_into("<I", header, 32, 1)
    struct.pack_into("<I", header, 56, 10)
    header[64] = (
        sei.SENSOR_FLAG_PRESENT
        | sei.SENSOR_FLAG_TIMING_PTS_VALID
        | sei.SENSOR_FLAG_EXPOSURE_START_PTS_VALID
        | sei.SENSOR_FLAG_EXPOSURE_TIME_VALID
        | sei.SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID
    )
    header[66] = 2
    header[67] = 1
    struct.pack_into("<HH", header, 68, 8 + 36, 0)
    struct.pack_into("<Q", header, 72, 1000)
    imu_blob = (
        struct.pack("<IHH", 5, 1, 1)
        + struct.pack("<hhhiQ", -10, 20, -30, 400, 50000)
        + struct.pack("<hhhiQ", 100, -200, 8192, 401, 50001)
    )
    yctc = bytes(header) + imu_blob
    sei_rbsp = bytes([5, len(yctc)]) + yctc + b"\x80"
    escaped = sei_rbsp.replace(b"\x00\x00", b"\x00\x00\x03")
    au = b"\x00\x00\x00\x01\x06" + escaped + b"\x00\x00\x00\x01\x65" + (b"\x55" * 4096)

    pkts = [
        Packet("ego/stereo", i, 1_000_000_000 + i * 33_333_333, au, "h264",
               device_ts=100_000 + i * 33333, device_clock="yctc_pts_us", trigger_id=i + 1)
        for i in range(5)
    ]

    inproc_dir = tmp_path / "inproc"
    iso_dir = tmp_path / "iso"
    for root, iso in ((inproc_dir, False), (iso_dir, True)):
        cfg = ReferenceConfig(enabled=True, video=False, isolate_writers=iso)
        vw = VideoWriter(root, "ego/stereo", "h264", 640, 480, 30, "stereo.mp4", cfg, lambda p: p.host_ns)
        vw.prepare()
        for p in pkts:
            vw.packet(p)
        vw.end_input()
        vw.close(10.0)
        if iso:
            assert vw._meta_process.process.poll() == 0

    for fname in ("frames.csv", "imu.csv", "imu_raw.csv"):
        assert (iso_dir / fname).read_bytes() == (inproc_dir / fname).read_bytes(), f"mismatch in {fname}"


def test_isolated_hand_worker_glove_roundtrip_and_abort(tmp_path):
    """HandProcess writes exact Parquet/raw/host_time in a child process and supports live compensation + abort."""
    import pyarrow.parquet as pq
    from collector.storage.config import ReferenceConfig, TimeCompensation
    from collector.storage.hand_worker import HandProcess

    cfg = ReferenceConfig(enabled=True, video=False, row_group_rows=2, isolate_writers=True)
    comp = TimeCompensation(0.0)
    hp = HandProcess(
        tmp_path / "hand_1", "glove", "left", {"firmware": "1.2.201", "serial": "GLV1"},
        cfg, comp, lambda p: p.host_ns,
    )
    hp.prepare()
    assert hp.process is not None and hp.process.poll() is None

    for i in range(4):
        if i == 2:
            comp.set_ms(12.0)
        p_raw = F.make_frame(G.TYPE_PRESSURE, i * 2, 1_000_000 + i * 16678, G.pack_pressure([i] * 256), version=(1, 2, 201))
        i_raw = F.make_frame(G.TYPE_IMU, i * 2 + 1, 1_000_001 + i * 16678, b"\xff\xff" + struct.pack("<64h", *([16384, 0, 0, 0] * 16)), version=(1, 2, 201))
        for raw in (p_raw, i_raw):
            hp.wire(raw, 2_000_000_000 + i * 16_000_000, 1_000_000_000 + i * 16_000_000)
            hp.packet(Packet("glove_left/imu", i, 2_000_000_000 + i * 16_000_000, raw, "stouch_g_frame"))

    hp.recording_window = {"enabled": True, "start_trigger": 1, "end_trigger": 4}
    meta = hp.close(15.0)
    assert hp.process.poll() == 0
    assert meta["row_count"] == 4
    assert pq.ParquetFile(tmp_path / "hand_1/data.parquet").metadata.num_rows == 4
    assert (tmp_path / "hand_1/meta.json").is_file()
    assert (tmp_path / "hand_1/session.json").is_file()

    # Verify abort cleanly kills a running worker with zero orphans.
    hp2 = HandProcess(
        tmp_path / "hand_2", "fingertip", "right", {"firmware": "0.2.172"},
        cfg, TimeCompensation(0.0), lambda p: p.host_ns,
    )
    hp2.prepare()
    assert hp2.process.poll() is None
    hp2.abort()
    assert hp2.process.poll() is not None
