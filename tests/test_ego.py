"""Ego camera plugin with fake control and capture: no camera is opened."""
import struct

import pytest

from collector.core.inspect import inspect_episode
from collector.core.packet import CaptureError
from collector.core.recorder import data_path, load_index
from conftest import raw_session as run_session
from collector.devices.ego_yctc import v4l2
from collector.devices.ego_yctc.device import EgoYctc, MAX_STARTUP_SKIPS


def escape_rbsp(data: bytes) -> bytes:
    result, zeros = bytearray(), 0
    for value in data:
        if zeros >= 2 and value <= 3:
            result.append(3)
            zeros = 0
        result.append(value)
        zeros = zeros + 1 if value == 0 else 0
    return bytes(result)


def sei_frame(trigger=42, *, right=None, flags=0x1F, exposure_us=1000):
    """One access unit: YCTC v3 SEI followed by a tiny IDR slice."""
    header = bytearray(88)
    header[:4] = b"YCTC"
    struct.pack_into("<HH", header, 4, 3, 88)
    struct.pack_into("<QQ", header, 8, 123456, 123466)
    struct.pack_into("<II", header, 24, exposure_us, exposure_us)
    struct.pack_into("<II", header, 32, trigger, trigger if right is None else right)
    struct.pack_into("<QQ", header, 40, 500000 + trigger * 33334, 500010 + trigger * 33334)
    struct.pack_into("<II", header, 56, trigger, 1)
    header[64:68] = bytes([flags, 0x1F, 0, 1])
    struct.pack_into("<QQ", header, 72, 123430, 99)
    nal = b"\x06" + escape_rbsp(bytes([5, len(header)]) + header + b"\x80")
    return b"\x00\x00\x00\x01" + nal + b"\x00\x00\x01\x65\x88\x84"


class FakeControl:
    def __init__(self, events):
        self.events = events

    def set_output_mode(self, mode):
        self.events.append(f"mode:{mode}")
        return {"mode": {"internal": 1, "external": 2}[mode]}

    def set_fixed_exposure_us(self, value):
        self.events.append(f"exposure:{value}")
        return {"min_us": value, "max_us": value}


class StubbornControl(FakeControl):
    """A camera that ignores exposure writes while stopped (the "B" unit)."""

    def __init__(self, events, *, never=False):
        super().__init__(events)
        self.never = never

    def calib_info(self):
        return {"payload_crc32": 1234, "payload_length": 10}

    def set_fixed_exposure_us(self, value):
        streaming = "STREAMON" in self.events and "STREAMOFF" not in self.events
        self.events.append(f"exposure:{value}:{'streaming' if streaming else 'stopped'}")
        if self.never or not streaming:
            raise v4l2.YctcError("EXPOSURE_TIME SET_CUR readback mismatch")
        return {"min_us": value, "max_us": value}


class FakeCapture:
    """Yields scripted frames; ``None`` in the script is a bad (error-flagged) buffer."""

    def __init__(self, events, script=None, first_trigger=1, first_seq=0):
        self.events, self.script = events, script
        self.trigger, self.seq = first_trigger, first_seq
        self.position = 0
        self.clock = 1_000_000_000

    def prepare(self):
        self.events.append("capture.prepare")
        return {"encoding": "h264"}

    def start(self):
        self.events.append("STREAMON")

    def close(self):
        self.events.append("STREAMOFF")

    def read(self, timeout):
        import time
        time.sleep(0.004)
        self.clock += 33_334_000
        seq = self.seq
        self.seq += 1
        item = "frame"
        if self.script is not None:
            if self.position >= len(self.script):
                return None
            item = self.script[self.position]
            self.position += 1
        if item is None:
            return v4l2.RawV4l2Frame(b"", seq, self.clock, self.clock - 5000, "monotonic",
                                     "end_of_frame", v4l2.BUF_ERROR | v4l2.TIMESTAMP_MONOTONIC)
        payload = item if isinstance(item, bytes) else sei_frame(self.trigger)
        self.trigger += 1
        return v4l2.RawV4l2Frame(payload, seq, self.clock, self.clock - 5000, "monotonic",
                                 "end_of_frame", v4l2.TIMESTAMP_MONOTONIC)


def ego(script=None, **kw):
    events = []
    capture_kw = {k: kw.pop(k) for k in ("first_trigger", "first_seq") if k in kw}
    kw.setdefault("settle_s", 0)
    kw.setdefault('warmup',False)  # These scripted tests inspect the unprimed recording path.
    device = EgoYctc(control=FakeControl(events), capture=FakeCapture(events, script, **capture_kw), **kw)
    return device, events


def test_modes_only_change_while_stream_is_stopped():
    device, events = ego()
    device.prepare()
    assert events == ["mode:external", "exposure:1000", "capture.prepare", "mode:internal"]
    device.start()
    device.read(0.1)
    device.stop()
    assert events[4:] == ["STREAMON", "STREAMOFF", "mode:external"]
    with pytest.raises(EOFError):
        device.read(0.1)
    device.stop()                       # idempotent
    assert events.count("STREAMOFF") == 1


def test_packet_carries_sei_trigger_and_unmodified_times():
    device, _ = ego(first_trigger=24, first_seq=0)
    device.prepare(); device.start()
    packet = device.read(0.1)
    assert packet.stream == "ego/stereo" and packet.encoding == "h264"
    assert packet.seq == 0 and packet.trigger_id == 24
    assert packet.device_ts == 500000 + 24 * 33334 and packet.device_clock == "yctc_pts_us"
    assert packet.host_ns == 1_000_000_000 + 33_334_000
    assert packet.meta["left_trigger"] == packet.meta["right_trigger"] == 24
    assert packet.meta["left_exposure_us"] == 1000
    assert "integrity_warnings" not in packet.meta
    assert packet.payload == sei_frame(24)


def test_bad_startup_buffers_are_skipped_counted_and_reported():
    device, _ = ego(script=[None, None, None, "frame", "frame"])
    device.prepare(); device.start()
    for _ in range(3):
        with pytest.raises(TimeoutError):
            device.read(0.1)
    packet = device.read(0.1)
    assert packet.seq == 3 and packet.trigger_id == 1
    report = device.startup_report()
    assert report["skipped_bad_buffers"] == 3
    assert [s["seq"] for s in report["skipped"]] == [0, 1, 2]
    assert report["first_good_frame"]["seq"] == 3


def test_bad_buffer_after_a_good_frame_is_fatal():
    device, _ = ego(script=["frame", None])
    device.prepare(); device.start()
    device.read(0.1)
    with pytest.raises(CaptureError, match="bad V4L2 buffer at driver sequence 1"):
        device.read(0.1)


def test_too_many_bad_startup_buffers_is_fatal():
    device, _ = ego(script=[None] * (MAX_STARTUP_SKIPS + 1))
    device.prepare(); device.start()
    for _ in range(MAX_STARTUP_SKIPS):
        with pytest.raises(TimeoutError):
            device.read(0.1)
    with pytest.raises(CaptureError, match="more than"):
        device.read(0.1)


def test_left_right_trigger_mismatch_and_missing_sei_are_flagged_not_dropped():
    device, _ = ego(script=[sei_frame(5, right=6), b"\x00\x00\x01\x65\x88\x84",
                            sei_frame(7, flags=0x0F)])
    device.prepare(); device.start()
    first, second, third = (device.read(0.1) for _ in range(3))
    assert first.trigger_id == 5
    assert first.meta["integrity_warnings"] == ["left/right trigger counters differ"]
    assert second.trigger_id is None and "expected one SEI record" in second.meta["integrity_warnings"][0]
    # A record whose trigger-valid bit is clear never yields a trigger number.
    assert third.trigger_id is None and third.meta["integrity_warnings"]
    assert third.payload == sei_frame(7, flags=0x0F)        # raw frame is kept


def test_exposure_range_is_validated():
    with pytest.raises(ValueError):
        EgoYctc(exposure_us=100, control=object(), capture=object())


def test_full_session_with_skipped_startup_buffers(tmp_path, fast, quiet_log):
    """The P17 situation: frames lost at start-up are visible in the manifest."""
    device, events = ego(script=[None] * 16 + ["frame"] * 400, first_trigger=17)
    out = tmp_path / "ep"
    manifest = run_session([device], out, duration_s=0.4, settings=fast, log=quiet_log)
    assert manifest["status"] == "complete", manifest["errors"]
    startup = manifest["device_reports"]["ego"]["startup"]
    assert startup["skipped_bad_buffers"] == 16
    assert manifest["startup"]["first_packets"]["ego/stereo"] == {
        "seq": 16, "trigger_id": 17, "host_ns": startup["first_good_frame"]["host_ns"],
        "phase": "run"}
    rows = load_index(out, "ego/stereo")
    assert rows[0]["seq"] == 16 and rows[0]["trigger_id"] == 17
    assert data_path(out, "ego/stereo").name == "data.h264"
    assert events[-2:] == ["STREAMOFF", "mode:external"]
    report = inspect_episode(out, min_fps_seconds=99)
    assert report["passed"], [c for c in report["checks"] if c["result"] == "FAIL"]
    assert report["streams"]["ego/stereo"]["first_trigger"] == 17


def test_required_first_trigger_rejects_the_p17_start(tmp_path, fast, quiet_log):
    device, _ = ego(script=[None] * 16 + ["frame"] * 400, first_trigger=17,
                    require_first_trigger=1)
    manifest = run_session([device], tmp_path / "ep", duration_s=0.4, settings=fast, log=quiet_log)
    assert manifest["status"] == "failed"
    assert any("first trigger is 17, required 1" in e for e in manifest["errors"])


class FakeSystem:
    """Minimal syscall boundary for V4l2H264Capture (after sync-capture's tests)."""

    def __init__(self, payload, flags):
        self.payload, self.flags = payload, flags
        self.requeued = 0

    def open(self, path):
        return 9

    def close(self, fd):
        pass

    def monotonic_ns(self):
        return 77

    def wait_readable(self, fd, timeout):
        return True

    def map_buffer(self, fd, length, offset):
        class Map(bytearray):
            def close(self):
                pass
        return Map(self.payload + bytes(length - len(self.payload)))

    def ioctl(self, fd, request, value):
        if request == v4l2.VIDIOC_QUERYCAP:
            value.capabilities = v4l2.CAP_DEVICE_CAPS
            value.device_caps = v4l2.CAPTURE | v4l2.CAP_STREAMING
        elif request == v4l2.VIDIOC_REQBUFS:
            value.count = 2
        elif request == v4l2.VIDIOC_QUERYBUF:
            value.length = 4096
        elif request == v4l2.VIDIOC_DQBUF:
            value.index, value.sequence, value.flags = 0, 5, self.flags
            value.bytesused = len(self.payload)
        elif request == v4l2.VIDIOC_QBUF:
            self.requeued += 1


def test_v4l2_returns_error_flagged_buffer_with_empty_payload_and_requeues():
    system = FakeSystem(b"\x00\x00\x01\x65", v4l2.BUF_ERROR | v4l2.TIMESTAMP_MONOTONIC)
    capture = v4l2.V4l2H264Capture("/dev/video0", 3200, 1200, system=system)
    capture.prepare(); capture.start()
    before = system.requeued
    frame = capture.read(0.1)
    assert frame.payload == b"" and frame.sequence == 5 and frame.flags & v4l2.BUF_ERROR
    assert system.requeued == before + 1


def test_v4l2_good_buffer_is_copied_verbatim():
    system = FakeSystem(b"\x00\x00\x01\x65\x88", v4l2.TIMESTAMP_MONOTONIC)
    capture = v4l2.V4l2H264Capture("/dev/video0", 3200, 1200, system=system)
    capture.prepare(); capture.start()
    frame = capture.read(0.1)
    assert frame.payload == b"\x00\x00\x01\x65\x88" and frame.received_monotonic_ns == 77
    assert frame.driver_timestamp_clock == "monotonic"


def test_start_waits_for_the_mode_switch_to_settle():
    import time
    device, events = ego(settle_s=0.2)
    device.prepare()
    began = time.monotonic()
    report = device.start()
    assert time.monotonic() - began >= 0.18
    assert report["settle_s_actual"] >= 0.2 and events[-1] == "STREAMON"


def stubborn(script=None, never=False, **kw):
    events = []
    kw.setdefault("settle_s", 0)
    kw.setdefault('warmup',False)
    return EgoYctc(control=StubbornControl(events, never=never),
                   capture=FakeCapture(events, script), **kw), events


def test_exposure_refused_while_stopped_is_set_right_after_streamon():
    device, events = stubborn()
    report = device.prepare()
    assert report["exposure_set_while_stopped"] is False
    assert "readback mismatch" in report["exposure_error_while_stopped"]
    assert report["camera_identity"] == {"payload_crc32": 1234, "payload_length": 10}
    started = device.start()
    assert started["exposure_readback_after_streamon"] == {"min_us": 1000, "max_us": 1000}
    assert events == ["mode:external", "exposure:1000:stopped", "capture.prepare",
                      "mode:internal", "STREAMON", "exposure:1000:streaming"]
    device.stop()


def test_exposure_that_cannot_be_set_at_all_fails_the_start():
    device, _ = stubborn(never=True)
    device.prepare()
    with pytest.raises(CaptureError, match="nor while streaming"):
        device.start()
    device.stop()


def test_exposure_when_stopped_keeps_the_strict_behaviour():
    device, _ = stubborn(exposure_when="stopped")
    with pytest.raises(v4l2.YctcError):
        device.prepare()
    device.stop()
    with pytest.raises(ValueError):
        EgoYctc(exposure_when="sometimes", control=object(), capture=object())


def test_exposure_when_streaming_never_writes_while_stopped():
    device, events = stubborn(exposure_when="streaming")
    device.prepare(); device.start(); device.stop()
    assert [e for e in events if e.startswith("exposure")] == ["exposure:1000:streaming"]


def test_measured_exposure_is_tracked_from_the_sei():
    # two long-exposure frames, then the requested value, then one frame that drifts
    script = [sei_frame(1, exposure_us=9440), sei_frame(2, exposure_us=9441),
              sei_frame(3, exposure_us=1047), sei_frame(4, exposure_us=1046),
              sei_frame(5, exposure_us=5000)]
    device, _ = ego(script)
    device.prepare(); device.start()
    for _ in script:
        device.read(0.1)
    device.stop()
    exposure = device.startup_report()["exposure"]
    assert exposure == {"requested_us": 1000, "first_us": 9440, "reached_at_trigger": 3,
                        "reached_at_seq": 2, "frames_before_reached": 2,
                        "frames_off_after_reached": 1, "last_us": 5000,
                        'max_allowed_us':3000,
                        'acceptance_policy':'positive actual exposure <= max_allowed_us'}


def test_inspection_flags_an_exposure_that_never_arrives(tmp_path, fast, quiet_log):
    events = []
    script = [sei_frame(n, exposure_us=10050) for n in range(1, 40)]
    device = EgoYctc(control=FakeControl(events), capture=FakeCapture(events, script), settle_s=0,warmup=False)
    run_session([device], tmp_path / "ep", duration_s=0.05, settings=fast, log=quiet_log)
    failed = [c["check"] for c in inspect_episode(tmp_path / "ep")["checks"] if c["result"] == "FAIL"]
    assert any("measured exposure within 0..3000 us" in name for name in failed)


def test_exposure_up_to_three_ms_is_accepted_without_relative_deviation_filter():
    script=[sei_frame(1,exposure_us=1300),sei_frame(2,exposure_us=3000),
            sei_frame(3,exposure_us=3001)]
    device,_=ego(script)
    device.prepare();device.start()
    for _ in script:device.read(.1)
    device.stop()
    state=device.startup_report()['exposure']
    assert state['reached_at_trigger']==1
    assert state['frames_off_after_reached']==1


def _sei_frame_with_imu(trigger=1, *, acc_samples=(), gyro_samples=(),
                        byte66=0, byte67=1, right_flags=0x1F, start_us=None, exposure_us=1000):
    imu_payload = bytearray()
    if acc_samples or gyro_samples:
        imu_payload += struct.pack("<IHH", 1, len(gyro_samples), len(acc_samples))
        for x, y, z, temp, pts in gyro_samples:
            imu_payload += struct.pack("<hhhiQ", x, y, z, temp, pts)
        for x, y, z, temp, pts in acc_samples:
            imu_payload += struct.pack("<hhhiQ", x, y, z, temp, pts)
    total_size = 88 + len(imu_payload)
    header = bytearray(88)
    header[:4] = b"YCTC"
    struct.pack_into("<HH", header, 4, 3, total_size)
    struct.pack_into("<QQ", header, 8, 123456, 123466 if right_flags & 1 else 0)
    struct.pack_into("<II", header, 24, exposure_us, exposure_us if right_flags & 1 else 0)
    struct.pack_into("<II", header, 32, trigger, trigger if right_flags & 1 else 0)
    if start_us is None:
        start_us = 500000 + trigger * 33334
    struct.pack_into("<QQ", header, 40, start_us, (start_us + 10) if right_flags & 1 else 0)
    struct.pack_into("<II", header, 56, trigger, 1)
    header[64:68] = bytes([0x1F, right_flags, byte66, byte67])
    struct.pack_into("<HH", header, 68, len(imu_payload), 0)
    struct.pack_into("<QQ", header, 72, 123430, 99 if right_flags & 1 else 0)
    body = bytes(header) + bytes(imu_payload)
    sz = b"\xff" * (len(body) // 255) + bytes([len(body) % 255])
    nal = b"\x06" + escape_rbsp(bytes([5]) + sz + body + b"\x80")
    return b"\x00\x00\x00\x01" + nal + b"\x00\x00\x01\x65\x88\x84"


def test_icm42688p_nominal_scales_and_v8_sei_empty_imu_ff():
    import math
    from collector.devices.ego_yctc import sei
    # ICM-42688-P nominal sensitivity: 32.8 LSB/(deg/s) for ±1000 dps (not 32.768), 4096 LSB/g for ±8g.
    assert sei.gyro_lsb_per_dps(1000.0) == pytest.approx(32.8)
    assert sei.gyro_lsb_per_dps(2000.0) == pytest.approx(16.4)
    assert sei.acc_lsb_per_g(8.0) == pytest.approx(4096.0)
    assert sei.acc_lsb_per_g(4.0) == pytest.approx(8192.0)
    assert 4096 * sei.acc_scale_for_fsr(8.0) == pytest.approx(9.80665)
    assert 328 * sei.GYRO_SCALE == pytest.approx(10.0 * math.pi / 180.0)

    # V8 single-sensor or empty-IMU V3 frame puts 0xFF/0xFF in offsets 66/67; must parse cleanly.
    frame = _sei_frame_with_imu(1, byte66=0xFF, byte67=0xFF, right_flags=0x00)
    recs = sei.parse_annex_b(frame)
    assert len(recs) == 1
    assert recs[0].imu_acc_fsr_sel == 0xFF
    assert recs[0].imu_gyro_fsr_sel == 0xFF


def test_yctc_control_get_imu_config_unified_v7_and_fallback(tmp_path):
    import json
    from types import SimpleNamespace
    from collector.devices.ego_yctc.control import YctcControl

    # 1. Unified XU response (selector 0x0F)
    calls = []
    def runner_unified(cmd, **kw):
        calls.append(cmd)
        assert "--unified" in cmd and "--get-imu-config" in cmd
        return SimpleNamespace(returncode=0, stderr="", stdout=json.dumps({
            "ok": True,
            "decoded": {"gyro_fsr_dps": 2000.0, "accel_fsr_g": 8.0},
        }))
    ctrl = YctcControl("/dev/video0", tmp_path / "dummy.py", runner=runner_unified)
    cfg = ctrl.get_imu_config()
    assert cfg["accel_fsr_g"] == 8.0 and cfg["gyro_fsr_dps"] == 2000.0
    assert cfg["acc_lsb_per_g"] == 4096.0 and cfg["gyro_lsb_per_dps"] == 16.4
    assert cfg["source"] == "xu_unified"

    # 2. Fallback to V7 compat XU (selector 0x0B) when unified fails
    def runner_v7(cmd, **kw):
        if "--unified" in cmd:
            return SimpleNamespace(returncode=1, stderr="UNSUPPORTED", stdout="")
        return SimpleNamespace(returncode=0, stderr="", stdout=json.dumps({
            "ok": True,
            "parameters": {"gyro_fsr_mdps": 1000000, "accel_fsr_mg": 8000},
        }))
    ctrl_v7 = YctcControl("/dev/video0", tmp_path / "dummy.py", runner=runner_v7)
    cfg_v7 = ctrl_v7.get_imu_config()
    assert cfg_v7["accel_fsr_g"] == 8.0 and cfg_v7["gyro_fsr_dps"] == 1000.0
    assert cfg_v7["source"] == "xu_v7"

    # 3. Old V5 camera (neither unified nor V7 IMU supported) -> returns None cleanly
    def runner_old(cmd, **kw):
        return SimpleNamespace(returncode=1, stderr="UNSUPPORTED", stdout="")
    assert YctcControl("/dev/video0", tmp_path / "dummy.py", runner=runner_old).get_imu_config() is None


def test_video_writer_dynamic_imu_scaling_for_v8_8g_and_legacy_4g(tmp_path):
    import csv, json, math
    from collector.storage.config import ReferenceConfig
    from collector.storage.video import VideoWriter

    class ImuControl(FakeControl):
        def get_imu_config(self):
            return {"accel_fsr_g": 8.0, "gyro_fsr_dps": 2000.0, "source": "xu_unified"}

    # A) New ±8g / ±2000 dps camera (like 334699992611120001): 4096 LSB -> 9.80665 m/s^2!
    events = []
    frame_8g = _sei_frame_with_imu(
        1, acc_samples=[(0, 0, 4096, 2500, 100000)], gyro_samples=[(164, 0, 0, 2500, 100000)],
        byte66=1, byte67=0,
    )
    dev = EgoYctc(control=ImuControl(events), capture=FakeCapture(events, [frame_8g]),
                  settle_s=0, warmup=False)
    dev.prepare()
    started = dev.start()
    assert started["imu_config"]["accel_fsr_g"] == 8.0
    pkt = dev.read(0.1)
    dev.stop()

    cfg = ReferenceConfig.parse({"video": False})
    w1 = VideoWriter(tmp_path / "v8", "ego/stereo", "h264", 3200, 1200, 30, "stereo.mp4",
                     cfg, lambda p: p.host_ns)
    w1.packet(pkt)
    meta1 = w1.close(5.0)
    rows1 = list(csv.DictReader((tmp_path / "v8" / "imu.csv").open()))
    acc_row = next(r for r in rows1 if r["sensor"] == "acc")
    gyro_row = next(r for r in rows1 if r["sensor"] == "gyro")
    assert float(acc_row["z"]) == pytest.approx(9.80665, rel=1e-5)
    assert float(gyro_row["x"]) == pytest.approx(10.0 * math.pi / 180.0, rel=1e-5)
    assert meta1["imu"]["accel_fsr_g"] == 8.0
    assert meta1["imu"]["gyro_fsr_dps"] == 2000.0
    assert meta1["imu"]["accel_lsb_per_g"] == 4096.0
    assert meta1["imu"]["scale_source"] == "xu_unified"

    # B) Legacy ±4g camera with vi_pipe=(0, 1) in offsets 66/67: MUST NOT misread 0 as ±16g!
    events2 = []
    frame_old = _sei_frame_with_imu(
        1, acc_samples=[(0, 0, 8192, 2500, 100000)], gyro_samples=[(328, 0, 0, 2500, 100000)],
        byte66=0, byte67=1,
    )
    dev2 = EgoYctc(control=FakeControl(events2), capture=FakeCapture(events2, [frame_old]),
                   settle_s=0, warmup=False)
    dev2.prepare(); dev2.start()
    pkt2 = dev2.read(0.1)
    dev2.stop()

    w2 = VideoWriter(tmp_path / "legacy", "ego/stereo", "h264", 3200, 1200, 30, "stereo.mp4",
                     cfg, lambda p: p.host_ns)
    w2.packet(pkt2)
    meta2 = w2.close(5.0)
    rows2 = list(csv.DictReader((tmp_path / "legacy" / "imu.csv").open()))
    acc_row2 = next(r for r in rows2 if r["sensor"] == "acc")
    assert float(acc_row2["z"]) == pytest.approx(9.80665, rel=1e-5)
    assert meta2["imu"]["accel_fsr_g"] == 4.0
    assert meta2["imu"]["scale_source"] == "default_icm42688p"

    # C) V8 SEI fallback without XU: empty-IMU 0xFF/0xFF confirms V8, then sel=(1, 0) decodes ±8g/±2000dps
    events3 = []
    f_empty = _sei_frame_with_imu(1, byte66=0xFF, byte67=0xFF)
    f_data = _sei_frame_with_imu(2, acc_samples=[(0, 0, 4096, 2500, 200000)], byte66=1, byte67=0)
    dev3 = EgoYctc(control=FakeControl(events3), capture=FakeCapture(events3, [f_empty, f_data]),
                   settle_s=0, warmup=False)
    dev3.prepare(); dev3.start()
    p3a, p3b = dev3.read(0.1), dev3.read(0.1)
    dev3.stop()

    w3 = VideoWriter(tmp_path / "sei_v8", "ego/stereo", "h264", 3200, 1200, 30, "stereo.mp4",
                     cfg, lambda p: p.host_ns)
    w3.packet(p3a); w3.packet(p3b)
    meta3 = w3.close(5.0)
    rows3 = list(csv.DictReader((tmp_path / "sei_v8" / "imu.csv").open()))
    assert float(rows3[0]["z"]) == pytest.approx(9.80665, rel=1e-5)
    assert meta3["imu"]["accel_fsr_g"] == 8.0
    assert meta3["imu"]["scale_source"] == "sei_v3_fsr"
