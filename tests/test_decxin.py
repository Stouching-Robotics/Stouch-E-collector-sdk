"""DECXIN wrist camera plugin on a fake SDK: no camera and no vendor library."""
import ctypes

import pytest

from collector.apps import cli
from collector.core.inspect import inspect_episode
from collector.core.packet import CaptureError
from collector.core.profile import CombinationError, validate_combination
from collector.core.recorder import data_path, load_index, read_payload
from conftest import raw_session as run_session
from collector.devices.decxin import nori
from collector.devices.decxin.device import Decxin
from collector.devices.decxin.pairing import cross_check, pair_camera
from collector.devices.decxin.sim import FakeNori, LOCATION
from collector.devices.sim import SimModule, SimSource

HZ = 50.0
TOLERANCE_MS = 1000 / HZ / 2


def rig(**fake_options):
    fake = FakeNori(**fake_options)
    cameras = [Decxin(name, device=f"sim:{port}", sdk=fake, location=LOCATION.format(port),
                      nominal_hz=HZ)
               for port, name in enumerate(("wrist_left", "wrist_right"))]
    return fake, [SimSource(hz=HZ), *cameras]


def record(tmp_path, fast, log, seconds=0.6, **fake_options):
    fake, devices = rig(**fake_options)
    manifest = run_session(devices, tmp_path / "ep", duration_s=seconds, settings=fast, log=log)
    return fake, manifest, tmp_path / "ep"


def test_three_cameras_record_pair_and_inspect(tmp_path, fast, quiet_log):
    fake, manifest, out = record(tmp_path, fast, quiet_log)
    assert manifest["status"] == "complete", manifest["errors"]
    assert manifest["combination"] == {"has_source": True, "source_type": "sim_source",
                                       "module_type": "decxin", "module_count": 2}
    assert inspect_episode(out)["passed"]
    reports = [pair_camera(out, name, expected_diff_ms=0.0) for name in ("wrist_left", "wrist_right")]
    for report in reports:
        assert report["passed"], [c for c in report["checks"] if c["result"] == "FAIL"]
        summary = report["summary"]
        # pulse 1 never arrives and pulse 2 is a bad buffer, as on the real camera
        assert summary["device_first_pulse"] == 3
        assert summary["ego_frames_before_first_device_frame"] == 2
        assert summary["paired"] == summary["ego_frames"] - 2
        assert all(p["device_seq"] == p["trigger_id"] for p in report["pairs"])
    assert cross_check(reports, TOLERANCE_MS)["result"] == "pass"


def test_explicit_wrist_association_keeps_raw_fields_and_final_trigger_mapping(tmp_path,fast,quiet_log):
    fake=FakeNori(cameras=1,hz=30)
    source=SimSource(hz=30,software_clock=True)
    camera=Decxin('wrist1',device='sim:0',sdk=fake,location=LOCATION.format(0),
                  nominal_hz=30,associate_triggers=True)
    calibration={'camera_payload_crc32':0,'capture':{'width':64,'height':32,'fps':30},
                 'measurements':{'1000':{'camera_receive_delay_ms':117,'host_anchor':'driver_ts_ns'}}}
    root=tmp_path/'wrist'
    manifest=run_session([source,camera],root,duration_s=.3,settings=fast,log=quiet_log,
                        software_sync={'calibration':calibration})
    assert manifest['status']=='complete',manifest['errors']
    assert manifest['device_checks']['wrist1']['passed']
    assert manifest['software_sync']['pairing_methods']['wrist1/image']=='trigger_id'
    rows=load_index(root,'wrist1/image')
    assert all(row['trigger_id'] is None and row['device_ts'] is None for row in rows)
    assert all(row['meta']['source_trigger_id']==row['seq'] for row in rows)


def test_frames_are_stored_byte_exact_without_trigger_numbers(tmp_path, fast, quiet_log):
    _, manifest, out = record(tmp_path, fast, quiet_log)
    rows = load_index(out, "wrist_left/image")
    assert manifest["streams"]["wrist_left/image"]["encoding"] == "mjpeg"
    assert data_path(out, "wrist_left/image").name == "data.mjpeg"
    assert all(row["trigger_id"] is None and row["device_ts"] is None for row in rows)
    with data_path(out, "wrist_left/image").open("rb") as handle:
        payload = read_payload(handle, rows[0])
    assert payload[:2] == b"\xff\xd8" and payload[-2:] == b"\xff\xd9"
    assert payload[2:6] == rows[0]["seq"].to_bytes(4, "little")
    assert rows[0]["meta"]["driver_ts_clock"] == "monotonic"


def test_configuration_order_readback_and_restore(tmp_path, fast, quiet_log):
    fake, manifest, _ = record(tmp_path, fast, quiet_log)
    left = [call.split(":")[0] for call in fake.calls if call.endswith(":0")]
    assert left == ["video_init", "trigger=2", "auto=1", "shutter=5000", "video_start",
                    "video_stop", "trigger=0", "video_uninit"]
    report = manifest["device_reports"]["wrist_left"]
    assert report["prepare"]["trigger_mode"] == "hardware"
    assert report["prepare"]["initial_trigger_mode"] == "none"
    assert report["prepare"]["exposure_readback_us"] == 5000
    assert report["stop"]["trigger_mode"] == "none"
    assert fake.trigger == {0: nori.TRIGGER_NONE, 1: nori.TRIGGER_NONE} and not fake.streaming


def test_startup_bad_buffer_is_counted_in_the_manifest(tmp_path, fast, quiet_log):
    _, manifest, _ = record(tmp_path, fast, quiet_log)
    startup = manifest["device_reports"]["wrist_right"]["startup"]
    assert startup["skipped_bad_buffers"] == 1
    assert startup["skipped"][0]["seq"] == 2 and startup["skipped"][0]["problem"] == "V4L2_BUF_FLAG_ERROR"
    assert startup["first_buffer"]["seq"] == 2 and startup["first_good_frame"]["seq"] == 3


def test_start_shifted_by_one_frame_is_detected_by_the_timing_check(tmp_path, fast, quiet_log):
    # the camera silently misses one more pulse at start: its first buffer is
    # trigger 3, but the anchor rule takes it for trigger 2
    _, manifest, out = record(tmp_path, fast, quiet_log, lost_pulses=2, bad_pulses=0)
    assert manifest["status"] == "complete"          # nothing looks wrong while recording
    report = pair_camera(out, "wrist_left", expected_diff_ms=0.0)
    failed = {c["check"]: c for c in report["checks"] if c["result"] == "FAIL"}
    timing = next(c for name, c in failed.items() if "expected value" in name)
    assert timing["detail"]["deviation_frames"] == pytest.approx(1, abs=0.3)
    # the stability check alone cannot see a constant shift
    assert not any("stable" in name for name in failed)
    # with the true relation given explicitly the episode pairs correctly
    assert pair_camera(out, "wrist_left", expected_diff_ms=0.0, sequence_offset=0)["passed"]


def test_pairing_does_not_depend_on_the_absolute_sequence_number(tmp_path, fast, quiet_log):
    # a stream that was not restarted for this recording: sequences continue at 52
    _, manifest, out = record(tmp_path, fast, quiet_log, sequence_shift=50)
    assert manifest["device_reports"]["wrist_left"]["startup"]["first_buffer"]["seq"] == 52
    report = pair_camera(out, "wrist_left", expected_diff_ms=0.0)
    assert report["passed"], [c for c in report["checks"] if c["result"] == "FAIL"]
    assert report["summary"]["sequence_offset"] == 50
    assert all(p["device_seq"] == p["trigger_id"] + 50 for p in report["pairs"])
    # taking the sequence number itself for the trigger number would be wrong
    assert not pair_camera(out, "wrist_left", expected_diff_ms=0.0, sequence_offset=0)["passed"]


def test_without_expected_value_only_stability_is_judged(tmp_path, fast, quiet_log):
    _, _, out = record(tmp_path, fast, quiet_log)
    report = pair_camera(out, "wrist_left")
    assert report["passed"]
    assert [c["result"] for c in report["checks"] if "expected value" in c["check"]] == ["skip"]


def test_frame_before_the_source_starts_fails_the_recording(tmp_path, fast, quiet_log):
    fake, manifest, _ = record(tmp_path, fast, quiet_log, leak_before_source=True)
    assert manifest["status"] == "failed"
    assert any("before the sync source started" in e for e in manifest["errors"])
    assert not fake.streaming and fake.trigger[0] == nori.TRIGGER_NONE


def test_lost_frame_during_recording_is_a_sequence_gap(tmp_path, fast, quiet_log):
    _, manifest, out = record(tmp_path, fast, quiet_log, drop_pulse=12)
    assert manifest["status"] == "failed"
    assert any("sequence discontinuity 11 -> 13" in e for e in manifest["errors"])
    report = pair_camera(out, "wrist_left", expected_diff_ms=0.0)
    failed = {c["check"] for c in report["checks"] if c["result"] == "FAIL"}
    assert "camera driver sequence continuous" in failed
    assert "every ego frame from the camera's first frame on has a partner" in failed


def test_bad_buffer_after_a_good_frame_is_fatal(tmp_path, fast, quiet_log):
    _, manifest, out = record(tmp_path, fast, quiet_log, bad_at_pulse=10)
    assert manifest["status"] == "failed"
    assert any("V4L2_BUF_FLAG_ERROR at driver sequence 10" in e for e in manifest["errors"])
    assert [r["seq"] for r in load_index(out, "wrist_left/image")][:3] == [3, 4, 5]


def test_too_many_bad_startup_buffers_fail(tmp_path, fast, quiet_log):
    _, manifest, _ = record(tmp_path, fast, quiet_log, bad_pulses=10)
    assert manifest["status"] == "failed"
    assert any("bad buffers before the first good frame" in e for e in manifest["errors"])


@pytest.mark.parametrize("options, message", [
    ({"trigger_readback": nori.TRIGGER_NONE}, "hardware trigger mode readback"),
    ({"shutter_readback": 999}, "exposure readback 999 us"),
    ({"fail_on": "video_init"}, "video_init failed"),
    ({"fail_on": "video_start"}, "video_start failed"),
])
def test_configuration_faults_fail_and_release_the_camera(tmp_path, fast, quiet_log, options, message):
    fake, manifest, _ = record(tmp_path, fast, quiet_log, **options)
    assert manifest["status"] == "failed"
    assert any(message in e for e in manifest["errors"]), manifest["errors"]
    assert not fake.streaming
    assert manifest["counts"]["ego/stereo"] == 0     # the source was never started


def test_camera_not_found_at_the_usb_location():
    camera = Decxin("wrist", device="sim:7", sdk=FakeNori(), location=LOCATION.format(7))
    with pytest.raises(CaptureError, match="expected one DECXIN camera"):
        camera.prepare()
    assert camera.stop() == {"was_streaming": False}


def test_automatic_exposure_skips_the_shutter():
    fake = FakeNori()
    camera = Decxin("wrist", device="sim:0", sdk=fake, location=LOCATION.format(0), exposure_us=None)
    report = camera.prepare()
    assert report["exposure_auto_readback"] == nori.EXPOSURE_APERTURE_PRIORITY
    assert not any(call.startswith("shutter") for call in fake.calls)
    camera.stop()


def test_stop_is_idempotent_and_read_after_stop_ends():
    fake = FakeNori()
    camera = Decxin("wrist", device="sim:0", sdk=fake, location=LOCATION.format(0))
    camera.prepare(); camera.start()
    with pytest.raises(TimeoutError):
        camera.read(0.01)                              # armed, no pulse yet
    camera.stop(); camera.stop()
    with pytest.raises(EOFError):
        camera.read(0.01)
    assert fake.calls.count("video_stop:0") == 1


def test_combination_rules():
    fake = FakeNori(cameras=3)
    make = lambda port: Decxin(f"w{port}", device="x", sdk=fake, location=LOCATION.format(port))
    with pytest.raises(CombinationError, match="cannot record without ego"):
        validate_combination([make(0).spec])
    with pytest.raises(CombinationError, match="at most 2 decxin"):
        validate_combination([SimSource().spec, make(0).spec, make(1).spec, make(2).spec])
    with pytest.raises(CombinationError, match="mixed module types"):
        validate_combination([SimSource().spec, make(0).spec, SimModule("left").spec])
    validate_combination([SimSource().spec, make(0).spec])


def test_sdk_structures_match_the_vendor_header():
    # struct v4l2_buffer on 64-bit Linux, and the packed/aligned(4) frame header
    assert ctypes.sizeof(nori.Buffer) == 88
    assert nori.FrameBufferData.pBufAddr.offset == 24
    assert nori.FrameBufferData.buffer.offset == 44
    assert ctypes.sizeof(nori.FrameBufferData) == 132
    assert ctypes.sizeof(nori.VideoInfo) == 16
    assert ctypes.sizeof(nori.DeviceInfo) == 1556


def fake_sysfs(root, *, vendor="1bcf", product="2d4f"):
    usb = root / "devices/pci0000:00/0000:0a:00.0/usb1/1-4/1-4.2"
    interface = usb / "1-4.2:1.0"
    (interface / "video4linux/video7").mkdir(parents=True)
    for name, value in (("idVendor", vendor), ("idProduct", product),
                        ("devpath", "4.2"), ("busnum", "1")):
        (usb / name).write_text(value + "\n")
    (root / "class/video4linux").mkdir(parents=True)
    (root / "class/video4linux/video7").symlink_to(interface / "video4linux/video7")
    (interface / "video4linux/video7/device").symlink_to(interface)
    return root


def test_usb_location_is_resolved_from_sysfs(tmp_path):
    root = fake_sysfs(tmp_path / "sys")
    assert nori.usb_location("/dev/video7", root) == {
        "location": "usb-0000:0a:00.0-4.2", "usb_port": "1-4.2", "video_node": "/dev/video7"}
    with pytest.raises(CaptureError, match="not a video node"):
        nori.usb_location("/dev/video8", root)


def test_usb_location_rejects_other_cameras(tmp_path):
    root = fake_sysfs(tmp_path / "sys", vendor="1d6b", product="0004")
    with pytest.raises(CaptureError, match="not a DECXIN camera"):
        nori.usb_location("/dev/video7", root)


def test_missing_sdk_library_is_reported(tmp_path):
    with pytest.raises(CaptureError, match="SDK library not found"):
        nori.NoriSdk(tmp_path / "nothing.so")


def test_cli_pair_on_a_three_camera_episode(tmp_path, capsys):
    out = tmp_path / "ep"
    assert cli.main(["record", "--profile", "profiles/sim_three_cameras.json",
                     "--seconds", "1", "--output", str(out)]) == 0
    assert cli.main(["pair", str(out), "--expected-diff-ms", "0"]) == 0
    text = capsys.readouterr().out
    assert "wrist cameras against each other" in text and "FAIL" not in text
    # a wrong start-up assumption (one frame off) must be reported
    assert cli.main(["pair", str(out), "--expected-diff-ms", "0", "--sequence-offset", "1"]) == 1
    assert cli.main(["pair", str(out), "--device", "ego"]) == 1


def test_linux_v4l2_uses_first_buffer_seq_as_first_trigger_while_windows_keeps_p2(monkeypatch):
    import platform
    from collector.core.sync import TriggerCounter

    # Real Linux V4L2 camera (no injected simulator SDK): P = seq (seq=2 -> P2, seq=3 -> P3)
    monkeypatch.setattr(platform, "system", lambda: "Linux")
    cam_linux = Decxin("wrist1", device="/dev/video0", sync_mode="hardware")
    assert cam_linux.effective_first_trigger({"seq": 2, "driver_ts_ns": 1000}) == 2
    assert cam_linux.effective_first_trigger({"seq": 3, "driver_ts_ns": 1000}) == 3
    tc = TriggerCounter({"seq": 3, "driver_ts_ns": 1_000_000_000},
                        cam_linux.effective_first_trigger({"seq": 3, "driver_ts_ns": 1_000_000_000}), 30.0)
    assert tc.update(3, 1_000_000_000)["trigger_id"] == 3
    assert tc.update(4, 1_033_333_333)["trigger_id"] == 4

    # Explicit override still respected
    cam_override = Decxin("wrist1", device="/dev/video0", sync_mode="hardware", first_trigger=2)
    assert cam_override.effective_first_trigger({"seq": 3, "driver_ts_ns": 1000}) == 2

    # Windows (libusb sequence starts at 0) keeps fixed first_trigger = 2
    monkeypatch.setattr(platform, "system", lambda: "Windows")
    cam_win = Decxin("wrist1", device="winusb:0", sync_mode="hardware")
    assert cam_win.effective_first_trigger({"seq": 0, "driver_ts_ns": 1000}) == 2
    assert cam_win.effective_first_trigger({"seq": 3, "driver_ts_ns": 1000}) == 2

    # Linux libuvc backend (FID/ERR frame counting matches uvcvideo: uses_v4l2_sequence=True) uses P = seq
    monkeypatch.setattr(platform, "system", lambda: "Linux")
    cam_libuvc = Decxin("wrist1", device="/dev/video0", sync_mode="hardware")
    cam_libuvc._uses_v4l2_sequence = True
    assert cam_libuvc.effective_first_trigger({"seq": 2, "driver_ts_ns": 1000}) == 2
    assert cam_libuvc.effective_first_trigger({"seq": 3, "driver_ts_ns": 1000}) == 3

    # Any non-P=seq backend (uses_v4l2_sequence=False) keeps fixed first_trigger = 2
    cam_legacy = Decxin("wrist1", device="/dev/video0", sync_mode="hardware")
    cam_legacy._uses_v4l2_sequence = False
    assert cam_legacy.effective_first_trigger({"seq": 1, "driver_ts_ns": 1000}) == 2
    assert cam_legacy.effective_first_trigger({"seq": 3, "driver_ts_ns": 1000}) == 2


def test_rv1126b_hybrid_libuvc_native_p_equals_seq(monkeypatch):
    import platform

    monkeypatch.setattr(platform, "system", lambda: "Linux")

    class FakeHybrid:
        uses_v4l2_sequence = True
        def __init__(self, frames):
            self._frames = list(frames)
        def prepare(self):
            return {"capture_backend": "nori_control_libuvc"}
        def start(self):
            return {"video_start": True}
        def read_frame(self, timeout):
            return self._frames.pop(0) if self._frames else None
        def stop(self):
            return {"was_streaming": True}

    jpeg = b"\xff\xd8\xff\xe0test\xff\xd9"
    # Case 1: seq=1 is a truncated P1 startup packet, seq=2 is P2, seq=3 is P3
    frames = [
        nori.RawFrame(payload=b"", sequence=1, received_monotonic_ns=1_000_000_000,
                      driver_timestamp_ns=1_000_000_000, driver_timestamp_clock="monotonic",
                      driver_timestamp_source="end_of_frame", flags=0, width=1280, height=960,
                      sdk_frame_time_us=0, problem="truncated_mjpeg_frame"),
        nori.RawFrame(payload=jpeg, sequence=2, received_monotonic_ns=1_042_000_000,
                      driver_timestamp_ns=1_042_000_000, driver_timestamp_clock="monotonic",
                      driver_timestamp_source="end_of_frame", flags=0, width=1280, height=960,
                      sdk_frame_time_us=0, problem=None),
        nori.RawFrame(payload=jpeg, sequence=3, received_monotonic_ns=1_075_333_333,
                      driver_timestamp_ns=1_075_333_333, driver_timestamp_clock="monotonic",
                      driver_timestamp_source="end_of_frame", flags=0, width=1280, height=960,
                      sdk_frame_time_us=0, problem=None),
    ]
    monkeypatch.setattr("collector.devices.decxin.device.decxin_capture", lambda **kw: FakeHybrid(frames))

    cam = Decxin("wrist2", device="1-1.3", sync_mode="hardware", associate_triggers=True)
    cam.prepare()
    cam.start()
    with pytest.raises(TimeoutError, match="bad start-up buffer skipped"):
        cam.read(0.1)
    p2 = cam.read(0.1)
    p3 = cam.read(0.1)
    cam.stop()

    assert p2.seq == 2 and p2.meta["source_trigger_id"] == 2
    assert p3.seq == 3 and p3.meta["source_trigger_id"] == 3
    report = cam.startup_report()
    assert report["skipped_bad_buffers"] == 1
    assert report["first_buffer"]["seq"] == 1
    assert report["first_buffer"]["first_trigger"] == 1

    # Case 2: libuvc discarded UVC_STREAM_ERR P1 & P2 internally, delivering P3 as seq=3
    frames2 = [
        nori.RawFrame(payload=jpeg, sequence=3, received_monotonic_ns=2_000_000_000,
                      driver_timestamp_ns=2_000_000_000, driver_timestamp_clock="monotonic",
                      driver_timestamp_source="end_of_frame", flags=0, width=1280, height=960,
                      sdk_frame_time_us=0, problem=None),
        nori.RawFrame(payload=jpeg, sequence=4, received_monotonic_ns=2_033_333_333,
                      driver_timestamp_ns=2_033_333_333, driver_timestamp_clock="monotonic",
                      driver_timestamp_source="end_of_frame", flags=0, width=1280, height=960,
                      sdk_frame_time_us=0, problem=None),
    ]
    monkeypatch.setattr("collector.devices.decxin.device.decxin_capture", lambda **kw: FakeHybrid(frames2))
    cam2 = Decxin("wrist1", device="1-1.2", sync_mode="hardware", associate_triggers=True)
    cam2.prepare()
    cam2.start()
    f3 = cam2.read(0.1)
    f4 = cam2.read(0.1)
    cam2.stop()

    assert f3.seq == 3 and f3.meta["source_trigger_id"] == 3
    assert f4.seq == 4 and f4.meta["source_trigger_id"] == 4
    report2 = cam2.startup_report()
    assert report2["skipped_bad_buffers"] == 0
    assert report2["first_buffer"]["seq"] == 3
    assert report2["first_buffer"]["first_trigger"] == 3
