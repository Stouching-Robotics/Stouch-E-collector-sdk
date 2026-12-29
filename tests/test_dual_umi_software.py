"""Dual, independently triggered YCTCs. All USB and serial endpoints are fake."""
import csv
from fractions import Fraction
import json
import random
import threading
from types import SimpleNamespace

import pytest

from collector.core import registry
from collector.core.device import PAIR_NONE, PAIR_SOURCE, SYNC_NONE, SYNC_SOURCE
from collector.core.packet import Packet
from collector.core.profile import validate_combination
from collector.core.recorder import EpisodeWriter
from collector.core.session import _describe, run_session
from collector.core.sync import SyncService, fit_clock
from collector.devices.ego_yctc.device import EgoYctc
from collector.devices.ego_yctc.sei import has_idr
from collector.devices.ego_yctc.v4l2 import RawV4l2Frame
from collector.devices.umi.device import TactileCamera
from collector.sdk import Episode, profile_from_devices
from collector.storage.config import ReferenceConfig
from collector.storage.reference import ReferenceSink
from collector.storage.window import RecordingWindow
from test_calibration_api import snapshot
from test_ego import FakeControl, FakeCapture


SOURCE = "gripper1/stereo"
FOLLOWER = "umi2/stereo"
BASE = 10**12
DELAY = 112_000_000


def unit(serial):
    return {
        "type": "umi", "id": f"umi:{serial}",
        "components": {"stereo": {"path": f"stereo{serial}", "identity": {"serial": serial}}},
        "options": {"controller_port": f"tty{serial}", "rgb_device": f"rgb{serial}",
                    "tactile_left": f"left{serial}", "tactile_right": f"right{serial}",
                    "identity": {"controller_serial": f"ESP{serial}", "bound_stereo_serial": serial}},
    }


def make_devices(**settings):
    profile = profile_from_devices([unit("B"), unit("A")], sync_mode="software", **settings)
    devices = [registry.create(e.type, e.name, e.options) for e in profile.devices]
    return profile, devices


def test_dual_software_profile_has_one_source_and_ten_streams_even_in_reverse_order():
    profile, devices = make_devices()
    assert profile.software_sync is not None
    assert profile.devices[0].options["device"] == "stereoA"
    assert profile.devices[0].options["umi_owner"] == "umi1"
    assert profile.devices[0].options["expected_serial"] == "A"
    by_name = {d.name: d for d in devices}
    assert validate_combination([d.spec for d in devices])["module_count"] == 2
    assert [d.name for d in devices if d.spec.sync == SYNC_SOURCE] == ["ego"]
    assert by_name["ego"].spec.streams[0].pairing == PAIR_SOURCE
    assert by_name["umi1"].stereo_stream is None
    stereo = by_name["umi2"].children[0]
    assert stereo.expected_serial == "B" and stereo.device == "stereoB"
    assert stereo.trigger_mode == "internal" and stereo.spec.sync == SYNC_NONE
    assert stereo.spec.max_count >= 2 and not stereo.spec.streams[0].silent_without_pulses
    assert stereo.spec.streams[0].pairing == PAIR_NONE
    streams = [s.name for d in devices for s in d.spec.streams]
    assert len(streams) == len(set(streams)) == 10
    assert {SOURCE, FOLLOWER} <= set(streams)
    with pytest.raises(ValueError, match="shared source"):
        profile_from_devices([unit("B"), unit("A")], sync_mode="hardware")
    # Independent Ego + two UMIs in software mode captures all 11 streams (all 3 stereos) with auto software_sync.
    external = {"type": "ego_yctc", "options": {"device": "external"}}
    triple = profile_from_devices([unit("A"), unit("B")], source=external, sync_mode="software")
    assert triple.software_sync is not None
    assert [e.options.get("stereo_device") for e in triple.devices[1:]] == ["stereoA", "stereoB"]
    triple_devices = [registry.create(e.type, e.name, e.options) for e in triple.devices]
    triple_streams = [s.name for d in triple_devices for s in d.spec.streams]
    assert len(triple_streams) == len(set(triple_streams)) == 11
    assert {"ego/stereo", "umi1/stereo", "umi2/stereo"} <= set(triple_streams)
    # Independent Ego + single UMI in software mode captures all 6 streams (both stereos) with auto software_sync.
    pair = profile_from_devices([unit("A")], source=external, sync_mode="software")
    assert pair.software_sync is not None
    assert pair.devices[1].options.get("stereo_device") == "stereoA"
    renamed, _ = make_devices(names={"umi:A": "umi2", "umi:B": "umi1"})
    assert renamed.devices[0].options["device"] == "stereoB"
    assert renamed.devices[0].options["umi_owner"] == "umi1"


def test_free_running_follower_switches_to_internal_without_claiming_shared_trigger():
    events = []
    cam = EgoYctc("umi2_stereo", stream=FOLLOWER, trigger_mode="internal", as_source=False,
                  control=FakeControl(events), capture=FakeCapture(events, first_trigger=72),
                  warmup=False, settle_s=0)
    cam.prepare()
    cam.start()
    try:
        packet = cam.read(.1)
    finally:
        cam.stop()
    assert events.index("mode:internal") < events.index("STREAMON")
    assert events[-1] == "mode:external"
    assert packet.trigger_id == 72 and "source_trigger_id" not in packet.meta
    assert packet.device_ts == 500_000 + 72 * 33334
    with pytest.raises(ValueError, match="sync source"):
        EgoYctc(trigger_mode="external", as_source=True)


def camera_reports(devices):
    def prepared(device):
        return {"capture": {"width": 64, "height": 48, "fps": 30, "backend": "v4l2",
                            "device": device.name}, "requested_exposure_us": 1000}
    reports = {}
    for device in devices:
        if device.spec.type == "umi":
            prep = {"children": {c.name: {"prepare": prepared(c)} for c in device.children},
                    "sync_mode": device.sync_mode}
        else:
            prep = prepared(device)
        reports[device.name] = {"prepare": prep}
    return reports


def test_separate_exposure_delays_offsets_preview_and_invalid_sei(tmp_path):
    config = {"device_offsets_ms": {SOURCE: -100, FOLLOWER: 3.25}, "source_receive_delay_ms": 87}
    profile, devices = make_devices(software_sync=config)
    sync = SyncService(devices, profile.software_sync)
    reports = camera_reports(devices)
    reports["umi2"]["prepare"]["children"]["umi2_stereo"]["prepare"]["capture"]["backend"] = "windows-winusb"
    sync.configure(reports)
    assert sync.roles["ego"]["kind"] == sync.roles["umi2_stereo"]["kind"] == "exposure"
    assert sync.roles["ego"]["receive_delay_ms"] == 87
    assert sync.roles["umi2_stereo"]["receive_delay_ms"] == 112
    assert FOLLOWER in sync.history and SOURCE not in sync.history
    assert sync.clocks["umi2_stereo"] is not sync.clocks["ego"]
    stream_specs = [s for d in devices for s in d.spec.streams]
    writer = EpisodeWriter(tmp_path / "raw", streams=stream_specs, manifest={"streams": _describe(devices)[1]})
    shown = []
    target = SimpleNamespace(put=shown.append)
    for i in range(12):
        t = BASE + i * 33_333_000
        for stream, delay, origin in [(SOURCE, 87_000_000, 80_000), (FOLLOWER, DELAY, 9_000_000)]:
            follower = stream == FOLLOWER
            meta = {"driver_ts_ns": t + delay, "left_exposure_us": 1000}
            if follower and i == 6:
                del meta["left_exposure_us"]
            device_ts = None if follower and i == 7 else origin + i * 33_333
            packet = Packet(stream, i, t + delay + (15_000_000 if follower else 0),
                            b"video", "h264", device_ts=device_ts, trigger_id=i+1, meta=meta)
            timed = sync.observe(packet)
            if i >= 2:
                expected = None if follower and i in (6, 7) else t + (3_250_000 if follower else 0)
                assert timed.sync_ns == expected
            sync.preview(timed, target)
            writer.append(timed, phase="run")
        assert sync.source_times.get(i+1) == (t if i >= 2 else None)
    assert [p.seq for p in shown if p.stream == FOLLOWER] == list(range(12))
    writer.flush()
    report = sync.finalize(writer.root)
    writer.finish(errors=[], extra={"software_sync": report})
    assert report["status"] == "ready"
    timeline = list(Episode(writer.root).packets(FOLLOWER))
    assert len(timeline) == 12 and timeline[6].sync_ns is timeline[7].sync_ns is None
    assert timeline[8].sync_ns == BASE + 8 * 33_333_000 + 3_250_000


def test_pre_fit_window_delay_and_h264_prefix_without_callback():
    _, devices = make_devices()
    queue = SimpleNamespace(hold_nowait=lambda n: None, release_hold=lambda n: None)
    emitted = []
    conf = ReferenceConfig(alignment_delays_ms={"ego/stereo": 93.0})
    window = RecordingWindow(devices, conf, queue, lambda p, m: emitted.append(p), None)
    assert window.sw_streams[FOLLOWER]["delay_ms"] == window.source_delay_ms == 93
    assert window.sw_streams["umi2/rgb"]["delay_ms"] == 0
    window.submit(Packet(FOLLOWER, 0, BASE-33_333_333, b"IDR", "h264", trigger_id=125))
    window.submit(Packet(FOLLOWER, 1, BASE, b"P", "h264", trigger_id=126))
    window.submit(Packet(SOURCE, 0, BASE, b"IDR", "h264", trigger_id=1))
    report = window.finish()
    assert report["streams"][FOLLOWER]["primed_before_window"] == 1
    assert [p.seq for p in emitted if p.stream == FOLLOWER] == [1]


def test_dual_exposure_online_and_final_keep_pairing_with_long_usb_delay_tail(tmp_path):
    profile, devices = make_devices()
    sync = SyncService(devices, profile.software_sync)
    sync.configure(camera_reports(devices))
    specs = [s for d in devices for s in d.spec.streams]
    writer = EpisodeWriter(tmp_path / "native", write_payloads=False, streams=specs,
                           manifest={"streams": _describe(devices)[1]})
    n, period, follower_phase = 9060, 33_333_333, 3_000_000
    for stream, origin, slope, phase, seed in (
        (SOURCE, 9_000_000, 1000.09, 0, 319),
        (FOLLOWER, 48_000_000, 999.86, follower_phase, 419),
    ):
        rng = random.Random(seed)
        anchors = []
        online = []
        previous_receive_ns = BASE
        for i in range(n):
            exposure_ns = BASE + i * period + phase
            late_ns = rng.randint(6_000_000, 35_000_000) if (i + seed) % 11 < 5 else rng.randint(-40_000, 40_000)
            receive_ns = max(exposure_ns + DELAY + late_ns, previous_receive_ns + 1_000)
            previous_receive_ns = receive_ns
            device_us = origin + round(i * period / slope)
            anchors.append((device_us + 500, receive_ns - DELAY))
            packet = Packet(stream, i, receive_ns, b"video", "h264",
                            device_ts=device_us, trigger_id=i+1, meta={"left_exposure_us": 1000})
            timed = sync.observe(packet)
            writer.append(timed, phase="run")
            if i >= 90:
                assert timed.sync_ns is not None
                online.append((i, timed.sync_ns))
        assert not fit_clock(anchors[:1800], 5_000_000)["ready"]
        clock = sync.clocks[sync.owners[stream]]
        assert clock.model["algorithm"] == "lower_convex_hull"
        assert clock.model["samples"] <= clock.ONLINE_MAX_FIT_POINTS
        assert max(abs(stamp - (BASE + i * period + phase)) for i, stamp in online) < 450_000

    writer.flush()
    report = sync.finalize(writer.root)
    writer.finish(errors=report["errors"], extra={"software_sync": report})
    assert report["status"] == "ready", report["errors"]
    assert report["pairing_methods"][FOLLOWER] == "nearest_estimated_timestamp"
    for name, slope in (("ego", 1000.09), ("umi2_stereo", 999.86)):
        assert len(report["models"][name]) >= 2
        for model in report["models"][name]:
            assert model["ready"] and model["algorithm"] == "lower_convex_hull"
            assert model["ns_per_device_us"] == pytest.approx(slope, abs=0.15)
    for stream in (SOURCE, FOLLOWER):
        stamps = [json.loads(line)["sync_ns"]
                  for line in (writer.root / report["timelines"][stream]).read_text().splitlines()]
        assert max(abs(b - a - period) for a, b in zip(stamps, stamps[1:])) < 450_000
    paired = (writer.root / report["frames_path"]).read_text().splitlines()
    assert len(paired) == n
    for i, line in enumerate(paired):
        sample = json.loads(line)["samples"][FOLLOWER]
        assert sample["index"] == i
        assert abs(sample["delta_ns"] - follower_phase) < 450_000


N = 121
GAP = 57
PREFIX = 5  # Intentionally inside the first GOP, not an IDR boundary.


def frame_ns(i):
    return BASE + round(i * 1e9 / 30)


def phase_ns(i):
    # Independent free-running frame periods differing by 100 ppm, with
    # both end frames inside the reference window.
    return 200_000 - round(i * 1e9 / 30 * 100e-6)


def pattern(i, follower):
    import numpy as np
    rgb = np.empty((48, 64, 3), dtype=np.uint8)
    rgb[:, :32] = (200, 70, 50) if follower else (40, 110, 210)
    rgb[:, 32:] = (60, 180, 140)
    x = 8 * (i % 7)
    rgb[8:40, x:x+16] = (230, 225, 185)
    return rgb


def camera_packets(camera, follower):
    import av
    from test_ego import _sei_frame_with_imu

    encoder = av.CodecContext.create("libx264", "w")
    encoder.width, encoder.height, encoder.pix_fmt = 64, 48, "yuv420p"
    encoder.time_base = Fraction(1, 30)
    encoder.max_b_frames, encoder.thread_count = 0, 1
    encoder.options = {"preset": "ultrafast", "tune": "zerolatency", "g": "12",
                       "x264-params": "scenecut=0:repeat-headers=1:annexb=1"}
    origin_us, rate, exp = (45_000_000, 1.000120, 2000) if follower else (800_000, .999920, 1000)
    seq = 0
    for i in range(-PREFIX if follower else 0, N):
        if follower and i == GAP:
            continue
        trigger = i + 1 + (PREFIX if follower else 0)
        t = frame_ns(i) + (phase_ns(i) if follower else 0)
        start = origin_us + round((t-BASE) * rate / 1000 - exp/2)
        header = _sei_frame_with_imu(trigger, start_us=start, exposure_us=exp,
                                     gyro_samples=[(1, 2, 3, 25, start)])
        frame = av.VideoFrame.from_ndarray(pattern(i, follower), format="rgb24")
        frame.pts, frame.time_base = seq, Fraction(1, 30)
        coded, = encoder.encode(frame)
        payload = header.rsplit(b"\x00\x00\x01\x65", 1)[0] + bytes(coded)
        if follower and i == 0:
            assert not has_idr(payload)
        # A USB delivery spike should be rejected as an anchor, not as a frame.
        received = t + DELAY + (11_000_000 if follower and i == 31 else 0)
        raw = RawV4l2Frame(payload, seq, received, received, "monotonic", "end_of_frame", 0)
        yield camera._packet(raw)
        seq += 1
    assert not encoder.encode(None)


def all_packets(devices):
    from test_media import images
    source = next(d for d in devices if d.spec.sync == SYNC_SOURCE)
    follower = next(c for d in devices for c in getattr(d, "children", []) if c.name == "umi2_stereo")
    source.calibration, follower.calibration = snapshot("A"), snapshot("B")
    source.control, follower.control = FakeControl([]), FakeControl([])
    for device in devices:
        for child in getattr(device, "children", []):
            if isinstance(child, TactileCamera):
                child.calibration = SimpleNamespace(raw=child.name.encode(), metadata={
                    "side": child.expected_side, "device_type": "bevel"})
    packets = [*camera_packets(source, False), *camera_packets(follower, True)]
    jpeg = images("mjpeg", 2)[1]
    for device in devices:
        for stream in device.spec.streams:
            if stream.encoding == "h264":
                continue
            for seq, i in enumerate(range(-2, N+2)):
                t = frame_ns(i) + (500_000 if i < N//2 else -500_000)
                payload = jpeg if stream.encoding == "mjpeg" else b"STATE ST=1 PCT=50\r\n"
                packets.append(Packet(stream.name, seq, t, payload, stream.encoding,
                                      meta={"driver_ts_ns": t, "driver_ts_source": "start_of_exposure",
                                            "driver_ts_clock": "monotonic", "PCT": 50}))
    return sorted(packets, key=lambda p: p.host_ns)


def test_dual_exposure_reference_roundtrip_with_drift_gap_and_non_idr_start(tmp_path):
    av = pytest.importorskip("av")
    np = pytest.importorskip("numpy")
    pytest.importorskip("pyarrow")
    pytest.importorskip("yaml")
    profile, devices = make_devices(software_sync={"window_s": 2})
    reports = camera_reports(devices)
    sync = SyncService(devices, profile.software_sync)
    sync.configure(reports)
    packets = all_packets(devices)
    device_rows, streams = _describe(devices)
    native, root = tmp_path / "native", tmp_path / "take"
    writer = EpisodeWriter(native, write_payloads=False,
                           manifest={"devices": device_rows, "streams": streams, "device_reports": reports},
                           streams=[s for d in devices for s in d.spec.streams])
    for device in devices:
        writer.archive_calibrations(device.name, device.calibration_assets())
    sink = ReferenceSink(root, devices, writer.manifest, ReferenceConfig(hardware="software"),
                         native_root=native, raw_payloads=False, software_sync=profile.software_sync)
    sink.configure(reports)
    try:
        for packet in packets:
            timed = sync.observe(packet)
            writer.append(timed, phase="run")
            sink.submit(timed)
        writer.flush()
        report = sync.finalize(native)
    finally:
        result = sink.finish()
        manifest = writer.finish(errors=result["errors"], extra={"reference": result})
    assert result["status"] == "complete", result["errors"]
    assert report["status"] == "ready", report["errors"]
    assert report["pairing_methods"][FOLLOWER] == "nearest_estimated_timestamp"
    assert report["models"]["ego"][0]["ns_per_device_us"] == pytest.approx(1000/.999920, abs=.002)
    assert report["models"]["umi2_stereo"][0]["ns_per_device_us"] == pytest.approx(1000/1.000120, abs=.002)
    assert report["models"]["umi2_stereo"][0]["rejected_anchors"] == 1
    sink.publish({**manifest, "software_sync": report})
    assert {p.name for p in root.iterdir()} == {"gripper1", "gripper2"}
    assert len(list(root.rglob("*.mp4"))) == 8
    assert result["window"]["streams"][FOLLOWER]["primed_before_window"] == PREFIX
    assert result["window"]["streams"][FOLLOWER]["alignment_delay_ms"] == 112
    for number, serial in enumerate(("A", "B"), 1):
        directory = root / f"gripper{number}"
        camera = directory / "yctc"
        path = camera / f"gripper{number}_stereo.mp4"
        info = json.loads((camera / "meta.json").read_text())
        if number == 2:
            assert info["video"]["primed_frames"] == PREFIX
            assert info["video"]["bridged_frames"] > 0
        assert json.loads((camera / "calibration.json").read_text())["blob"]["serial_number"] == serial
        expected = [i for i in range(N) if number == 1 or i != GAP]
        with (camera / "frames.csv").open() as handle:
            rows = list(csv.DictReader(handle))
        assert [int(row["left_trigger_index"]) for row in rows] == [
            i + 1 + (PREFIX if number == 2 else 0) for i in expected]
        assert len((camera / "imu.csv").read_text().splitlines()) == len(expected) + 1
        assert len((camera / "imu_raw.csv").read_text().splitlines()) == len(expected) + 1
        with av.open(str(path)) as media:
            decoded = list(media.decode(video=0))
        assert len(decoded) == len(expected) and decoded[0].key_frame
        for frame, i in zip(decoded, expected):
            assert not frame.is_corrupt
            difference = frame.to_ndarray(format="rgb24").astype(float) - pattern(i, number == 2)
            assert np.abs(difference).mean() < 6, (number, i)
        assert len((directory / "grip.jsonl").read_text().splitlines()) == N
        for channel in ("rgb", "tactile_left", "tactile_right"):
            assert len((directory / channel / "frames.jsonl").read_text().splitlines()) == N
            if channel.startswith("tactile"):
                assert (directory / channel / "flash.bin").read_bytes() == f"umi{number}_{channel}".encode()
    table = json.loads((root / "gripper1/yctc/sync_rows.json").read_text())
    assert table["format"] == "collector-reference-sync/1" and table["index_space"] == "reference"
    assert len(table["frames"]) == N
    errors, deltas = [], []
    for i, row in enumerate(table["frames"]):
        assert row["camera_index"] == i and row["trigger_id"] == i+1
        assert abs(row["sync_ns"] - frame_ns(i)) < 2000
        assert set(row["samples"]) == set(streams) - {SOURCE}
        for name, item in row["samples"].items():
            if name == FOLLOWER and i == GAP:
                assert item is None
                continue
            assert item["index"] == i - int(name == FOLLOWER and i > GAP), (i, name, item)
            assert abs(item["delta_ns"]) <= 16_700_000
            if name == FOLLOWER:
                deltas.append(abs(item["delta_ns"]))
                errors.append(abs(item["delta_ns"] - phase_ns(i)))
    assert len(deltas) == N-1 and max(errors) < 2000
    print(f"stereo pairs={len(deltas)}/{N}, missing reference P{GAP+1}, "
          f"mean|delta|={sum(deltas)/len(deltas)/1e6:.6f} ms, max|delta|={max(deltas)/1e6:.6f} ms, "
          f"max estimation error={max(errors)} ns")


def test_session_stereo_gap_preserves_other_streams_through_the_last_frame(tmp_path, quiet_log):
    """A nonfatal integrity error must not discard the gripper look-ahead buffers."""
    for package in ("av", "numpy", "pyarrow", "yaml"):
        pytest.importorskip(package)
    profile, devices = make_devices()
    packets = all_packets(devices)
    reports = camera_reports(devices)
    source_started = threading.Event()
    finished = threading.Event()

    def replay(device):
        names = {s.name for s in device.spec.streams}
        pending = iter(p for p in packets if p.stream in names)
        stopped = threading.Event()

        def start():
            if SOURCE in names:
                source_started.set()
            return {}

        def read(timeout):
            if source_started.wait(timeout):
                packet = next(pending, None)
                if packet is not None:
                    return packet
                if stopped.wait(timeout):
                    raise EOFError()
            raise TimeoutError()

        device.prepare = lambda: reports[device.name]["prepare"]
        device.start = start
        device.read = read
        device.stop = lambda: stopped.set() or {}
        device.startup_report = lambda: {}

    for device in devices:
        replay(device)

    def notify(kind, data):
        if kind == "counts" and sum(data["counts"].values()) == len(packets):
            finished.set()

    root = tmp_path / "take"
    result = run_session(devices, root, duration_s=3, log=quiet_log, cancel=finished, notify=notify,
                         storage={"hardware": "software"}, software_sync=profile.software_sync)
    assert sum(result["counts"].values()) == len(packets)
    assert result["status"] == result["reference"]["status"] == "failed"
    assert any("umi2/stereo: trigger discontinuity" in err for err in result["errors"])
    assert result["software_sync"]["status"] == "ready"
    for number in (1, 2):
        assert len((root / f"gripper{number}/grip.jsonl").read_text().splitlines()) == N
    rows = json.loads((root / "gripper1/yctc/sync_rows.json").read_text())["frames"]
    assert len(rows) == N
    assert [(i, name) for i, row in enumerate(rows)
            for name, item in row["samples"].items() if item is None] == [(GAP, FOLLOWER)]
    # Follower H.264 stereo must emit software frames.jsonl alongside frames.csv for post-processing;
    # source stereo stays hardware_trigger (frames.csv only).
    assert not (root / "gripper1/yctc/frames.jsonl").exists()
    g2_jsonl = root / "gripper2/yctc/frames.jsonl"
    assert g2_jsonl.is_file()
    g2_rows = [json.loads(line) for line in g2_jsonl.read_text().splitlines() if line.strip()]
    assert len(g2_rows) == N - 1
    assert g2_rows[0]["frame_index"] == 0
    assert all(
        r["window_time_ns"] is not None
        and r["presentation_ns"] is not None
        and r["sync_ns"] is not None
        and r["reference_trigger_id"] is not None
        and r["left_exp_start_pts_us"] is not None
        for r in g2_rows
    )


def test_window_waits_for_late_follower_stereo_so_saved_mp4s_start_aligned():
    """If gripper2 stereo starts 10 frames after gripper1, trim/prime gripper1's first 10 frames."""
    _, devices = make_devices()
    queue = SimpleNamespace(hold_nowait=lambda n: None, release_hold=lambda n: None)
    emitted = []
    primed = []
    window = RecordingWindow(
        devices, ReferenceConfig(), queue,
        lambda p, m: emitted.append((p.stream, p.seq, p.trigger_id, m)),
        lambda p: primed.append((p.stream, p.seq, p.trigger_id)),
    )
    period = 33_333_333
    # Source sends 25 frames starting at BASE; follower starts 10 frames (333 ms) later.
    for i in range(25):
        t = BASE + i * period
        window.submit(Packet(SOURCE, i, t + DELAY, b"IDR" if i == 0 else b"P", "h264", trigger_id=i + 1))
        if i >= 10:
            # 8 ms phase difference after frame 10
            ft = t + 8_000_000
            window.submit(Packet(FOLLOWER, i - 10, ft + DELAY, b"IDR" if i == 10 else b"P", "h264", trigger_id=i - 9))
    report = window.finish()
    assert report["start_trigger"] == 11
    assert report["streams"][SOURCE]["excluded_before"] == 10
    assert report["streams"][SOURCE]["primed_before_window"] == 10
    assert report["streams"][SOURCE]["saved"] == 15
    assert report["streams"][FOLLOWER]["excluded_before"] == 0
    # Last follower frame at i=24 is +8 ms past window_end_ns, so 14 in-window + 1 excluded_after
    assert report["streams"][FOLLOWER]["saved"] == 14
    assert report["streams"][FOLLOWER]["excluded_after"] == 1
    assert len([x for x in primed if x[0] == SOURCE]) == 10
    follower_emitted = [x for x in emitted if x[0] == FOLLOWER]
    assert len(follower_emitted) == 14
    assert follower_emitted[0][3]["reference_trigger_id"] == 11
    assert abs(follower_emitted[0][3]["presentation_ns"] - 8_000_000) < 1_000_000


def test_default_pair_tolerance_is_20ms_for_antiphase_jitter(tmp_path):
    """Default 20 ms tolerance survives 180-deg anti-phase (16.67 ms) + real jitter without false gaps."""
    profile, devices = make_devices()
    assert "pair_tolerance_ms" not in profile.software_sync
    sync = SyncService(devices, profile.software_sync)
    assert sync.pair_tolerance_ns == 20_000_000
    sync.configure(camera_reports(devices))
    stream_specs = [s for d in devices for s in d.spec.streams]
    writer = EpisodeWriter(tmp_path / "raw", streams=stream_specs, manifest={"streams": _describe(devices)[1]})
    period = 33_333_333
    # Frame 0 starts +18.0 ms after source frame 0 (> old 16.7 ms limit, < 20 ms default):
    # with no earlier follower frame, it still pairs cleanly under the 20 ms tolerance.
    for i in range(15):
        t = BASE + i * period
        src_pkt = sync.observe(Packet(SOURCE, i, t + DELAY, b"v", "h264",
                                      device_ts=1_000_000 + i * 33_333, trigger_id=i + 1,
                                      meta={"left_exposure_us": 1000}))
        writer.append(src_pkt, phase="run")
        shift = 18_000_000 if i == 0 else 16_700_000
        ft = t + shift
        f_pkt = sync.observe(Packet(FOLLOWER, i, ft + DELAY, b"v", "h264",
                                    device_ts=2_000_000 + i * 33_333 + ((shift - 16_700_000) // 1000),
                                    trigger_id=i + 1, meta={"left_exposure_us": 1000}))
        writer.append(f_pkt, phase="run")
    writer.flush()
    report = sync.finalize(writer.root)
    assert report["status"] == "ready"
    rows = [json.loads(line) for line in (writer.root / "sync/frames.jsonl").read_text().splitlines() if line.strip()]
    assert [r["camera_index"] for r in rows if r["samples"].get(FOLLOWER) is None] == []
    assert rows[0]["samples"][FOLLOWER]["index"] == 0
    assert 17_000_000 < abs(rows[0]["samples"][FOLLOWER]["delta_ns"]) <= 20_000_000


def test_independent_ego_plus_two_umis_software_sync_end_to_end(tmp_path):
    """Independent Ego + 2 UMIs in software mode aligns all 3 free-running stereos."""
    external = {"type": "ego_yctc", "options": {"device": "external"}, "identity": {"serial": "EGO0"}}
    profile = profile_from_devices([unit("B"), unit("A")], source=external, sync_mode="software")
    devices = [registry.create(e.type, e.name, e.options) for e in profile.devices]
    by_name = {d.name: d for d in devices}
    assert validate_combination([d.spec for d in devices])["module_count"] == 2
    assert by_name["ego"].spec.streams[0].name == "ego/stereo"
    for uname in ("umi1", "umi2"):
        stereo = by_name[uname].children[0]
        assert stereo.trigger_mode == "internal" and stereo.spec.sync == SYNC_NONE
        assert stereo.spec.streams[0].pairing == PAIR_NONE

    sync = SyncService(devices, profile.software_sync)
    sync.configure(camera_reports(devices))
    assert sync.source == "ego"
    assert sync.roles["ego"]["kind"] == "exposure"
    assert sync.roles["umi1_stereo"]["kind"] == "exposure"
    assert sync.roles["umi2_stereo"]["kind"] == "exposure"
    assert len({sync.clocks["ego"], sync.clocks["umi1_stereo"], sync.clocks["umi2_stereo"]}) == 3

    stream_specs = [s for d in devices for s in d.spec.streams]
    writer = EpisodeWriter(tmp_path / "raw", streams=stream_specs, manifest={"streams": _describe(devices)[1]})
    period = 33_333_333
    for i in range(18):
        t = BASE + i * period
        ego_pkt = sync.observe(Packet("ego/stereo", i, t + DELAY, b"v", "h264",
                                      device_ts=1_000_000 + i * 33_333, trigger_id=i + 1,
                                      meta={"left_exposure_us": 1000}))
        u1_pkt = sync.observe(Packet("umi1/stereo", i, t + 4_000_000 + DELAY, b"v", "h264",
                                     device_ts=2_000_000 + i * 33_333, trigger_id=i + 1,
                                     meta={"left_exposure_us": 1000}))
        u2_pkt = sync.observe(Packet("umi2/stereo", i, t - 6_000_000 + DELAY, b"v", "h264",
                                     device_ts=3_000_000 + i * 33_333, trigger_id=i + 1,
                                     meta={"left_exposure_us": 1000}))
        for pkt in (ego_pkt, u1_pkt, u2_pkt):
            writer.append(pkt, phase="run")
    writer.flush()
    report = sync.finalize(writer.root)
    assert report["status"] == "ready"
    assert report["pairing_methods"]["umi1/stereo"] == "nearest_estimated_timestamp"
    assert report["pairing_methods"]["umi2/stereo"] == "nearest_estimated_timestamp"
    rows = [json.loads(line) for line in (writer.root / "sync/frames.jsonl").read_text().splitlines() if line.strip()]
    assert len(rows) == 18
    for row in rows:
        assert row["samples"]["umi1/stereo"] is not None
        assert row["samples"]["umi2/stereo"] is not None
        assert abs(row["samples"]["umi1/stereo"]["delta_ns"] - 4_000_000) < 500_000
        assert abs(row["samples"]["umi2/stereo"]["delta_ns"] + 6_000_000) < 500_000

    # Common window waits for BOTH follower stereos (umi1 starts at frame 4, umi2 starts at frame 8).
    emitted, primed = [], []
    queue = SimpleNamespace(hold_nowait=lambda n: None, release_hold=lambda n: None)
    window = RecordingWindow(
        devices, ReferenceConfig(), queue,
        lambda p, m: emitted.append((p.stream, p.seq, p.trigger_id, m)),
        lambda p: primed.append((p.stream, p.seq, p.trigger_id)),
    )
    assert set(window._required_sw_h264) == {"umi1/stereo", "umi2/stereo"}
    for i in range(22):
        t = BASE + i * period
        window.submit(Packet("ego/stereo", i, t + DELAY, b"IDR" if i == 0 else b"P", "h264", trigger_id=i + 1))
        if i >= 4:
            window.submit(Packet("umi1/stereo", i - 4, t + 4_000_000 + DELAY, b"IDR" if i == 4 else b"P", "h264", trigger_id=i - 3))
        if i >= 8:
            window.submit(Packet("umi2/stereo", i - 8, t + 6_000_000 + DELAY, b"IDR" if i == 8 else b"P", "h264", trigger_id=i - 7))
    wrep = window.finish()
    assert wrep["start_trigger"] == 9
    assert wrep["streams"]["ego/stereo"]["excluded_before"] == 8
    assert wrep["streams"]["umi1/stereo"]["excluded_before"] == 4
    assert wrep["streams"]["umi2/stereo"]["excluded_before"] == 0
    assert wrep["streams"]["ego/stereo"]["saved"] == 14
    assert wrep["streams"]["umi1/stereo"]["saved"] == 13
    assert wrep["streams"]["umi2/stereo"]["saved"] == 13


def test_window_reference_trigger_hysteresis_prevents_antiphase_pingpong():
    """Anti-phase (+/-2 ms around 16.67 ms midpoint) must not create false holes, while real drops still advance."""
    external = {"type": "ego_yctc", "options": {"device": "external"}, "identity": {"serial": "EGO0"}}
    profile = profile_from_devices([unit("A")], source=external, sync_mode="software")
    devices = [registry.create(e.type, e.name, e.options) for e in profile.devices]
    emitted = []
    queue = SimpleNamespace(hold_nowait=lambda n: None, release_hold=lambda n: None)
    window = RecordingWindow(
        devices, ReferenceConfig(), queue,
        lambda p, m: emitted.append((p.stream, p.seq, m)),
        lambda p: None,
    )
    period = 33_333_333
    # Follower oscillates across the 16.67 ms midpoint (15.5 ms <-> 18.2 ms)
    for i in range(40):
        t = BASE + i * period
        window.submit(Packet("ego/stereo", i, t + DELAY, b"IDR" if i == 0 else b"P", "h264", trigger_id=i + 1))
        if i == 25:
            # Simulate one genuine dropped follower frame at i=25
            continue
        jitter_ns = 18_200_000 if (i % 4 in (2, 3)) else 15_500_000
        window.submit(Packet("umi1/stereo", i, t + jitter_ns + DELAY, b"IDR" if i == 0 else b"P", "h264", trigger_id=i + 1))
    window.finish()
    refs = [m["reference_trigger_id"] for s, _seq, m in emitted if s == "umi1/stereo"]
    # Before the real drop at i=25, reference_trigger_id must be strictly consecutive 1..25 (zero holes, zero dupes)
    assert refs[:25] == list(range(1, 26))
    # After the genuine drop at i=25, it advances cleanly past 26 and remains strictly consecutive with zero ping-pong
    assert refs[25] >= 27
    assert refs[25:] == list(range(refs[25], refs[25] + len(refs) - 25))
