"""Glove plugin on simulated firmware: no hardware."""
import pytest

from collector.apps import cli
from collector.core.inspect import inspect_episode
from collector.core.packet import CaptureError
from collector.core.profile import CombinationError, validate_combination
from collector.core.recorder import data_path, load_index, load_manifest, read_payload
from conftest import raw_session as run_session
from collector.devices.glove import protocol as P
from collector.devices.glove.device import Glove
from collector.devices.glove.simfw import SimGloveTransport
from collector.devices.glove.timing import clock_report, unwrap
from collector.devices.sim import SimModule, SimSource


def glove(name="left", **faults):
    options = {k: faults.pop(k) for k in ("fail_on_device_gaps", "settle_s") if k in faults}
    side = None if "version" in faults else ("right" if "right" in name else "left")
    return Glove(name, side=side, probe_s=0.6, ping_interval_s=0.1,
                 **{"settle_s": 0.1, **options},
                 transport=SimGloveTransport(side=side or "left", **faults))


def record(tmp_path, fast, log, *devices, seconds=1.0):
    manifest = run_session(list(devices), tmp_path / "ep", duration_s=seconds, settings=fast, log=log)
    return manifest, tmp_path / "ep"


def failed(report):
    return [c["check"] for c in report["checks"] if c["result"] == "FAIL"]


# ---- protocol -----------------------------------------------------------
def test_pressure_round_trip_with_and_without_range_mask():
    values = [(7 * i) & 0xFFF for i in range(256)]
    assert P.unpack_pressure(P.pack_pressure(values)) == (values, None)
    packed = P.pack_pressure(values, 0x8001)
    assert len(packed) == 386 and P.unpack_pressure(packed) == (values, 0x8001)
    with pytest.raises(ValueError):
        P.unpack_pressure(bytes(240))            # a fingertip payload


def test_ping_reply_and_version_helpers():
    ack = P.parse_ping_ack(P.ping_ack_payload(9, 123456789012, 0xFFFFFFF0, 5))
    assert (ack.seq, ack.t1_us, ack.t2_us, ack.t3_us) == (9, 123456789012, 0xFFFFFFF0, 5)
    assert P.parse_ping_ack(bytes(17)) is None
    assert P.side_from_version((2, 0, 61)) == "left" and P.side_from_version((1, 2, 162)) == "right"
    assert P.is_fingertip_version((0, 0, 151)) and not P.is_fingertip_version((2, 0, 61))
    assert P.sequence_bits((1, 2, 101)) == 15 and P.sequence_bits((1, 2, 131)) == 16
    assert P.sequence_bits((2, 0, 61)) == 16


def test_unwrap_handles_the_32_bit_wrap():
    assert unwrap([0xFFFFFF00, 0xFFFFFFF0, 0x10, 0x30]) == [
        0xFFFFFF00, 0xFFFFFFF0, 0x100000010, 0x100000030]


# ---- recording ----------------------------------------------------------
def test_two_gloves_record_and_pass_inspection_and_clock_report(tmp_path, fast, quiet_log):
    manifest, out = record(tmp_path, fast, quiet_log, glove("left"),
                           glove("right", drift_ppm=-9000.0), seconds=3.2)
    assert manifest["status"] == "complete", manifest["errors"]
    assert manifest["combination"] == {"has_source": False, "source_type": None,
                                       "module_type": "glove", "module_count": 2}
    assert inspect_episode(out)["passed"], failed(inspect_episode(out))
    for name, drift in (("left", 12000.0), ("right", -9000.0)):
        report = clock_report(out, name)
        assert report["passed"], failed(report)
        clock = report["summary"]["clock"]
        assert clock["drift_ppm"] == pytest.approx(drift, abs=400)
        assert abs(clock["residual_ms"]["max"]) < 1.0
        assert report["summary"]["pressure"]["interval_us"]["median"] == P.PRESSURE_PERIOD_US
        assert report["summary"]["imu"]["interval_us"]["median"] == P.IMU_PERIOD_US


def test_frames_are_stored_byte_exact_with_untouched_timestamps(tmp_path, fast, quiet_log):
    transport = SimGloveTransport()
    device = Glove("left", side="left", probe_s=0.6, ping_interval_s=0.1, settle_s=0.1,
                   transport=transport)
    manifest, out = record(tmp_path, fast, quiet_log, device, seconds=0.6)
    rows = load_index(out, "left/pressure")
    with data_path(out, "left/pressure").open("rb") as handle:
        raw = read_payload(handle, rows[0])
    frame = P.FrameParser().feed(raw)[0]
    assert frame.raw == raw and frame.kind == P.TYPE_PRESSURE and len(frame.payload) == 386
    # device time and receive time are stored as they came: nothing is added
    assert rows[0]["device_ts"] == frame.timestamp_us
    assert rows[0]["device_clock"] == "stm32_us" and rows[0]["trigger_id"] is None
    assert rows[0]["meta"]["range_mask"] == 0x0005
    imu = load_index(out, "left/imu")
    assert imu[0]["meta"]["valid_mask"] == 0xFFFF
    kinds = {row["meta"]["kind"] for row in load_index(out, "left/aux")}
    assert kinds == {"ping_ack"}


def test_the_100_ms_is_only_a_note_in_the_manifest(tmp_path, fast, quiet_log):
    manifest, out = record(tmp_path, fast, quiet_log, glove("left"), seconds=0.5)
    note = manifest["compensation"]["left"]
    assert note["legacy_pressure_receive_delay_us"] == 100000 and note["applied"] is False
    rows = load_index(out, "left/pressure")
    host = [row["host_ns"] for row in rows]
    assert manifest["started_monotonic_ns"] <= host[0] and host[-1] <= manifest["finished_monotonic_ns"]


def test_stale_frames_from_the_send_queue_are_discarded_and_counted(tmp_path, fast, quiet_log):
    manifest, out = record(tmp_path, fast, quiet_log, glove("left", stale_frames=3), seconds=0.6)
    assert manifest["status"] == "complete", manifest["errors"]
    startup = manifest["device_reports"]["left"]["startup"]
    assert startup["discarded_at_start"] >= 3
    stamps = unwrap([row["device_ts"] for row in load_index(out, "left/pressure")])
    assert all(0 < b - a < 20000 for a, b in zip(stamps, stamps[1:]))


def test_frame_dropped_inside_the_glove_shows_only_in_the_timestamps(tmp_path, fast, quiet_log):
    manifest, out = record(tmp_path, fast, quiet_log, glove("left", drop_pressure_at=30))
    assert manifest["status"] == "failed"
    assert any("about 1 frame(s) were not sent by the glove" in e for e in manifest["errors"])
    startup = manifest["device_reports"]["left"]["startup"]
    assert startup["device_gaps"] == {"pressure": 1, "imu": 0}
    assert startup["frames_missing_in_device_gaps"]["pressure"] == 1
    assert startup["wire_sequence_gaps"] == 0        # the counter does not show it
    assert "pressure: no frame missing (every interval within 1.5 periods of 16667 us)" in \
        failed(clock_report(out, "left"))


def test_device_gaps_can_be_recorded_without_failing(tmp_path, fast, quiet_log):
    manifest, _ = record(tmp_path, fast, quiet_log,
                         glove("left", drop_imu_at=20, fail_on_device_gaps=False))
    assert manifest["status"] == "complete", manifest["errors"]
    assert manifest["device_reports"]["left"]["startup"]["device_gaps"]["imu"] == 1


def test_frame_lost_on_the_wire_is_a_counter_gap(tmp_path, fast, quiet_log):
    manifest, _ = record(tmp_path, fast, quiet_log, glove("left", lose_wire_frame=40))
    assert manifest["status"] == "failed"
    assert any("wire sequence gap" in e for e in manifest["errors"])
    assert manifest["device_reports"]["left"]["startup"]["wire_sequence_gaps"] == 1


def test_corrupted_frame_is_reported(tmp_path, fast, quiet_log):
    manifest, _ = record(tmp_path, fast, quiet_log, glove("left", corrupt_at_frame=40))
    assert manifest["status"] == "failed"
    assert any("CRC failures" in e for e in manifest["errors"])


def test_glove_that_goes_silent_fails_the_recording(tmp_path, fast, quiet_log):
    manifest, _ = record(tmp_path, fast, quiet_log, glove("left", mute_after_s=0.5), seconds=3.0)
    assert manifest["status"] == "failed"
    assert any("no data for" in e for e in manifest["errors"])


def test_device_clock_wrap_during_recording(tmp_path, fast, quiet_log):
    manifest, out = record(tmp_path, fast, quiet_log,
                           glove("left", boot_us=0xFFFFFFFF - 400_000), seconds=1.2)
    assert manifest["status"] == "complete", manifest["errors"]
    raw = [row["device_ts"] for row in load_index(out, "left/pressure")]
    assert max(raw) > 0xFFF00000 and min(raw) < 0x00100000     # it really wrapped
    report = clock_report(out, "left")
    assert report["passed"], failed(report)
    assert report["summary"]["clock"]["drift_ppm"] == pytest.approx(12000, abs=1500)


def test_invalid_imu_sensors_are_counted_not_dropped(tmp_path, fast, quiet_log):
    manifest, out = record(tmp_path, fast, quiet_log, glove("left", imu_invalid_mask=0x0008),
                           seconds=0.5)
    assert manifest["status"] == "complete"
    rows = load_index(out, "left/imu")
    assert rows and all(row["meta"]["valid_mask"] == 0xFFF7 for row in rows)
    assert manifest["device_reports"]["left"]["startup"]["imu_frames_with_invalid_sensors"] == len(rows)


def test_without_ping_replies_the_clock_cannot_be_mapped(tmp_path, fast, quiet_log):
    # aux then carries nothing, so the recording itself also reports the silence
    device = glove("left", answer_ping=False)
    device.prepare()
    assert device._identity["ping_supported"] is False and device._identity["firmware"] == "2.0.61"
    device.stop()


def test_384_byte_pressure_frames_are_accepted(tmp_path, fast, quiet_log):
    manifest, out = record(tmp_path, fast, quiet_log,
                           glove("left", range_mask=False, version=(1, 2, 161)), seconds=0.5)
    assert manifest["status"] == "complete", manifest["errors"]
    assert manifest["device_reports"]["left"]["prepare"]["firmware"] == "1.2.161"
    assert manifest["device_reports"]["left"]["startup"]["pressure_payload_sizes"].keys() == {"384"}
    assert "range_mask" not in load_index(out, "left/pressure")[0]["meta"]


# ---- identification -----------------------------------------------------
def test_a_fingertip_on_the_port_is_refused():
    device = glove("left", version=(0, 0, 151))
    with pytest.raises(CaptureError, match="fingertip sleeve, not a glove"):
        device.prepare()
    device.stop()


def test_wrong_hand_is_refused():
    device = Glove("left", side="left", probe_s=0.6, transport=SimGloveTransport(side="right"))
    with pytest.raises(CaptureError, match="configured as left but firmware 2.0.62 reports right"):
        device.prepare()
    device.stop()


def test_nothing_on_the_port_is_reported():
    class Dead(SimGloveTransport):
        def read(self, max_bytes, timeout):
            return b""
    device = Glove("left", probe_s=0.3, transport=Dead())
    with pytest.raises(CaptureError, match="nothing received"):
        device.prepare()
    device.stop()


def test_legacy_firmware_bytes_without_valid_frames_are_explained():
    class Legacy(SimGloveTransport):
        def read(self, max_bytes, timeout):
            return b"\xA5\x5A" + bytes(40)
    device = Glove("left", probe_s=0.3, transport=Legacy())
    with pytest.raises(CaptureError, match="older than 1.2.10"):
        device.prepare()
    device.stop()


def test_combination_rules():
    make = lambda name: glove(name)
    validate_combination([make("left").spec])
    validate_combination([make("left").spec, make("right").spec])
    validate_combination([SimSource().spec, make("left").spec, make("right").spec])
    with pytest.raises(CombinationError, match="at most 2 glove"):
        validate_combination([make("a").spec, make("b").spec, make("c").spec])
    with pytest.raises(CombinationError, match="mixed module types"):
        validate_combination([SimSource().spec, make("left").spec, SimModule("x").spec])


def test_ego_plus_glove_records_without_pairing(tmp_path, fast, quiet_log):
    manifest, out = record(tmp_path, fast, quiet_log, SimSource(hz=50), glove("left"), seconds=0.8)
    assert manifest["status"] == "complete", manifest["errors"]
    assert manifest["streams"]["left/pressure"]["pairing"] == "none"
    assert manifest["streams"]["left/pressure"]["silent_without_pulses"] is False
    assert load_index(out, "ego/stereo") and load_index(out, "left/pressure")


def test_cli_clock(tmp_path, capsys):
    out = tmp_path / "ep"
    assert cli.main(["record", "--profile", "profiles/sim_gloves.json",
                     "--seconds", "1.5", "--output", str(out)]) == 0
    assert cli.main(["clock", str(out)]) == 0
    assert cli.main(["clock", str(out), "--window-seconds", "2"]) == 0
    text = capsys.readouterr().out
    assert "drift_ppm" in text and "FAIL" not in text
    assert {d["type"] for d in load_manifest(out)["devices"]} == {"glove"}
    assert cli.main(["clock", str(out), "--device", "nobody"]) == 1


@pytest.mark.parametrize("stream,field", [("pressure", "device_ts"), ("imu", "device_ts"),
                                          ("aux", "t1_us"), ("aux", "t2_us")])
def test_clock_report_detects_index_timestamp_compensation(tmp_path, fast, quiet_log, stream, field):
    import json
    manifest, out = record(tmp_path, fast, quiet_log, glove("left"), seconds=0.6)
    assert manifest["status"] == "complete"
    path = out / "streams" / "left" / stream / "index.jsonl"
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    for row in rows:
        target = row if field == "device_ts" else row["meta"]
        if field in target:
            target[field] += 100000
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))
    report = clock_report(out, "left")
    assert not report["passed"]
    assert f"{stream}: index timestamps and metadata equal raw wire frames" in failed(report)


def test_current_right_glove_firmware_records_without_range_mask(tmp_path, fast, quiet_log):
    manifest, out = record(tmp_path, fast, quiet_log,
                           glove("right", version=(1, 2, 212), range_mask=False), seconds=0.6)
    assert manifest["status"] == "complete", manifest["errors"]
    assert clock_report(out, "right")["passed"]
    assert manifest["device_reports"]["right"]["prepare"]["firmware"] == "1.2.212"



def test_host_receive_timestamp_is_not_compensated(monkeypatch):
    import time
    device = glove("left", settle_s=0)
    device.prepare()
    try:
        device.start()
        received_ns = 1234567890123456
        monkeypatch.setattr("collector.devices.glove.device.host_time_ns", lambda: received_ns)
        packet = device.read(0.1)
        assert packet.host_ns == received_ns
        assert packet.device_ts == P.parse_frame(packet.payload).timestamp_us
    finally:
        device.stop()



def test_changing_clock_drift_requires_shorter_fit_windows(tmp_path, fast, quiet_log):
    manifest, out = record(tmp_path, fast, quiet_log,
                           glove("left", drift_ppm=0, drift_rate_ppm_per_s=16000), seconds=3.2)
    assert manifest["status"] == "complete", manifest["errors"]
    full = clock_report(out, "left")
    assert not full["passed"]
    assert full["summary"]["clock_model"] == "linear"
    windowed = clock_report(out, "left", window_s=1.2)
    assert windowed["passed"], failed(windowed)
    assert windowed["summary"]["clock_model"] == "piecewise_linear"
    segments = windowed["summary"]["clock_segments"]
    assert len(segments) >= 3
    assert segments[-1]["drift_ppm"] > segments[0]["drift_ppm"] + 20000


def test_clock_window_needs_enough_measurements(tmp_path, fast, quiet_log):
    _, out = record(tmp_path, fast, quiet_log, glove("left"), seconds=0.6)
    report = clock_report(out, "left", window_s=0.05)
    assert not report["passed"]
    assert any("at least 3 ping replies" in check for check in failed(report))
    with pytest.raises(ValueError, match="positive"):
        clock_report(out, "left", window_s=0)


def test_clock_merges_short_tail_and_cli_uses_clock_options(tmp_path, fast, quiet_log, capsys):
    from collector.apps import cli
    _, out = record(tmp_path, fast, quiet_log, glove("left"), seconds=0.7)
    rows = [r for r in load_index(out, "left/aux") if r["meta"].get("kind") == "ping_ack"]
    middle = [(r["meta"]["t1_us"] + r["host_ns"] / 1000) / 2 for r in rows]
    window = ((middle[-3] + middle[-2]) / 2 - middle[0]) / 1e6
    report = clock_report(out, "left", window_s=window)
    assert report["passed"], failed(report)
    segments = report["summary"]["clock_segments"]
    assert len(segments) == 1
    assert segments[0]["samples"] == len(rows)
    assert segments[0]["last_ping"] == rows[-1]["meta"]["ping_seq"]
    assert segments[0]["span_s"] > window
    assert cli.main(["clock", str(out)]) == 0
    assert cli.main(["clock", str(out), "--window-seconds", str(window)]) == 0
    assert "piecewise_linear" in capsys.readouterr().out


def test_single_frame_pressure_jitter_compensated_on_next_frame_does_not_fail():
    """Reproduce real incident: 25.133 ms interval followed by 8.223 ms (sum 33.356 ms ~= 2 periods)
    is single-frame scheduling jitter, not a dropped frame."""
    device = glove("right", settle_s=0)
    payload = P.pack_pressure([100] * 256, 0x0005)
    # Timestamps: 0 -> 16667 -> +25133 (41800) -> +8223 (50023) -> +16667 (66690)
    timestamps = [1_000_000, 1_016_667, 1_041_800, 1_050_023, 1_066_690]
    packets = []
    for seq, ts in enumerate(timestamps, start=1):
        raw = P.make_frame(P.TYPE_PRESSURE, seq, ts, payload, version=(2, 0, 62))
        frame = P.parse_frame(raw)
        packets.append(device._packet(frame, ts * 1000))
    assert all("integrity_warnings" not in p.meta for p in packets)
    report = device.startup_report()
    assert report["device_gaps"] == {"pressure": 0, "imu": 0}
    assert report["device_jitter"] == {"pressure": 1, "imu": 0}
    assert report["frames_missing_in_device_gaps"] == {"pressure": 0, "imu": 0}


def _pressure_packets(device, intervals):
    ts = 535_788_467
    payload = P.pack_pressure([100] * 256, 0x0005)
    packets = []
    for seq, delta in enumerate([0, *intervals]):
        ts += delta
        raw = P.make_frame(P.TYPE_PRESSURE, seq, ts, payload, version=(1, 2, 201))
        packets.append(device._packet(P.parse_frame(raw), ts * 1000))
    return packets


def test_two_late_pressure_scans_catch_up_before_the_window_ends():
    device = glove(settle_s=0)
    packets = _pressure_packets(device, [26_522, 23_399, 15_191, 14_319, 7_261, 13_306])
    assert all("integrity_warnings" not in packet.meta for packet in packets)
    assert packets[5].meta["jitter_compensated_us"] == 26_522
    report = device.stop()
    assert report["device_gaps"] == {"pressure": 0, "imu": 0}
    assert report["device_jitter"] == {"pressure": 1, "imu": 0}


@pytest.mark.parametrize("start", [[33_334], [26_522, 23_399]])
def test_unrecovered_pressure_gap_fails_at_interval_30(start):
    device = glove(settle_s=0)
    packets = _pressure_packets(device, start + [16_667] * (30 - len(start)))
    assert all("integrity_warnings" not in p.meta for p in packets[:-1])
    assert packets[-1].meta["missing_before"] == 1
    assert "about 1 frame(s)" in packets[-1].meta["integrity_warnings"][0]
    report = device.stop()
    assert report["device_gaps"] == {"pressure": 1, "imu": 0}
    assert report["frames_missing_in_device_gaps"] == {"pressure": 1, "imu": 0}


def test_pressure_gap_can_recover_on_the_last_interval():
    device = glove(settle_s=0)
    packets = _pressure_packets(device, [33_334] + [16_667] * 28 + [8_333])
    assert all("integrity_warnings" not in p.meta for p in packets)
    assert packets[-1].meta["jitter_compensated_us"] == 33_334
    assert device.stop()["device_gaps"]["pressure"] == 0


def test_large_pressure_gap_still_fails_on_the_first_frame_after_the_gap():
    device = glove(settle_s=0)
    packet = _pressure_packets(device, [50_001])[-1]
    assert packet.meta["missing_before"] == 2
    assert "integrity_warnings" in packet.meta
    assert device.stop()["device_gaps"]["pressure"] == 1


def test_imu_keeps_its_shorter_gap_tolerance():
    device = glove(settle_s=0)
    payload = b"\xff\xff" + bytes(P.IMU_PAYLOAD - 2)
    for seq, ts in enumerate([0, 26_522, 49_921]):
        raw = P.make_frame(P.TYPE_IMU, seq, ts, payload, version=(1, 2, 201))
        packet = device._packet(P.parse_frame(raw), ts * 1000)
    assert packet.meta["missing_before"] == 1
    assert "integrity_warnings" in packet.meta
    assert device.stop()["device_gaps"] == {"pressure": 0, "imu": 1}


@pytest.mark.parametrize("strict", [True, False])
def test_stop_settles_pending_pressure_gap_once(tmp_path, fast, quiet_log, strict):
    device = glove(drop_pressure_at=20, mute_after_s=0.43, fail_on_device_gaps=strict)
    manifest, out = record(tmp_path, fast, quiet_log, device, seconds=0.5)
    assert manifest["status"] == ("failed" if strict else "complete")
    assert any("still unrecovered at stop" in e for e in manifest["errors"]) == strict
    report = manifest["device_reports"]["left"]["stop"]
    assert report["device_gaps"]["pressure"] == 1
    assert report["frames_missing_in_device_gaps"]["pressure"] == 1
    assert device.stop() == report
    assert any(msg.startswith("pressure: no frame missing") for msg in failed(clock_report(out, "left")))


def test_pressure_catchup_also_passes_offline_clock_check(tmp_path, fast, quiet_log):
    class LateScans(SimGloveTransport):
        def _data_frame(self, kind, at_us):
            # Cumulative offsets from the H618 002.pending pressure timestamps.
            shifts = (9_855, 16_587, 15_111, 12_763, 3_357, -4)
            i = self._counts[kind] - 18
            if kind == P.TYPE_PRESSURE and 0 <= i < len(shifts):
                at_us += shifts[i]
            super()._data_frame(kind, at_us)

    device = Glove("left", transport=LateScans(), settle_s=0.1, ping_interval_s=0.1)
    fast.fail_fast_on_gap = True
    manifest, out = record(tmp_path, fast, quiet_log, device, seconds=0.6)
    assert manifest["status"] == "complete", manifest["errors"]
    report = clock_report(out, "left")
    assert report["passed"], failed(report)
    assert report["summary"]["pressure"]["jitter_events"] == 1


def test_two_frame_pressure_jitter_compensated_within_three_periods_does_not_fail():
    """Reproduce real incident (take 020, seq 55913): 29.450 ms + 14.949 ms + 5.608 ms = 50.007 ms
    equals 3 nominal 60 Hz periods within 7 us; no frame was dropped."""
    device = glove("left", settle_s=0)
    payload = P.pack_pressure([100] * 256, 0x0005)
    timestamps = [
        2_503_103_342,
        2_503_120_000,  # +16.658 ms
        2_503_149_450,  # +29.450 ms (late)
        2_503_164_399,  # +14.949 ms (partial catch-up)
        2_503_170_007,  # + 5.608 ms (full catch-up: 3-frame sum 50.007 ms)
        2_503_186_675,  # +16.668 ms
    ]
    packets = []
    for seq, ts in enumerate(timestamps, start=1):
        raw = P.make_frame(P.TYPE_PRESSURE, seq, ts, payload, version=(2, 0, 62))
        frame = P.parse_frame(raw)
        packets.append(device._packet(frame, ts * 1000))
    assert all("integrity_warnings" not in p.meta for p in packets)
    report = device.startup_report()
    assert report["device_gaps"] == {"pressure": 0, "imu": 0}
    assert report["device_jitter"] == {"pressure": 1, "imu": 0}
    assert report["frames_missing_in_device_gaps"] == {"pressure": 0, "imu": 0}


def test_unrecovered_multi_frame_pressure_gap_still_fails():
    """29.450 ms + 14.949 ms followed by steady 16.668 ms frames never catches up within 30 frames and must fail."""
    device = glove("left", settle_s=0)
    payload = P.pack_pressure([100] * 256, 0x0005)
    timestamps = [
        2_503_103_342,
        2_503_120_000,
        2_503_149_450,  # +29.450 ms
        2_503_164_399,  # +14.949 ms (partial recovery, still +0.66T behind)
    ]
    for _ in range(30):
        timestamps.append(timestamps[-1] + 16_668)
    packets = []
    for seq, ts in enumerate(timestamps, start=1):
        raw = P.make_frame(P.TYPE_PRESSURE, seq, ts, payload, version=(2, 0, 62))
        frame = P.parse_frame(raw)
        packets.append(device._packet(frame, ts * 1000))
    assert any("integrity_warnings" in p.meta for p in packets)
    report = device.startup_report()
    assert report["device_gaps"] == {"pressure": 1, "imu": 0}
    assert report["device_jitter"] == {"pressure": 0, "imu": 0}
    assert report["frames_missing_in_device_gaps"] == {"pressure": 1, "imu": 0}


def test_gradual_12_frame_pressure_jitter_catchup_does_not_fail():
    """Reproduce H618 take 003: +26.700 ms late frame, +16.823 ms next frame, then gradual recovery
    saving ~10.3 ms over the next 10 frames (0 frames lost) must be classified as jitter, not a gap."""
    device = glove("right", settle_s=0)
    payload = P.pack_pressure([100] * 256, 0x0005)
    ts = 10_000_000
    timestamps = [ts]
    # Warm up normal period (~16,678 us)
    for _ in range(20):
        ts += 16_678
        timestamps.append(ts)
    # 26.700 ms jitter, followed by 16.823 ms, then 10 frames gradually recovering 10.3 ms (~1,030 us/frame)
    ts += 26_700
    timestamps.append(ts)
    ts += 16_823
    timestamps.append(ts)
    for _ in range(10):
        ts += 15_648
        timestamps.append(ts)
    for _ in range(5):
        ts += 16_678
        timestamps.append(ts)

    packets = []
    for seq, t in enumerate(timestamps, start=1):
        raw = P.make_frame(P.TYPE_PRESSURE, seq, t, payload, version=(1, 2, 202))
        packets.append(device._packet(P.parse_frame(raw), t * 1000))
    assert all("integrity_warnings" not in p.meta for p in packets)
    report = device.startup_report()
    assert report["device_gaps"] == {"pressure": 0, "imu": 0}
    assert report["device_jitter"] == {"pressure": 1, "imu": 0}
    assert report["frames_missing_in_device_gaps"] == {"pressure": 0, "imu": 0}


def test_gradual_jitter_catchup_with_rc_oscillator_drift_does_not_fail():
    """A glove whose RC oscillator runs +2% slow (17,000 us/frame) must still classify a 20-frame
    gradual jitter recovery as jitter rather than falsely failing due to nominal-period drift."""
    device = glove("left", settle_s=0)
    payload = P.pack_pressure([100] * 256, 0x0005)
    actual_period = 17_000  # +2% slower than 16,667 us nominal
    ts = 50_000_000
    timestamps = [ts]
    for _ in range(40):
        ts += actual_period
        timestamps.append(ts)
    # +27.000 ms (+10.000 ms late), then recover 10.000 ms over 20 frames (-500 us/frame)
    ts += actual_period + 10_000
    timestamps.append(ts)
    for _ in range(20):
        ts += actual_period - 500
        timestamps.append(ts)
    for _ in range(5):
        ts += actual_period
        timestamps.append(ts)

    packets = []
    for seq, t in enumerate(timestamps, start=1):
        raw = P.make_frame(P.TYPE_PRESSURE, seq, t, payload, version=(1, 2, 201))
        packets.append(device._packet(P.parse_frame(raw), t * 1000))
    assert all("integrity_warnings" not in p.meta for p in packets)
    report = device.startup_report()
    assert report["device_gaps"] == {"pressure": 0, "imu": 0}
    assert report["device_jitter"] == {"pressure": 1, "imu": 0}
    assert report["frames_missing_in_device_gaps"] == {"pressure": 0, "imu": 0}
