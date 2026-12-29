"""Fingertip protocol, device, pairing and fault injection (simulated firmware)."""
import json
import struct

import pytest

from collector.apps import cli
from collector.core.inspect import inspect_episode
from collector.core.packet import CaptureError
from collector.core.recorder import data_path, load_index, load_manifest
from conftest import raw_session as run_session
from collector.devices import sim
from collector.devices.fingertip import protocol as P
from collector.devices.fingertip.device import Fingertip
from collector.devices.fingertip.pairing import pair_episode
from collector.devices.fingertip.simfw import SimFingertipTransport
from collector.devices.sim import SimSource


# ---- protocol (A6) -------------------------------------------------------

def test_crc_matches_reference_vector():
    assert P.crc16(b"123456789") == 0x29B1        # CRC-16/CCITT-FALSE check value


def test_frame_round_trip_and_fields():
    payload = P.pack_12bit(list(range(160)))
    raw = P.make_frame(P.TYPE_PRESSURE, 3, 4, payload, version=(1, 2, 61))
    frame = P.parse_frame(raw)
    assert frame.version_text == "1.2.61" and frame.kind == 3
    assert frame.seq_raw == 3 and frame.timestamp_us == 4 and frame.raw == raw
    assert P.unpack_12bit(frame.payload) == list(range(160))
    edge = [0, 1, 4094, 4095] + list(range(4, 160))
    assert P.unpack_12bit(P.pack_12bit(edge)) == edge


def test_parser_handles_split_frames_garbage_and_counts_what_it_drops():
    one = P.make_frame(P.TYPE_IMU, 1, 10, bytes(10))
    two = P.make_frame(P.TYPE_IMU, 2, 20, bytes(10))
    parser = P.FrameParser()
    assert parser.feed(one[:9]) == []
    assert [f.seq_raw for f in parser.feed(one[9:] + b"\x00\x11\x22" + two)] == [1, 2]
    assert parser.skipped_bytes == 3 and parser.crc_errors == 0
    # A corrupted frame is rejected, counted, and the next frame still parses.
    bad = bytearray(one)
    bad[16] ^= 0xFF
    parser = P.FrameParser()
    assert [f.seq_raw for f in parser.feed(bytes(bad) + two)] == [2]
    assert parser.crc_errors == 1 and parser.skipped_bytes == len(one)
    # Frames stuck together.
    assert len(P.FrameParser().feed(one + two + one)) == 3


@pytest.mark.parametrize("index", [0, 1, 5, 6, 13, 14, 25])
def test_any_corrupted_byte_rejects_the_frame(index):
    raw = bytearray(P.make_frame(P.TYPE_IMU, 1, 10, bytes(10)))
    raw[index] ^= 0xFF
    assert P.FrameParser().feed(bytes(raw)) == []


def test_pulse_payload_and_side():
    assert P.parse_pulse(P.pulse_payload(7, 123456, 33334)) == P.Pulse(7, 123456, 33334)
    assert P.parse_pulse(struct.pack("<II", 7, 9)) == P.Pulse(7, 9, None)
    assert P.parse_pulse(b"\x00" * 5) is None
    assert P.side_from_version((0, 0, 151)) == "left"
    assert P.side_from_version((0, 0, 152)) == "right"
    assert P.side_from_version((0, 0, 3)) is None


# ---- device --------------------------------------------------------------

def fingertip(name="left", **faults):
    side = faults.pop("side", "left")
    return Fingertip(name, side=side, probe_s=0.3,
                     transport=SimFingertipTransport(side=side, **faults))


def test_prepare_identifies_firmware_and_side():
    device = fingertip()
    report = device.prepare()
    assert report["firmware"] == "0.0.151" and report["side"] == "left"
    assert report["side_source"] == "firmware"
    device.stop()


def test_prepare_fails_without_ping_reply_or_on_wrong_side():
    with pytest.raises(CaptureError, match="no ping reply"):
        fingertip(answer_ping=False).prepare()
    wrong = Fingertip("left", side="left", probe_s=0.3,
                      transport=SimFingertipTransport(side="right"))
    with pytest.raises(CaptureError, match="configured as left but firmware 0.0.152 reports right"):
        wrong.prepare()


def record(tmp_path, fast, log, *devices, seconds=0.5, hz=100, **source):
    out = tmp_path / "ep"
    manifest = run_session([SimSource(hz=hz, **source), *devices], out, duration_s=seconds,
                           settings=fast, log=log)
    return out, manifest


def test_ego_plus_two_fingertips_records_and_pairs_every_frame(tmp_path, fast, quiet_log):
    out, manifest = record(tmp_path, fast, quiet_log, fingertip("left"),
                           fingertip("right", side="right"))
    assert manifest["status"] == "complete", manifest["errors"]
    assert manifest["startup"]["pre_source_quiet"]["streams_with_data"] == []
    assert inspect_episode(out, min_fps_seconds=99)["passed"]
    frames = len(load_index(out, "ego/stereo"))
    for name in ("left", "right"):
        report = pair_episode(out, name)
        assert report["passed"], [c for c in report["checks"] if c["result"] == "FAIL"]
        assert report["summary"]["paired"] == frames == report["summary"]["pulse_reports"]
        assert report["pairs"][0]["trigger_id"] == 1
    startup = manifest["device_reports"]["right"]["startup"]
    assert startup["side"] == "right" and startup["first_pulse"]["period_us"] == 0
    assert startup["crc_errors"] == 0 and startup["wire_sequence_gaps"] == 0


def test_recorded_bytes_are_the_wire_frames(tmp_path, fast, quiet_log):
    out, _ = record(tmp_path, fast, quiet_log, fingertip())
    for stream in ("left/frames", "left/pulses"):
        parser = P.FrameParser()
        frames = parser.feed(data_path(out, stream).read_bytes())
        rows = load_index(out, stream)
        assert len(frames) == len(rows) and parser.skipped_bytes == 0 and parser.crc_errors == 0
        assert [f.timestamp_us for f in frames] == [r["device_ts"] for r in rows]
    pulses = load_index(out, "left/pulses")
    assert all(r["meta"]["kind"] == "sync_pulse" for r in pulses)
    assert [r["trigger_id"] for r in pulses] == list(range(1, len(pulses) + 1))
    kinds = {r["meta"]["kind"] for r in load_index(out, "left/frames")}
    assert {"pressure", "imu", "parameter_ack"} <= kinds and "sync_pulse" not in kinds


def test_pairing_follows_the_trigger_number_when_camera_starts_late(tmp_path, fast, quiet_log):
    """The P17 situation: the camera's first saved frame is trigger 17."""
    out = tmp_path / "ep"
    source = SimSource(hz=100, first_trigger=17, silent_pulses=0)
    # The sync line carried 16 pulses before the first saved frame.
    original = source.start
    def start():
        report = original()
        sim.PULSE_EDGES_US.extend(1_000_000 + i * 10_000 for i in range(16))
        return report
    source.start = start
    manifest = run_session([source, fingertip()], out, duration_s=0.5, settings=fast, log=quiet_log)
    assert manifest["status"] == "complete", manifest["errors"]
    report = pair_episode(out, "left")
    assert report["passed"], [c for c in report["checks"] if c["result"] == "FAIL"]
    assert report["pairs"][0]["trigger_id"] == 17 and report["pairs"][0]["pulse_index"] == 16
    assert report["summary"]["pulses_before_first_frame"] == 16


def failed(report):
    return [c["check"] for c in report["checks"] if c["result"] == "FAIL"]


def test_missed_first_pulses_are_detected(tmp_path, fast, quiet_log):
    out, manifest = record(tmp_path, fast, quiet_log, fingertip(miss_first_pulses=3))
    assert manifest["status"] == "failed"
    assert any("not the start of a burst" in e for e in manifest["errors"])
    assert "fingertip saw the start of the pulse burst" in failed(pair_episode(out, "left"))


def test_fingertip_going_silent_during_streaming_fails(tmp_path, fast, quiet_log):
    """The "0 bytes while the camera streams" symptom."""
    out, manifest = record(tmp_path, fast, quiet_log, fingertip(mute_after_pulses=20),
                           seconds=4.0)
    assert manifest["status"] == "failed"
    assert any("left/pulses: no data" in e or "left/frames: no data" in e for e in manifest["errors"])
    assert "every camera frame has a pulse report with its trigger number" in \
        failed(pair_episode(out, "left"))


def test_fingertip_silent_from_the_start_fails_at_start_up(tmp_path, fast, quiet_log):
    out, manifest = record(tmp_path, fast, quiet_log, fingertip(mute_after_pulses=0))
    assert manifest["status"] == "failed"
    assert any("no first packet from" in e and "left/pulses" in e for e in manifest["errors"])


def test_pulse_before_source_start_fails(tmp_path, fast, quiet_log):
    out, manifest = record(tmp_path, fast, quiet_log, fingertip(pulse_before_source=True))
    assert manifest["status"] == "failed"
    assert any("before the sync source started" in e for e in manifest["errors"])


def test_lost_wire_frame_and_crc_error_are_reported(tmp_path, fast, quiet_log):
    out, manifest = record(tmp_path, fast, quiet_log, fingertip(drop_wire_frame=40))
    assert manifest["status"] == "failed"
    assert any("wire sequence gap" in e for e in manifest["errors"])
    assert manifest["device_reports"]["left"]["startup"]["wire_sequence_gaps"] == 1

    out2, manifest2 = record(tmp_path / "second", fast, quiet_log, fingertip(corrupt_at_frame=40))
    assert manifest2["status"] == "failed"
    startup = manifest2["device_reports"]["left"]["startup"]
    assert startup["crc_errors"] == 1 and startup["skipped_bytes"] > 0
    assert any("CRC failures" in e for e in manifest2["errors"])


def test_fingertip_alone_without_pulses_reports_why(tmp_path, fast, quiet_log):
    """FSIN firmware sends nothing without a sync signal; the reason must be clear."""
    manifest = run_session([fingertip()], tmp_path / "ep", duration_s=5.0, settings=fast,
                           log=quiet_log)
    assert manifest["status"] == "failed"
    assert any("left/frames: no data for" in e for e in manifest["errors"])
    # The pulse stream is not expected without a sync source, so it is not blamed.
    assert not any("left/pulses" in e for e in manifest["errors"])


def test_cli_pair(tmp_path, capsys):
    profile = tmp_path / "p.json"
    profile.write_text(json.dumps({
        "storage": {"format": "raw"},
        "devices": [{"type": "sim_source", "name": "ego", "options": {"hz": 100}},
                    {"type": "sim_fingertip", "name": "left"}],
        "settings": {"quiet_s": 0.1, "drain_s": 0.1, "flush_interval_s": 0.05}}))
    out = tmp_path / "ep"
    assert cli.main(["record", "--profile", str(profile), "--output", str(out), "--seconds", "0.4"]) == 0
    table = tmp_path / "pairs.jsonl"
    # The simulated devices are not registered as type "fingertip": name it.
    assert cli.main(["pair", str(out), "--device", "left", "--write", str(table)]) == 0
    assert "=> PASS" in capsys.readouterr().out
    rows = [json.loads(line) for line in table.read_text().splitlines()]
    assert rows and rows[0]["device"] == "left" and rows[0]["trigger_id"] == 1
    assert len(rows) == load_manifest(out)["counts"]["ego/stereo"]


def test_timestamp_layout_per_firmware_generation():
    assert P.timestamp_layout((0, 0, 151)) == P.timestamp_layout("0.0.122") == P.LAYOUT_ABSOLUTE
    assert P.timestamp_layout((0, 0, 111)) == P.timestamp_layout("0.0.112") == P.LAYOUT_CYCLE_OFFSET
    assert P.timestamp_layout((1, 2, 61)) == P.timestamp_layout("garbage") == P.LAYOUT_UNKNOWN


def test_fsin_grid_filter_rejects_bounce_burst_and_preserves_trigger_alignment():
    """Exact Take 021 bounce burst pattern: split periods collapse back to exact 30 Hz triggers."""
    gf = P.FsinGridFilter(nominal_hz=30.0)
    t0 = 1_000_000
    # P1..P3 normal 30 Hz edges
    assert gf.process(1, t0, 0)["trigger_id"] == 1
    assert gf.process(2, t0 + 33334, 33334)["trigger_id"] == 2
    assert gf.process(3, t0 + 66668, 33334)["trigger_id"] == 3

    # Bounce burst between P3 and P4 (identical deltas to RV1126B Take 021):
    # +21944, +775, +134, +581, then real P4 at +9901 (total = 33335 us from P3!), then +401 bounce
    base = t0 + 66668
    for cnt, dt, rep in [(4, 21944, 21944), (5, 22719, 0), (6, 22853, 0), (7, 23434, 0)]:
        d = gf.process(cnt, base + dt, rep)
        assert not d["accepted"] and d["trigger_id"] is None and d["reason"] == "off_grid"

    # Real P4 arrives 33335 us after P3 even though firmware reported period=0
    d_p4 = gf.process(8, base + 33335, 0)
    assert d_p4["accepted"] and d_p4["trigger_id"] == 4 and d_p4["slots"] == 1

    # Immediate +401 us trailing bounce is rejected without moving P4 anchor
    d_b5 = gf.process(9, base + 33335 + 401, 0)
    assert not d_b5["accepted"] and d_b5["trigger_id"] is None

    # Real P5 arrives 33334 us after P4 (32933 us after trailing bounce)
    d_p5 = gf.process(10, base + 33335 + 33334, 32933)
    assert d_p5["accepted"] and d_p5["trigger_id"] == 5 and d_p5["slots"] == 1

    # Mid-period split: +16326 (spurious) + 17008 = +33334 (real P6)
    p5_edge = base + 33335 + 33334
    assert not gf.process(11, p5_edge + 16326, 16326)["accepted"]
    d_p6 = gf.process(12, p5_edge + 33334, 17008)
    assert d_p6["accepted"] and d_p6["trigger_id"] == 6 and d_p6["slots"] == 1

    assert gf.rejected_pulses == 6
    assert gf.accepted_pulses == 6
    assert gf.burst_index == 6
    # Fixed nominal grid period was never dragged down by short bounces
    assert abs(gf.nominal_us - 1e6 / 30.0) < 1.0


def test_fsin_grid_filter_missed_edges_and_resync():
    gf = P.FsinGridFilter(nominal_hz=30.0)
    t0 = 2_000_000
    assert gf.process(1, t0, 0)["trigger_id"] == 1
    assert gf.process(2, t0 + 33333, 33333)["trigger_id"] == 2
    # Miss 1 real edge (2 * 33333 = 66667 us) -> advances to P4
    d4 = gf.process(3, t0 + 33333 + 66667, 66667)
    assert d4["accepted"] and d4["trigger_id"] == 4 and d4["slots"] == 2 and not d4["resync"]
    # Wide gap of 10 frames -> resync advances by 10 to P14
    d14 = gf.process(4, t0 + 33333 + 66667 + 333333, 333333)
    assert d14["accepted"] and d14["trigger_id"] == 14 and d14["slots"] == 10 and d14["resync"]
    assert gf.missed_pulses == 10 and gf.resync_count == 1


def test_fingertip_tracker_filters_bounce_samples_and_compensates_missed_trigger():
    """Verify _FingertipTracker cleans Take-021 FIFO-lagged bounce samples and compensates gaps."""
    from collector.core.packet import Packet
    from collector.storage.window import _FingertipTracker

    tracker = _FingertipTracker("finger_1", "finger_1/frames", "finger_1/pulses", nominal_hz=30.0)
    gf = P.FsinGridFilter(nominal_hz=30.0)
    seq = [0]

    def mk_pulse(cnt, edge, rep):
        seq[0] += 1
        d = gf.process(cnt, edge, rep)
        meta = {"kind": "sync_pulse", "count": cnt, "edge_us": edge, "period_us": rep}
        trig = None
        if d["accepted"]:
            trig = d["trigger_id"]
            if d["slots"] > 1:
                meta["grid_slots"] = d["slots"]
        else:
            meta["rejected_pulse"] = True
            meta["reject_reason"] = d["reason"]
        raw = P.make_frame(P.TYPE_SYNC_PULSE, seq[0], edge, P.pulse_payload(cnt, edge, rep))
        return Packet("finger_1/pulses", seq[0], edge * 1000, raw, "stouch_c_frame",
                      device_ts=edge, trigger_id=trig, meta=meta)

    def mk_sample(ts):
        seq[0] += 1
        raw_i = P.make_frame(P.TYPE_IMU, seq[0], ts, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0))
        i_pkt = Packet("finger_1/frames", seq[0], ts * 1000, raw_i, "stouch_c_frame",
                       device_ts=ts, meta={"kind": "imu"})
        seq[0] += 1
        raw_p = P.make_frame(P.TYPE_PRESSURE, seq[0], ts, P.pack_12bit([100] * 160))
        p_pkt = Packet("finger_1/frames", seq[0], ts * 1000, raw_p, "stouch_c_frame",
                       device_ts=ts, meta={"kind": "pressure"})
        return i_pkt, p_pkt

    t0 = 10_000_000
    # P1 normal (phase 0 + phase 1)
    tracker.add_pulse(mk_pulse(1, t0, 0))
    for pkt in mk_sample(t0): tracker.add_frame(pkt)
    for pkt in mk_sample(t0 + 16667): tracker.add_frame(pkt)

    # Bounce burst between P1 and P2: 2 bounce pulses + P2 pulse + P3 pulse arrive BEFORE P2 samples drain!
    b1, b2 = t0 + 21944, t0 + 22719
    p2_edge = t0 + 33334
    p3_edge = t0 + 66668
    tracker.add_pulse(mk_pulse(2, b1, 21944))
    tracker.add_pulse(mk_pulse(3, b2, 775))
    tracker.add_pulse(mk_pulse(4, p2_edge, 0))
    tracker.add_pulse(mk_pulse(5, p3_edge, 33334))

    # Firmware FIFO drains bounce samples, then real P2 phase0+phase1, then real P3 phase0+phase1
    for ts in (b1, b1 + 10972, b2, b2 + 16640, p2_edge, p2_edge + 16667, p3_edge, p3_edge + 16667):
        for pkt in mk_sample(ts):
            tracker.add_frame(pkt)

    # P4 missed on wire; P5 arrives 2 periods after P3
    p5_edge = p3_edge + 66668
    tracker.add_pulse(mk_pulse(6, p5_edge, 66668))
    for ts in (p5_edge, p5_edge + 16667):
        for pkt in mk_sample(ts):
            tracker.add_frame(pkt)

    tracker.flush_final()
    emitted_ts = []
    for p in range(1, 6):
        pairs = tracker.pop_trigger_samples(p)
        assert len(pairs) == 2, f"P{p} expected 2 samples, got {len(pairs)}"
        for p_pkt, i_pkt in pairs:
            pf = P.parse_frame(p_pkt.payload)
            if_ = P.parse_frame(i_pkt.payload)
            assert pf.timestamp_us == if_.timestamp_us
            emitted_ts.append(pf.timestamp_us)

    # Strictly increasing monotonic timestamps across all 5 triggers (10 samples)
    assert len(emitted_ts) == 10
    assert all(b > a for a, b in zip(emitted_ts, emitted_ts[1:])), emitted_ts
    # Exact real P2 timestamps recovered despite FIFO-interleaved bounce samples
    assert emitted_ts[2] == p2_edge and emitted_ts[3] == p2_edge + 16667
    # P4 compensated cleanly between P3 and P5 (step = round(1e6 / 30.0) = 33333 us)
    assert emitted_ts[6] == p3_edge + 33333 and emitted_ts[7] == p3_edge + 33333 + 16667
    assert tracker.rejected_pulses == 2
    assert tracker.rejected_samples == 4
    assert tracker.missed_pulses == 1
    assert tracker.compensated_triggers == 1


def test_fingertip_wire_filter_cleans_bounce_and_preserves_clean_stream(tmp_path):
    """FingertipWireFilter preserves clean streams byte-for-byte and removes bounce pulses/samples."""
    # 1. Clean stream: byte-for-byte identical
    wf_clean = P.FingertipWireFilter(nominal_hz=30.0)
    clean_chunks = []
    seq = 100
    t0 = 5_000_000
    clean_chunks.append(P.make_frame(P.TYPE_PARAMETER_ACK, 0x8000 | seq, t0 - 1000, b"\x01"))
    seq += 1
    for i in range(4):
        edge = t0 + i * 33334
        clean_chunks.append(P.make_frame(P.TYPE_SYNC_PULSE, 0x8000 | seq, edge, P.pulse_payload(10 + i, edge, 0 if i == 0 else 33334)))
        seq += 1
        for ts in (edge, edge + 16667):
            clean_chunks.append(P.make_frame(P.TYPE_IMU, 0x8000 | seq, ts, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0)))
            seq += 1
            clean_chunks.append(P.make_frame(P.TYPE_PRESSURE, 0x8000 | seq, ts, P.pack_12bit([50] * 160)))
            seq += 1
    orig = b"".join(clean_chunks)
    out = b"".join(b for b, _ in wf_clean.feed(orig, 1_000_000_000)) + b"".join(b for b, _ in wf_clean.flush())
    assert out == orig
    assert wf_clean.stats()["rejected_pulses"] == 0 and wf_clean.stats()["rejected_samples"] == 0

    # 2. Take-025 style bounce (+11341 + 21994 = 33335 us) -> removed cleanly, count/period/seq contiguous
    fdir = tmp_path / "finger_2"
    fdir.mkdir()
    buf = bytearray()
    anchors = bytearray(b"RVGLVTIM" + struct.pack("<II", 1, 16))
    seq = 22992
    def push(raw_frame, wall_us):
        anchors.extend(struct.pack("<qQ", wall_us, len(buf)))
        buf.extend(raw_frame)

    e1 = 245_965_707
    push(P.make_frame(P.TYPE_SYNC_PULSE, 0x8000 | seq, e1, P.pulse_payload(116005, e1, 0)), 1000); seq += 1
    push(P.make_frame(P.TYPE_IMU, 0x8000 | seq, e1, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0)), 1001); seq += 1
    push(P.make_frame(P.TYPE_PRESSURE, 0x8000 | seq, e1, P.pack_12bit([10] * 160)), 1002); seq += 1
    # Bounce pulse at +11341 us
    eb = e1 + 11341
    push(P.make_frame(P.TYPE_SYNC_PULSE, 0x8000 | seq, eb, P.pulse_payload(116006, eb, 11341)), 1011); seq += 1
    # Real P1 phase 1 (+16667 us)
    push(P.make_frame(P.TYPE_IMU, 0x8000 | seq, e1 + 16667, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0)), 1016); seq += 1
    push(P.make_frame(P.TYPE_PRESSURE, 0x8000 | seq, e1 + 16667, P.pack_12bit([11] * 160)), 1017); seq += 1
    # Bounce phase 0 + bounce phase 1
    for bts in (eb, eb + 5670):
        push(P.make_frame(P.TYPE_IMU, 0x8000 | seq, bts, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0)), 1018); seq += 1
        push(P.make_frame(P.TYPE_PRESSURE, 0x8000 | seq, bts, P.pack_12bit([99] * 160)), 1019); seq += 1
    # Real P2 (+33335 us from e1, firmware reported period=21994 and count=116007)
    e2 = e1 + 33335
    push(P.make_frame(P.TYPE_SYNC_PULSE, 0x8000 | seq, e2, P.pulse_payload(116007, e2, 21994)), 1033); seq += 1
    for ts in (e2, e2 + 16667):
        push(P.make_frame(P.TYPE_IMU, 0x8000 | seq, ts, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0)), 1034); seq += 1
        push(P.make_frame(P.TYPE_PRESSURE, 0x8000 | seq, ts, P.pack_12bit([20] * 160)), 1035); seq += 1
    # Real P3 (+33335 us from e2)
    e3 = e2 + 33335
    push(P.make_frame(P.TYPE_SYNC_PULSE, 0x8000 | seq, e3, P.pulse_payload(116008, e3, 33335)), 1066); seq += 1
    for ts in (e3, e3 + 16667):
        push(P.make_frame(P.TYPE_IMU, 0x8000 | seq, ts, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0)), 1067); seq += 1
        push(P.make_frame(P.TYPE_PRESSURE, 0x8000 | seq, ts, P.pack_12bit([30] * 160)), 1068); seq += 1

    (fdir / "raw_stream.bin").write_bytes(bytes(buf))
    (fdir / "host_time.bin").write_bytes(bytes(anchors))
    (fdir / "meta.json").write_text(json.dumps({"raw_stream_bytes": len(buf), "recording": {"raw_stream_bytes": len(buf)}}))

    rep = P.repair_fingertip_bin(fdir, nominal_hz=30.0)
    assert rep["modified"] is True
    assert rep["rejected_pulses"] == 1 and rep["rejected_samples"] == 2 and rep["dropped_frames"] == 5

    parser = P.FrameParser()
    cleaned = parser.feed((fdir / "raw_stream.bin").read_bytes())
    assert parser.crc_errors == 0 and parser.skipped_bytes == 0
    assert len(cleaned) == 15  # 3 triggers * (1 pulse + 2 imu + 2 pressure)
    # Contiguous 15-bit wire_seq with bit 15 preserved
    seqs = [f.seq_raw & 0x7FFF for f in cleaned]
    assert seqs == list(range(22992, 22992 + 15))
    assert all(f.seq_raw & 0x8000 for f in cleaned)
    # Contiguous pulse count & fixed period_us
    pulses = [P.parse_pulse(f.payload) for f in cleaned if f.kind == P.TYPE_SYNC_PULSE]
    assert [(p.count, p.edge_us, p.period_us) for p in pulses] == [
        (116005, e1, 0), (116006, e2, 33335), (116007, e3, 33335)
    ]
    # All IMU/pressure timestamps strictly monotonic (no bounce timestamps)
    imu_ts = [f.timestamp_us for f in cleaned if f.kind == P.TYPE_IMU]
    assert imu_ts == [e1, e1 + 16667, e2, e2 + 16667, e3, e3 + 16667]
    # meta.json updated to new byte count
    meta = json.loads((fdir / "meta.json").read_text())
    assert meta["raw_stream_bytes"] == (fdir / "raw_stream.bin").stat().st_size == rep["new_bytes"]


def test_wire_seq_tracker_accepts_small_local_reorder_and_wraparound():
    from collector.devices.fingertip.device import _WireSeqTracker

    # Exact STM32 parameter_ack overtake pattern: 7416 -> 7419 -> 7417 -> 7418 -> 7420
    tracker = _WireSeqTracker(window=8)
    seqs = []
    reordered_flags = []
    for wire in (7415, 7416, 7419, 7417, 7418, 7420, 7421):
        seq, warns, reordered = tracker.observe(wire)
        assert warns == []
        seqs.append(seq)
        reordered_flags.append(reordered)
    assert seqs == [7415, 7416, 7419, 7417, 7418, 7420, 7421]
    assert reordered_flags == [False, False, False, True, True, False, False]
    assert tracker.gaps == 0 and tracker.reorders == 2 and tracker.missing == {}

    # 16-bit wraparound (65535 -> 0) combined with local reorder
    wrap16 = _WireSeqTracker(window=8, bits=16)
    w_seqs = []
    for wire in (65534, 1, 65535, 0, 2):
        seq, warns, _ = wrap16.observe(wire)
        assert warns == []
        w_seqs.append(seq)
    assert w_seqs == [65534, 65537, 65535, 65536, 65538]
    assert wrap16.gaps == 0 and wrap16.reorders == 2 and wrap16.missing == {}


def test_wire_seq_tracker_still_reports_real_dropped_wire_frames():
    from collector.devices.fingertip.device import _WireSeqTracker

    # Dropping 2 consecutive frames (40, 41) reports one clean gap once window passes
    tracker = _WireSeqTracker(window=8)
    all_warns = []
    for wire in [38, 39, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51]:
        _, warns, _ = tracker.observe(wire)
        all_warns.extend(warns)
    assert all_warns == ["wire sequence gap 39 -> 42"]
    assert tracker.gaps == 1 and tracker.reorders == 0


def test_fingertip_packet_local_reorder_has_no_integrity_warning():
    device = fingertip()
    ts = 1_000_000
    a_vals = [100] * 160
    b_vals = [0] * 5
    frames = [
        P.parse_frame(P.make_frame(P.TYPE_SYNC_PULSE, 7415, ts, P.pulse_payload(1, ts, 0), version=(0, 2, 171))),
        P.parse_frame(P.make_frame(P.TYPE_PARAMETER_ACK, 7416, ts + 2000, bytes(8), version=(0, 2, 171))),
        P.parse_frame(P.make_frame(P.TYPE_PARAMETER_ACK, 7419, ts + 4000, bytes(8), version=(0, 2, 171))),
        P.parse_frame(P.make_frame(P.TYPE_IMU, 7417, ts, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0), version=(0, 2, 171))),
        P.parse_frame(P.make_frame(P.TYPE_PRESSURE, 7418, ts, P.pack_u16le(a_vals + b_vals), version=(0, 2, 171))),
        P.parse_frame(P.make_frame(P.TYPE_PARAMETER_ACK, 7420, ts + 6000, bytes(8), version=(0, 2, 171))),
    ]
    packets = [device._packet(f, ts * 1000 + i * 1000) for i, f in enumerate(frames)]
    assert all("integrity_warnings" not in p.meta for p in packets)
    assert [p.seq for p in packets] == [7415, 7416, 7419, 7417, 7418, 7420]
    assert packets[3].meta.get("wire_reordered") is True
    assert packets[4].meta.get("wire_reordered") is True
    report = device.startup_report()
    assert report["wire_sequence_gaps"] == 0 and report["wire_reorders"] == 2


def test_v17_protocol_decodes_330b_and_keeps_160_pressure_only():
    assert P.is_v17_protocol((0, 2, 171)) is True
    assert P.is_v17_protocol((0, 2, 172)) is True
    assert P.is_v17_protocol("0.0.172") is True
    assert P.is_v17_protocol((0, 0, 152)) is False
    assert P.is_v17_protocol((0, 0, 132)) is False
    assert P.sequence_bits((0, 2, 172)) == 16
    assert P.sequence_bits((0, 0, 152)) == 15
    assert P.timestamp_layout((0, 2, 171)) == P.LAYOUT_ABSOLUTE
    assert P.timestamp_layout((0, 2, 172)) == P.LAYOUT_ABSOLUTE
    assert P.timestamp_layout("0.0.171") == P.LAYOUT_ABSOLUTE

    # 330 B = 160 A-side pressure + 5 B-side stretch (uint16 LE)
    a_vals = [620 + (i * 11) % 3000 for i in range(160)]
    b_vals = [3900, 3500, 3100, 2700, 2300]
    payload_330 = P.pack_u16le(a_vals + b_vals)
    assert len(payload_330) == 330

    # v17 extracts only the 160 pressure values; pre-v17 rejects 330 B
    assert P.unpack_pressure(payload_330, version=(0, 2, 172)) == a_vals
    assert P.unpack_pressure(P.pack_u16le(a_vals), version=(0, 2, 171)) == a_vals
    assert P.unpack_pressure(P.pack_12bit([700] * 160), version=(0, 0, 152)) == [700] * 160
    with pytest.raises(ValueError, match="240 bytes"):
        P.unpack_pressure(payload_330, version=(0, 0, 152))

    # 16-bit sequence tracking on v17 across 32767 -> 32768 and 65535 -> 0
    dev = fingertip()
    ts = 2_000_000
    f_p = P.parse_frame(P.make_frame(P.TYPE_PRESSURE, 0x8000, ts, payload_330, version=(0, 2, 172)))
    f_i = P.parse_frame(P.make_frame(P.TYPE_IMU, 0x8001, ts, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0), version=(0, 2, 172)))
    pkt_p = dev._packet(f_p, ts * 1000)
    pkt_i = dev._packet(f_i, ts * 1000 + 1000)
    assert pkt_p.seq == 0x8000 and pkt_i.seq == 0x8001
    assert "integrity_warnings" not in pkt_p.meta and "integrity_warnings" not in pkt_i.meta


def test_v17_hand_writer_keeps_unchanged_parquet_schema_and_wire_filter_16bit(tmp_path):
    try:
        import pyarrow.parquet as pq
    except Exception:
        pytest.skip("pyarrow unavailable in this Python environment")
    from collector.storage.hands import HandWriter, hand_schema
    from collector.storage.reference import ReferenceConfig

    a_vals = [620 + (i * 11) % 3000 for i in range(160)]
    b_vals = [3900, 3500, 3100, 2700, 2300]
    payload_330 = P.pack_u16le(a_vals + b_vals)
    dev = fingertip()
    ts = 2_000_000
    f_p = P.parse_frame(P.make_frame(P.TYPE_PRESSURE, 0x8000, ts, payload_330, version=(0, 2, 172)))
    f_i = P.parse_frame(P.make_frame(P.TYPE_IMU, 0x8001, ts, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0), version=(0, 2, 172)))
    pkt_p = dev._packet(f_p, ts * 1000)
    pkt_i = dev._packet(f_i, ts * 1000 + 1000)

    writer = HandWriter(
        tmp_path / "finger_v17",
        "fingertip",
        "right",
        {"firmware": "0.2.172", "serial": "test"},
        ReferenceConfig(),
        None,
        lambda pkt: pkt.host_ns,
    )
    writer.wire(f_p.raw + f_i.raw, ts * 1000, ts * 1000)
    writer.packet(pkt_p)
    writer.packet(pkt_i)
    meta = writer.close()
    assert meta["row_count"] == 1

    parquet_path = tmp_path / "finger_v17/data.parquet"
    assert parquet_path.read_bytes()[-4:] == b"PAR1"
    table = pq.read_table(parquet_path)
    assert table.schema == hand_schema("fingertip")
    row = table.to_pylist()[0]
    assert row["pressure_raw"] == a_vals
    assert row["pressure_valid"] is True
    assert row["sequence"] == 0x8001
    assert row["imu_valid"] is True

    # Verify FingertipWireFilter preserves full 16-bit sequence across 0x7FFF -> 0x8000 when rewriting
    wf = P.FingertipWireFilter(nominal_hz=30.0)
    wf._dirty = True
    raw1, _ = wf._encode_frame(
        P.parse_frame(P.make_frame(P.TYPE_PRESSURE, 0x7FFF, ts, payload_330, version=(0, 2, 172))),
        ts * 1000,
    )
    raw2, _ = wf._encode_frame(
        P.parse_frame(P.make_frame(P.TYPE_IMU, 0x8000, ts, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0), version=(0, 2, 172))),
        ts * 1000,
    )
    assert P.parse_frame(raw1).seq_raw == 0x7FFF
    assert P.parse_frame(raw2).seq_raw == 0x8000


def test_v17_hand_writer_unwraps_16bit_sequence_across_multiple_rollovers(tmp_path):
    try:
        import pyarrow.parquet as pq
    except Exception:
        pytest.skip("pyarrow unavailable in this Python environment")
    from collector.storage.hands import HandWriter
    from collector.storage.reference import ReferenceConfig

    a_vals = [700] * 160
    payload_330 = P.pack_u16le(a_vals + [3900, 3500, 3100, 2700, 2300])
    dev = fingertip()

    writer = HandWriter(
        tmp_path / "finger_wrap",
        "fingertip",
        "left",
        {"firmware": "0.2.172", "serial": "test-wrap"},
        ReferenceConfig(),
        None,
        lambda pkt: pkt.host_ns,
    )

    # Simulate real multi-rollover sequence like zt/006:
    # 65532 -> 65534 -> 1 (wrap 1, +3) -> 32768 -> 65533 -> 0 (wrap 2, +3) -> 2
    wire_seqs = [65532, 65534, 1, 32768, 65533, 0, 2]
    ts = 1_000_000
    for idx, seq in enumerate(wire_seqs):
        ts_i = ts + idx * 33_333
        f_p = P.parse_frame(P.make_frame(P.TYPE_PRESSURE, (seq - 1) & 0xFFFF, ts_i, payload_330, version=(0, 2, 172)))
        f_i = P.parse_frame(P.make_frame(P.TYPE_IMU, seq, ts_i, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0), version=(0, 2, 172)))
        writer.packet(dev._packet(f_p, ts_i * 1000))
        writer.packet(dev._packet(f_i, ts_i * 1000 + 500))

    meta = writer.close()
    assert meta["row_count"] == len(wire_seqs)
    assert meta["sequence_wraps"] == 2

    seqs = pq.read_table(tmp_path / "finger_wrap/data.parquet")["sequence"].to_pylist()
    # Strictly monotonic across both 65535 -> 0 wraparounds
    assert all(b > a for a, b in zip(seqs, seqs[1:])), f"non-monotonic sequence: {seqs}"
    assert seqs[0] == 65532
    assert seqs[1] == 65534
    assert seqs[2] == 65537  # 65534 + 3 across 65535 -> 0 -> 1
    assert seqs[5] == seqs[4] + 3  # 65533 -> 0 across second wraparound
    assert seqs[6] == seqs[5] + 2


def test_fingertip_tracker_preserves_phase1_across_uint32_half_and_full_wrap():
    """Regression: phase-1 samples must not be dropped as pre-recording after ~35m47s (2^31 us)."""
    from collector.core.packet import Packet
    from collector.storage.window import _FingertipTracker

    tracker = _FingertipTracker("finger_1", "finger_1/frames", "finger_1/pulses", nominal_hz=30.0)
    seq = [0]

    def mk_pulse(p, edge_us, period_us):
        seq[0] += 1
        edge = edge_us & 0xFFFFFFFF
        raw = P.make_frame(P.TYPE_SYNC_PULSE, seq[0], edge, P.pulse_payload(p, edge, period_us))
        return Packet(
            "finger_1/pulses",
            seq[0],
            p * 33_333_333,
            raw,
            "stouch_c_frame",
            device_ts=edge,
            trigger_id=p,
            meta={"kind": "sync_pulse", "count": p, "edge_us": edge, "period_us": period_us},
        )

    def mk_sample(ts_us, host_ns):
        ts = ts_us & 0xFFFFFFFF
        seq[0] += 1
        raw_i = P.make_frame(P.TYPE_IMU, seq[0], ts, struct.pack("<Hhhhh", 1, 16384, 0, 0, 0))
        i_pkt = Packet("finger_1/frames", seq[0], host_ns, raw_i, "stouch_c_frame",
                       device_ts=ts, meta={"kind": "imu"})
        seq[0] += 1
        raw_p = P.make_frame(P.TYPE_PRESSURE, seq[0], ts, P.pack_12bit([100] * 160))
        p_pkt = Packet("finger_1/frames", seq[0], host_ns, raw_p, "stouch_c_frame",
                       device_ts=ts, meta={"kind": "pressure"})
        return i_pkt, p_pkt

    period = 33_333
    half = 16_667
    t0 = 100_000_000

    # 1. One genuine pre-recording sample before the first pulse must still be excluded_before.
    for pkt in mk_sample(t0 - half, 0):
        tracker.add_frame(pkt)

    # 2. Stream past 35m47s (2^31 us = 64,425 triggers), full 71m35s wrap (2^32 us = 128,850 triggers),
    #    and 107m22s (1.5 * 2^32 us) using fast forward via realistic pruning + dense checks around each boundary.
    #    First run startup triggers 1..80 with pruning.
    emitted_counts = {}
    p = 1
    while p <= 80:
        edge = t0 + (p - 1) * period
        tracker.add_pulse(mk_pulse(p, edge, 0 if p == 1 else period))
        for ts in (edge, edge + half):
            for pkt in mk_sample(ts, p * 33_333_333):
                tracker.add_frame(pkt)
        ready = tracker.ready_max_p()
        if ready is not None:
            for ep in range((tracker.last_emitted_p or 0) + 1, ready + 1):
                emitted_counts[ep] = len(tracker.pop_trigger_samples(ep))
            tracker.prune_before(ready - 64)
        p += 1

    assert tracker.excluded_before == 1
    assert all(cnt == 2 for cnt in emitted_counts.values())

    # Jump cleanly across boundaries (just before & after 2^31 us, 2^32 us, and 3*2^31 us)
    # by advancing _elapsed_us and feeding contiguous 10-trigger bursts at each checkpoint.
    checkpoints = [
        (2**31 - 5 * period, "half_wrap_35m47s"),
        (2**32 - 5 * period, "full_wrap_71m35s"),
        (3 * 2**31 - 5 * period, "third_half_wrap_107m22s"),
    ]
    for offset_us, label in checkpoints:
        # Advance tracker cleanly in steps of 20M us (< 2^31) so _elapsed_us matches real time
        cur_p = tracker.max_p
        target_p = 1 + offset_us // period
        # Fast-forward pulse state to target_p - 1, then feed 12 real consecutive pulses with phase0+phase1
        tracker.pulses.clear()
        tracker.edge_to_p.clear()
        tracker.by_trigger.clear()
        tracker.unassigned.clear()
        tracker.last_pulse_p = target_p - 1
        tracker.last_emitted_p = target_p - 1
        tracker.max_p = target_p - 1
        tracker._elapsed_us = (target_p - 1) * period
        tracker._last_edge_us = (t0 + (target_p - 2) * period) & 0xFFFFFFFF

        burst_counts = []
        for bp in range(target_p, target_p + 12):
            edge = t0 + (bp - 1) * period
            # Deliver pulse P, then phase0, then phase1 BEFORE pulse P+1 arrives (real streaming order!)
            tracker.add_pulse(mk_pulse(bp, edge, period))
            for pkt in mk_sample(edge, bp * 33_333_333):
                tracker.add_frame(pkt)
            for pkt in mk_sample(edge + half, bp * 33_333_333 + 16_667_000):
                tracker.add_frame(pkt)
            ready = tracker.ready_max_p()
            if ready is not None and ready > tracker.last_emitted_p:
                for ep in range(tracker.last_emitted_p + 1, ready + 1):
                    burst_counts.append(len(tracker.pop_trigger_samples(ep)))
                tracker.prune_before(ready - 64)

        tracker.flush_final()
        for ep in range(tracker.last_emitted_p + 1, target_p + 12):
            burst_counts.append(len(tracker.pop_trigger_samples(ep)))
        assert len(burst_counts) == 12, f"{label}: expected 12 triggers, got {len(burst_counts)}"
        assert all(c == 2 for c in burst_counts), f"{label}: dropped phase-1 samples! counts={burst_counts}"

    assert tracker.excluded_before == 1, f"unexpected excluded_before={tracker.excluded_before}"
    assert tracker.rejected_samples == 0, f"unexpected rejected_samples={tracker.rejected_samples}"
