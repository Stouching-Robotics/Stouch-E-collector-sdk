import struct

import numpy as np
import pytest

from collector.devices.glove import protocol as P
from collector.devices.glove.ledtruth import fit_light, truth_report


def light_scene():
    rng = np.random.default_rng(31017)
    camera = np.arange(640) * 33334.0 + 9000000
    actual = 1.0012 * (camera - camera[0]) + 7000000
    before = np.arange(actual[0] - 1000000, actual[-1] + 1000000, 70000)
    state = 0x46A19D23
    colours = []
    for _ in before:
        state ^= (state << 13) & 0xFFFFFFFF
        state ^= state >> 17
        state ^= (state << 5) & 0xFFFFFFFF
        state &= 0xFFFFFFFF
        colours.append(state & 7)
    colours = np.array(colours)
    codes = colours[np.searchsorted(before, actual, side="right") - 1]
    bits = np.stack([(codes >> channel) & 1 for channel in range(3)], axis=1)
    values = np.clip(bits @ np.array([[180, 9, 14], [25, 170, 16], [16, 22, 190]])
                     + [15, 20, 12], 0, 255) + rng.normal(0, 1.5, (len(camera), 3))
    rough = actual + 124000 + 0.0002 * (camera - camera.mean())
    return camera, rough, values, before, before + 105, colours, np.full(len(camera), 1000)


def test_gld1_payload_matches_firmware_layout():
    raw = struct.pack("<4sIIIBBHI", b"GLD1", 27, 0xFFFFFFD0, 0x39, 5, 1, 100, 0)
    event = P.parse_led_event(raw)
    assert (event.event, event.before_us, event.after_us, event.rgb, event.side,
            event.pwm_period_us, event.dropped) == (27, 0xFFFFFFD0, 0x39, 5, 1, 100, 0)
    assert P.parse_led_event(raw[:-1]) is None
    assert P.parse_led_event(b"XXXX" + raw[4:]) is None


def test_optical_sequence_recovers_offset_and_clock_drift():
    report = fit_light(*light_scene())
    assert report["passed"], report
    assert report["agreement"] >= 0.98
    assert report["offset_us"] == pytest.approx(-124000, abs=2000)
    assert report["device_us_per_camera_us"] == pytest.approx(1.0012, abs=0.00015)
    assert report["runner_up_outside_35ms"] < 0.7


def test_wrong_lamp_cannot_pass_by_refitting_its_colours():
    args = list(light_scene())
    args[2] = np.random.default_rng(56).normal(100, 30, args[2].shape)
    report = fit_light(*args, search_us=150000)
    assert not report["passed"]


def test_missing_diagnostic_event_fails_before_video_analysis(tmp_path):
    from collector.core.device import StreamSpec
    from collector.core.packet import Packet
    from collector.core.recorder import EpisodeWriter
    out = tmp_path / "episode"
    writer = EpisodeWriter(out, manifest={
        "devices": [{"name": "ego", "sync": "source", "streams": ["ego/stereo"]}],
        "streams": {"ego/stereo": {"encoding": "h264"}}},
        streams=[StreamSpec("ego/stereo", "h264"), StreamSpec("left/aux", "stouch_g_frame")])
    for i in range(100):
        event_id = i + (i >= 40)
        stamp = 1000000 + i * 70000
        payload = struct.pack("<4sIIIBBHI", b"GLD1", event_id, stamp, stamp + 103,
                              i & 7, 1, 100, 0)
        raw = P.make_frame(P.TYPE_DIAGNOSTIC, i, stamp, payload, (2, 0, 61))
        writer.append(Packet("left/aux", i, stamp * 1000, raw, "stouch_g_frame",
                             device_ts=stamp), phase="run")
    writer.finish(errors=[], extra={})
    report = truth_report(out, "left", (0, 0, 10, 10))
    assert not report["passed"]
    assert "GLD1 event counter has gaps" in report["errors"]



def test_glove_records_optical_events_as_raw_aux_frames(tmp_path, fast, quiet_log):
    from collector.core.recorder import load_index
    from conftest import raw_session as run_session
    from collector.devices.glove.device import Glove
    from collector.devices.glove.simfw import SimGloveTransport
    from collector.devices.glove.timing import clock_report

    class Calibration(SimGloveTransport):
        def _data_frame(self, kind, at_us):
            super()._data_frame(kind, at_us)
            if kind == P.TYPE_PRESSURE and self._counts[kind] % 4 == 0:
                event = self._counts[kind] // 4
                stamp = self.device_us(at_us)
                raw = struct.pack("<4sIIIBBHI", b"GLD1", event, stamp, stamp + 103,
                                  event & 7, 1, 100, 0)
                self._emit(P.TYPE_DIAGNOSTIC, stamp, raw)

    device = Glove("left", probe_s=0.6, settle_s=0.1, ping_interval_s=0.1,
                   transport=Calibration(range_mask=False))
    episode = tmp_path / "episode"
    manifest = run_session([device], episode, duration_s=0.6, settings=fast, log=quiet_log)
    assert manifest["status"] == "complete", manifest["errors"]
    assert manifest["device_reports"]["left"]["startup"]["ledcal_protocol"] == "GLD1"
    rows = [r for r in load_index(episode, "left/aux") if r["meta"]["kind"] == "diagnostic"]
    assert rows and all(r["meta"]["ledcal"]["protocol"] == "GLD1" for r in rows)
    assert clock_report(episode, "left")["passed"]



@pytest.mark.parametrize("track", [False, True, "lost", "pure"])
def test_h264_episode_optical_mapping_and_short_tail(tmp_path, track, monkeypatch):
    import av
    from fractions import Fraction
    from collector.core.device import StreamSpec
    from collector.core.packet import Packet
    from collector.core.recorder import EpisodeWriter
    if track:
        pytest.importorskip("cv2")
    frames = 1810
    marker = np.random.default_rng(3917).integers(40, 220, (44, 44, 3), dtype=np.uint8)
    camera = np.arange(frames) * 33334
    before = np.arange(4800000, 5000000 + camera[-1] + 1000000, 70000, dtype=int)
    state, colours = 0x46A19D23, []
    for _ in before:
        state ^= (state << 13) & 0xFFFFFFFF
        state ^= state >> 17
        state ^= (state << 5) & 0xFFFFFFFF
        state &= 0xFFFFFFFF
        colours.append(state & 7)
    colours = np.asarray(colours)
    if track == "pure":
        colours = np.array([0, 1, 2, 4])[colours & 3]
    out = tmp_path / "optical"
    writer = EpisodeWriter(out, manifest={
        "devices": [{"name": "ego", "sync": "source", "streams": ["ego/stereo"]},
                    {"name": "left", "sync": "none", "type": "glove", "streams": ["left/aux"]}],
        "streams": {"ego/stereo": {"encoding": "h264"}, "left/aux": {"encoding": "stouch_g_frame"}}},
        streams=[StreamSpec("ego/stereo", "h264"), StreamSpec("left/aux", "stouch_g_frame")])
    encoder = av.CodecContext.create("libx264", "w")
    encoder.width, encoder.height, encoder.pix_fmt = (320, 160, "yuv420p") if track else (64, 32, "yuv420p")
    encoder.time_base = Fraction(1, 30)
    encoder.options = {"bf": "0", "tune": "zerolatency", "preset": "ultrafast"}
    for i, stamp in enumerate(camera):
        colour = int(colours[np.searchsorted(before, 5000000 + stamp + 500, side="right") - 1])
        rgb = np.full((160, 320, 3) if track else (32, 64, 3), 15, dtype=np.uint8)
        x, y = (64+i//120, 24+i//150) if track else (0, 0)
        if track:
            dx, dy = i//120, i//150
            rgb[80+dy:124+dy, 52+dx:96+dx] = marker
        rgb[y:y+16, x:x+16] = [20 + 180 * (colour & 1), 20 + 85 * (colour & 2), 20 + 47 * (colour & 4)]
        image = av.VideoFrame.from_ndarray(rgb, format="rgb24")
        image.pts = i
        units = encoder.encode(image)
        assert len(units) == 1
        writer.append(Packet("ego/stereo", i, int((2000000000 + stamp + 124000) * 1000),
                             bytes(units[0]), "h264", device_ts=int(9000000 + stamp),
                             trigger_id=i+1, meta={"left_exposure_us": 1000}), phase="run")
    records = []
    for i, stamp in enumerate(before):
        payload = struct.pack("<4sIIIBBHI", b"GLD1", i, int(stamp), int(stamp + 105),
                              int(colours[i]), 1, 100, 0)
        records.append((int(stamp), P.TYPE_DIAGNOSTIC, payload, int((2000000000 + stamp - 5000000 + 200) * 1000)))
    for elapsed in range(-100000, int(camera[-1]) + 1000000, 200000):
        host = 2000000000 + elapsed
        device = 5000000 + elapsed
        payload = P.ping_ack_payload((elapsed + 100000) // 200000, host - 100, device - 5, device + 5)
        records.append((device + 5, P.TYPE_PING_ACK, payload, (host + 100) * 1000))
    for seq, (stamp, kind, payload, host) in enumerate(sorted(records)):
        raw = P.make_frame(kind, seq, stamp, payload, (2, 0, 61))
        writer.append(Packet("left/aux", seq, host, raw, "stouch_g_frame", device_ts=stamp), phase="run")
    writer.finish(errors=[], extra={})
    if track == "lost":
        from collector.devices.glove.tracking import RoiTracker, TrackingLost
        original = RoiTracker.update
        def lose_after_1600(self, rgb):
            if self.frames == 1600:
                raise TrackingLost("synthetic board leaves view")
            return original(self, rgb)
        monkeypatch.setattr(RoiTracker, "update", lose_after_1600)
    report = truth_report(out, "left", (64, 24, 16, 16) if track else (0, 0, 16, 16), track_roi=track)
    if track == "lost":
        assert not report["passed"]
        assert report["errors"] == ["synthetic board leaves view"]
        assert report["decoded_camera_frames"] == frames
        assert report["analyzed_camera_frames"] == 1600
        assert report["windows"][0]["last_camera_index"] == 1599
        return
    assert report["passed"], report
    if track == "pure":
        assert report["windows"][0]["rgb_palette"] == [0, 1, 2, 4]
    assert len(report["windows"]) == 1
    assert report["windows"][0]["last_camera_index"] == frames - 1
    assert report["windows"][0]["camera_receive_delay_ms"] == pytest.approx(123.5, abs=2)



def test_spatial_lamp_footprint_preserves_information_lost_by_rgb_mean():
    from collector.devices.glove.ledtruth import roi_features
    args = list(light_scene())
    camera, rough, _, before, after, colours, exposure = args
    actual = rough - 124000 - 0.0002 * (camera - camera.mean())
    codes = colours[np.searchsorted(before, actual, side="right") - 1]
    features, means = [], []
    for code in codes:
        image = np.full((16, 16, 3), 20.0)
        for bit in range(3):
            row = 0 if code & (1 << bit) else 12
            image[row:row+4, bit*4:bit*4+4, bit] = 220
        features.append(roi_features(image))
        means.append(image.mean(axis=(0, 1)))
    assert np.max(np.ptp(means, axis=0)) == 0
    args[2] = features
    assert fit_light(*args)["passed"]
    args[2] = means
    assert not fit_light(*args)["passed"]


def test_pure_rgb_palette_recovers_the_same_clock_without_mixed_colours():
    args = list(light_scene())
    camera, rough, _, before, after, old_colours, exposure = args
    palette = np.array([0, 1, 2, 4])
    colours = palette[old_colours & 3]
    actual = rough - 124000 - 0.0002 * (camera - camera.mean())
    codes = colours[np.searchsorted(before, actual, side="right") - 1]
    bits = np.stack([(codes >> c) & 1 for c in range(3)], axis=1)
    args[2] = bits @ np.array([[180, 9, 14], [25, 170, 16], [16, 22, 190]]) + [15, 20, 12]
    args[5] = colours
    report = fit_light(*args)
    assert report["passed"], report
    assert report["rgb_palette"] == [0, 1, 2, 4]
    assert report["offset_us"] == pytest.approx(-124000, abs=2000)
    args[2] = np.random.default_rng(91).normal(100, 30, args[2].shape)
    assert not fit_light(*args)["passed"]
