"""Platform boundaries: raw samples, clock choice and unchanged Linux dispatch."""
from fractions import Fraction
from types import SimpleNamespace
import sys

import pytest

from collector.platforms import camera, clock
from collector.platforms.windows.ego import DirectShowH264Capture
from collector.core.packet import CaptureError


def test_host_clock_uses_qpc_on_windows_and_monotonic_raw_on_linux(monkeypatch):
    monkeypatch.setattr(clock.time, 'perf_counter_ns', lambda: 101)
    monkeypatch.setattr(clock.time, 'monotonic_ns', lambda: 202)
    monkeypatch.setattr(clock.time, 'CLOCK_MONOTONIC_RAW', 4, raising=False)
    monkeypatch.setattr(clock.time, 'clock_gettime_ns',
                        lambda clk: 303 if clk == 4 else 202, raising=False)
    monkeypatch.setattr(sys, 'platform', 'win32')
    assert clock.host_time_ns() == 101
    assert clock.host_now_and_mono_offset_ns() == (101, 0)
    assert clock.monotonic_to_host_ns(500) == 500
    monkeypatch.setattr(sys, 'platform', 'linux')
    assert clock.host_time_ns() == 303
    assert clock.host_now_and_mono_offset_ns() == (303, 101)
    assert clock.monotonic_to_host_ns(500) == 601
    assert clock.monotonic_to_host_ns(0) == 0


def test_host_clock_falls_back_when_monotonic_raw_absent(monkeypatch):
    monkeypatch.setattr(clock.time, 'monotonic_ns', lambda: 202)
    monkeypatch.delattr(clock.time, 'CLOCK_MONOTONIC_RAW', raising=False)
    monkeypatch.setattr(sys, 'platform', 'linux')
    assert clock.host_time_ns() == 202
    assert clock.host_now_and_mono_offset_ns() == (202, 0)
    assert clock.monotonic_to_host_ns(500) == 500


def test_monotonic_to_host_ns_cancels_ntp_slew_on_driver_timestamps(monkeypatch):
    # Simulate OS CLOCK_MONOTONIC slewing +1500 ppm relative to CLOCK_MONOTONIC_RAW
    # over 60 seconds: raw advances 60.000 s while OS monotonic advances 60.090 s.
    monkeypatch.setattr(sys, 'platform', 'linux')
    monkeypatch.setattr(clock.time, 'CLOCK_MONOTONIC_RAW', 4, raising=False)
    state = {'raw': 1_000_000_000_000, 'mono': 500_000_000_000}
    monkeypatch.setattr(clock.time, 'clock_gettime_ns', lambda clk: state['raw'], raising=False)
    monkeypatch.setattr(clock.time, 'monotonic_ns', lambda: state['mono'])

    t0_host, off0 = clock.host_now_and_mono_offset_ns()
    drv0 = clock.monotonic_to_host_ns(state['mono'] - 5_000_000, offset_ns=off0)

    state['raw'] += 60_000_000_000
    state['mono'] += 60_090_000_000  # +90 ms NTP slew!
    t1_host, off1 = clock.host_now_and_mono_offset_ns()
    drv1 = clock.monotonic_to_host_ns(state['mono'] - 5_000_000, offset_ns=off1)

    assert t1_host - t0_host == 60_000_000_000
    assert drv1 - drv0 == 60_000_000_000


def test_reference_sink_wall_time_anchors_all_streams_to_manifest_clock(tmp_path):
    from collector.core.packet import Packet
    from collector.storage.reference import ReferenceSink

    manifest = {'started_wall_ns': 1_700_000_000_000_000_000,
                'started_monotonic_ns': 10_000_000_000}
    sink = ReferenceSink(tmp_path, [], manifest, {'video': False})
    try:
        # Even if a serial reader attached an NTP-slewed CLOCK_REALTIME host_wall_ns,
        # ReferenceSink.wall_time derives wall time from started_wall_ns + host_ns delta.
        pkt = Packet('hand/imu', 0, 10_500_000_000, b'x', 'imu',
                     meta={'host_wall_ns': 1_700_000_000_999_000_000})
        assert sink.wall_time(pkt) == 1_700_000_000_500_000_000
    finally:
        sink.finish()


def test_linux_dispatch_keeps_existing_capture_and_control(monkeypatch):
    from collector.devices.ego_yctc.v4l2 import V4l2H264Capture, YctcControl
    monkeypatch.setattr(sys, 'platform', 'linux')
    assert type(camera.ego_capture('/dev/video0', 3200, 1200, 30, 32)) is V4l2H264Capture
    assert type(camera.ego_control('/dev/video0', 'vendor.py')) is YctcControl


class Sample:
    size = 7
    pts = 123456
    time_base = Fraction(1, 10_000_000)
    is_corrupt = False

    def __bytes__(self):
        return b'\x00\x00\x01\x06sei'


class Graph:
    def __init__(self, codec='h264'):
        self.streams = SimpleNamespace(video=[SimpleNamespace(
            codec_context=SimpleNamespace(name=codec), width=3200, height=1200)])
        self.flags = 0
        self.closed = False

    def demux(self, **kwargs):
        yield Sample()

    def close(self):
        self.closed = True


def test_windows_starts_graph_only_at_start_and_retains_packet_and_timestamp(monkeypatch):
    import av
    calls = []
    graph = Graph()
    def open_graph(*args, **kwargs):
        calls.append((args, kwargs))
        return graph
    monkeypatch.setattr(av, 'open', open_graph)
    capture = DirectShowH264Capture('bound-path', 3200, 1200)
    assert capture.prepare()['sequence_origin'] == 'sdk_packet_counter'
    assert calls == []
    capture.start()
    frame = capture.read(0)
    assert frame.payload == bytes(Sample())
    assert frame.driver_timestamp_ns == 12_345_600
    assert frame.driver_timestamp_clock == 'directshow_reference'
    assert calls[0][1]['options']['use_video_device_timestamps'] == '1'
    capture.close()
    assert graph.closed


def test_windows_rejects_format_substitution_and_closes_graph(monkeypatch):
    import av
    graph = Graph(codec='mjpeg')
    monkeypatch.setattr(av, 'open', lambda *a, **kw: graph)
    capture = DirectShowH264Capture('bound-path', 3200, 1200)
    with pytest.raises(CaptureError, match='native H.264'):
        capture.start()
    assert graph.closed and capture.container is None
