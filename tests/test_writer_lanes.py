"""Stream isolation, shared byte/item caps, FIFO and pre-capture encoder readiness."""
import queue
import threading
import time
from types import SimpleNamespace

import pytest

from collector.core.lanes import LaneQueue
from collector.core.packet import Packet
from collector.storage.reference import ReferenceSink


def packet(stream, seq=0, size=100):
    return Packet(stream, seq, seq, b"x" * size, "mjpeg")


def test_budget_includes_inflight_jobs_and_is_shared_not_multiplied():
    lanes = LaneQueue(2, 150, lambda job: len(job[2].payload))
    lanes.register("a"); lanes.register("b")
    lanes.put_nowait("a", ("packet", "a/image", packet("a/image")))
    job, size = lanes.get("a")
    with pytest.raises(queue.Full):
        lanes.put_nowait("b", ("packet", "b/image", packet("b/image")))
    assert lanes.snapshot()["bytes"] == 100
    lanes.task_done("a", size)
    lanes.put_nowait("b", ("packet", "b/image", packet("b/image")))
    assert lanes.snapshot()["peak_bytes"] <= 150
    lanes.close()


def test_one_blocked_video_does_not_block_another_stream():
    entered, release = threading.Event(), threading.Event()
    seen = []
    class Slow:
        def packet(self, packet, *, window_meta=None):
            entered.set(); release.wait(2)
    class Fast:
        def packet(self, packet, *, window_meta=None):
            seen.append(packet.seq)
    sink = object.__new__(ReferenceSink)
    # Simulate an accepted packet from the recording window. This test isolates writer queues.
    sink.window=SimpleNamespace(submit=lambda p:sink._emit_window_packet(p,{}))
    sink.errors=[]; sink._error_lock=threading.Lock()
    sink.queue=LaneQueue(16, 4096, lambda job:len(job[2].payload))
    sink.video={"slow/image":Slow(), "fast/image":Fast()}
    sink.hands={}; sink.hand_streams={}; sink.grips={}; sink.threads={}
    sink._start_lane("video:slow/image"); sink._start_lane("video:fast/image")
    try:
        sink.submit(packet("slow/image"))
        assert entered.wait(1)
        for seq in range(8):sink.submit(packet("fast/image",seq))
        end=time.monotonic()+1
        while len(seen)<8 and time.monotonic()<end:time.sleep(.005)
        assert seen==list(range(8))
        stats=sink.queue.snapshot()
        assert stats["lanes"]["video:slow/image"]["in_flight"]==1
        assert stats["lanes"]["video:fast/image"]["completed"]==8
        assert not sink.errors
    finally:
        release.set(); sink.queue.close()
        for thread in sink.threads.values():thread.join(2)


def test_failed_lane_releases_pending_budget_and_records_discard_not_success():
    lanes=LaneQueue(4,1000,lambda job:len(job[2].payload))
    lanes.register("bad")
    for seq in range(3):lanes.put_nowait("bad",("packet","a/image",packet("a/image",seq)))
    _,size=lanes.get("bad")
    lanes.task_done("bad",size,"injected failure")
    stats=lanes.snapshot()
    assert stats["bytes"]==stats["items"]==0
    assert stats["lanes"]["bad"]["discarded"]==2
    assert stats["lanes"]["bad"]["completed"]==0
    with pytest.raises(EOFError):lanes.get("bad")


def test_ffmpeg_worker_is_ready_before_first_frame_and_uses_native_frame_path(tmp_path,monkeypatch):
    from collector.media.ffmpeg import FFmpegVideoWriter,FFmpegDecoder
    from collector.media.process import VideoProcess
    from test_media import images
    # The writer must no longer invoke the public RGB-bytes conversion API.
    monkeypatch.setattr(FFmpegDecoder,"decode",lambda *args:pytest.fail("unnecessary RGB copy"))
    writer=FFmpegVideoWriter(tmp_path/"direct.mp4","mjpeg",64,48,hardware="software")
    for i,data in enumerate(images(count=3)):writer.write(data,i*33333333,33333333)
    assert writer.close()["frames_in"]==3
    process=VideoProcess(tmp_path/"worker.mp4","mjpeg",64,48,30,hardware="software")
    process.wait_ready(5)
    assert process.submitted==0 and process.result["ready"]
    for i,data in enumerate(images(count=3)):process.write(data,i*33333333,33333333)
    process.end_input()
    report=process.wait(5)
    assert report["ready_handshake"] and report["startup_ms"]>=0
    assert report["frames_in"]==report["packets_out"]==3


def test_native_h264_mp4_flushes_fragments_before_close(tmp_path):
    import av
    from collector.media.ffmpeg import FFmpegVideoWriter
    from test_media import images
    path=tmp_path/'copy.mp4'
    writer=FFmpegVideoWriter(path,'h264',64,48,hardware='software')
    payloads=images('h264',12)
    for index,payload in enumerate(payloads[:8]):writer.write(payload,index*33333333,33333333)
    size=path.stat().st_size
    assert size>0
    for index,payload in enumerate(payloads[8:],8):writer.write(payload,index*33333333,33333333)
    writer.close()
    with av.open(str(path)) as container:
        packets=[packet for packet in container.demux(video=0) if packet.size]
    assert len(packets)==12 and sum(packet.is_keyframe for packet in packets)>=3
    assert path.stat().st_size>size


def test_encoder_prepare_failure_prevents_any_formal_capture(tmp_path,fast,monkeypatch):
    from collector.storage.video import VideoWriter
    from collector.core.session import run_session
    from test_output_selection import Camera
    camera=Camera();started=[]
    original=camera.start
    def start():started.append(True);return original()
    camera.start=start
    def fail(writer):raise RuntimeError('injected encoder preparation error')
    monkeypatch.setattr(VideoWriter,'prepare',fail)
    result=run_session([camera],tmp_path/'prepare_failed',duration_s=.1,settings=fast,
                       log=lambda _:None,storage={'hardware':'software'})
    assert result['status']=='failed' and not started
    assert result['counts']['ego/stereo']==0
    assert 'video:ego/stereo prepare: injected encoder preparation error' in result['errors']


def _read_mp4_mdhd_timescales(path) -> list[int]:
    import struct
    data = path.read_bytes()
    out, pos = [], 0
    while True:
        idx = data.find(b'mdhd', pos)
        if idx < 0:
            break
        version = data[idx + 4]
        timescale = struct.unpack_from('>I', data, idx + (24 if version == 1 else 16))[0]
        out.append(timescale)
        pos = idx + 4
    return out


def test_h264_mp4_locks_1mhz_timescale_direct_and_bridged(tmp_path):
    import av
    from fractions import Fraction
    from collector.media.ffmpeg import FFmpegVideoWriter, MUX_TIME_BASE
    from test_media import images

    payloads = images('h264', 12)  # index 0 is IDR, index 1.. includes non-IDR frames

    # 1) H.264 direct passthrough path
    direct = tmp_path / 'direct_h264.mp4'
    w1 = FFmpegVideoWriter(direct, 'h264', 64, 48, fps=30, hardware='software')
    for i, p in enumerate(payloads):
        w1.write(p, i * 33_333_333, 33_333_333)
    w1.close()
    assert _read_mp4_mdhd_timescales(direct) == [1_000_000]
    with av.open(str(direct)) as c:
        assert c.streams.video[0].time_base == MUX_TIME_BASE == Fraction(1, 1_000_000)

    # 2) Non-IDR first-frame bridge path (_encode_bridge)
    bridged = tmp_path / 'bridged_h264.mp4'
    w2 = FFmpegVideoWriter(bridged, 'h264', 64, 48, fps=30, hardware='software')
    w2.prime(payloads[0])
    for i, p in enumerate(payloads[1:]):
        w2.write(p, i * 33_333_333, 33_333_333)
    rep = w2.close()
    assert rep.get('bridged_frames', 0) > 0
    assert _read_mp4_mdhd_timescales(bridged) == [1_000_000]
    with av.open(str(bridged)) as c:
        assert c.streams.video[0].time_base == MUX_TIME_BASE == Fraction(1, 1_000_000)
