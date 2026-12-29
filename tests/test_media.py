"""Actual software FFmpeg encoding/decoding; MPP claims require a real board."""
from fractions import Fraction
import io
import json
import platform
import queue
import subprocess
import sys

import pytest

av=pytest.importorskip('av')
np=pytest.importorskip('numpy')

from collector.core.buffers import BudgetQueue
from collector.media.ffmpeg import FFmpegDecoder,FFmpegVideoWriter,png_bytes
from collector.media.process import VideoProcess
from collector.storage.config import TimeCompensation,ReferenceConfig


def images(codec='mjpeg',count=8):
    context=av.CodecContext.create('mjpeg' if codec=='mjpeg' else 'libx264','w')
    context.width=64;context.height=48;context.pix_fmt='yuvj420p' if codec=='mjpeg' else 'yuv420p'
    context.time_base=Fraction(1,30);context.thread_count=1;context.max_b_frames=0
    if codec=='h264':context.options={'preset':'ultrafast','tune':'zerolatency','g':'4'}
    packets=[]
    for i in range(count):
        frame=av.VideoFrame.from_ndarray(np.full((48,64,3),i*20,dtype=np.uint8),'rgb24')
        frame.pts=i;frame.time_base=Fraction(1,30)
        packets+=context.encode(frame)
    packets+=context.encode(None)
    return [bytes(packet) for packet in packets]


@pytest.mark.parametrize('encoding',['mjpeg','h264','rgb24'])
def test_real_ffmpeg_streaming_mp4_roundtrip(tmp_path,encoding):
    packets=images(encoding) if encoding!='rgb24' else [bytes([i*20])*(64*48*3) for i in range(8)]
    path=tmp_path/'video.mp4'
    writer=VideoProcess(path,encoding,64,48,30,hardware='software')
    for index,payload in enumerate(packets):writer.write(payload,index*33333333,33333333)
    writer.end_input();report=writer.wait(15)
    assert report['frames_in']==report['packets_out']==len(packets)==8
    assert report['faststart'] is False and report['streaming']
    with av.open(str(path)) as media:
        assert media.streams.video[0].time_base.denominator<=1_200_000
        frames=list(media.decode(video=0))
    assert len(frames)==8 and all((frame.width,frame.height)==(64,48) for frame in frames)
    assert [frame.pts for frame in frames]==sorted({frame.pts for frame in frames})
    if encoding!='h264':
        assert any(int(frame.pict_type)==2 for frame in frames)


def test_decoder_and_baseline_png_keep_dimensions():
    decoder=FFmpegDecoder('mjpeg','software')
    frame=decoder.decode(images(count=1)[0],123000)[0]
    assert frame.pts_ns==123000 and (frame.width,frame.height)==(64,48)
    with av.open(io.BytesIO(png_bytes(frame)),format='image2') as source:
        restored=next(source.decode(video=0))
    assert restored.to_ndarray(format='rgb24').tobytes()==frame.data
    auto_decoder=FFmpegDecoder('mjpeg','auto')
    auto_decoder.warmup(64,48)
    assert auto_decoder.selected=='software' and auto_decoder.failures=={}


def test_budget_queue_blocks_on_bytes_even_with_free_item_slots():
    buffer=BudgetQueue(8,10,len)
    buffer.put_nowait(b'12345678')
    with pytest.raises(queue.Full):buffer.put_nowait(b'123')
    assert buffer.snapshot()['rejected']==1 and buffer.snapshot()['peak_bytes']==8
    assert buffer.get()==b'12345678'
    buffer.task_done();buffer.put_nowait(b'123');assert buffer.snapshot()['bytes']==3


def test_default_compensation_is_configurable_and_versioned():
    value=TimeCompensation();before=value.snapshot()
    assert before[0]==0.0
    value.set_ms(12.5)
    assert value.snapshot()==(12.5,before[1]+1)
    with pytest.raises(ValueError):value.set_ms(float('nan'))


def test_mpp_does_not_pretend_to_work_on_an_x86_pc(tmp_path):
    if platform.machine().lower() in ('aarch64','arm64'):pytest.skip('non-Rockchip host guard test')
    with pytest.raises(RuntimeError,match='requires Linux aarch64'):
        ReferenceConfig(enabled=True,backend='mpp',hardware='required').preflight()



@pytest.mark.parametrize("write_log", [False, True])
def test_video_process_retains_recent_stderr(tmp_path, monkeypatch, write_log):
    script = (
        "import sys\n"
        "for index in range(300):\n"
        "    print(f'Cedar frame {index:03d} ' + 'x' * 1000, file=sys.stderr)\n"
        "sys.exit(7)\n"
    )
    popen = subprocess.Popen

    def start_worker(_args, **kwargs):
        return popen([sys.executable, "-c", script], **kwargs)

    monkeypatch.setattr(subprocess, "Popen", start_worker)
    log_path = tmp_path / "diagnostics" / "worker.log" if write_log else None
    writer = VideoProcess(tmp_path / "video.mp4", "mjpeg", 64, 48, 30, log_path=log_path)
    try:
        writer.end_input()
        with pytest.raises(RuntimeError, match=r"worker failed \(7\)") as error:
            writer.wait(10)

        lines = [f"Cedar frame {index:03d} " + "x" * 1000 for index in range(300)]
        assert list(writer.tail) == lines[-24:]
        assert str(error.value).split(": ", 1)[1].split("; ") == lines[-24:]
        if log_path is None:
            assert writer.log is None
        else:
            assert log_path.read_text().splitlines() == lines
    finally:
        writer.abort()
