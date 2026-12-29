"""Bounded MPP window bridge for non-keyframe H.264 starts on RV1126B."""
from __future__ import annotations

import queue
import threading

from .mpp import MPPDecoder, create_encoder


class MPPWindowBridge:
    """Decode pre-window + in-window H.264 via MPP, drop pre-window frames, stream-encode in-window."""

    def __init__(self, path, width, height, fps=30, *, worker=None, bsp=None,
                 queue_capacity=16, timeout_s=30):
        self.path, self.width, self.height, self.fps = path, width, height, fps
        self.worker, self.bsp, self.timeout_s = worker, bsp, timeout_s
        self._queue: queue.Queue = queue.Queue(maxsize=queue_capacity)
        self._primed = 0
        self._submitted = 0
        self._error: Exception | None = None
        self._encoder = create_encoder(path, width, height, fps, worker=worker, bsp=bsp)
        self._decoder = MPPDecoder('h264', width, height, fps, worker=worker, bsp=bsp, timeout_s=timeout_s)
        self._thread = threading.Thread(target=self._run, name='mpp-window-bridge', daemon=True)
        self._thread.start()

    def prime(self, payload: bytes, pts_ns: int = 0, duration_ns: int = 0) -> None:
        if self._error is not None:
            raise self._error
        self._primed += 1
        self._queue.put(('prime', payload, pts_ns, duration_ns))

    def write(self, payload: bytes, pts_ns: int, duration_ns: int) -> None:
        if self._error is not None:
            raise self._error
        self._submitted += 1
        self._queue.put(('write', payload, pts_ns, duration_ns))

    def end_input(self) -> None:
        if not getattr(self, '_input_ended', False):
            self._input_ended = True
            self._queue.put(None)

    def _run(self) -> None:
        skip_remaining = 0
        out_meta: queue.Queue = queue.Queue()

        def source_packets():
            nonlocal skip_remaining
            while True:
                item = self._queue.get()
                if item is None:
                    return
                kind, payload, pts_ns, duration_ns = item
                if kind == 'prime':
                    skip_remaining += 1
                    yield payload, pts_ns, duration_ns
                else:
                    out_meta.put((pts_ns, duration_ns))
                    yield payload, pts_ns, duration_ns

        try:
            skipped = 0
            for frame in self._decoder.decode(source_packets(), idle_timeout=True):
                if skipped < skip_remaining:
                    skipped += 1
                    continue
                pts_ns, duration_ns = out_meta.get(timeout=self.timeout_s)
                self._encoder.write(frame.data, pts_ns, duration_ns)
        except Exception as exc:
            self._error = exc

    def abort(self) -> None:
        self._input_ended = True
        try:
            while True:
                self._queue.get_nowait()
        except queue.Empty:
            pass
        try:
            self._queue.put_nowait(None)
        except queue.Full:
            pass
        try:
            self._encoder.abort()
        except Exception:
            pass
        self._thread.join(timeout=2.0)

    def close(self) -> dict:
        self.end_input()
        self._thread.join(timeout=self.timeout_s)
        self._encoder.end_input()
        report = self._encoder.wait(self.timeout_s)
        if self._error is not None:
            raise RuntimeError(f'MPP window bridge failed: {self._error}') from self._error
        return {**report, 'window_bridge': 'mpp', 'primed_frames': self._primed}


class H264PrefixBridge:
    """Bridge only the non-keyframe H.264 prefix before the next camera IDR.

    Re-encodes the short leading non-IDR segment (typically < 1 GOP) into valid
    Annex-B H.264 starting with an IDR keyframe while preserving original SEI
    NAL units, so the MPP worker remains 100% zero-copy H.264 passthrough for
    the entire rest of the recording.
    """

    def __init__(self, width: int, height: int, fps: float = 30.0):
        import av
        from .ffmpeg import MUX_TIME_BASE, _extract_sei_nals
        self._av = av
        self._time_base = MUX_TIME_BASE
        self._extract_sei = _extract_sei_nals
        self._last_pts_us: int | None = None
        self.width, self.height, self.fps = width, height, fps
        self._decoder = av.CodecContext.create('h264', 'r')
        self._decoder.thread_count = 1
        self._encoder = None
        self.primed_frames = 0
        self.bridged_frames = 0

    def prime(self, payload: bytes) -> None:
        try:
            self._decoder.decode(self._av.Packet(payload))
        except Exception:
            pass
        self.primed_frames += 1

    def bridge(self, payload: bytes, pts_ns: int, *, force_idr: bool = False) -> bytes:
        frames = self._decoder.decode(self._av.Packet(payload))
        if len(frames) != 1:
            raise ValueError(f'H.264 prefix bridge expected 1 decoded frame, got {len(frames)}')
        if self._encoder is None:
            from fractions import Fraction
            enc = self._av.CodecContext.create('libx264', 'w')
            enc.width, enc.height = self.width, self.height
            enc.pix_fmt = 'yuv420p'
            enc.time_base = self._time_base
            enc.framerate = Fraction(round(self.fps), 1)
            enc.max_b_frames = 0
            enc.gop_size = max(1, round(self.fps))
            enc.thread_count = 2
            enc.options = {'preset': 'ultrafast', 'tune': 'zerolatency', 'crf': '28',
                           'x264-params': 'repeat-headers=1:annexb=1'}
            enc.open()
            self._encoder = enc
        picture = frames[0].reformat(width=self.width, height=self.height, format='yuv420p')
        pts_us = round(pts_ns / 1000)
        if self._last_pts_us is not None and pts_us <= self._last_pts_us:
            pts_us = self._last_pts_us + 1
        self._last_pts_us = pts_us
        picture.pts = pts_us
        picture.time_base = self._time_base
        picture.pict_type = 1 if force_idr else 0
        encoded = b''.join(bytes(pkt) for pkt in self._encoder.encode(picture))
        if not encoded:
            raise ValueError('H.264 prefix bridge encoder produced no packet')
        self.bridged_frames += 1
        return self._extract_sei(payload) + encoded

    def release(self) -> None:
        self._decoder = None
        self._encoder = None
