"""Universal system-FFmpeg hardware transcoder & H.264 preview decoder.

Supports board-agnostic Linux hardware video acceleration exposed via system
``ffmpeg`` (without bundling board-specific BSP libraries):
  - ``rkmpp``: Rockchip MPP + RGA (RK3588 / RK3588S / RK3576 / RK3568, etc.)
      * Encode: ``mjpeg_rkmpp -> scale_rkrga=format=nv12 -> h264_rkmpp``
        (zero-copy DRM-PRIME) or ``mjpeg -> format=nv12 -> h264_rkmpp``
      * Preview decode: ``h264_rkmpp -> scale_rkrga=w:h:format=rgb24``
  - ``v4l2m2m``: Standard Linux V4L2 Memory-to-Memory (Raspberry Pi, i.MX, etc.)
      * Encode: ``mjpeg -> format=nv12 -> h264_v4l2m2m``
      * Preview decode: ``h264_v4l2m2m -> scale=w:h,format=rgb24``
"""
from __future__ import annotations

from collections import deque
from fractions import Fraction
import io
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
from typing import Any

from .ffmpeg import FFmpegVideoWriter, frame_png_bytes

_START_CODE = b'\x00\x00\x00\x01'
_PROBE_ENCODE_CACHE: dict[str, dict[str, dict[str, Any]]] = {}
_PROBE_DECODE_CACHE: dict[str, dict[str, dict[str, Any]]] = {}
_SAMPLE_H264_CACHE: bytes | None = None


def _clean_host_env() -> dict[str, str]:
    """Strip portable bundle LD_LIBRARY_PATH so system MPP/RGA/V4L2 libs load cleanly."""
    env = os.environ.copy()
    env.pop('LD_LIBRARY_PATH', None)
    return env


def find_system_ffmpeg() -> Path | None:
    if not sys.platform.startswith('linux'):
        return None
    candidates: list[str] = ['/usr/bin/ffmpeg', '/usr/local/bin/ffmpeg']
    found = shutil.which('ffmpeg')
    if found and found not in candidates:
        candidates.append(found)
    for cand in candidates:
        p = Path(cand)
        if p.is_file() and os.access(p, os.X_OK):
            return p
    return None


def _sample_h264_idr() -> bytes | None:
    global _SAMPLE_H264_CACHE
    if _SAMPLE_H264_CACHE is not None:
        return _SAMPLE_H264_CACHE
    try:
        import av
        enc = av.CodecContext.create('libx264', 'w')
        enc.width, enc.height = 192, 128
        enc.pix_fmt = 'yuv420p'
        enc.time_base = Fraction(1, 30)
        enc.framerate = Fraction(30, 1)
        enc.max_b_frames = 0
        enc.options = {'preset': 'ultrafast', 'tune': 'zerolatency'}
        enc.open()
        frame = av.VideoFrame(192, 128, 'yuv420p')
        for pl in frame.planes:
            pl.update(bytes(pl.buffer_size))
        frame.pts = 0
        frame.time_base = Fraction(1, 30)
        raw = b''.join(bytes(p) for p in enc.encode(frame) + enc.encode(None))
        if raw:
            _SAMPLE_H264_CACHE = raw
            return raw
    except Exception:
        return None
    return None


def _active_test_sys_encode(exe: Path, encoder: str, extra_args: list[str]) -> tuple[bool, str]:
    cmd = [
        str(exe), '-hide_banner', '-loglevel', 'error',
        '-f', 'lavfi', '-i', 'color=c=black:s=192x128:r=30:d=0.1',
        '-frames:v', '2',
        '-vf', 'format=nv12',
        '-c:v', encoder, *extra_args,
        '-f', 'h264', 'pipe:1',
    ]
    try:
        res = subprocess.run(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            env=_clean_host_env(), timeout=6,
        )
        if res.returncode == 0 and _START_CODE in res.stdout:
            return True, ''
        return False, res.stderr.decode('utf-8', 'replace').strip()[-240:] or f'rc={res.returncode}'
    except Exception as exc:
        return False, str(exc)[:240]


def _active_test_sys_decode(exe: Path, mode: str, sample: bytes) -> tuple[bool, str]:
    r_fd, w_fd = os.pipe()
    try:
        if mode == 'rkmpp':
            cmd = [
                str(exe), '-hide_banner', '-loglevel', 'error',
                '-hwaccel', 'rkmpp', '-hwaccel_output_format', 'drm_prime', '-afbc', 'off',
                '-deint', '0', '-c:v', 'h264_rkmpp', '-f', 'h264', '-i', 'pipe:0',
                '-vf', 'scale_rkrga=w=192:h=128:format=bgra,hwdownload,format=bgra',
                '-frames:v', '1', '-f', 'rawvideo', '-pix_fmt', 'bgra', f'pipe:{w_fd}',
            ]
        elif mode == 'rkmpp_swscale':
            cmd = [
                str(exe), '-hide_banner', '-loglevel', 'error',
                '-deint', '0', '-c:v', 'h264_rkmpp', '-f', 'h264', '-i', 'pipe:0',
                '-vf', 'scale=192:128,format=bgra',
                '-frames:v', '1', '-f', 'rawvideo', '-pix_fmt', 'bgra', f'pipe:{w_fd}',
            ]
        elif mode == 'v4l2m2m':
            cmd = [
                str(exe), '-hide_banner', '-loglevel', 'error',
                '-c:v', 'h264_v4l2m2m', '-f', 'h264', '-i', 'pipe:0',
                '-vf', 'scale=192:128,format=bgra',
                '-frames:v', '1', '-f', 'rawvideo', '-pix_fmt', 'bgra', f'pipe:{w_fd}',
            ]
        else:
            return False, f'unknown mode {mode}'

        proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
            pass_fds=(w_fd,),
            close_fds=True,
            env=_clean_host_env(),
        )
        os.close(w_fd)
        w_fd = -1
        out_chunks: list[bytes] = []
        def _read_out() -> None:
            try:
                while True:
                    chunk = os.read(r_fd, 65536)
                    if not chunk:
                        break
                    out_chunks.append(chunk)
            except OSError:
                pass
        reader = threading.Thread(target=_read_out, daemon=True)
        reader.start()
        try:
            _, err_bytes = proc.communicate(input=sample, timeout=6)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            reader.join(timeout=1.0)
            return False, 'decode probe timed out'
        reader.join(timeout=2.0)
        total_out = sum(len(c) for c in out_chunks)
        expected = 192 * 128 * 4
        if proc.returncode == 0 and total_out == expected:
            return True, ''
        return False, err_bytes.decode('utf-8', 'replace').strip()[-240:] or f'rc={proc.returncode} bytes={total_out}'
    except Exception as exc:
        return False, str(exc)[:240]
    finally:
        if w_fd >= 0:
            try:
                os.close(w_fd)
            except OSError:
                pass
        try:
            os.close(r_fd)
        except OSError:
            pass


def probe_sys_ffmpeg_encoders(*, force_refresh: bool = False) -> dict[str, dict[str, Any]]:
    """Actively probe available Linux system-FFmpeg hardware H.264 encoders."""
    exe = find_system_ffmpeg()
    if exe is None:
        return {}
    key = str(exe)
    if not force_refresh and key in _PROBE_ENCODE_CACHE:
        return {k: dict(v) for k, v in _PROBE_ENCODE_CACHE[key].items()}
    env = _clean_host_env()
    try:
        enc_txt = subprocess.check_output(
            [str(exe), '-hide_banner', '-encoders'], stderr=subprocess.DEVNULL,
            text=True, env=env, timeout=5,
        )
        dec_txt = subprocess.check_output(
            [str(exe), '-hide_banner', '-decoders'], stderr=subprocess.DEVNULL,
            text=True, env=env, timeout=5,
        )
        flt_txt = subprocess.check_output(
            [str(exe), '-hide_banner', '-filters'], stderr=subprocess.DEVNULL,
            text=True, env=env, timeout=5,
        )
    except Exception:
        return {}

    results: dict[str, dict[str, Any]] = {}

    if 'h264_rkmpp' in enc_txt:
        if Path('/dev/mpp_service').exists() and os.access('/dev/mpp_service', os.R_OK | os.W_OK):
            ok, reason = _active_test_sys_encode(exe, 'h264_rkmpp', ['-rc_mode', 'CQP', '-qp_init', '28', '-g', '30'])
            has_zerocopy = ('mjpeg_rkmpp' in dec_txt) and ('scale_rkrga' in flt_txt)
            results['rkmpp'] = {
                'id': 'rkmpp',
                'available': ok,
                'hardware': True,
                'ffmpeg': str(exe),
                'mode': 'rkmpp_zerocopy' if has_zerocopy else 'mjpeg_sw_h264_rkmpp',
                'decoder': 'mjpeg_rkmpp' if has_zerocopy else 'mjpeg',
                'encoder': 'h264_rkmpp',
                'label': 'Rockchip MPP 硬件编码 (h264_rkmpp)',
                'reason': reason,
            }
        else:
            results['rkmpp'] = {
                'id': 'rkmpp',
                'available': False,
                'hardware': True,
                'ffmpeg': str(exe),
                'encoder': 'h264_rkmpp',
                'label': 'Rockchip MPP 硬件编码 (h264_rkmpp)',
                'reason': '/dev/mpp_service 不可用或无读写权限',
            }

    if 'h264_v4l2m2m' in enc_txt:
        ok, reason = _active_test_sys_encode(exe, 'h264_v4l2m2m', ['-b:v', '4M', '-g', '30'])
        results['v4l2m2m'] = {
            'id': 'v4l2m2m',
            'available': ok,
            'hardware': True,
            'ffmpeg': str(exe),
            'mode': 'mjpeg_sw_h264_v4l2m2m',
            'decoder': 'mjpeg',
            'encoder': 'h264_v4l2m2m',
            'label': 'Linux V4L2 硬件编码 (h264_v4l2m2m)',
            'reason': reason,
        }

    _PROBE_ENCODE_CACHE[key] = results
    return {k: dict(v) for k, v in results.items()}


def probe_sys_ffmpeg_decoders(*, force_refresh: bool = False) -> dict[str, dict[str, Any]]:
    """Actively probe available Linux system-FFmpeg hardware H.264 preview decoders."""
    exe = find_system_ffmpeg()
    if exe is None:
        return {}
    key = str(exe)
    if not force_refresh and key in _PROBE_DECODE_CACHE:
        return {k: dict(v) for k, v in _PROBE_DECODE_CACHE[key].items()}
    sample = _sample_h264_idr()
    if not sample:
        return {}
    env = _clean_host_env()
    try:
        dec_txt = subprocess.check_output(
            [str(exe), '-hide_banner', '-decoders'], stderr=subprocess.DEVNULL,
            text=True, env=env, timeout=5,
        )
        flt_txt = subprocess.check_output(
            [str(exe), '-hide_banner', '-filters'], stderr=subprocess.DEVNULL,
            text=True, env=env, timeout=5,
        )
    except Exception:
        return {}

    results: dict[str, dict[str, Any]] = {}

    if 'h264_rkmpp' in dec_txt and Path('/dev/mpp_service').exists() and os.access('/dev/mpp_service', os.R_OK | os.W_OK):
        has_rga = 'scale_rkrga' in flt_txt
        ok, reason = _active_test_sys_decode(exe, 'rkmpp' if has_rga else 'rkmpp_swscale', sample)
        mode = 'rkmpp' if (ok and has_rga) else 'rkmpp_swscale'
        if not ok and has_rga:
            ok, reason = _active_test_sys_decode(exe, 'rkmpp_swscale', sample)
        results['rkmpp'] = {
            'id': 'rkmpp',
            'available': ok,
            'hardware': True,
            'ffmpeg': str(exe),
            'mode': mode,
            'decoder': 'h264_rkmpp',
            'label': 'Rockchip MPP 硬件解码 (h264_rkmpp + RGA)' if mode == 'rkmpp' else 'Rockchip MPP 硬件解码 (h264_rkmpp)',
            'reason': reason,
        }

    if 'h264_v4l2m2m' in dec_txt:
        ok, reason = _active_test_sys_decode(exe, 'v4l2m2m', sample)
        results['v4l2m2m'] = {
            'id': 'v4l2m2m',
            'available': ok,
            'hardware': True,
            'ffmpeg': str(exe),
            'mode': 'v4l2m2m',
            'decoder': 'h264_v4l2m2m',
            'label': 'Linux V4L2 硬件解码 (h264_v4l2m2m)',
            'reason': reason,
        }

    _PROBE_DECODE_CACHE[key] = results
    return {k: dict(v) for k, v in results.items()}


def _iter_annexb_aus(fd: int):
    """Yield complete H.264 Annex-B Access Units from a raw pipe fd."""
    buf = bytearray()
    cur_au = bytearray()
    has_vcl = False

    def _push_nal(nal: bytes) -> bytes | None:
        nonlocal cur_au, has_vcl
        if len(nal) < 5:
            return None
        ntype = nal[4] & 0x1F
        out = None
        if has_vcl and ntype in (1, 2, 3, 4, 5, 6, 7, 8, 9):
            out = bytes(cur_au)
            cur_au = bytearray()
            has_vcl = False
        cur_au.extend(nal)
        if 1 <= ntype <= 5:
            has_vcl = True
        return out

    while True:
        chunk = os.read(fd, 65536)
        if not chunk:
            break
        buf.extend(chunk)
        pos = buf.find(_START_CODE)
        if pos < 0:
            if len(buf) > 4:
                del buf[:-4]
            continue
        while True:
            nxt = buf.find(_START_CODE, pos + 4)
            if nxt < 0:
                if pos > 0:
                    del buf[:pos]
                break
            au = _push_nal(bytes(buf[pos:nxt]))
            if au is not None:
                yield au
            pos = nxt
    if buf:
        pos = buf.find(_START_CODE)
        if pos >= 0:
            au = _push_nal(bytes(buf[pos:]))
            if au is not None:
                yield au
    if cur_au and has_vcl:
        yield bytes(cur_au)


class SysFfmpegVideoWriter:
    """Streams MJPEG frames through system FFmpeg hardware (rkmpp / v4l2m2m) into FFmpegVideoWriter."""

    def __init__(
        self,
        path,
        encoding,
        width,
        height,
        fps,
        *,
        hw_backend: str = 'rkmpp',
        hardware: str = 'auto',
        baseline=None,
        baseline_frames: int = 0,
    ):
        if encoding != 'mjpeg':
            raise ValueError('SysFfmpegVideoWriter only handles mjpeg input')
        probed = probe_sys_ffmpeg_encoders().get(hw_backend)
        if not probed or not probed.get('available'):
            reason = (probed or {}).get('reason') or f'{hw_backend} hardware encoder unavailable'
            raise RuntimeError(reason)

        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self._fps_int = max(1, round(self.fps))
        self._hw_backend = hw_backend
        self._mode = str(probed['mode'])
        self._decoder_name = str(probed['decoder'])
        self._encoder_name = str(probed['encoder'])
        self._ffmpeg = str(probed['ffmpeg'])
        self._baseline = Path(baseline) if baseline else None
        self._baseline_frames = int(baseline_frames or 0)
        self._baseline_pending: list[tuple[int, bytes]] = []
        self.frames_in = 0
        self._closed = False
        self._in_mux = None
        self._in_stream = None
        self._in_pts = 0
        self._ts_queue: deque[tuple[int, int | None]] = deque()
        self._ts_lock = threading.Lock()
        self._reader_error: BaseException | None = None
        self._stderr_tail: deque[str] = deque(maxlen=24)

        r_fd, w_fd = os.pipe()
        if self._mode == 'rkmpp_zerocopy':
            qp = os.environ.get('COLLECTOR_MPP_QP', '28').strip() or '28'
            rc_mode = os.environ.get('COLLECTOR_RKMPP_RC_MODE', 'CQP').strip() or 'CQP'
            cmd = [
                self._ffmpeg, '-hide_banner', '-loglevel', 'error',
                '-hwaccel', 'rkmpp', '-hwaccel_output_format', 'drm_prime', '-afbc', 'off',
                '-c:v', 'mjpeg_rkmpp', '-f', 'nut', '-i', 'pipe:0',
                '-vf', 'scale_rkrga=format=nv12',
                '-c:v', 'h264_rkmpp', '-rc_mode', rc_mode, '-qp_init', qp, '-g', str(self._fps_int),
                '-f', 'h264', '-flush_packets', '1', f'pipe:{w_fd}',
            ]
        elif self._hw_backend == 'rkmpp':
            qp = os.environ.get('COLLECTOR_MPP_QP', '28').strip() or '28'
            rc_mode = os.environ.get('COLLECTOR_RKMPP_RC_MODE', 'CQP').strip() or 'CQP'
            cmd = [
                self._ffmpeg, '-hide_banner', '-loglevel', 'error',
                '-f', 'nut', '-i', 'pipe:0',
                '-vf', 'format=nv12',
                '-c:v', 'h264_rkmpp', '-rc_mode', rc_mode, '-qp_init', qp, '-g', str(self._fps_int),
                '-f', 'h264', '-flush_packets', '1', f'pipe:{w_fd}',
            ]
        elif self._hw_backend == 'v4l2m2m':
            bitrate = os.environ.get('COLLECTOR_V4L2_BITRATE', '6M').strip() or '6M'
            cmd = [
                self._ffmpeg, '-hide_banner', '-loglevel', 'error',
                '-f', 'nut', '-i', 'pipe:0',
                '-vf', 'format=nv12',
                '-c:v', 'h264_v4l2m2m', '-b:v', bitrate, '-g', str(self._fps_int),
                '-f', 'h264', '-flush_packets', '1', f'pipe:{w_fd}',
            ]
        else:
            os.close(r_fd)
            os.close(w_fd)
            raise ValueError(f'unsupported system ffmpeg hw_backend: {hw_backend}')

        self._out_rfd = r_fd
        self._muxer = FFmpegVideoWriter(
            path, 'h264', self.width, self.height, self.fps,
            hardware='software', baseline=None, baseline_frames=0,
        )
        try:
            self._proc = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                pass_fds=(w_fd,),
                close_fds=True,
                env=_clean_host_env(),
            )
        except Exception:
            os.close(r_fd)
            os.close(w_fd)
            self._muxer.close()
            raise
        os.close(w_fd)
        self._reader_thread = threading.Thread(target=self._drain_stdout, daemon=True)
        self._stderr_thread = threading.Thread(target=self._drain_stderr, daemon=True)
        self._reader_thread.start()
        self._stderr_thread.start()

    def _drain_stderr(self) -> None:
        assert self._proc.stderr is not None
        try:
            for line in iter(self._proc.stderr.readline, b''):
                text = line.decode('utf-8', errors='replace').strip()
                if text:
                    self._stderr_tail.append(text)
        finally:
            try:
                self._proc.stderr.close()
            except OSError:
                pass

    def _drain_stdout(self) -> None:
        try:
            for au in _iter_annexb_aus(self._out_rfd):
                with self._ts_lock:
                    if not self._ts_queue:
                        raise RuntimeError(f'{self._encoder_name} produced more AUs than submitted MJPEG frames')
                    pts_ns, dur_ns = self._ts_queue.popleft()
                self._muxer.write(au, pts_ns, dur_ns)
        except BaseException as exc:
            self._reader_error = exc
        finally:
            try:
                os.close(self._out_rfd)
            except OSError:
                pass

    def _flush_one_baseline(self) -> None:
        if not self._baseline_pending or self._baseline is None:
            return
        import av
        idx, mjpeg_bytes = self._baseline_pending.pop(0)
        with av.open(io.BytesIO(mjpeg_bytes), format='mjpeg') as c:
            for fr in c.decode(video=0):
                self._baseline.mkdir(parents=True, exist_ok=True)
                (self._baseline / f'frame-{idx:02d}.png').write_bytes(
                    frame_png_bytes(fr.reformat(format='rgb24'))
                )
                break

    def prime(self, payload: bytes) -> None:
        return

    def write(self, payload: bytes, pts: int, duration: int | None = None) -> None:
        import av
        if self._closed:
            raise RuntimeError('SysFfmpegVideoWriter already closed')
        if self._reader_error is not None:
            raise RuntimeError(f'{self._hw_backend} mux error: {self._reader_error}') from self._reader_error
        if self._proc.poll() is not None:
            detail = '; '.join(self._stderr_tail)
            raise RuntimeError(f'{self._hw_backend} ffmpeg exited early ({self._proc.returncode}): {detail}')

        if self._in_mux is None:
            with av.open(io.BytesIO(payload), format='mjpeg') as tpl:
                self._in_mux = av.open(self._proc.stdin, mode='w', format='nut')
                self._in_stream = self._in_mux.add_stream_from_template(tpl.streams.video[0])

        if self._baseline is not None and self.frames_in < self._baseline_frames:
            self._baseline_pending.append((self.frames_in, payload))
        elif self._baseline_pending and self.frames_in >= 60:
            self._flush_one_baseline()

        with self._ts_lock:
            self._ts_queue.append((int(pts), int(duration) if duration is not None else None))

        pkt = av.Packet(payload)
        pkt.stream = self._in_stream
        pkt.pts = pkt.dts = self._in_pts
        pkt.time_base = Fraction(1, self._fps_int)
        self._in_pts += 1
        self._in_mux.mux(pkt)
        self.frames_in += 1

    def report(self) -> dict[str, Any]:
        rep = self._muxer.report()
        rep.update({
            'backend': self._hw_backend,
            'input': 'mjpeg',
            'decoder': self._decoder_name,
            'encoder': self._encoder_name,
            'hardware_used': True,
            'frames_in': self.frames_in,
        })
        return rep

    def close(self) -> dict[str, Any]:
        if self._closed:
            return self.report()
        self._closed = True
        close_err: BaseException | None = None
        try:
            if self._in_mux is not None:
                try:
                    self._in_mux.close()
                except Exception as exc:
                    close_err = exc
                self._in_mux = None
            if self._proc.stdin and not self._proc.stdin.closed:
                try:
                    self._proc.stdin.close()
                except OSError:
                    pass
            self._reader_thread.join(timeout=20.0)
            self._stderr_thread.join(timeout=5.0)
            if self._proc.poll() is None:
                try:
                    self._proc.wait(timeout=15.0)
                except subprocess.TimeoutExpired:
                    self._proc.terminate()
                    try:
                        self._proc.wait(timeout=3.0)
                    except subprocess.TimeoutExpired:
                        self._proc.kill()
                        self._proc.wait()
            while self._baseline_pending:
                self._flush_one_baseline()
        finally:
            mux_rep = self._muxer.close()

        if self._reader_error is not None:
            raise RuntimeError(f'{self._hw_backend} mux error: {self._reader_error}') from self._reader_error
        if close_err is not None:
            raise RuntimeError(f'{self._hw_backend} input close error: {close_err}') from close_err
        if self._proc.returncode != 0:
            detail = '; '.join(self._stderr_tail)
            raise RuntimeError(f'{self._hw_backend} ffmpeg failed ({self._proc.returncode}): {detail}')
        if mux_rep.get('packets_out') != self.frames_in:
            raise RuntimeError(
                f'{self._hw_backend} frame count mismatch: in={self.frames_in}, out={mux_rep.get("packets_out")}'
            )
        mux_rep.update({
            'backend': self._hw_backend,
            'input': 'mjpeg',
            'decoder': self._decoder_name,
            'encoder': self._encoder_name,
            'hardware_used': True,
            'frames_in': self.frames_in,
        })
        return mux_rep


class SysFfmpegH264PreviewDecoder:
    """Low-latency H.264 hardware preview decoder via system FFmpeg (rkmpp / v4l2m2m).

    Accepts raw Annex-B H.264 access units and continuously decodes + hardware-scales
    to compact ``rgb24`` frames, keeping only the newest frame in a non-blocking slot.
    """

    def __init__(self, hw_backend: str, src_width: int, src_height: int, *, max_width: int = 640, pix_fmt: str = 'rgb24'):
        probed = probe_sys_ffmpeg_decoders().get(hw_backend)
        if not probed or not probed.get('available'):
            raise RuntimeError(f'{hw_backend} H.264 hardware preview decoder unavailable')
        self.hw_backend = hw_backend
        self.src_width = int(src_width)
        self.src_height = int(src_height)
        self.pix_fmt = 'bgra' if pix_fmt == 'bgra' else 'rgb24'
        self._bpp = 4 if self.pix_fmt == 'bgra' else 3
        self.out_width = min(self.src_width, int(max_width))
        self.out_height = max(2, round(self.src_height * self.out_width / max(1, self.src_width) / 2) * 2)
        # RGA prefers even/aligned widths (multiple of 4)
        self.out_width = max(4, (self.out_width // 4) * 4)
        self.out_height = max(2, (self.out_height // 2) * 2)
        self._frame_bytes = self.out_width * self.out_height * self._bpp
        self._mode = str(probed['mode'])
        exe = str(probed['ffmpeg'])

        r_fd, w_fd = os.pipe()
        if self._mode == 'rkmpp':
            cmd = [
                exe, '-hide_banner', '-loglevel', 'error',
                '-fflags', '+nobuffer', '-flags', 'low_delay',
                '-probesize', '32768', '-analyzeduration', '0', '-fpsprobesize', '0',
                '-hwaccel', 'rkmpp', '-hwaccel_output_format', 'drm_prime', '-afbc', 'off',
                '-deint', '0', '-c:v', 'h264_rkmpp', '-f', 'h264', '-framerate', '30', '-i', 'pipe:0',
                '-vf', f'scale_rkrga=w={self.out_width}:h={self.out_height}:format={self.pix_fmt},hwdownload,format={self.pix_fmt}',
                '-f', 'rawvideo', '-pix_fmt', self.pix_fmt, '-flush_packets', '1', f'pipe:{w_fd}',
            ]
        elif self._mode == 'rkmpp_swscale':
            cmd = [
                exe, '-hide_banner', '-loglevel', 'error',
                '-fflags', '+nobuffer', '-flags', 'low_delay',
                '-probesize', '32768', '-analyzeduration', '0', '-fpsprobesize', '0',
                '-deint', '0', '-c:v', 'h264_rkmpp', '-f', 'h264', '-framerate', '30', '-i', 'pipe:0',
                '-vf', f'scale={self.out_width}:{self.out_height},format={self.pix_fmt}',
                '-f', 'rawvideo', '-pix_fmt', self.pix_fmt, '-flush_packets', '1', f'pipe:{w_fd}',
            ]
        else:
            cmd = [
                exe, '-hide_banner', '-loglevel', 'error',
                '-fflags', '+nobuffer', '-flags', 'low_delay',
                '-probesize', '32768', '-analyzeduration', '0', '-fpsprobesize', '0',
                '-c:v', 'h264_v4l2m2m', '-f', 'h264', '-framerate', '30', '-i', 'pipe:0',
                '-vf', f'scale={self.out_width}:{self.out_height},format={self.pix_fmt}',
                '-f', 'rawvideo', '-pix_fmt', self.pix_fmt, '-flush_packets', '1', f'pipe:{w_fd}',
            ]

        self._out_rfd = r_fd
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._latest: bytes | None = None
        self._latest_seq = 0
        self._consumed_seq = 0
        self._fed_count = 0
        self._dead = False
        try:
            self._proc = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                bufsize=0,
                pass_fds=(w_fd,),
                close_fds=True,
                env=_clean_host_env(),
            )
        except Exception:
            os.close(r_fd)
            os.close(w_fd)
            raise
        os.close(w_fd)
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

    def _read_loop(self) -> None:
        fd = self._out_rfd
        buf = bytearray()
        need = self._frame_bytes
        try:
            while True:
                chunk = os.read(fd, max(65536, need))
                if not chunk:
                    break
                buf.extend(chunk)
                if len(buf) >= need:
                    frame: bytes | None = None
                    while len(buf) >= need:
                        frame = bytes(buf[:need])
                        del buf[:need]
                    if frame is not None:
                        with self._cond:
                            self._latest = frame
                            self._latest_seq += 1
                            self._cond.notify_all()
        except OSError:
            pass
        finally:
            with self._cond:
                self._dead = True
                self._cond.notify_all()
            try:
                os.close(fd)
            except OSError:
                pass

    def feed_and_take(self, payloads: list[bytes]) -> tuple[bytes, int, int] | None:
        if self._dead or self._proc.poll() is not None or self._proc.stdin is None:
            raise RuntimeError(f'{self.hw_backend} preview decoder exited')
        for data in payloads:
            if data:
                self._proc.stdin.write(data)
                self._fed_count += 1
        with self._cond:
            if self._latest_seq <= self._consumed_seq and not self._dead:
                # Hardware decode + RGA scale takes ~4-6ms; wait briefly on the
                # condition variable so 30fps streams return 1:1 without extra delay.
                self._cond.wait(timeout=0.015)
            if self._latest is None or self._latest_seq <= self._consumed_seq:
                return None
            self._consumed_seq = self._latest_seq
            return self._latest, self.out_width, self.out_height

    def close(self) -> None:
        self._dead = True
        proc = getattr(self, '_proc', None)
        if proc is None:
            return
        try:
            if proc.stdin and not proc.stdin.closed:
                proc.stdin.close()
        except OSError:
            pass
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        self._reader.join(timeout=1.0)
