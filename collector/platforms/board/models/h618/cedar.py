"""Allwinner H618 CedarVE zero-copy hardware MJPEG decode -> H.264 encode runtime.

Self-contained inside the H618 board adapter: prefers the SDK-bundled CedarC
BSP libraries under ``vendor/allwinner/bsp/h618-aarch64/lib`` and worker under
``vendor/allwinner/bin/aarch64/collector-cedar-transcode``, with transparent
fallback to system-installed ``/opt/h618-{transcode,codec}``.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import time
from typing import Any

from .....core.pipe_io import PipeWriter
from .....media.ffmpeg import FFmpegVideoWriter

HEADER = struct.Struct('<IIQQII')
MAGIC_READY = 0x52564630
MAGIC_FRAME = 0x52564631

_PACKAGE_ROOT = Path(__file__).resolve().parents[5]
BUNDLED_BSP_LIB = _PACKAGE_ROOT / 'vendor' / 'allwinner' / 'bsp' / 'h618-aarch64' / 'lib'
BUNDLED_WORKER = _PACKAGE_ROOT / 'vendor' / 'allwinner' / 'bin' / 'aarch64' / 'collector-cedar-transcode'

SYSTEM_CODEC_LIB = Path('/opt/h618-codec/lib')
SYSTEM_TRANSCODE_LIB = Path('/opt/h618-transcode/lib')
SYSTEM_WORKER = Path('/opt/h618-transcode/bin/collector-cedar-transcode')


def find_worker(worker: str | Path | None = None) -> Path | None:
    candidates: list[Path] = []
    if worker:
        candidates.append(Path(worker))
    env_worker = os.environ.get('COLLECTOR_CEDAR_WORKER', '').strip()
    if env_worker:
        candidates.append(Path(env_worker))
    candidates.extend((BUNDLED_WORKER, SYSTEM_WORKER))
    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate
    return None


def find_bsp_libs(bsp: str | Path | None = None) -> tuple[list[Path], Path | None]:
    """Return ``(ld_library_dirs, ion_compat_so)`` for CedarC user-space libs."""
    candidates: list[Path] = []
    if bsp:
        p = Path(bsp)
        candidates.extend((p / 'lib', p))
    env_bsp = os.environ.get('COLLECTOR_CEDAR_BSP', '').strip()
    if env_bsp:
        p = Path(env_bsp)
        candidates.extend((p / 'lib', p))
    candidates.append(BUNDLED_BSP_LIB)

    for lib_dir in candidates:
        ion = lib_dir / 'libcedar_ion_compat.so'
        if (
            ion.is_file()
            and (lib_dir / 'libvencoder.so').is_file()
            and (lib_dir / 'libawmjpeg.so').is_file()
        ):
            return ([lib_dir], ion)

    # Fallback to legacy split /opt/h618-{transcode,codec}/lib installation.
    sys_ion = SYSTEM_CODEC_LIB / 'libcedar_ion_compat.so'
    if (
        sys_ion.is_file()
        and (SYSTEM_CODEC_LIB / 'libvencoder.so').is_file()
        and (SYSTEM_TRANSCODE_LIB / 'libawmjpeg.so').is_file()
    ):
        return ([SYSTEM_TRANSCODE_LIB, SYSTEM_CODEC_LIB], sys_ion)

    return ([], None)


def cedar_env(
    base_env: dict[str, str] | None = None,
    *,
    bsp: str | Path | None = None,
) -> dict[str, str]:
    env = dict(os.environ if base_env is None else base_env)
    lib_dirs, ion_preload = find_bsp_libs(bsp)
    if lib_dirs:
        existing_ld = env.get('LD_LIBRARY_PATH', '')
        parts = [str(d) for d in lib_dirs] + ([existing_ld] if existing_ld else [])
        env['LD_LIBRARY_PATH'] = ':'.join(parts)
    if ion_preload is not None:
        existing_preload = env.get('LD_PRELOAD', '')
        preload_str = str(ion_preload)
        if preload_str not in existing_preload.split(':'):
            env['LD_PRELOAD'] = f'{preload_str}:{existing_preload}' if existing_preload else preload_str
    env.setdefault('H618_VE_MHZ', '600')
    return env


def cedar_available(*, worker: str | Path | None = None, bsp: str | Path | None = None) -> bool:
    if find_worker(worker) is None:
        return False
    lib_dirs, ion_preload = find_bsp_libs(bsp)
    if not lib_dirs or ion_preload is None:
        return False
    return Path('/dev/cedar_dev').exists() and Path('/dev/cedar_heap').exists()


def probe_cedar(*, worker: str | Path | None = None, bsp: str | Path | None = None) -> dict[str, Any]:
    exe = find_worker(worker)
    lib_dirs, ion_preload = find_bsp_libs(bsp)
    if exe is None:
        return {'available': False, 'backend': 'cedar', 'reason': 'collector-cedar-transcode worker not found'}
    if not lib_dirs or ion_preload is None:
        return {'available': False, 'backend': 'cedar', 'reason': 'CedarC user-space BSP libraries not found'}
    if not Path('/dev/cedar_dev').exists() or not Path('/dev/cedar_heap').exists():
        return {
            'available': False,
            'backend': 'cedar',
            'worker': str(exe),
            'bsp_libs': [str(d) for d in lib_dirs],
            'reason': '/dev/cedar_dev or /dev/cedar_heap missing (load cedar_heap.ko)',
        }
    try:
        res = subprocess.run(
            [str(exe), '--probe'],
            env=cedar_env(bsp=bsp),
            capture_output=True,
            text=True,
            timeout=5,
        )
        if res.returncode != 0:
            return {
                'available': False,
                'backend': 'cedar',
                'worker': str(exe),
                'bsp_libs': [str(d) for d in lib_dirs],
                'reason': res.stderr.strip()[-300:] or f'probe exited {res.returncode}',
            }
        for line in reversed(res.stdout.splitlines()):
            line = line.strip()
            if line.startswith('{'):
                info = json.loads(line)
                info.setdefault('backend', 'cedar')
                info['available'] = bool(info.get('available', info.get('ok', False)))
                info['worker'] = str(exe)
                info['bsp_libs'] = [str(d) for d in lib_dirs]
                return info
        return {'available': False, 'backend': 'cedar', 'worker': str(exe), 'reason': 'no probe JSON'}
    except Exception as exc:
        return {'available': False, 'backend': 'cedar', 'worker': str(exe), 'reason': str(exc)}


def _read_exact_fd(fd: int, size: int, timeout_s: float) -> bytes:
    buf = bytearray()
    deadline = time.monotonic() + timeout_s
    while len(buf) < size:
        rem = deadline - time.monotonic()
        if rem <= 0:
            raise TimeoutError('cedar hardware transcoder timed out')
        rlist, _, _ = select.select([fd], [], [], min(0.2, rem))
        if not rlist:
            continue
        chunk = os.read(fd, size - len(buf))
        if not chunk:
            raise EOFError('cedar hardware transcoder exited unexpectedly')
        buf.extend(chunk)
    return bytes(buf)


class CedarVideoWriter:
    """Streams MJPEG frames through collector-cedar-transcode into FFmpeg copy MP4 muxer."""

    def __init__(self, path, encoding, width, height, fps, *, hardware='auto',
                 baseline=None, baseline_frames=0, worker=None, bsp=None):
        if encoding != 'mjpeg':
            raise ValueError('CedarVideoWriter only handles mjpeg input')
        if (width % 32) != 0 or (height % 16) != 0:
            raise ValueError(f'CedarC requires width%32==0 and height%16==0, got {width}x{height}')
        exe = find_worker(worker)
        if exe is None or not cedar_available(worker=worker, bsp=bsp):
            raise RuntimeError('H618 CedarC hardware transcoder unavailable')

        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self.frames_in = 0
        self._closed = False
        self._proc = subprocess.Popen(
            [str(exe), str(self.width), str(self.height), str(max(1, round(self.fps)))],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=sys.stderr,
            bufsize=0,
            env=cedar_env(bsp=bsp),
        )
        try:
            self._input = PipeWriter(self._proc, "CedarC", 10.0)
            ready_raw = _read_exact_fd(self._proc.stdout.fileno(), HEADER.size, timeout_s=10.0)
            magic, size, _, _, rw, rh = HEADER.unpack(ready_raw)
            if magic != MAGIC_READY or size != 0 or (rw, rh) != (self.width, self.height):
                raise RuntimeError(f'invalid cedar ready handshake: magic=0x{magic:x} {rw}x{rh}')
            self._muxer = FFmpegVideoWriter(
                path, 'h264', self.width, self.height, self.fps,
                hardware='software', baseline=baseline, baseline_frames=baseline_frames,
            )
        except Exception:
            self._terminate_proc()
            raise

    def prime(self, payload: bytes) -> None:
        return

    def write(self, payload: bytes, pts: int, duration: int) -> None:
        if self._closed:
            raise RuntimeError('CedarVideoWriter already closed')
        hdr = HEADER.pack(MAGIC_FRAME, len(payload), pts, duration, self.width, self.height)
        self._input.write_all(hdr)
        self._input.write_all(payload)

        out_hdr_raw = _read_exact_fd(self._proc.stdout.fileno(), HEADER.size, timeout_s=10.0)
        magic, size, opts, odur, ow, oh = HEADER.unpack(out_hdr_raw)
        if magic != MAGIC_FRAME or size == 0 or (ow, oh) != (self.width, self.height):
            raise RuntimeError(f'invalid cedar output frame header: magic=0x{magic:x} size={size}')
        annexb = _read_exact_fd(self._proc.stdout.fileno(), size, timeout_s=10.0)
        self._muxer.write(annexb, opts, odur)
        self.frames_in += 1

    def report(self) -> dict[str, Any]:
        rep = self._muxer.report()
        rep.update({
            'backend': 'cedar',
            'input': 'mjpeg',
            'decoder': 'libawmjpeg',
            'encoder': 'libvencoder_h264',
            'hardware_used': True,
        })
        return rep

    def _terminate_proc(self) -> None:
        proc = getattr(self, '_proc', None)
        if proc is None:
            return
        try:
            if proc.stdin and not proc.stdin.closed:
                proc.stdin.close()
        except OSError:
            pass
        if proc.poll() is None:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
        try:
            if proc.stdout and not proc.stdout.closed:
                proc.stdout.close()
        except OSError:
            pass

    def close(self) -> dict[str, Any]:
        if not self._closed:
            self._closed = True
            self._terminate_proc()
            rep = self._muxer.close()
            rep.update({
                'backend': 'cedar',
                'input': 'mjpeg',
                'decoder': 'libawmjpeg',
                'encoder': 'libvencoder_h264',
                'hardware_used': True,
            })
            return rep
        return self.report()
