"""Capability inventory & active cross-platform codec path discovery.

Distinguishes compiled support from actual device probes so the GUI and CLI
only offer encode / preview-decode paths that genuinely execute on this host.
"""
from __future__ import annotations

from fractions import Fraction
import sys
from typing import Any

_ENCODE_PATHS_CACHE: dict[str, Any] | None = None
_PREVIEW_PATHS_CACHE: dict[str, Any] | None = None

_PYAV_ENCODER_LABELS = {
    'h264_nvenc': 'NVIDIA 硬件编码 (h264_nvenc)',
    'h264_qsv': 'Intel QSV 硬件编码 (h264_qsv)',
    'h264_amf': 'AMD AMF 硬件编码 (h264_amf)',
    'h264_videotoolbox': 'Apple 硬件编码 (h264_videotoolbox)',
    'h264_vaapi': 'Linux VAAPI 硬件编码 (h264_vaapi)',
    'libx264': 'CPU 软编 (libx264)',
}

_PYAV_DECODER_LABELS = {
    'cuda': 'NVIDIA 硬件解码 (CUDA)',
    'd3d11va': 'Windows 硬件解码 (D3D11VA)',
    'qsv': 'Intel QSV 硬件解码 (QSV)',
    'vaapi': 'Linux VAAPI 硬件解码 (VAAPI)',
    'videotoolbox': 'Apple 硬件解码 (VideoToolbox)',
}


def inspect_codecs(backend: str = 'auto') -> dict[str, Any]:
    if backend == 'auto':
        from ..platforms.board import current_board
        board = current_board()
        backend = board.storage_defaults().codec_backend if board is not None else 'ffmpeg'
    if backend == 'mpp':
        from .mpp import probe
        try:
            executable, _, result = probe()
            return {'available': True, 'backend': 'mpp', 'worker': str(executable), **result}
        except Exception as exc:
            return {'available': False, 'backend': 'mpp', 'reason': str(exc)}
    try:
        import av
        encoders = [
            name for name in ('libx264', 'h264_nvenc', 'h264_qsv', 'h264_amf', 'h264_videotoolbox', 'h264_vaapi')
            if name in av.codecs_available
        ]
        info: dict[str, Any] = {
            'available': True,
            'backend': 'ffmpeg',
            'binding': 'PyAV',
            'binding_version': av.__version__,
            'library_versions': av.library_versions,
            'compiled_encoders': encoders,
            'hardware_execution_verified': False,
            'selection': 'hardware auto/required runs an active encoder probe; compiled names alone are not availability',
        }
        from .hw_pipe import probe_sys_ffmpeg_encoders
        sys_hw = probe_sys_ffmpeg_encoders()
        if sys_hw:
            info['system_ffmpeg_hardware'] = sys_hw
        return info
    except ImportError as exc:
        return {'available': False, 'backend': 'ffmpeg', 'reason': str(exc)}


def _probe_pyav_encoder(name: str) -> tuple[bool, str]:
    try:
        import av
        if name not in av.codecs_available:
            return False, 'not compiled into PyAV'
        from .ffmpeg import _blank
        ctx = av.CodecContext.create(name, 'w')
        ctx.width, ctx.height = 192, 128
        ctx.pix_fmt = 'yuv420p'
        ctx.time_base = Fraction(1, 30)
        ctx.max_b_frames = 0
        ctx.thread_count = 1
        frame = _blank(192, 128)
        frame.time_base = Fraction(1, 30)
        packets = ctx.encode(frame) + ctx.encode(None)
        if not packets:
            return False, 'encoder produced no packet during probe'
        return True, ''
    except Exception as exc:
        return False, str(exc)[:240]


def _probe_pyav_hwaccel_decode(device_type: str, sample: bytes) -> tuple[bool, str]:
    try:
        import av
        if not hasattr(av.codec, 'hwaccel'):
            return False, 'PyAV build has no HWAccel API'
        from av.codec.hwaccel import HWAccel, hwdevices_available
        if device_type not in hwdevices_available():
            return False, f'{device_type} not in hwdevices_available'
        hw = HWAccel(device_type=device_type, allow_software_fallback=False)
        ctx = av.CodecContext.create('h264', 'r', hwaccel=hw)
        ctx.thread_type = 'SLICE'
        ctx.thread_count = 1
        ctx.open()
        frames = ctx.decode(av.Packet(sample)) + ctx.decode(None)
        if not frames:
            return False, 'decoder produced no frames'
        if not bool(getattr(ctx, 'is_hwaccel', False)):
            return False, 'fell back to software decode'
        # Verify frame can be reformatted to rgb24 for Qt QImage
        frames[-1].reformat(width=192, height=128, format='rgb24')
        return True, ''
    except Exception as exc:
        return False, str(exc)[:240]


def list_encode_paths(*, force_refresh: bool = False) -> dict[str, Any]:
    """Actively probe and return all verified recording encode paths for this machine."""
    global _ENCODE_PATHS_CACHE
    if not force_refresh and _ENCODE_PATHS_CACHE is not None:
        return {
            'recommended': _ENCODE_PATHS_CACHE['recommended'],
            'recommended_label': _ENCODE_PATHS_CACHE['recommended_label'],
            'options': [dict(o) for o in _ENCODE_PATHS_CACHE['options']],
        }

    available_items: list[dict[str, Any]] = []
    seen: set[str] = set()

    def _add(item: dict[str, Any]) -> None:
        if item['id'] in seen:
            return
        seen.add(item['id'])
        available_items.append(item)

    # 1. Board-specific hardware backends (H618 Cedar, RV1126B GStreamer MPP)
    try:
        from ..platforms.board import current_board
        board = current_board()
        if board is not None:
            if board.model == 'h618':
                from ..platforms.board.models.h618.cedar import probe_cedar
                cedar = probe_cedar()
                if cedar.get('available'):
                    _add({
                        'id': 'cedar',
                        'label': 'Allwinner Cedar 硬件编码 (H618)',
                        'hardware': True,
                        'available': True,
                        'backend': 'cedar',
                    })
            elif board.model == 'rv1126b':
                from ..platforms.board.models.rv1126b.mpp import probe_mpp
                mpp = probe_mpp()
                if mpp.get('available'):
                    _add({
                        'id': 'mpp',
                        'label': 'Rockchip GStreamer MPP 硬件编码 (RV1126B)',
                        'hardware': True,
                        'available': True,
                        'backend': 'mpp',
                    })
    except Exception:
        pass

    # 2. Universal Linux system-FFmpeg hardware encoders (Rockchip MPP, Linux V4L2 M2M)
    try:
        from .hw_pipe import probe_sys_ffmpeg_encoders
        for key in ('rkmpp', 'v4l2m2m'):
            info = probe_sys_ffmpeg_encoders(force_refresh=force_refresh).get(key)
            if info and info.get('available'):
                _add({
                    'id': key,
                    'label': info['label'],
                    'hardware': True,
                    'available': True,
                    'backend': key,
                    'mode': info.get('mode', ''),
                })
    except Exception:
        pass

    # 3. PyAV native hardware encoders (PC: NVENC, QSV, AMF, VideoToolbox, VAAPI)
    pyav_hw_candidates = (
        ('h264_nvenc', 'h264_qsv', 'h264_amf')
        if sys.platform == 'win32'
        else ('h264_videotoolbox',)
        if sys.platform == 'darwin'
        else ('h264_nvenc', 'h264_qsv', 'h264_amf', 'h264_vaapi')
    )
    for name in pyav_hw_candidates:
        ok, _ = _probe_pyav_encoder(name)
        if ok:
            _add({
                'id': name,
                'label': _PYAV_ENCODER_LABELS.get(name, name),
                'hardware': True,
                'available': True,
                'backend': 'ffmpeg',
            })

    # 4. CPU software fallback (always included if libx264 works)
    sw_ok, _ = _probe_pyav_encoder('libx264')
    if sw_ok or not available_items:
        _add({
            'id': 'libx264',
            'label': _PYAV_ENCODER_LABELS['libx264'],
            'hardware': False,
            'available': sw_ok,
            'backend': 'ffmpeg',
        })

    recommended = available_items[0]['id']
    recommended_label = available_items[0]['label']
    options = [
        {
            'id': 'auto',
            'label': f'自动推荐（当前：{recommended_label}）',
            'hardware': available_items[0]['hardware'],
            'available': True,
            'resolved': recommended,
        },
        *available_items,
    ]
    result = {
        'recommended': recommended,
        'recommended_label': recommended_label,
        'options': options,
    }
    _ENCODE_PATHS_CACHE = result
    return {
        'recommended': recommended,
        'recommended_label': recommended_label,
        'options': [dict(o) for o in options],
    }


def list_preview_decode_paths(*, force_refresh: bool = False) -> dict[str, Any]:
    """Actively probe and return all verified H.264 live preview decode paths."""
    global _PREVIEW_PATHS_CACHE
    if not force_refresh and _PREVIEW_PATHS_CACHE is not None:
        return {
            'recommended': _PREVIEW_PATHS_CACHE['recommended'],
            'recommended_label': _PREVIEW_PATHS_CACHE['recommended_label'],
            'options': [dict(o) for o in _PREVIEW_PATHS_CACHE['options']],
        }

    available_items: list[dict[str, Any]] = []
    seen: set[str] = set()

    def _add(item: dict[str, Any]) -> None:
        if item['id'] in seen:
            return
        seen.add(item['id'])
        available_items.append(item)

    # 1. Universal Linux system-FFmpeg hardware H.264 preview decoders (rkmpp, v4l2m2m)
    try:
        from .hw_pipe import _sample_h264_idr, probe_sys_ffmpeg_decoders
        for key in ('rkmpp', 'v4l2m2m'):
            info = probe_sys_ffmpeg_decoders(force_refresh=force_refresh).get(key)
            if info and info.get('available'):
                _add({
                    'id': key,
                    'label': info['label'],
                    'hardware': True,
                    'available': True,
                    'backend': key,
                })
        sample = _sample_h264_idr()
    except Exception:
        sample = None

    # 2. PyAV native HWAccel H.264 decoders (PC: CUDA, D3D11VA, QSV, VAAPI, VideoToolbox)
    if sample:
        hw_candidates = (
            ('cuda', 'd3d11va', 'qsv')
            if sys.platform == 'win32'
            else ('videotoolbox',)
            if sys.platform == 'darwin'
            else ('cuda', 'qsv', 'vaapi')
        )
        for dev in hw_candidates:
            ok, _ = _probe_pyav_hwaccel_decode(dev, sample)
            if ok:
                _add({
                    'id': dev,
                    'label': _PYAV_DECODER_LABELS.get(dev, dev),
                    'hardware': True,
                    'available': True,
                    'backend': 'pyav_hwaccel',
                })

    # 3. CPU software decode (always available fallback)
    _add({
        'id': 'software',
        'label': 'CPU 软解 (PyAV)',
        'hardware': False,
        'available': True,
        'backend': 'software',
    })

    recommended = available_items[0]['id']
    recommended_label = available_items[0]['label']
    options = [
        {
            'id': 'auto',
            'label': f'自动推荐（当前：{recommended_label}）',
            'hardware': available_items[0]['hardware'],
            'available': True,
            'resolved': recommended,
        },
        *available_items,
    ]
    result = {
        'recommended': recommended,
        'recommended_label': recommended_label,
        'options': options,
    }
    _PREVIEW_PATHS_CACHE = result
    return {
        'recommended': recommended,
        'recommended_label': recommended_label,
        'options': [dict(o) for o in options],
    }
