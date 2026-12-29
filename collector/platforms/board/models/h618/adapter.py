"""Allwinner H618 (aarch64, KickPi K2B) concrete board-model adapter.

Supports both single-Ego and full multi-device capture (Ego + Gloves/Fingertips
+ Wrist RGB):
- YCTC Ego outputs native H.264 + SEI over Linux V4L2 and uses the isolated
  ``ffmpeg`` (PyAV) worker with ``encoder='copy'`` zero-reencode streaming
  fragmented MP4 muxing.
- DECXIN Wrist RGB MJPEG streams automatically use the Allwinner CedarVE
  hardware transcoder (``libawmjpeg`` -> ``libvencoder_h264`` zero-copy) when
  available, with transparent fallback to software ``ffmpeg``.
- DECXIN Wrist RGB MJPEG streams default to the shared ``DecxinHybridCapture``
  (``nori_control_libuvc``: Nori control with ``find_sunxi_decxin`` + patched
  ``libuvc.so`` streaming & hardware-PTS lower-convex-hull clock), with an
  emergency fallback to pure Nori V4L2 via ``COLLECTOR_DECXIN_BACKEND=nori``.
"""
from __future__ import annotations

import os
import sys
from typing import Any, ClassVar

from ... import register_board
from ...base import BoardAdapter, BoardStorageDefaults, normalize_arch
from ..rv1126b.decxin import DecxinHybridCapture
from .cedar import CedarVideoWriter, cedar_available, probe_cedar
from .decxin import H618DecxinCapture, find_sunxi_decxin

_COMPATIBLE_TOKENS = (
    'allwinner,sun50i-h618',
    'allwinner,h618',
    'allwinner,h616',
    'sun50i-h618',
    'orangepi-zero2w',
    'orangepi-zero3',
    'kickpi-k2b',
    'allwinner,sun50iw9',
    'arm,sun50iw9',
    'arm,sun50iw9p1',
)


@register_board
class H618Adapter(BoardAdapter):
    model: ClassVar[str] = 'h618'
    display_name: ClassVar[str] = 'Allwinner H618 (aarch64)'

    @classmethod
    def matches(cls, arch: str, compatible: tuple[str, ...]) -> bool:
        if normalize_arch(arch) != 'aarch64':
            return False
        joined = ' '.join(compatible).lower()
        return any(token in joined for token in _COMPATIBLE_TOKENS)

    def storage_defaults(self) -> BoardStorageDefaults:
        return BoardStorageDefaults(
            codec_backend='ffmpeg',
            hardware_mode='auto',
            queue_capacity=2048,
            queue_bytes=96 * 1024 * 1024,
            periodic_fsync_s=10.0,
            temp_dir_policy='capture_parent',
        )

    def probe_media(self, *, worker: str | None = None, bsp: str | None = None) -> dict[str, Any]:
        from .....media.capabilities import inspect_codecs
        info = inspect_codecs('ffmpeg')
        cedar = probe_cedar(worker=worker, bsp=bsp)
        if info.get('available'):
            return {
                **info,
                'h264_passthrough': True,
                'single_ego_zero_reencode': True,
                'cedar': cedar,
                'hardware_transcode': bool(cedar.get('available')),
            }
        return {**info, 'cedar': cedar, 'hardware_transcode': bool(cedar.get('available'))}

    def create_video_writer(self, **config: Any) -> Any:
        if config.get('encoding') != 'mjpeg':
            return None
        if config.get('hardware', 'auto') == 'software':
            return None
        if not cedar_available():
            return None
        try:
            return CedarVideoWriter(**config)
        except Exception as exc:
            if config.get('hardware') == 'required':
                raise
            print(f'[h618] CedarVideoWriter init failed, falling back to ffmpeg: {exc}',
                  file=sys.stderr, flush=True)
            return None

    def decxin_backend(self) -> str:
        env = os.environ.get('COLLECTOR_DECXIN_BACKEND', '').strip().lower()
        if env in ('nori', 'nori_control_libuvc'):
            return env
        return 'nori_control_libuvc'

    def create_decxin_capture(
        self,
        *,
        name: str = 'decxin',
        device: str,
        width: int,
        height: int,
        mode_fps: float,
        sync_mode: str,
        exposure_us: int | None,
        backend: str = 'auto',
        sdk_library: str | None = None,
        sysfs_root: str = '/sys',
        location: str | None = None,
        sdk: Any = None,
    ) -> Any:
        if sdk is not None:
            return None
        effective = self.decxin_backend() if backend == 'auto' else backend
        if effective == 'nori':
            return H618DecxinCapture(
                name=name,
                device=device,
                width=width,
                height=height,
                mode_fps=mode_fps,
                sync_mode=sync_mode,
                exposure_us=exposure_us,
                sdk_library=sdk_library,
                sysfs_root=sysfs_root,
                location=location,
            )
        return DecxinHybridCapture(
            name=name,
            device=device,
            width=width,
            height=height,
            mode_fps=mode_fps,
            sync_mode=sync_mode,
            exposure_us=exposure_us,
            sdk_library=sdk_library,
            sysfs_root=sysfs_root,
            location=location,
            device_finder=find_sunxi_decxin,
        )
