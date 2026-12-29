"""Rockchip RK3588 (aarch64, e.g. LubanCat-5 / OrangePi 5) board adapter.

Provides RK3588-appropriate storage queue defaults (4GB+ RAM, no 10s fsync stalls).
Hardware video transcoding (``rkmpp``) is handled universally in
``collector.media.hw_pipe`` so all Rockchip boards benefit automatically.
"""
from __future__ import annotations

from typing import Any, ClassVar

from ... import register_board
from ...base import BoardAdapter, BoardStorageDefaults, normalize_arch

_COMPATIBLE_TOKENS = ('rockchip,rk3588', 'rk3588')


@register_board
class Rk3588Adapter(BoardAdapter):
    model: ClassVar[str] = 'rk3588'
    display_name: ClassVar[str] = 'Rockchip RK3588 (aarch64)'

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
            queue_capacity=4096,
            queue_bytes=192 * 1024 * 1024,
            periodic_fsync_s=None,
            temp_dir_policy='capture_parent',
            isolate_writers=True,
        )

    def sightac_flash_backend(self) -> str:
        return 'uvc_xu'

    def probe_media(self, *, worker: str | None = None, bsp: str | None = None) -> dict[str, Any]:
        from .....media.capabilities import inspect_codecs
        return inspect_codecs('ffmpeg')
