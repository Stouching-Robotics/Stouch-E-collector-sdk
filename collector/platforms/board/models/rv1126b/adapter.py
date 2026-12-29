"""RV1126B (Luckfox Aura / EVB1) concrete board-model adapter."""
from __future__ import annotations

from typing import Any, ClassVar

from ... import register_board
from ...base import BoardAdapter, BoardStorageDefaults, normalize_arch
from .decxin import DecxinHybridCapture
from .mpp import probe_mpp

_COMPATIBLE_TOKENS = ('rockchip,rv1126b', 'luckfox,aura')


@register_board
class Rv1126bAdapter(BoardAdapter):
    model: ClassVar[str] = 'rv1126b'
    display_name: ClassVar[str] = 'Rockchip RV1126B (aarch64)'

    @classmethod
    def matches(cls, arch: str, compatible: tuple[str, ...]) -> bool:
        if normalize_arch(arch) != 'aarch64':
            return False
        joined = ' '.join(compatible).lower()
        return any(token in joined for token in _COMPATIBLE_TOKENS)

    def storage_defaults(self) -> BoardStorageDefaults:
        return BoardStorageDefaults(
            codec_backend='mpp',
            hardware_mode='required',
            queue_capacity=2048,
            queue_bytes=96 * 1024 * 1024,
            periodic_fsync_s=10.0,
            temp_dir_policy='capture_parent',
        )

    def decxin_backend(self) -> str:
        return 'nori_control_libuvc'

    def sightac_flash_backend(self) -> str:
        return 'uvc_xu'

    def probe_media(self, *, worker: str | None = None, bsp: str | None = None) -> dict[str, Any]:
        return probe_mpp(worker=worker, bsp=bsp)

    def create_decxin_capture(self, *, name: str = 'decxin', device: str, width: int,
                              height: int, mode_fps: float, sync_mode: str,
                              exposure_us: int | None,
                              backend: str = 'auto',
                              sdk_library: str | None = None,
                              sysfs_root: str = '/sys',
                              location: str | None = None,
                              sdk: Any = None) -> Any:
        if sdk is not None or backend == 'nori':
            return None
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
        )
