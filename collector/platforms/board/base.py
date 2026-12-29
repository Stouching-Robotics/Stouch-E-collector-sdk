"""Generic embedded Linux board adaptation layer.

Separates board-class concerns (detection, headless storage budgets, platform-bus
USB discovery/handoff, architecture-independent UVC XU flash access, media probe
contracts) from board-model-specific implementations under ``models/``.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from pathlib import Path
import platform
from typing import Any, ClassVar

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]


def normalize_arch(machine: str | None = None) -> str:
    raw = (machine or platform.machine()).strip().lower()
    return {'amd64': 'x86_64', 'arm64': 'aarch64'}.get(raw, raw)


@dataclass(frozen=True)
class BoardInfo:
    model: str
    arch: str
    compatible: tuple[str, ...] = ()
    display_name: str = ''

    def as_dict(self) -> dict[str, Any]:
        return {
            'model': self.model,
            'arch': self.arch,
            'compatible': list(self.compatible),
            'display_name': self.display_name or self.model,
        }


@dataclass(frozen=True)
class BoardStorageDefaults:
    codec_backend: str = 'ffmpeg'
    hardware_mode: str = 'auto'
    queue_capacity: int = 2048
    queue_bytes: int = 96 * 1024 * 1024
    periodic_fsync_s: float | None = 10.0
    temp_dir_policy: str = 'capture_parent'
    isolate_writers: bool = True

    def as_dict(self) -> dict[str, Any]:
        return {
            'codec_backend': self.codec_backend,
            'hardware_mode': self.hardware_mode,
            'queue_capacity': self.queue_capacity,
            'queue_bytes': self.queue_bytes,
            'periodic_fsync_s': self.periodic_fsync_s,
            'temp_dir_policy': self.temp_dir_policy,
            'isolate_writers': self.isolate_writers,
        }


class BoardAdapter(ABC):
    """Contract implemented by each concrete board-model adapter."""

    model: ClassVar[str] = 'generic'
    display_name: ClassVar[str] = 'Generic Linux Board'

    def __init__(self, arch: str, compatible: tuple[str, ...] = ()):
        self.info = BoardInfo(
            model=self.model,
            arch=normalize_arch(arch),
            compatible=tuple(compatible),
            display_name=self.display_name,
        )

    @classmethod
    @abstractmethod
    def matches(cls, arch: str, compatible: tuple[str, ...]) -> bool:
        """Return True if this adapter matches the running Linux board."""

    def storage_defaults(self) -> BoardStorageDefaults:
        return BoardStorageDefaults()

    def decxin_backend(self) -> str:
        """Default DECXIN backend: 'nori' or 'nori_control_libuvc'."""
        return 'nori'

    def sightac_flash_backend(self) -> str:
        """Default Sightac Flash backend: 'uvc_xu' or 'sonix_sdk'."""
        return 'uvc_xu'

    def libuvc_library(self) -> Path:
        vendor_root = _PACKAGE_ROOT / 'vendor' / 'libuvc'
        arch_path = vendor_root / 'lib' / self.info.arch / 'libuvc.so'
        if arch_path.is_file():
            return arch_path
        legacy = vendor_root / 'libuvc.so'
        if legacy.is_file():
            return legacy
        return arch_path

    def nori_library(self) -> Path:
        return _PACKAGE_ROOT / 'vendor' / 'nori' / 'lib' / self.info.arch / 'libNori_Xvision_Std.so'

    def probe_media(self, *, worker: str | None = None, bsp: str | None = None) -> dict[str, Any]:
        from ...media.capabilities import inspect_codecs
        backend = self.storage_defaults().codec_backend
        return inspect_codecs(backend)

    def prepare_usb_control(self, usb_path: str | Path, vid: int, pid: int, *,
                            sysfs_root: str | Path = '/sys') -> bool:
        from .usb import ensure_uvcvideo_bound
        return ensure_uvcvideo_bound(
            usb_path, expected_vid=vid, expected_pid=pid, sysfs_root=sysfs_root,
        )

    def restore_usb_drivers(self, usb_path: str | Path, *,
                            sysfs_root: str | Path = '/sys') -> None:
        usb = Path(usb_path).resolve()
        probe = Path(sysfs_root) / 'bus/usb/drivers_probe'
        if not probe.exists():
            return
        for iface in sorted(usb.glob(usb.name + ':*')):
            if not (iface / 'driver').exists():
                try:
                    probe.write_bytes(iface.name.encode('ascii'))
                except OSError:
                    pass

    def create_decxin_capture(self, *, name: str = 'decxin', device: str,
                              width: int, height: int, mode_fps: float,
                              sync_mode: str, exposure_us: int | None,
                              backend: str = 'auto',
                              sdk_library: str | None = None,
                              sysfs_root: str = '/sys',
                              location: str | None = None,
                              sdk: Any = None) -> Any:
        return None

    def create_video_writer(self, **config: Any) -> Any:
        """Optional board-specific VideoWriter for the isolated media worker."""
        return None

    def summary(self) -> dict[str, Any]:
        return {
            **self.info.as_dict(),
            'storage_defaults': self.storage_defaults().as_dict(),
            'decxin_backend': self.decxin_backend(),
            'sightac_flash_backend': self.sightac_flash_backend(),
            'libuvc_library': str(self.libuvc_library()),
            'nori_library': str(self.nori_library()),
        }


class GenericLinuxBoardAdapter(BoardAdapter):
    """Fallback adapter for embedded Linux boards without a dedicated SoC module."""

    model: ClassVar[str] = 'generic'
    display_name: ClassVar[str] = 'Generic Embedded Linux Board'

    @classmethod
    def matches(cls, arch: str, compatible: tuple[str, ...]) -> bool:
        norm = normalize_arch(arch)
        return norm not in ('x86_64', 'i386', 'i686') or bool(compatible)
