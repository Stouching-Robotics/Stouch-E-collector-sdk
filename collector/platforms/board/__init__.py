"""Board detection and board-model registry.

Two-tier structure:
1. Generic board layer (``platforms/board/``): detection, base contract,
   platform-bus USB helpers, architecture-independent UVC XU Flash reader.
2. Board-model-specific layer (``platforms/board/models/<model>/``): SoC/BSP
   bindings (starting with ``rv1126b``).

On x86_64 Linux PCs and Windows hosts, ``detect_board()`` returns ``None``
unless explicitly overridden via ``COLLECTOR_BOARD`` so PC behavior stays
unchanged.
"""
from __future__ import annotations

import os
from pathlib import Path
import platform
import sys

from .base import BoardAdapter, BoardInfo, BoardStorageDefaults, GenericLinuxBoardAdapter, normalize_arch

_REGISTRY: dict[str, type[BoardAdapter]] = {}
_MODELS_LOADED = False


def register_board(adapter_cls: type[BoardAdapter]) -> type[BoardAdapter]:
    if not issubclass(adapter_cls, BoardAdapter):
        raise TypeError('board adapter must subclass BoardAdapter')
    _REGISTRY[adapter_cls.model.lower()] = adapter_cls
    return adapter_cls


def _ensure_models_loaded() -> None:
    global _MODELS_LOADED
    if not _MODELS_LOADED:
        _MODELS_LOADED = True
        from . import models  # noqa: F401


def registered_boards() -> dict[str, type[BoardAdapter]]:
    _ensure_models_loaded()
    return dict(_REGISTRY)


def read_device_tree_compatible(path: str | Path = '/proc/device-tree/compatible') -> tuple[str, ...]:
    target = Path(path)
    if not target.is_file():
        return ()
    try:
        raw = target.read_bytes()
    except OSError:
        return ()
    return tuple(item for item in raw.decode('utf-8', errors='replace').split('\0') if item)


def detect_board(*, system: str | None = None, arch: str | None = None,
                 compatible: tuple[str, ...] | list[str] | None = None,
                 override: str | None = None) -> BoardAdapter | None:
    """Detect the active board adapter, or return None on PC / Windows hosts."""
    _ensure_models_loaded()
    selected = override if override is not None else os.environ.get('COLLECTOR_BOARD')
    resolved_system = (system or sys.platform).lower()
    if not resolved_system.startswith('linux'):
        if selected and selected.strip().lower() not in ('', 'none', 'pc', 'off', 'false', '0'):
            raise RuntimeError(f'board override {selected!r} requires Linux (current: {resolved_system})')
        return None

    norm_arch = normalize_arch(arch or platform.machine())
    compat = tuple(compatible) if compatible is not None else read_device_tree_compatible()

    if selected is not None:
        key = selected.strip().lower()
        if key in ('', 'none', 'pc', 'off', 'false', '0'):
            return None
        if key == 'generic':
            return GenericLinuxBoardAdapter(norm_arch, compat)
        adapter_cls = _REGISTRY.get(key)
        if adapter_cls is None:
            known = ', '.join(sorted([*_REGISTRY.keys(), 'generic', 'none']))
            raise ValueError(f'unknown COLLECTOR_BOARD={selected!r}; expected one of: {known}')
        return adapter_cls(norm_arch, compat)

    # Check concrete board models first.
    for adapter_cls in _REGISTRY.values():
        if adapter_cls.matches(norm_arch, compat):
            return adapter_cls(norm_arch, compat)

    # Embedded non-x86 Linux falls back to GenericLinuxBoardAdapter; x86 PC stays None.
    if norm_arch not in ('x86_64', 'i386', 'i686'):
        return GenericLinuxBoardAdapter(norm_arch, compat)
    return None


def current_board() -> BoardAdapter | None:
    """Return the active board adapter for this host (or None on PC/Windows)."""
    return detect_board()


__all__ = [
    'BoardAdapter',
    'BoardInfo',
    'BoardStorageDefaults',
    'GenericLinuxBoardAdapter',
    'current_board',
    'detect_board',
    'normalize_arch',
    'read_device_tree_compatible',
    'register_board',
    'registered_boards',
]
