"""RV1126B Rockchip MPP runtime & BSP helpers."""
from __future__ import annotations

from typing import Any


def probe_mpp(*, worker: str | None = None, bsp: str | None = None) -> dict[str, Any]:
    from .....media.mpp import probe
    try:
        executable, _, result = probe(worker=worker, bsp=bsp)
        return {'available': True, 'backend': 'mpp', 'worker': str(executable), **result}
    except Exception as exc:
        return {'available': False, 'backend': 'mpp', 'reason': str(exc)}
