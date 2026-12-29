"""Device plugins register a factory under their type name."""
from __future__ import annotations

from typing import Any, Callable

from .device import Device

_FACTORIES: dict[str, Callable[..., Device]] = {}


def register(type_name: str):
    def decorate(factory: Callable[..., Device]):
        if type_name in _FACTORIES:
            raise ValueError(f"device type already registered: {type_name}")
        _FACTORIES[type_name] = factory
        return factory
    return decorate


def create(type_name: str, name: str, options: dict[str, Any]) -> Device:
    load_builtin()
    try:
        factory = _FACTORIES[type_name]
    except KeyError:
        raise ValueError(f"unknown device type: {type_name}; "
                         f"known: {sorted(_FACTORIES)}") from None
    return factory(name=name, **options)


def known_types() -> list[str]:
    load_builtin()
    return sorted(_FACTORIES)


def load_builtin() -> None:
    """Import the bundled plugins so their @register calls run."""
    from ..devices import replay, sim  # noqa: F401
    from ..devices.ego_yctc import device  # noqa: F401
    from ..devices.fingertip import device as _fingertip, simfw  # noqa: F401
    from ..devices.decxin import device as _decxin, sim as _decxin_sim  # noqa: F401
    from ..devices.glove import device as _glove, simfw as _glove_sim  # noqa: F401
    from ..devices.umi import device as _umi  # noqa: F401
