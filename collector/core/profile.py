"""Which devices take part in one recording, and whether that set is allowed.

Rules (docs/01):
  * a single module on its own, if it can record standalone; or
  * the ego camera plus at most ``max_count`` devices of ONE other type; or
  * one Ego plus one/two gloves and one/two DECXIN wrist cameras.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Any, Iterable

from .device import DeviceSpec, SYNC_SOURCE


class CombinationError(ValueError):
    pass


def validate_combination(specs: Iterable[DeviceSpec]) -> dict[str, Any]:
    specs = list(specs)
    if not specs:
        raise CombinationError("no devices selected")
    sources = [s for s in specs if s.sync == SYNC_SOURCE]
    others = [s for s in specs if s.sync != SYNC_SOURCE]
    if len(sources) > 1:
        raise CombinationError("only one sync source (ego) is allowed")
    counts = Counter(s.type for s in others)
    wrist_system=(set(counts)=={'glove','decxin'} and len(sources)==1
                  and sources[0].type=='ego_yctc')
    if len(counts) > 1 and not wrist_system:
        raise CombinationError(
            "mixed module types are not supported: " + ", ".join(sorted(counts)))
    for spec in others:
        limit=min(2,spec.max_count) if wrist_system else spec.max_count
        if counts[spec.type] > limit:
            raise CombinationError(
                f"at most {limit} {spec.type} device(s) allowed, got {counts[spec.type]}")
    if not sources:
        for spec in others:
            if not spec.standalone:
                raise CombinationError(f"{spec.type} cannot record without ego")
    return {"has_source": bool(sources),
            "source_type": sources[0].type if sources else None,
            "module_type": 'wrist_capture' if wrist_system else next(iter(counts), None),
            "module_count": sum(counts.values())}


@dataclass
class Settings:
    queue_capacity: int = 4096
    quiet_s: float = 1.3            # silence required before the source starts
    drain_s: float = 1.3            # silence required after the source stops
    first_packet_timeout_s: float = 10.0
    no_data_timeout_s: float = 5.0
    flush_interval_s: float = 1.0   # index/data flush cadence (crash safety)
    queue_bytes: int = 128*1024*1024
    fail_fast_on_gap: bool = False

    def validate(self) -> "Settings":
        if type(self.queue_capacity) is not int or not 4 <= self.queue_capacity <= 65536:
            raise ValueError("queue_capacity must be 4..65536")
        if type(self.queue_bytes) is not int or not 4096<=self.queue_bytes<=2**31:
            raise ValueError('queue_bytes must be 4096..2147483648')
        for name, low, high in (("quiet_s", 0, 10), ("drain_s", 0, 10),
                                ("first_packet_timeout_s", 0.1, 120),
                                ("no_data_timeout_s", 0.1, 120),
                                ("flush_interval_s", 0.05, 60)):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
                raise ValueError(f"{name} must be {low}..{high}")
        return self


@dataclass
class DeviceEntry:
    type: str
    name: str
    options: dict[str, Any] = field(default_factory=dict)


@dataclass
class Profile:
    devices: list[DeviceEntry]
    settings: Settings = field(default_factory=Settings)
    software_sync: dict[str, Any] | None = None
    storage: dict[str, Any] | None = None

    @classmethod
    def from_dict(cls, value: dict[str, Any]) -> "Profile":
        unknown = set(value) - {"devices", "settings", "software_sync", "storage"}
        if unknown:
            raise ValueError(f"unknown profile keys: {sorted(unknown)}")
        entries = []
        for item in value.get("devices", []):
            extra = set(item) - {"type", "name", "options"}
            if extra or "type" not in item:
                raise ValueError(f"invalid device entry: {item!r}")
            entries.append(DeviceEntry(item["type"], item.get("name", item["type"]),
                                       dict(item.get("options", {}))))
        names = [e.name for e in entries]
        if len(set(names)) != len(names):
            raise ValueError("device names must be unique")
        storage=value.get('storage')
        if storage is not None:
            from ..storage.config import ReferenceConfig
            storage=ReferenceConfig.parse(storage).as_dict()
        return cls(entries, Settings(**value.get("settings", {})).validate(),
                   value.get("software_sync"),storage)

    @classmethod
    def load(cls, path: str | Path) -> "Profile":
        path = Path(path)
        value = json.loads(path.read_text(encoding="utf-8"))
        sync = value.get("software_sync")
        if sync and isinstance(sync.get("calibration"), str):
            calibration = path.parent / sync["calibration"]
            sync["calibration"] = json.loads(calibration.read_text(encoding="utf-8"))
        return cls.from_dict(value)
