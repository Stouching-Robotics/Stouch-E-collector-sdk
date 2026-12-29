"""One unit of captured data, exactly as the device or driver delivered it.

Nothing here is ever adjusted after capture: ``host_ns`` is the receive time on
the host monotonic clock and ``device_ts`` is the device's own value in the unit
named by ``device_clock``. Software synchronization adds a separate sync_ns estimate.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import re
from typing import Any

STREAM_NAME = re.compile(r"[a-z0-9_]+(/[a-z0-9_]+)*\Z")


class CaptureError(RuntimeError):
    """A checked capture operation failed; the session must be marked failed."""


@dataclass(frozen=True)
class Packet:
    stream: str
    seq: int
    host_ns: int
    payload: bytes
    encoding: str
    device_ts: int | None = None
    device_clock: str = "unknown"
    trigger_id: int | None = None
    meta: dict[str, Any] = field(default_factory=dict)
    # Derived sample/exposure time on host CLOCK_MONOTONIC; raw fields stay intact.
    sync_ns: int | None = None

    def __post_init__(self):
        if not STREAM_NAME.match(self.stream):
            raise ValueError(f"invalid stream name: {self.stream!r}")
        for name in ("seq", "host_ns"):
            value = getattr(self, name)
            if type(value) is not int or value < 0:
                raise ValueError(f"{name} must be a nonnegative integer")
        for name in ("device_ts", "trigger_id"):
            value = getattr(self, name)
            if value is not None and (type(value) is not int or value < 0):
                raise ValueError(f"{name} must be a nonnegative integer or None")
        if not isinstance(self.payload, bytes) or not self.payload:
            raise ValueError("payload must be nonempty bytes")
        if not self.encoding:
            raise ValueError("encoding is required")
