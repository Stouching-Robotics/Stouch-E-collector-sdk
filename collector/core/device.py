"""The interface every module implements, and its self-description.

Combination rules are derived from ``DeviceSpec`` only (see profile.py); the
session never looks at concrete device classes.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any

from .packet import Packet

SYNC_SOURCE = "source"   # the ego camera: emits the sync pulses
SYNC_HW = "hw"           # wired to the ego sync line
SYNC_NONE = "none"       # free-running; no hardware pulse input

PAIR_SOURCE = "source"         # the reference stream itself
PAIR_TRIGGER = "trigger_id"    # packets carry the source's trigger number
PAIR_INDEX = "index"           # n-th packet belongs to n-th pulse (start-up contract)
PAIR_NONE = "none"             # no hardware pairing identifier


@dataclass(frozen=True)
class StreamSpec:
    name: str
    encoding: str
    nominal_hz: float | None = None
    pairing: str = PAIR_NONE
    device_clock: str = "unknown"
    # True when the stream must stay silent until the sync source starts
    # pulsing. The session then proves that silence before starting the source.
    silent_without_pulses: bool = False
    # File extension of the raw data file; derived from the encoding when None.
    extension: str | None = None
    # False when ``Packet.seq`` is not expected to advance by exactly one per
    # packet in this stream (e.g. one wire counter shared by several streams).
    # The device then reports gaps itself through meta["integrity_warnings"].
    seq_contiguous: bool = True
    # Allowed relative deviation of the measured rate from nominal_hz, for
    # devices whose own clock sets the rate and is known to be imprecise.
    # None: the inspection default applies.
    rate_tolerance: float | None = None


@dataclass(frozen=True)
class DeviceSpec:
    type: str
    streams: tuple[StreamSpec, ...]
    standalone: bool
    sync: str
    max_count: int = 1
    # Source only: required trigger number of the first saved frame, or None.
    require_first_trigger: int | None = None
    notes: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class CalibrationAsset:
    name: str
    data: bytes
    format: str
    source: str
    identity: dict[str, Any]
    version: str | int | None = None


class Device(ABC):
    """Lifecycle: prepare() -> start() -> read()* -> stop(). stop() is idempotent."""

    spec: DeviceSpec
    name: str

    @abstractmethod
    def prepare(self) -> dict[str, Any]:
        """Open and configure with readback. Must not produce data or pulses."""

    @abstractmethod
    def start(self) -> dict[str, Any]:
        """Begin delivering data. For the sync source this also starts pulses."""

    @abstractmethod
    def read(self, timeout: float) -> Packet:
        """Return the next packet. Raise TimeoutError when none arrived in time,
        EOFError once the device has been stopped, CaptureError on a fault."""

    @abstractmethod
    def stop(self) -> dict[str, Any]:
        """Stop data (and pulses). Safe to call more than once and after a failure."""

    def calibration_assets(self) -> tuple[CalibrationAsset, ...]:
        """Snapshots actually read for this recording; no device protocol lives in the writer."""
        return ()

    def startup_report(self) -> dict[str, Any]:
        """Facts about start-up that must reach the manifest (skipped buffers...)."""
        return {}

    def finalize_episode(self, root, reports) -> dict[str, Any]:
        """Validate persisted device-specific associations after stop and flush."""
        return {}

    def status(self) -> dict[str, Any]:
        return {}
