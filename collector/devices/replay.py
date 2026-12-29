"""Replay one device of a recorded episode as if it were live.

Used to develop and test on machines without hardware: record once on the real
rig, then feed the raw bytes back through the whole pipeline. With
``preserve_host_ns`` the original receive times are kept, so a replayed
recording must reproduce the original data and index exactly.
"""
from __future__ import annotations

from ..platforms.clock import host_time_ns

from pathlib import Path
import threading
import time
from typing import Any

from ..core.device import Device, DeviceSpec, StreamSpec, SYNC_SOURCE
from ..core.packet import Packet
from ..core.recorder import data_path, load_index, load_manifest, read_payload
from ..core.registry import register


# Set while a replayed sync source is running. Replayed pulse-driven devices
# stay silent until then, exactly like the hardware they stand in for.
SOURCE_RUNNING = threading.Event()


class ReplayDevice(Device):
    def __init__(self, name: str, *, episode: str | Path, device: str | None = None,
                 speed: float = 0.0, preserve_host_ns: bool = True,
                 phases: tuple[str, ...] = ("run",), wait_for_source: bool | None = None):
        """speed=0 replays as fast as possible; 1.0 keeps the original pacing.

        wait_for_source: hold back data until a replayed sync source runs.
        Default: only for devices whose streams are silent without pulses.
        """
        self.name = name
        self.episode = Path(episode)
        self.speed, self.preserve = float(speed), preserve_host_ns
        manifest = load_manifest(self.episode)
        original = device or name
        row = next((d for d in manifest["devices"] if d["name"] == original), None)
        if row is None:
            raise ValueError(f"episode has no device named {original!r}")
        streams = []
        for stream in row["streams"]:
            info = manifest["streams"][stream]
            streams.append(StreamSpec(
                stream, info["encoding"], nominal_hz=info.get("nominal_hz"),
                pairing=info.get("pairing", "none"),
                device_clock=info.get("device_clock", "unknown"),
                silent_without_pulses=info.get("silent_without_pulses", False),
                seq_contiguous=info.get("seq_contiguous", True),
                extension=data_path(self.episode, stream).suffix.lstrip(".")))
        self.spec = DeviceSpec(type=row["type"], standalone=row.get("standalone", True),
                               sync=row["sync"], max_count=2, streams=tuple(streams))
        self._is_source = row["sync"] == SYNC_SOURCE
        self._gated = (any(s.silent_without_pulses for s in streams) and not self._is_source
                       if wait_for_source is None else wait_for_source)
        rows = []
        for stream in row["streams"]:
            rows += [(r["host_ns"], stream, r) for r in load_index(self.episode, stream)
                     if r.get("phase", "run") in phases]
        rows.sort(key=lambda item: item[0])
        self._rows = rows
        self._handles: dict[str, Any] = {}
        self._position = 0
        self._started = self._stopped = False
        self._wall0 = self._host0 = 0.0

    def prepare(self) -> dict[str, Any]:
        for stream in {s.name for s in self.spec.streams}:
            self._handles[stream] = data_path(self.episode, stream).open("rb")
        return {"replay_of": str(self.episode), "packets": len(self._rows)}

    def start(self) -> dict[str, Any]:
        self._started = True
        if self._is_source:
            SOURCE_RUNNING.set()
        self._wall0 = time.monotonic()
        self._host0 = self._rows[0][0] if self._rows else 0
        return {}

    def read(self, timeout: float) -> Packet:
        if self._stopped:
            raise EOFError(self.name)
        if (not self._started or self._position >= len(self._rows)
                or (self._gated and not SOURCE_RUNNING.is_set())):
            time.sleep(min(timeout, 0.01))
            raise TimeoutError(self.name)
        host_ns, stream, row = self._rows[self._position]
        if self.speed > 0:
            due = self._wall0 + (host_ns - self._host0) / 1e9 / self.speed
            wait = due - time.monotonic()
            if wait > timeout:
                time.sleep(timeout)
                raise TimeoutError(self.name)
            if wait > 0:
                time.sleep(wait)
        self._position += 1
        return Packet(stream=stream, seq=row["seq"],
                      host_ns=host_ns if self.preserve else host_time_ns(),
                      payload=read_payload(self._handles[stream], row),
                      encoding=self.spec.streams[[s.name for s in self.spec.streams].index(stream)].encoding,
                      device_ts=row["device_ts"], device_clock=row.get("device_clock", "unknown"),
                      trigger_id=row["trigger_id"], meta=row.get("meta", {}))

    @property
    def exhausted(self) -> bool:
        return self._position >= len(self._rows)

    def stop(self) -> dict[str, Any]:
        self._stopped = True
        if self._is_source:
            SOURCE_RUNNING.clear()
        for handle in self._handles.values():
            handle.close()
        self._handles.clear()
        return {"replayed": self._position}


@register("replay")
def _create(name: str, **options: Any) -> Device:
    return ReplayDevice(name, **options)
