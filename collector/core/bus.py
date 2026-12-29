"""Preview side-channel: keeps only the newest packet per stream.

Readers overwrite; a slow or blocked preview can never apply back-pressure to
recording because nothing here blocks or queues.
"""
from __future__ import annotations

import threading

from .packet import Packet


class LatestSlot:
    def __init__(self):
        self._lock = threading.Lock()
        self._latest: dict[str, Packet] = {}
        self.dropped: dict[str, int] = {}

    def put(self, packet: Packet) -> None:
        with self._lock:
            if packet.stream in self._latest:
                self.dropped[packet.stream] = self.dropped.get(packet.stream, 0) + 1
            self._latest[packet.stream] = packet

    def take(self, stream: str) -> Packet | None:
        with self._lock:
            return self._latest.pop(stream, None)

    def streams(self) -> list[str]:
        with self._lock:
            return sorted(self._latest)


class PreviewQueue:
    """Bounded per-stream queue for encodings whose frames depend on earlier
    ones (H.264). put() never blocks: when a stream's queue is full, everything
    queued for it is dropped and the consumer is told to wait for a keyframe.
    """

    def __init__(self, capacity: int = 60):
        if capacity < 1:
            raise ValueError("capacity must be positive")
        self.capacity = capacity
        self._lock = threading.Lock()
        self._queues: dict[str, list[Packet]] = {}
        self._broken: set[str] = set()
        self.dropped: dict[str, int] = {}

    def put(self, packet: Packet) -> None:
        with self._lock:
            pending = self._queues.setdefault(packet.stream, [])
            if len(pending) >= self.capacity:
                self.dropped[packet.stream] = self.dropped.get(packet.stream, 0) + len(pending)
                pending.clear()
                self._broken.add(packet.stream)
            pending.append(packet)

    def drain(self, stream: str) -> tuple[list[Packet], bool]:
        """Return (packets in order, discontinuity before the first one)."""
        with self._lock:
            packets = self._queues.get(stream, [])
            self._queues[stream] = []
            broken = stream in self._broken
            self._broken.discard(stream)
            return packets, broken

    def streams(self) -> list[str]:
        with self._lock:
            return sorted(self._queues)


class PreviewHub:
    """What the session's ``preview`` argument normally is: routes each packet
    by encoding to a keyframe-aware queue (H.264) or a newest-only slot."""

    # Encodings whose packets must all reach the decoder in order: H.264 (frames
    # depend on earlier ones) and fingertip wire frames (mixed frame types).
    DEPENDENT = frozenset({"h264", "stouch_c_frame"})

    def __init__(self, capacity: int = 60):
        self.latest = LatestSlot()
        self.queued = PreviewQueue(capacity)
        self._lock = threading.Lock()
        self.encodings: dict[str, str] = {}
        self.counts: dict[str, int] = {}
        self.last: dict[str, dict] = {}
        self._generation = 0

    @property
    def generation(self) -> int:
        with self._lock:
            return self._generation

    def reset(self) -> None:
        """Start a new preview session, discarding only preview-owned data."""
        with self._lock:
            self.latest = LatestSlot()
            self.queued = PreviewQueue(self.queued.capacity)
            self.encodings.clear()
            self.counts.clear()
            self.last.clear()
            self._generation += 1

    def put(self, packet: Packet) -> None:
        with self._lock:
            self.encodings[packet.stream] = packet.encoding
            self.counts[packet.stream] = self.counts.get(packet.stream, 0) + 1
            self.last[packet.stream] = {"seq": packet.seq, "trigger_id": packet.trigger_id}
            (self.queued if packet.encoding in self.DEPENDENT else self.latest).put(packet)

    def snapshot(self) -> dict[str, dict]:
        with self._lock:
            return {name: {"encoding": self.encodings[name], "count": self.counts[name],
                           "generation": self._generation,
                           **self.last[name]} for name in self.encodings}

    def fetch(self, stream: str, *, generation: int | None = None) -> tuple[list[Packet], bool]:
        """Packets to decode now, oldest first, and whether data was dropped before them."""
        with self._lock:
            if generation is not None and generation != self._generation:
                return [], False
            encoding = self.encodings.get(stream)
            if encoding in self.DEPENDENT:
                return self.queued.drain(stream)
            packet = self.latest.take(stream)
            return ([packet] if packet else []), False
