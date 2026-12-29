"""Simulated fingertip firmware behind a Transport. No hardware.

Follows the pulses of the simulated sync source (devices/sim.py): for every
pulse it sends a pulse report, a pressure frame stamped with the edge time, an
IMU frame and a second pressure frame half a cycle later. Faults can be
injected to exercise the checks.
"""
from __future__ import annotations

import time
from typing import Any

from ...core.device import Device
from ...core.registry import register
from ...transports.base import Transport
from .. import sim
from . import protocol as P
from .device import Fingertip


class SimFingertipTransport(Transport):
    def __init__(self, *, side: str = "left", miss_first_pulses: int = 0,
                 mute_after_pulses: int | None = None, corrupt_at_frame: int | None = None,
                 drop_wire_frame: int | None = None, answer_ping: bool = True,
                 pulse_before_source: bool = False, chunk: int = 97):
        self.version = (0, 0, 151 if side == "left" else 152)
        self.miss, self.mute_after = miss_first_pulses, mute_after_pulses
        self.corrupt_at, self.drop_at = corrupt_at_frame, drop_wire_frame
        self.answer_ping, self.early_pulse, self.chunk = answer_ping, pulse_before_source, chunk
        self._out = bytearray()
        self._seq = 0
        self._frames = 0
        self._consumed = 0
        self._previous_edge: int | None = None
        self._open = False
        self._early_sent = False
        self._flushed = False

    def _emit(self, kind: int, timestamp_us: int, payload: bytes) -> None:
        raw = bytearray(P.make_frame(kind, self._seq, timestamp_us, payload, self.version))
        self._seq = (self._seq + 1) & 0x7FFF
        self._frames += 1
        if self.drop_at is not None and self._frames == self.drop_at:
            return                                   # lost on the wire
        if self.corrupt_at is not None and self._frames == self.corrupt_at:
            raw[20] ^= 0xFF
        self._out.extend(raw)

    def _generate(self) -> None:
        if self.early_pulse and self._flushed and not self._early_sent:
            self._early_sent = True
            self._emit(P.TYPE_SYNC_PULSE, 500, P.pulse_payload(0, 500, 0))
        edges = sim.PULSE_EDGES_US
        if self._consumed > len(edges):          # the sync source began a new burst
            self._consumed, self._previous_edge = 0, None
        while self._consumed < len(edges):
            index = self._consumed
            edge = edges[index]
            self._consumed += 1
            if index < self.miss:
                self._previous_edge = edge
                continue
            if self.mute_after is not None and index >= self.mute_after:
                continue
            period = 0 if index == 0 else edge - (self._previous_edge or edge)
            self._previous_edge = edge
            pressure = P.pack_12bit([(600 + index + point) & 0xFFF for point in range(160)])
            self._emit(P.TYPE_SYNC_PULSE, edge, P.pulse_payload(index, edge, period))
            self._emit(P.TYPE_PRESSURE, edge, pressure)
            self._emit(P.TYPE_IMU, edge, b"\x01\x00\x00\x40\x00\x00\x00\x00\x00\x00")
            mid = (edge + (period or 10000) // 2) & 0xFFFFFFFF
            self._emit(P.TYPE_PRESSURE, mid, pressure)
            self._emit(P.TYPE_IMU, mid, b"\x01\x00\x00\x40\x00\x00\x00\x00\x00\x00")

    def open(self) -> dict[str, Any]:
        self._open = True
        return {"port": "simulated"}

    def read(self, max_bytes: int, timeout: float) -> bytes:
        deadline = time.monotonic() + timeout
        while True:
            self._generate()
            if self._out or time.monotonic() >= deadline:
                break
            time.sleep(0.002)
        size = min(max_bytes, self.chunk, len(self._out))
        data = bytes(self._out[:size])
        del self._out[:size]
        return data

    def write(self, data: bytes) -> None:
        if data.startswith(P.MAGIC + P.PING_COMMAND) and self.answer_ping:
            self._emit(P.TYPE_PING_ACK, 0, data[3:13] + bytes(8))
        elif data == P.READ_FIT_COMMAND:
            self._emit(P.TYPE_PARAMETER_ACK, 0, bytes(4))

    def reset_input(self) -> None:
        self._out.clear()
        self._flushed = True

    def close(self) -> None:
        self._open = False


@register("sim_fingertip")
def _create(name: str, *, side: str | None = None, **faults: Any) -> Device:
    side = side or ("right" if "right" in name else "left")
    return Fingertip(name, side=side, probe_s=0.5,
                     transport=SimFingertipTransport(side=side, **faults))
