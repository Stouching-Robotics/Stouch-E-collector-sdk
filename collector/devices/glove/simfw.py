"""Simulated glove firmware behind a Transport. No hardware.

Behaves like firmware 2.0.6 as read from its source: free-running from the
moment the port is open, two independent schedulers (pressure 16667 us, IMU
16678 us on the device clock), one 16-bit counter shared by every frame kind, a
frame that does not fit the send queue is dropped WITHOUT consuming a counter
value, and ping replies carry the device clock. The device clock starts at an
arbitrary value and runs at a slightly different rate from the host. Faults can
be injected.
"""
from __future__ import annotations

import time
from typing import Any

from ...core.device import Device
from ...core.registry import register
from ...transports.base import Transport
from ...platforms.clock import host_time
from . import protocol as P
from .device import Glove


class SimGloveTransport(Transport):
    def __init__(self, *, side: str = "left", version: tuple[int, int, int] | None = None,
                 range_mask: bool = True, drift_ppm: float = 12000.0,
                 boot_us: int = 123_456_789, speed: float = 1.0,
                 drift_rate_ppm_per_s: float = 0.0,
                 drop_pressure_at: int | None = None, drop_imu_at: int | None = None,
                 lose_wire_frame: int | None = None, corrupt_at_frame: int | None = None,
                 answer_ping: bool = True, stale_frames: int = 3, mute_after_s: float | None = None,
                 imu_invalid_mask: int = 0, chunk: int = 211):
        self.version = tuple(version) if version else (2, 0, 61 if side == "left" else 62)
        self.range_mask, self.rate = range_mask, 1.0 + drift_ppm / 1e6
        self.boot_us, self.speed = boot_us, speed
        self.drift_rate_ppm_per_s = drift_rate_ppm_per_s
        self.drop_pressure_at, self.drop_imu_at = drop_pressure_at, drop_imu_at
        self.lose_wire_frame, self.corrupt_at = lose_wire_frame, corrupt_at_frame
        self.answer_ping, self.stale_frames, self.mute_after_s = answer_ping, stale_frames, mute_after_s
        self.imu_mask = ((1 << P.IMU_COUNT) - 1) & ~imu_invalid_mask
        self.chunk = chunk
        self._out = bytearray()
        self._seq = 0
        self._emitted = 0
        self._counts = {P.TYPE_PRESSURE: 0, P.TYPE_IMU: 0}
        self._next = {P.TYPE_PRESSURE: 0.0, P.TYPE_IMU: 0.0}     # device microseconds since open
        self._t0: float | None = None

    # device clock ---------------------------------------------------------
    def _elapsed_us(self) -> float:
        elapsed = (host_time() - self._t0) * self.speed
        return elapsed * 1e6 * self.rate + 0.5 * self.drift_rate_ppm_per_s * elapsed ** 2

    def device_us(self, elapsed_us: float | None = None) -> int:
        value = self._elapsed_us() if elapsed_us is None else elapsed_us
        return (self.boot_us + int(value)) & 0xFFFFFFFF

    # frames ---------------------------------------------------------------
    def _emit(self, kind: int, timestamp_us: int, payload: bytes) -> None:
        raw = bytearray(P.make_frame(kind, self._seq, timestamp_us, payload, self.version))
        self._seq = (self._seq + 1) & 0xFFFF
        self._emitted += 1
        if self.lose_wire_frame is not None and self._emitted == self.lose_wire_frame:
            return                                   # lost between glove and host
        if self.corrupt_at is not None and self._emitted == self.corrupt_at:
            raw[20] ^= 0xFF
        self._out.extend(raw)

    def _data_frame(self, kind: int, at_us: float) -> None:
        self._counts[kind] += 1
        number = self._counts[kind]
        if number == (self.drop_pressure_at if kind == P.TYPE_PRESSURE else self.drop_imu_at):
            return                                   # send queue full: no counter value used
        stamp = self.device_us(at_us)
        if kind == P.TYPE_PRESSURE:
            values = [(2048 + number + point) & 0xFFF for point in range(P.PRESSURE_COUNT)]
            self._emit(kind, stamp, P.pack_pressure(values, 0x0005 if self.range_mask else None))
        else:
            body = self.imu_mask.to_bytes(2, "little") + b"\x00\x40\x00\x00\x00\x00\x00\x00" * P.IMU_COUNT
            self._emit(kind, stamp, body)

    def _generate(self) -> None:
        if self._t0 is None:
            return
        now = self._elapsed_us()
        if self.mute_after_s is not None and now > self.mute_after_s * 1e6 * self.rate:
            return
        while True:
            kind = min(self._next, key=self._next.get)
            due = self._next[kind]
            if due > now:
                break
            self._data_frame(kind, due)
            self._next[kind] = due + (P.PRESSURE_PERIOD_US if kind == P.TYPE_PRESSURE
                                      else P.IMU_PERIOD_US)

    # transport ------------------------------------------------------------
    def open(self) -> dict[str, Any]:
        self._t0 = host_time()
        # frames that sat in the send queue while nobody was reading
        for index in range(self.stale_frames):
            self._emit(P.TYPE_PRESSURE, (self.boot_us - 5_000_000 + index * 16667) & 0xFFFFFFFF,
                       P.pack_pressure([2048] * P.PRESSURE_COUNT, 0 if self.range_mask else None))
        return {"port": "simulated"}

    def read(self, max_bytes: int, timeout: float) -> bytes:
        deadline = time.monotonic() + timeout
        while True:
            self._generate()
            if self._out or time.monotonic() >= deadline:
                break
            time.sleep(0.001)
        size = min(max_bytes, self.chunk, len(self._out))
        data = bytes(self._out[:size])
        del self._out[:size]
        return data

    def write(self, data: bytes) -> None:
        if data.startswith(P.MAGIC + P.PING_COMMAND) and len(data) == 13 and self.answer_ping:
            self._generate()
            t2 = self.device_us()
            seq = int.from_bytes(data[3:5], "little")
            t1 = int.from_bytes(data[5:13], "little")
            self._emit(P.TYPE_PING_ACK, t2, P.ping_ack_payload(seq, t1, t2, t2 + 3))

    def reset_input(self) -> None:
        pass          # the stale frames are still on their way, as on the real device

    def close(self) -> None:
        self._t0 = None


@register("sim_glove")
def _create(name: str, *, side: str | None = None, ping_interval_s: float = 0.2,
            settle_s: float = 0.1, fail_on_device_gaps: bool = True, **faults: Any) -> Device:
    side = side or ("right" if "right" in name else "left")
    if "version" in faults:
        faults["version"] = tuple(faults["version"])
    return Glove(name, side=side if "version" not in faults else None, probe_s=0.6,
                 ping_interval_s=ping_interval_s, settle_s=settle_s,
                 fail_on_device_gaps=fail_on_device_gaps,
                 transport=SimGloveTransport(side=side, **faults))
