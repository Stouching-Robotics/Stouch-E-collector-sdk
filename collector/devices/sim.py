"""Simulated devices for development and automatic tests. No hardware involved.

``sim_source`` behaves like the ego camera (trigger numbers, pulses while
started); ``sim_module`` behaves like a module that is either pulse-driven
(silent until the source runs) or free-running. Faults can be injected.
"""
from __future__ import annotations

from ..platforms.clock import host_time_ns

import threading
import time
from typing import Any

from ..core.device import (Device, DeviceSpec, PAIR_INDEX, PAIR_NONE, PAIR_SOURCE,
                           StreamSpec, SYNC_HW, SYNC_NONE, SYNC_SOURCE)
from ..core.packet import CaptureError, Packet
from ..core.registry import register

# Shared "sync line": set while a simulated source is pulsing.
PULSING = threading.Event()
# Every simulated source frame appends its pulse edge time (microseconds on a
# pretend device clock). Simulated pulse-driven firmware reads this log, so a
# simulated module sees exactly the pulses the simulated camera produced.
PULSE_EDGES_US: list[int] = []


class _SimBase(Device):
    def __init__(self, name: str, stream: str, hz: float, *, payload_size: int = 64,
                 first_seq: int = 0, drop_seq: int | None = None,
                 fail_at: int | None = None, limit: int | None = None):
        self.name, self.stream, self.hz = name, stream, float(hz)
        self.payload_size, self.first_seq = payload_size, first_seq
        self.drop_seq, self.fail_at, self.limit = drop_seq, fail_at, limit
        self._started = self._stopped = False
        self._count = 0
        self._next_at = 0.0
        self.calls: list[str] = []

    def prepare(self) -> dict[str, Any]:
        self.calls.append("prepare")
        return {"simulated": True}

    def start(self) -> dict[str, Any]:
        self.calls.append("start")
        self._started = True
        self._next_at = time.monotonic() + 1.0 / self.hz
        return {}

    def stop(self) -> dict[str, Any]:
        self.calls.append("stop")
        self._stopped = True
        return {}

    def _active(self) -> bool:
        return True

    def _extra(self, seq: int) -> dict[str, Any]:
        return {}

    def read(self, timeout: float) -> Packet:
        deadline = time.monotonic() + timeout
        while True:
            if self._stopped:
                raise EOFError(self.name)
            now = time.monotonic()
            due = self._started and self._active() and now >= self._next_at
            exhausted = self.limit is not None and self._count >= self.limit
            if due and not exhausted:
                break
            if not self._active():
                self._next_at = now + 1.0 / self.hz
            if now >= deadline:
                raise TimeoutError(self.name)
            time.sleep(min(0.002, max(0.0, deadline - now)))
        self._next_at += 1.0 / self.hz
        seq = self.first_seq + self._count
        self._count += 1
        if self.drop_seq is not None and seq >= self.drop_seq:
            seq += 1                       # one packet lost upstream
        if self.fail_at is not None and self._count > self.fail_at:
            raise CaptureError("injected device fault")
        body = seq.to_bytes(4, "little") * (self.payload_size // 4 or 1)
        return Packet(stream=self.stream, seq=seq, host_ns=host_time_ns(),
                      payload=body, encoding="simraw", **self._extra(seq))


class SimSource(_SimBase):
    def __init__(self, name: str = "ego", *, stream: str = "ego/stereo", hz: float = 100.0,
                 first_trigger: int = 1, require_first_trigger: int | None = None,
                 silent_pulses: int = 0, software_clock: bool = False,
                 receive_delay_ms: float = 117, exposure_us: int = 1000, **kw: Any):
        super().__init__(name, stream, hz, **kw)
        self.first_trigger = first_trigger
        self.silent_pulses = silent_pulses
        self.software_clock = software_clock
        self.receive_delay_ms, self.exposure_us = receive_delay_ms, exposure_us
        self.spec = DeviceSpec(
            type="sim_source", standalone=True, sync=SYNC_SOURCE,
            require_first_trigger=require_first_trigger,
            streams=(StreamSpec(stream, "simraw", nominal_hz=hz, pairing=PAIR_SOURCE,
                                device_clock="sim_us"),),
            notes={"software_clock":{"kind":"exposure","exposure_meta":"left_exposure_us"}}
                  if software_clock else {})

    def start(self) -> dict[str, Any]:
        PULSE_EDGES_US.clear()
        PULSING.set()
        return super().start()

    def stop(self) -> dict[str, Any]:
        PULSING.clear()
        return super().stop()

    def prepare(self) -> dict[str, Any]:
        PULSE_EDGES_US.clear()             # a new burst: nothing on the sync line yet
        info = super().prepare()
        if self.software_clock:
            info.update(requested_exposure_us=self.exposure_us,
                        capture={"width":64,"height":32,"fps":self.hz},
                        camera_identity={"payload_crc32":0})
        return info

    def _extra(self, seq: int) -> dict[str, Any]:
        number = seq - self.first_seq
        if number < self.silent_pulses:
            pass                       # this frame's pulse never reached the sync line
        else:
            PULSE_EDGES_US.append(1_000_000 + len(PULSE_EDGES_US) * round(1e6 / self.hz))
        if self.software_clock:
            now = host_time_ns()
            return {"trigger_id":self.first_trigger+number,
                    "device_ts":int(now/1000-self.receive_delay_ms*1000-self.exposure_us/2)&0xffffffff,
                    "device_clock":"sim_us", "meta":{"left_exposure_us":self.exposure_us,
                    "driver_ts_ns":now,"driver_ts_clock":"monotonic"}}
        return {"trigger_id": self.first_trigger + number, "device_ts": number * 1000,
                "device_clock": "sim_us"}


class SimModule(_SimBase):
    def __init__(self, name: str, *, stream: str | None = None, hz: float = 100.0,
                 triggered: bool = True, standalone: bool = True, max_count: int = 2,
                 type_name: str = "sim_module", leak_before_source: bool = False, **kw: Any):
        super().__init__(name, stream or f"{name}/data", hz, **kw)
        self.triggered, self.leak = triggered, leak_before_source
        self.spec = DeviceSpec(
            type=type_name, standalone=standalone,
            sync=SYNC_HW if triggered else SYNC_NONE, max_count=max_count,
            streams=(StreamSpec(self.stream, "simraw", nominal_hz=hz,
                                pairing=PAIR_INDEX if triggered else PAIR_NONE,
                                device_clock="sim_us", silent_without_pulses=triggered),))

    def _active(self) -> bool:
        return not self.triggered or self.leak or PULSING.is_set()


@register("sim_source")
def _source(name: str, **options: Any) -> Device:
    return SimSource(name, **options)


@register("sim_module")
def _module(name: str, **options: Any) -> Device:
    return SimModule(name, **options)
