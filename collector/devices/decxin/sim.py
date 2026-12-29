"""Simulated DECXIN camera: the real ``Decxin`` device on top of a fake SDK.

The fake follows the simulated sync line (devices/sim.py): it only produces a
frame once the simulated ego camera has emitted that pulse, and reproduces what
the real camera does at start-up: there is no frame for the ego frame with
trigger number 1, the first buffer (trigger number 2) is flagged bad by default,
and right after VideoStart it has driver sequence 2.
Faults can be injected.
"""
from __future__ import annotations

from ...platforms.clock import host_time_ns

import threading
import time
from typing import Any

from ...core.device import Device
from ...core.packet import CaptureError
from ...core.registry import register
from .. import sim
from . import nori
from .device import Decxin

LOCATION = "usb-sim-{}"


class FakeNori:
    """Stands in for ``nori.NoriSdk`` for one or more simulated cameras."""

    def __init__(self, cameras: int = 2, *, lost_pulses: int = 1, bad_pulses: int = 1,
                 sequence_shift: int = 0, leak_before_source: bool = False,
                 drop_pulse: int | None = None, bad_at_pulse: int | None = None,
                 trigger_readback: int | None = None, shutter_readback: int | None = None,
                 fail_on: str | None = None, hz: float = 100.0, payload_size: int = 64):
        self.cameras, self.hz = cameras, float(hz)
        self.lost_pulses, self.bad_pulses = lost_pulses, bad_pulses
        self.sequence_shift, self.leak = sequence_shift, leak_before_source
        self.drop_pulse, self.bad_at_pulse = drop_pulse, bad_at_pulse
        self.trigger_readback, self.shutter_readback = trigger_readback, shutter_readback
        self.fail_on, self.payload_size = fail_on, payload_size
        self.calls: list[str] = []
        self.trigger = {i: nori.TRIGGER_NONE for i in range(cameras)}
        self.auto = {i: nori.EXPOSURE_APERTURE_PRIORITY for i in range(cameras)}
        self.shutter = {i: 10000 for i in range(cameras)}
        self.streaming: set[int] = set()
        self.next_pulse = {i: 1 for i in range(cameras)}
        self.leaked = {i: 0 for i in range(cameras)}
        self.lock = threading.Lock()

    def _call(self, name: str, sdk_id: int) -> None:
        self.calls.append(f"{name}:{sdk_id}")
        if self.fail_on == name:
            raise CaptureError(f"DECXIN SDK {name} failed: rc=0x1 (injected)")

    def devices(self) -> list[dict[str, Any]]:
        return [{"sdk_id": i, "vid": nori.VENDOR_ID, "pid": nori.PRODUCT_ID, "serial": "01.00.00",
                 "product": "DECXIN CAMERA (simulated)", "location": LOCATION.format(i),
                 "sdk_version": "sim", "device_type": "sim", "isp_version": "sim"}
                for i in range(self.cameras)]

    def find(self, location: str) -> dict[str, Any]:
        matches = [row for row in self.devices() if row["location"] == location]
        if len(matches) != 1:
            raise CaptureError(f"expected one DECXIN camera at {location}, SDK reports {len(matches)}")
        return matches[0]

    def video_modes(self, sdk_id: int):
        return [(nori.MEDIA_MJPG, 1280, 960, 120.0), (nori.MEDIA_MJPG, 1280, 960, 30.0)]

    def video_init(self, sdk_id, width, height, fps): self._call("video_init", sdk_id)
    def video_uninit(self, sdk_id): self._call("video_uninit", sdk_id)
    def get_trigger_mode(self, sdk_id): return self.trigger[sdk_id]

    def set_trigger_mode(self, sdk_id, mode):
        self._call(f"trigger={mode}", sdk_id)
        self.trigger[sdk_id] = mode
        return mode if self.trigger_readback is None else self.trigger_readback

    def set_exposure_auto(self, sdk_id, mode):
        self._call(f"auto={mode}", sdk_id)
        self.auto[sdk_id] = mode
        return mode

    def set_shutter_us(self, sdk_id, value):
        self._call(f"shutter={value}", sdk_id)
        self.shutter[sdk_id] = value
        return value if self.shutter_readback is None else self.shutter_readback

    def video_start(self, sdk_id):
        self._call("video_start", sdk_id)
        self.streaming.add(sdk_id)

    def video_stop(self, sdk_id):
        self._call("video_stop", sdk_id)
        self.streaming.discard(sdk_id)

    def _frame(self, sequence: int, *, problem: str | None = None) -> nori.RawFrame:
        now = host_time_ns()
        body = b"" if problem else (b"\xff\xd8" + sequence.to_bytes(4, "little")
                                    * (self.payload_size // 4 or 1) + b"\xff\xd9")
        return nori.RawFrame(payload=body, sequence=sequence, received_monotonic_ns=now,
                             driver_timestamp_ns=now, driver_timestamp_clock="monotonic",
                             driver_timestamp_source="start_of_exposure",
                             flags=0x40 if problem else 0, width=1280, height=960,
                             sdk_frame_time_us=now // 1000, problem=problem)

    def read_frame(self, sdk_id: int, timeout_s: float):
        deadline = time.monotonic() + timeout_s
        while True:
            with self.lock:
                if sdk_id in self.streaming:
                    if self.leak and not sim.PULSING.is_set() and self.leaked[sdk_id] < 3:
                        self.leaked[sdk_id] += 1       # a frame nobody triggered
                        return self._frame(1000 + self.leaked[sdk_id])
                    while self.next_pulse[sdk_id] <= len(sim.PULSE_EDGES_US):
                        pulse = self.next_pulse[sdk_id]
                        self.next_pulse[sdk_id] += 1
                        if pulse <= self.lost_pulses or pulse == self.drop_pulse:
                            continue                   # this frame never reaches the host
                        sequence = pulse + self.sequence_shift
                        bad = (pulse <= self.lost_pulses + self.bad_pulses
                               or pulse == self.bad_at_pulse)
                        return self._frame(sequence, problem="V4L2_BUF_FLAG_ERROR" if bad else None)
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.001)


_SHARED: dict[str, FakeNori] = {}


def shared_fake(group: str = "default", **options: Any) -> FakeNori:
    """One fake SDK per group, so two simulated cameras share it like the real one."""
    if group not in _SHARED:
        _SHARED[group] = FakeNori(**options)
    return _SHARED[group]


def reset() -> None:
    _SHARED.clear()


@register("decxin_sim")
def _create(name: str, *, port: int = 0, group: str = "default",
            exposure_us: int | None = 5000, nominal_hz: float = 100.0,
            **fake_options: Any) -> Device:
    fake = shared_fake(group, **fake_options)
    return Decxin(name, device=f"sim:{port}", exposure_us=exposure_us, nominal_hz=nominal_hz,
                  sdk=fake, location=LOCATION.format(port))
