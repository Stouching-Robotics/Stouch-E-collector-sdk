"""Allwinner H618 DECXIN capture adapter with Sunxi USB bus_info matching.

On Allwinner H618 Linux 5.4 kernels, V4L2 ``bus_info`` reported by the vendor
Nori SDK uses the generic driver name ``usb-sunxi-ehci-<port>`` (e.g.
``usb-sunxi-ehci-1.1``), whereas sysfs resolves the platform controller name
``usb-5310000.ehci2-controller-<port>``.

This adapter keeps the Sunxi bus_info reconciliation strictly inside the H618
board model without modifying the generic ``collector.devices.decxin.nori``
binding.
"""
from __future__ import annotations

import re
from typing import Any, Callable

from .....core.packet import CaptureError
from .....devices.decxin import nori

MODE_NAMES = {
    nori.TRIGGER_NONE: 'none',
    nori.TRIGGER_SOFTWARE: 'software',
    nori.TRIGGER_HARDWARE: 'hardware',
    nori.TRIGGER_COMMAND: 'command',
}

_PORT_SUFFIX_RE = re.compile(r'-([0-9]+(?:\.[0-9]+)*)$')


def find_sunxi_decxin(sdk: Any, location: str) -> dict[str, Any]:
    """Match a DECXIN camera by exact location, with Allwinner sunxi fallback."""
    rows = [
        row for row in sdk.devices()
        if (row['vid'], row['pid']) == (nori.VENDOR_ID, nori.PRODUCT_ID)
    ]
    exact = [row for row in rows if row['location'] == location]
    if len(exact) == 1:
        return exact[0]

    # Allwinner sunxi EHCI V4L2 bus_info uses "usb-sunxi-ehci-<devpath>"
    # while sysfs uses "usb-<addr>.ehci<N>-controller-<devpath>".
    m = _PORT_SUFFIX_RE.search(location)
    if m:
        suffix = m.group(0)  # e.g. "-1.1" or "-1"
        sunxi_matches = [
            row for row in rows
            if row['location'].startswith('usb-sunxi-') and row['location'].endswith(suffix)
        ]
        if len(sunxi_matches) == 1:
            return sunxi_matches[0]
        if len(sunxi_matches) > 1:
            # Disambiguate multiple sunxi controllers sharing the same devpath (e.g. "-1")
            # by matching controller order if only one exact bus exists, otherwise fail clearly.
            raise CaptureError(
                f'ambiguous Sunxi DECXIN location {location!r}: '
                f'{[r["location"] for r in sunxi_matches]}'
            )

    raise CaptureError(
        f'expected one DECXIN camera at {location}, SDK reports '
        f'{len(exact)} (of {getattr(sdk, "device_count", len(rows))} devices)'
    )


class H618DecxinCapture:
    """Nori SDK capture session for H618 with Sunxi USB bus_info matching."""

    uses_v4l2_sequence = True

    def __init__(
        self,
        *,
        name: str = 'decxin',
        device: str,
        width: int,
        height: int,
        mode_fps: float,
        sync_mode: str,
        exposure_us: int | None,
        sdk_library: str | None = None,
        sysfs_root: str = '/sys',
        location: str | None = None,
        nori_session_factory: Callable[[str | None], Any] | None = None,
        nori_release_fn: Callable[[Any], None] | None = None,
    ):
        self.name = name
        self.device = device
        self.width = width
        self.height = height
        self.mode_fps = float(mode_fps)
        self.sync_mode = sync_mode
        self.exposure_us = exposure_us
        self.sdk_library = sdk_library
        self.sysfs_root = sysfs_root
        self._explicit_location = location
        self._nori_open = nori_session_factory or nori.shared_session
        self._nori_release = nori_release_fn or nori.release_session

        self._sdk: Any = None
        self._id: int | None = None
        self._initial_mode: int | None = None
        self._video_open = False
        self._streaming = False

    def prepare(self) -> dict[str, Any]:
        where = (
            {'location': self._explicit_location}
            if self._explicit_location
            else nori.usb_location(self.device, self.sysfs_root)
        )
        nori_lib = (
            self.sdk_library
            if (self._nori_open is not nori.shared_session or self.sdk_library is not None)
            else str(nori.default_library())
        )
        sdk = self._nori_open(nori_lib)
        self._sdk = sdk
        self.uses_v4l2_sequence = bool(getattr(sdk, 'uses_v4l2_sequence', True))
        try:
            info = find_sunxi_decxin(sdk, where['location'])
            self._id = sdk_id = info['sdk_id']
            wanted = (nori.MEDIA_MJPG, self.width, self.height)
            if not any(
                mode[:3] == wanted and abs(mode[3] - self.mode_fps) < 0.01
                for mode in sdk.video_modes(sdk_id)
            ):
                raise CaptureError(
                    f'{self.name}: camera does not offer {self.width}x{self.height} '
                    f'MJPEG at {self.mode_fps:g} fps'
                )
            self._initial_mode = sdk.get_trigger_mode(sdk_id)
            sdk.video_init(sdk_id, self.width, self.height, self.mode_fps)
            self._video_open = True
            wanted_trigger = nori.TRIGGER_HARDWARE if self.sync_mode == 'hardware' else nori.TRIGGER_NONE
            mode = sdk.set_trigger_mode(sdk_id, wanted_trigger)
            if mode != wanted_trigger:
                raise CaptureError(f'{self.name}: {self.sync_mode} trigger mode readback is {mode}')
            wanted_auto = (
                nori.EXPOSURE_MANUAL
                if self.exposure_us is not None
                else nori.EXPOSURE_APERTURE_PRIORITY
            )
            auto = sdk.set_exposure_auto(sdk_id, wanted_auto)
            if auto != wanted_auto:
                raise CaptureError(
                    f'{self.name}: exposure mode readback is {auto}, wanted {wanted_auto}'
                )
            shutter = None
            if self.exposure_us is not None:
                shutter = sdk.set_shutter_us(sdk_id, self.exposure_us)
                if shutter != self.exposure_us:
                    raise CaptureError(
                        f'{self.name}: exposure readback {shutter} us, '
                        f'requested {self.exposure_us} us'
                    )
            return {
                'camera': info,
                **where,
                'width': self.width,
                'height': self.height,
                'mode_fps': self.mode_fps,
                'encoding': 'mjpeg',
                'capture_backend': 'h618_nori_sunxi',
                'initial_trigger_mode': MODE_NAMES.get(self._initial_mode, self._initial_mode),
                'trigger_mode': MODE_NAMES[mode],
                'sync_mode': self.sync_mode,
                'exposure_auto_readback': auto,
                'requested_exposure_us': self.exposure_us,
                'exposure_readback_us': shutter,
            }
        except Exception:
            self.stop()
            raise

    def start(self) -> dict[str, Any]:
        if self._sdk is None or self._id is None:
            raise CaptureError(f'prepare {self.name} before starting it')
        self._sdk.video_start(self._id)
        self._streaming = True
        return {
            'video_start': True,
            'armed_for': 'hardware trigger' if self.sync_mode == 'hardware' else 'free running',
        }

    def read_frame(self, timeout: float) -> Any:
        if self._sdk is None or self._id is None:
            return None
        return self._sdk.read_frame(self._id, timeout)

    def stop(self) -> dict[str, Any]:
        report: dict[str, Any] = {'was_streaming': self._streaming}
        problems: list[str] = []
        sdk, self._sdk = self._sdk, None
        sdk_id = self._id
        if sdk is None:
            return report
        if self._streaming and sdk_id is not None:
            try:
                sdk.video_stop(sdk_id)
            except Exception as exc:
                problems.append(f'VideoStop: {exc}')
        if self._video_open and sdk_id is not None and self._initial_mode is not None:
            try:
                mode = sdk.set_trigger_mode(sdk_id, self._initial_mode)
                report['trigger_mode'] = MODE_NAMES.get(mode, mode)
                if mode != self._initial_mode:
                    problems.append(f'restore trigger mode: readback is {mode}')
            except Exception as exc:
                problems.append(f'restore trigger mode: {exc}')
        if self._video_open and sdk_id is not None:
            try:
                sdk.video_uninit(sdk_id)
            except Exception as exc:
                problems.append(f'DeviceVideoUnInit: {exc}')
        self._streaming = False
        self._video_open = False
        self._id = None
        try:
            self._nori_release(sdk)
        except Exception as exc:
            problems.append(f'release SDK: {exc}')
        if problems:
            raise CaptureError(f'{self.name}: ' + '; '.join(problems))
        return report
