"""RV1126B DECXIN hybrid backend: Nori control + USB handoff + libuvc streaming.

On RV1126B Linux boards, streaming MJPEG directly through the vendor Nori SDK
cannot apply the UVC altsetting/payload budget quirk needed for multi-camera
USB 2.0 captures (e.g. dual wrist RGB or dual UMI). This backend uses:
  1. ``ensure_uvcvideo_bound`` + short-lived ``NoriSdk`` ONLY for trigger mode
     and exposure configuration/readback (and restoring trigger mode on stop).
  2. Patched ``libuvc`` (with 30 fps / 120 fps alt7/1280B quirk) for raw MJPEG
     streaming.
"""
from __future__ import annotations

import threading
from typing import Any, Callable

from .....core.packet import CaptureError
from .....devices.decxin import nori
from .....transports.libuvc import LibuvcCapture
from ...usb import ensure_uvcvideo_bound, resolve_usb_device, video_node_for_usb

_CONTROL_LOCK = threading.Lock()
MODE_NAMES = {
    nori.TRIGGER_NONE: 'none',
    nori.TRIGGER_SOFTWARE: 'software',
    nori.TRIGGER_HARDWARE: 'hardware',
    nori.TRIGGER_COMMAND: 'command',
}


def _usb_location_from_sysfs(usb_dir, video_node: str | None) -> dict[str, str]:
    read = lambda name: (usb_dir / name).read_text().strip()
    vid, pid = int(read('idVendor'), 16), int(read('idProduct'), 16)
    if (vid, pid) != (nori.VENDOR_ID, nori.PRODUCT_ID):
        raise CaptureError(f'{usb_dir.name}: not a DECXIN camera ({vid:04x}:{pid:04x})')
    devpath = read('devpath')
    for parent in usb_dir.parents:
        if parent.name.startswith('usb') and parent.name[3:].isdigit():
            return {
                'location': f'usb-{parent.parent.name}-{devpath}',
                'usb_port': f"{read('busnum')}-{devpath}",
                'video_node': video_node or str(usb_dir),
            }
    raise CaptureError(f'{usb_dir}: cannot find its USB controller in sysfs')


class DecxinHybridCapture:
    """Drop-in control+capture session for Decxin on RV1126B.

    Uses patched ``libuvc.so`` which tracks every UVC FID/EOF frame boundary
    across UVC_STREAM_ERR startup frames starting at seq=1, so P == seq.
    """

    uses_v4l2_sequence = True

    def __init__(self, *, name: str, device: str, width: int, height: int,
                 mode_fps: float, sync_mode: str, exposure_us: int | None,
                 sdk_library: str | None = None, sysfs_root: str = '/sys',
                 location: str | None = None,
                 nori_session_factory: Callable[[str | None], Any] | None = None,
                 nori_release_fn: Callable[[Any], None] | None = None,
                 uvc_factory: Callable[..., Any] | None = None,
                 handoff_fn: Callable[..., bool] | None = None,
                 device_finder: Callable[[Any, str], dict[str, Any]] | None = None):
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
        self._uvc_factory = uvc_factory or LibuvcCapture
        self._handoff = handoff_fn or ensure_uvcvideo_bound
        self._device_finder = device_finder or (lambda sdk, loc: sdk.find(loc))

        self._usb_dir = None
        self._location: str | None = location
        self._initial_mode: int | None = None
        self._uvc: Any = None
        self._streaming = False

    def prepare(self) -> dict[str, Any]:
        self._usb_dir = resolve_usb_device(self.device, sysfs_root=self.sysfs_root)
        handoff_rebound = self._handoff(
            self._usb_dir,
            expected_vid=nori.VENDOR_ID,
            expected_pid=nori.PRODUCT_ID,
            sysfs_root=self.sysfs_root,
        )
        node = video_node_for_usb(self._usb_dir, sysfs_root=self.sysfs_root)
        where = (
            {'location': self._explicit_location, 'usb_port': self._usb_dir.name, 'video_node': node or self.device}
            if self._explicit_location
            else _usb_location_from_sysfs(self._usb_dir, node)
        )
        self._location = where['location']

        # Step 1: Configure trigger mode and exposure via short-lived Nori control session.
        with _CONTROL_LOCK:
            nori_lib = (
                self.sdk_library
                if (self._nori_open is not nori.shared_session or self.sdk_library is not None)
                else str(nori.default_library())
            )
            sdk = self._nori_open(nori_lib)
            video_inited = False
            sdk_id = None
            try:
                info = self._device_finder(sdk, self._location)
                sdk_id = info['sdk_id']
                wanted = (nori.MEDIA_MJPG, self.width, self.height)
                if not any(mode[:3] == wanted and abs(mode[3] - self.mode_fps) < 0.01
                           for mode in sdk.video_modes(sdk_id)):
                    raise CaptureError(
                        f'{self.name}: camera does not offer {self.width}x{self.height} '
                        f'MJPEG at {self.mode_fps:g} fps'
                    )
                self._initial_mode = sdk.get_trigger_mode(sdk_id)
                sdk.video_init(sdk_id, self.width, self.height, self.mode_fps)
                video_inited = True
                wanted_trigger = nori.TRIGGER_HARDWARE if self.sync_mode == 'hardware' else nori.TRIGGER_NONE
                mode = sdk.set_trigger_mode(sdk_id, wanted_trigger)
                if mode != wanted_trigger:
                    raise CaptureError(f'{self.name}: {self.sync_mode} trigger mode readback is {mode}')
                wanted_auto = (
                    nori.EXPOSURE_MANUAL if self.exposure_us is not None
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
                            f'{self.name}: exposure readback {shutter} us, requested {self.exposure_us} us'
                        )
            finally:
                if video_inited and sdk_id is not None:
                    try:
                        sdk.video_uninit(sdk_id)
                    except Exception:
                        pass
                self._nori_release(sdk)

        # Step 2: Prepare libuvc capture on the physical USB device (with alt7/1280B quirk).
        uvc = self._uvc_factory(str(self._usb_dir), self.width, self.height, round(self.mode_fps))
        try:
            uvc_report = uvc.prepare()
        except Exception:
            try:
                uvc.close()
            except Exception:
                pass
            raise
        self._uvc = uvc
        return {
            'camera': info,
            **where,
            'width': self.width,
            'height': self.height,
            'mode_fps': self.mode_fps,
            'encoding': 'mjpeg',
            'capture_backend': 'nori_control_libuvc',
            'uvc': uvc_report,
            'usb_handoff_rebound': bool(handoff_rebound),
            'initial_trigger_mode': MODE_NAMES.get(self._initial_mode, self._initial_mode),
            'trigger_mode': MODE_NAMES[mode],
            'sync_mode': self.sync_mode,
            'exposure_auto_readback': auto,
            'requested_exposure_us': self.exposure_us,
            'exposure_readback_us': shutter,
        }

    def start(self) -> dict[str, Any]:
        if self._uvc is None:
            raise CaptureError(f'prepare {self.name} before starting it')
        self._uvc.start()
        self._streaming = True
        return {
            'video_start': True,
            'capture_backend': 'nori_control_libuvc',
            'armed_for': 'hardware trigger' if self.sync_mode == 'hardware' else 'free running',
        }

    def read_frame(self, timeout: float) -> nori.RawFrame | None:
        if self._uvc is None:
            return None
        raw = self._uvc.read(timeout)
        if raw is None:
            return None
        payload = raw.payload
        problem = None
        if not payload:
            problem = 'empty_uvc_frame'
        elif len(payload) < 4 or payload[:2] != b'\xff\xd8' or payload.rfind(b'\xff\xd9', max(0, len(payload) - 64)) == -1:
            problem = 'truncated_mjpeg_frame'
        return nori.RawFrame(
            payload=payload if problem is None else b'',
            sequence=raw.sequence,
            received_monotonic_ns=raw.received_monotonic_ns,
            driver_timestamp_ns=raw.driver_timestamp_ns,
            driver_timestamp_clock=raw.driver_timestamp_clock,
            driver_timestamp_source=raw.driver_timestamp_source,
            flags=raw.flags,
            width=self.width,
            height=self.height,
            sdk_frame_time_us=0,
            problem=problem,
        )

    def stop(self) -> dict[str, Any]:
        report: dict[str, Any] = {
            'was_streaming': self._streaming,
            'capture_backend': 'nori_control_libuvc',
        }
        problems: list[str] = []
        uvc, self._uvc = self._uvc, None
        self._streaming = False
        if uvc is not None:
            try:
                uvc.close()
            except Exception as exc:
                problems.append(f'libuvc close: {exc}')

        # Ensure uvcvideo is bound again so Nori can restore the initial trigger mode.
        if self._usb_dir is not None and self._initial_mode is not None and self._location is not None:
            try:
                self._handoff(
                    self._usb_dir,
                    expected_vid=nori.VENDOR_ID,
                    expected_pid=nori.PRODUCT_ID,
                    sysfs_root=self.sysfs_root,
                )
                with _CONTROL_LOCK:
                    nori_lib = (
                        self.sdk_library
                        if (self._nori_open is not nori.shared_session or self.sdk_library is not None)
                        else str(nori.default_library())
                    )
                    sdk = self._nori_open(nori_lib)
                    try:
                        info = self._device_finder(sdk, self._location)
                        mode = sdk.set_trigger_mode(info['sdk_id'], self._initial_mode)
                        report['trigger_mode'] = MODE_NAMES.get(mode, mode)
                        if mode != self._initial_mode:
                            raise CaptureError(f'readback is {mode}')
                    finally:
                        self._nori_release(sdk)
            except Exception as exc:
                problems.append(f'restore trigger mode: {exc}')

        if problems:
            raise CaptureError(f'{self.name}: ' + '; '.join(problems))
        return report
