"""Linux libuvc Isochronous UVC backend for DECXIN wrist cameras.

Caps Isochronous payload bandwidth (default 1280 B/uframe -> alt=7, 2x640 B)
via collector/vendor/libuvc/libuvc.so instead of V4L2/Nori's oversized
3060 B/uframe allocation, allowing Ego + UMI (YCTC + DECXIN + 2x tactile +
ESP32) to stream cleanly without exhausting USB 2.0 hub bandwidth.
"""
from __future__ import annotations

import ctypes as C
from pathlib import Path
import struct
import threading
import time
from typing import Any

from ...core.packet import CaptureError
from ...devices.decxin.nori import (
    EXPOSURE_APERTURE_PRIORITY,
    EXPOSURE_MANUAL,
    MAX_PAYLOAD,
    MEDIA_MJPG,
    PRODUCT_ID,
    RawFrame,
    VENDOR_ID,
)
from ...transports.libuvc import Control, Frame, frame_timeout_us
from ..clock import host_now_and_mono_offset_ns
from ..usb import kernel_driver_lease

DEFAULT_MAX_PAYLOAD_BYTES = 1280

UVC_FRAME_FORMAT_MJPEG = 7
UVC_GET_CUR = 0x81
UVC_ERROR_TIMEOUT = -7

XU_UNIT_ID = 0x03
XU_CONFIG_SELECTOR = 0x07
XU_CONFIG_LEN = 64


def _load_libuvc() -> C.CDLL:
    from ..board import normalize_arch
    vendor = Path(__file__).resolve().parents[3] / "vendor" / "libuvc"
    arch_lib = vendor / "lib" / normalize_arch() / "libuvc.so"
    path = arch_lib if arch_lib.is_file() else (vendor / "libuvc.so")
    if not path.is_file():
        raise CaptureError(f"libuvc shared library not found: {path}")
    lib = C.CDLL(str(path))
    vp = C.c_void_p
    pp = C.POINTER(vp)
    signatures = {
        "uvc_init": ([pp, vp], C.c_int),
        "uvc_get_device_list": ([vp, C.POINTER(pp)], C.c_int),
        "uvc_free_device_list": ([pp, C.c_uint8], None),
        "uvc_get_bus_number": ([vp], C.c_uint8),
        "uvc_get_device_address": ([vp], C.c_uint8),
        "uvc_ref_device": ([vp], None),
        "uvc_open": ([vp, pp], C.c_int),
        "uvc_get_stream_ctrl_format_size": (
            [vp, C.POINTER(Control), C.c_int, C.c_int, C.c_int, C.c_int],
            C.c_int,
        ),
        "uvc_stream_open_ctrl": ([vp, pp, C.POINTER(Control)], C.c_int),
        "uvc_stream_start": ([vp, vp, vp, C.c_uint8], C.c_int),
        "uvc_stream_get_frame": ([vp, C.POINTER(C.POINTER(Frame)), C.c_int32], C.c_int),
        "uvc_stream_stop": ([vp], C.c_int),
        "uvc_stream_close": ([vp], None),
        "uvc_close": ([vp], None),
        "uvc_unref_device": ([vp], None),
        "uvc_exit": ([vp], None),
        "uvc_get_ctrl": ([vp, C.c_uint8, C.c_uint8, vp, C.c_int, C.c_int], C.c_int),
        "uvc_set_ctrl": ([vp, C.c_uint8, C.c_uint8, vp, C.c_int], C.c_int),
        "uvc_get_ae_mode": ([vp, C.POINTER(C.c_uint8), C.c_int], C.c_int),
        "uvc_set_ae_mode": ([vp, C.c_uint8], C.c_int),
    }
    for name, (args, ret) in signatures.items():
        fn = getattr(lib, name)
        fn.argtypes = args
        fn.restype = ret
    return lib


def _read_text(path: Path, default: str = "") -> str:
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return default


class _CameraState:
    def __init__(
        self,
        sdk_id: int,
        usb_sysfs: Path,
        bus: int,
        address: int,
        location: str,
        usb_port: str,
        bcd: int,
        product: str,
        manufacturer: str,
        serial: str,
    ):
        self.sdk_id = sdk_id
        self.usb_sysfs = usb_sysfs
        self.bus = bus
        self.address = address
        self.location = location
        self.usb_port = usb_port
        self.bcd = bcd
        self.product = product
        self.manufacturer = manufacturer
        self.serial = serial
        self.lock = threading.Lock()
        self.ctx = C.c_void_p()
        self.dev = C.c_void_p()
        self.handle = C.c_void_p()
        self.stream = C.c_void_p()
        self.ctrl = Control()
        self.kernel_lease: Any = None
        self.streaming = False
        self.width = 1280
        self.height = 960
        self.fps = 120.0
        self.payload_bytes = 0


class LinuxLibuvcDecxinSdk:
    """Linux libuvc DECXIN SDK with Isochronous payload cap (default 1280 B/uframe).

    collector/vendor/libuvc/libuvc.so counts every UVC FID/EOF frame boundary
    (including discarded UVC_STREAM_ERR startup frames) and exports 0-based
    frame->sequence matching Linux uvcvideo (garbage=0, P1=1, P2=2, P3=3) so
    hardware trigger ordinal P == sequence.
    """

    uses_v4l2_sequence = True

    def __init__(
        self,
        max_payload_bytes: int = DEFAULT_MAX_PAYLOAD_BYTES,
        sysfs_root: str | Path = "/sys",
    ):
        self.max_payload_bytes = int(max_payload_bytes)
        self.sysfs_root = Path(sysfs_root)
        self.lib = _load_libuvc()
        self._open = True
        self._cams: dict[int, _CameraState] = {}
        self._enumerate()
        self.device_count = len(self._cams)

    @staticmethod
    def _check(rc: int, action: str) -> None:
        if rc == -3:
            raise CaptureError(
                f"DECXIN libuvc {action} failed: -3 (USB 设备权限不足，请在「查找设备」中点击「配置 USB 权限」或运行 sudo ./setup_usb_permissions.sh 后重试)"
            )
        if rc < 0:
            raise CaptureError(f"DECXIN libuvc {action} failed: {rc}")

    def _enumerate(self) -> None:
        usb_dir = self.sysfs_root / "bus" / "usb" / "devices"
        if not usb_dir.is_dir():
            return
        found: list[tuple[int, str, _CameraState]] = []
        for entry in sorted(usb_dir.iterdir()):
            if ":" in entry.name:
                continue
            vid_path = entry / "idVendor"
            pid_path = entry / "idProduct"
            if not (vid_path.is_file() and pid_path.is_file()):
                continue
            try:
                vid = int(_read_text(vid_path), 16)
                pid = int(_read_text(pid_path), 16)
            except ValueError:
                continue
            if (vid, pid) != (VENDOR_ID, PRODUCT_ID):
                continue
            usb = entry.resolve()
            devpath = _read_text(usb / "devpath")
            bus = int(_read_text(usb / "busnum", "0"))
            address = int(_read_text(usb / "devnum", "0"))
            if not devpath or bus <= 0 or address <= 0:
                continue
            controller = None
            for parent in usb.parents:
                if parent.name.startswith("usb") and parent.name[3:].isdigit():
                    controller = parent.parent.name
                    break
            if not controller:
                continue
            location = f"usb-{controller}-{devpath}"
            usb_port = f"{bus}-{devpath}"
            bcd_text = _read_text(usb / "bcdDevice", "0")
            try:
                bcd = int(bcd_text, 16)
            except ValueError:
                bcd = 0
            state = _CameraState(
                sdk_id=0,
                usb_sysfs=usb,
                bus=bus,
                address=address,
                location=location,
                usb_port=usb_port,
                bcd=bcd,
                product=_read_text(usb / "product", "DECXIN CAMERA"),
                manufacturer=_read_text(usb / "manufacturer", "DECXIN"),
                serial=_read_text(usb / "serial", ""),
            )
            found.append((bus, devpath, state))
        found.sort(key=lambda item: (item[0], item[1]))
        for idx, (_, _, state) in enumerate(found):
            state.sdk_id = idx
            self._cams[idx] = state

    def _cam(self, sdk_id: int) -> _CameraState:
        cam = self._cams.get(sdk_id)
        if cam is None:
            raise CaptureError(f"Unknown DECXIN sdk_id={sdk_id}")
        return cam

    def _ensure_open(self, cam: _CameraState) -> C.c_void_p:
        if cam.handle:
            return cam.handle
        # Refresh bus/devnum from sysfs in case of re-enumeration before open
        bus = int(_read_text(cam.usb_sysfs / "busnum", str(cam.bus)))
        address = int(_read_text(cam.usb_sysfs / "devnum", str(cam.address)))
        cam.bus, cam.address = bus, address
        cam.kernel_lease = kernel_driver_lease(cam.usb_sysfs)
        try:
            self._check(self.lib.uvc_init(C.byref(cam.ctx), None), "init")
            devices = C.POINTER(C.c_void_p)()
            self._check(self.lib.uvc_get_device_list(cam.ctx, C.byref(devices)), "enumerate")
            try:
                i = 0
                while devices[i]:
                    dev = devices[i]
                    if (
                        int(self.lib.uvc_get_bus_number(dev)) == bus
                        and int(self.lib.uvc_get_device_address(dev)) == address
                    ):
                        cam.dev = C.c_void_p(dev)
                        self.lib.uvc_ref_device(cam.dev)
                        break
                    i += 1
            finally:
                self.lib.uvc_free_device_list(devices, 1)
            if not cam.dev:
                raise CaptureError(f"DECXIN UVC device not found at {bus}:{address}")
            self._check(self.lib.uvc_open(cam.dev, C.byref(cam.handle)), f"open({cam.location})")
            return cam.handle
        except Exception:
            self._close_camera(cam)
            raise

    def _close_camera(self, cam: _CameraState) -> None:
        if cam.stream:
            if cam.streaming:
                try:
                    self.lib.uvc_stream_stop(cam.stream)
                except Exception:
                    pass
                cam.streaming = False
            try:
                self.lib.uvc_stream_close(cam.stream)
            except Exception:
                pass
            cam.stream = C.c_void_p()
        if cam.handle:
            try:
                self.lib.uvc_close(cam.handle)
            except Exception:
                pass
            cam.handle = C.c_void_p()
        if cam.dev:
            try:
                self.lib.uvc_unref_device(cam.dev)
            except Exception:
                pass
            cam.dev = C.c_void_p()
        if cam.ctx:
            try:
                self.lib.uvc_exit(cam.ctx)
            except Exception:
                pass
            cam.ctx = C.c_void_p()
        if cam.kernel_lease is not None:
            lease, cam.kernel_lease = cam.kernel_lease, None
            lease.restore()

    def _read_xu_config(self, cam: _CameraState) -> list[int]:
        h = self._ensure_open(cam)
        buf = (C.c_uint8 * XU_CONFIG_LEN)()
        rc = self.lib.uvc_get_ctrl(h, XU_UNIT_ID, XU_CONFIG_SELECTOR, buf, XU_CONFIG_LEN, UVC_GET_CUR)
        if rc < XU_CONFIG_LEN:
            self._check(rc if rc < 0 else -1, f"get_xu_config(rc={rc})")
        return list(struct.unpack(">16I", bytes(buf)))

    def _write_xu_config(self, cam: _CameraState, words: list[int]) -> None:
        h = self._ensure_open(cam)
        payload = struct.pack(">16I", *words[:16])
        buf = (C.c_uint8 * XU_CONFIG_LEN).from_buffer_copy(payload)
        rc = self.lib.uvc_set_ctrl(h, XU_UNIT_ID, XU_CONFIG_SELECTOR, buf, XU_CONFIG_LEN)
        if rc < XU_CONFIG_LEN:
            self._check(rc if rc < 0 else -1, f"set_xu_config(rc={rc})")

    # -- enumeration -------------------------------------------------------
    def devices(self) -> list[dict[str, Any]]:
        return [
            {
                "sdk_id": cam.sdk_id,
                "vid": VENDOR_ID,
                "pid": PRODUCT_ID,
                "bcd_device": cam.bcd,
                "product": cam.product,
                "manufacturer": cam.manufacturer,
                "serial": cam.serial,
                "location": cam.location,
                "usb_port": cam.usb_port,
                "bus": cam.bus,
                "address": cam.address,
                "backend": "linux-libuvc",
                "max_payload_bytes": self.max_payload_bytes,
            }
            for cam in self._cams.values()
        ]

    def find(self, location: str) -> dict[str, Any]:
        matches = [row for row in self.devices() if row["location"] == location]
        if len(matches) != 1:
            raise CaptureError(
                f"expected one DECXIN camera at {location}, libuvc reports "
                f"{len(matches)} (of {self.device_count} devices)"
            )
        return matches[0]

    # -- configuration -----------------------------------------------------
    def video_modes(self, sdk_id: int) -> list[tuple[int, int, int, float]]:
        self._cam(sdk_id)
        return [
            (MEDIA_MJPG, 1280, 960, 120.0),
            (MEDIA_MJPG, 1280, 960, 60.0),
            (MEDIA_MJPG, 1280, 960, 30.0),
        ]

    def video_init(self, sdk_id: int, width: int, height: int, fps: float) -> None:
        cam = self._cam(sdk_id)
        with cam.lock:
            h = self._ensure_open(cam)
            cam.width, cam.height, cam.fps = int(width), int(height), float(fps)
            self._check(
                self.lib.uvc_get_stream_ctrl_format_size(
                    h,
                    C.byref(cam.ctrl),
                    UVC_FRAME_FORMAT_MJPEG,
                    cam.width,
                    cam.height,
                    int(round(cam.fps)),
                ),
                f"MJPEG {cam.width}x{cam.height}@{cam.fps:g}",
            )
            if cam.ctrl.max_payload > self.max_payload_bytes:
                cam.ctrl.max_payload = self.max_payload_bytes
            self._check(
                self.lib.uvc_stream_open_ctrl(h, C.byref(cam.stream), C.byref(cam.ctrl)),
                "stream_open_ctrl",
            )
            cam.payload_bytes = int(cam.ctrl.max_payload)

    def video_uninit(self, sdk_id: int) -> None:
        cam = self._cam(sdk_id)
        with cam.lock:
            self._close_camera(cam)

    def get_trigger_mode(self, sdk_id: int) -> int:
        cam = self._cam(sdk_id)
        with cam.lock:
            return int(self._read_xu_config(cam)[1])

    def set_trigger_mode(self, sdk_id: int, mode: int) -> int:
        cam = self._cam(sdk_id)
        with cam.lock:
            words = self._read_xu_config(cam)
            words[0] = 1
            words[1] = int(mode)
            self._write_xu_config(cam, words)
            return int(self._read_xu_config(cam)[1])

    def get_exposure_auto(self, sdk_id: int) -> int:
        cam = self._cam(sdk_id)
        with cam.lock:
            h = self._ensure_open(cam)
            val = C.c_uint8(0)
            self._check(self.lib.uvc_get_ae_mode(h, C.byref(val), UVC_GET_CUR), "get_ae_mode")
            if val.value == 0x01:
                return EXPOSURE_MANUAL
            if val.value in (0x02, 0x08):
                return EXPOSURE_APERTURE_PRIORITY
            return int(val.value)

    def set_exposure_auto(self, sdk_id: int, mode: int) -> int:
        cam = self._cam(sdk_id)
        with cam.lock:
            h = self._ensure_open(cam)
            ae_val = 0x01 if int(mode) == EXPOSURE_MANUAL else 0x08
            self._check(self.lib.uvc_set_ae_mode(h, ae_val), "set_ae_mode")
            val = C.c_uint8(0)
            self._check(self.lib.uvc_get_ae_mode(h, C.byref(val), UVC_GET_CUR), "get_ae_mode")
            if val.value == 0x01:
                return EXPOSURE_MANUAL
            if val.value in (0x02, 0x08):
                return EXPOSURE_APERTURE_PRIORITY
            return int(val.value)

    def get_shutter_us(self, sdk_id: int) -> int:
        cam = self._cam(sdk_id)
        with cam.lock:
            return int(self._read_xu_config(cam)[4])

    def set_shutter_us(self, sdk_id: int, exposure_us: int) -> int:
        cam = self._cam(sdk_id)
        with cam.lock:
            words = self._read_xu_config(cam)
            words[0] = 1
            words[4] = int(exposure_us)
            self._write_xu_config(cam, words)
            return int(self._read_xu_config(cam)[4])

    # -- streaming ---------------------------------------------------------
    def video_start(self, sdk_id: int) -> None:
        cam = self._cam(sdk_id)
        with cam.lock:
            if not cam.stream:
                raise CaptureError(f"DECXIN {cam.location} stream not initialized")
            self._check(self.lib.uvc_stream_start(cam.stream, None, None, 0), "stream_start")
            cam.streaming = True

    def video_stop(self, sdk_id: int) -> None:
        cam = self._cam(sdk_id)
        with cam.lock:
            if cam.stream:
                if cam.streaming:
                    try:
                        self.lib.uvc_stream_stop(cam.stream)
                    finally:
                        cam.streaming = False
                self.lib.uvc_stream_close(cam.stream)
                cam.stream = C.c_void_p()

    def read_frame(self, sdk_id: int, timeout_s: float) -> RawFrame | None:
        cam = self._cam(sdk_id)
        with cam.lock:
            if not cam.stream or not cam.streaming:
                return None
            frame_ptr = C.POINTER(Frame)()
            timeout_us = frame_timeout_us(timeout_s)
            rc = self.lib.uvc_stream_get_frame(cam.stream, C.byref(frame_ptr), timeout_us)
            if rc == UVC_ERROR_TIMEOUT:
                return None
            self._check(rc, "read_frame")
            if not frame_ptr:
                return None
            received, mono_offset = host_now_and_mono_offset_ns()
            f = frame_ptr.contents
            length = int(f.data_bytes)
            problem = None
            payload = b""
            if not f.data or not 4 <= length <= MAX_PAYLOAD:
                problem = f"invalid libuvc buffer (length={length})"
            else:
                raw = C.string_at(f.data, length)
                if raw[:2] != b"\xff\xd8" or raw[-2:] != b"\xff\xd9":
                    problem = "incomplete MJPEG frame"
                else:
                    payload = raw
            finished_ns = int(f.finished.sec) * 1_000_000_000 + int(f.finished.nsec)
            if finished_ns <= 0:
                finished_ns = received
            else:
                finished_ns += mono_offset
                last_fin = getattr(cam, '_last_finished_ns', 0)
                if finished_ns <= last_fin:
                    finished_ns = last_fin + 1000
                cam._last_finished_ns = finished_ns
            return RawFrame(
                payload=payload,
                sequence=int(f.sequence),
                received_monotonic_ns=received,
                driver_timestamp_ns=finished_ns,
                driver_timestamp_clock="monotonic",
                driver_timestamp_source="end_of_frame",
                flags=1 if problem else 0,
                width=int(f.width) if f.width else cam.width,
                height=int(f.height) if f.height else cam.height,
                sdk_frame_time_us=finished_ns // 1000,
                problem=problem,
            )

    def close(self) -> None:
        if not self._open:
            return
        self._open = False
        for cam in list(self._cams.values()):
            with cam.lock:
                try:
                    self._close_camera(cam)
                except Exception:
                    pass
        self._cams.clear()
