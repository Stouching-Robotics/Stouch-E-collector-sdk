"""Windows libusb/libusbK Isochronous UVC backend for DECXIN wrist cameras.

Caps Isochronous payload bandwidth (default 1280 B/uframe -> alt=7, 640x2) instead of
the camera's advertised 3060 B/uframe (alt=11), allowing two DECXIN cameras plus one
YCTC stereo camera to stream simultaneously on the same USB 2.0 hub without hitting
Windows usbvideo.sys "Insufficient USB controller resources" errors.

Requires the DECXIN camera video interface (VID_1BCF&PID_2D4F&MI_00) to be bound to
the libusbK driver (e.g. via Zadig). Linux code paths are untouched.
"""
from __future__ import annotations

import ctypes as C
import queue
import struct
import subprocess
import threading
import time
from typing import Any

from ..clock import host_time_ns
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

DEFAULT_MAX_PAYLOAD_BYTES = 1280
NUM_ISO_TRANSFERS = 16  # 16 * 8 ms = 128 ms ring buffer to prevent camera FIFO overflow under 30fps GUI load
ISO_PACKETS_PER_TRANSFER = 64

VC_INTF = 0
VS_INTF = 1
EP_ISO_IN = 0x81

UVC_SET_CUR = 0x01
UVC_GET_CUR = 0x81
UVC_GET_DEF = 0x87
VS_PROBE_CONTROL = 0x01
VS_COMMIT_CONTROL = 0x02

CT_UNIT_ID = 0x01
CT_AE_MODE_CONTROL = 0x02
XU_UNIT_ID = 0x03
XU_CONFIG_SELECTOR = 0x07
XU_CONFIG_LEN = 64

LIBUSB_TRANSFER_TYPE_ISOCHRONOUS = 1
LIBUSB_TRANSFER_COMPLETED = 0
LIBUSB_SUCCESS = 0
LIBUSB_ERROR_TIMEOUT = -7


class _Timeval(C.Structure):
    _fields_ = [("tv_sec", C.c_long), ("tv_usec", C.c_long)]


class _IsoPacketDesc(C.Structure):
    _fields_ = [
        ("length", C.c_uint32),
        ("actual_length", C.c_uint32),
        ("status", C.c_int32),
    ]


class _LibusbTransferHeader(C.Structure):
    _fields_ = [
        ("dev_handle", C.c_void_p),
        ("flags", C.c_uint8),
        ("endpoint", C.c_uint8),
        ("type", C.c_uint8),
        ("timeout", C.c_uint32),
        ("status", C.c_int32),
        ("length", C.c_int32),
        ("actual_length", C.c_int32),
        ("callback", C.c_void_p),
        ("user_data", C.c_void_p),
        ("buffer", C.c_void_p),
        ("num_iso_packets", C.c_int32),
    ]


_ISO_DESC_OFFSET = 60  # offsetof(struct libusb_transfer, iso_packet_desc) on x64
_TRANSFER_CB_TYPE = C.CFUNCTYPE(None, C.c_void_p)


def is_libusbk_decxin_present() -> bool:
    """Return True when at least one DECXIN camera MI_00 is bound to libusbK."""
    from .usb import has_present_usb_service
    return has_present_usb_service("VID_1BCF&PID_2D4F&MI_00", "libusbk")


def _load_libusb() -> C.CDLL:
    import libusb_package
    lib_path = libusb_package.get_library_path()
    if not lib_path:
        raise CaptureError("libusb-1.0.dll not found in libusb_package")
    lib = C.CDLL(str(lib_path))
    vp, pp = C.c_void_p, C.POINTER(C.c_void_p)
    lib.libusb_init.argtypes = [pp]
    lib.libusb_init.restype = C.c_int
    lib.libusb_exit.argtypes = [vp]
    lib.libusb_exit.restype = None
    lib.libusb_get_device_list.argtypes = [vp, C.POINTER(pp)]
    lib.libusb_get_device_list.restype = C.c_ssize_t
    lib.libusb_free_device_list.argtypes = [pp, C.c_int]
    lib.libusb_free_device_list.restype = None
    lib.libusb_get_bus_number.argtypes = [vp]
    lib.libusb_get_bus_number.restype = C.c_uint8
    lib.libusb_get_device_address.argtypes = [vp]
    lib.libusb_get_device_address.restype = C.c_uint8
    lib.libusb_get_port_numbers.argtypes = [vp, C.POINTER(C.c_uint8), C.c_int]
    lib.libusb_get_port_numbers.restype = C.c_int
    lib.libusb_open.argtypes = [vp, pp]
    lib.libusb_open.restype = C.c_int
    lib.libusb_close.argtypes = [vp]
    lib.libusb_close.restype = None
    lib.libusb_claim_interface.argtypes = [vp, C.c_int]
    lib.libusb_claim_interface.restype = C.c_int
    lib.libusb_release_interface.argtypes = [vp, C.c_int]
    lib.libusb_release_interface.restype = C.c_int
    lib.libusb_set_interface_alt_setting.argtypes = [vp, C.c_int, C.c_int]
    lib.libusb_set_interface_alt_setting.restype = C.c_int
    lib.libusb_control_transfer.argtypes = [
        vp, C.c_uint8, C.c_uint8, C.c_uint16, C.c_uint16, C.c_void_p, C.c_uint16, C.c_uint
    ]
    lib.libusb_control_transfer.restype = C.c_int
    lib.libusb_alloc_transfer.argtypes = [C.c_int]
    lib.libusb_alloc_transfer.restype = vp
    lib.libusb_free_transfer.argtypes = [vp]
    lib.libusb_free_transfer.restype = None
    lib.libusb_submit_transfer.argtypes = [vp]
    lib.libusb_submit_transfer.restype = C.c_int
    lib.libusb_cancel_transfer.argtypes = [vp]
    lib.libusb_cancel_transfer.restype = C.c_int
    lib.libusb_handle_events_timeout_completed.argtypes = [vp, C.POINTER(_Timeval), C.POINTER(C.c_int)]
    lib.libusb_handle_events_timeout_completed.restype = C.c_int
    lib.libusb_ref_device.argtypes = [vp]
    lib.libusb_ref_device.restype = vp
    lib.libusb_unref_device.argtypes = [vp]
    lib.libusb_unref_device.restype = None
    lib.libusb_strerror.argtypes = [C.c_int]
    lib.libusb_strerror.restype = C.c_char_p
    return lib


class _LibusbDeviceDescriptor(C.Structure):
    _fields_ = [
        ("bLength", C.c_uint8), ("bDescriptorType", C.c_uint8), ("bcdUSB", C.c_uint16),
        ("bDeviceClass", C.c_uint8), ("bDeviceSubClass", C.c_uint8), ("bDeviceProtocol", C.c_uint8),
        ("bMaxPacketSize0", C.c_uint8), ("idVendor", C.c_uint16), ("idProduct", C.c_uint16),
        ("bcdDevice", C.c_uint16), ("iManufacturer", C.c_uint8), ("iProduct", C.c_uint8),
        ("iSerialNumber", C.c_uint8), ("bNumConfigurations", C.c_uint8),
    ]


def _pick_iso_alt_setting(bus: int, address: int, max_payload_bytes: int) -> tuple[int, int, int, int, int]:
    """Return (alt_setting, packet_size_bytes, mjpeg_fmt_idx, mjpeg_1280x960_frm_idx, clock_hz)."""
    import libusb_package
    import usb.core

    backend = libusb_package.get_libusb1_backend()
    dev = next(
        (d for d in (usb.core.find(find_all=True, idVendor=VENDOR_ID, idProduct=PRODUCT_ID, backend=backend) or [])
         if int(d.bus) == bus and int(d.address) == address),
        None,
    )
    if dev is None:
        raise CaptureError(f"DECXIN USB device bus={bus} addr={address} disappeared")

    clock_hz = 48_000_000
    best_alt, best_pkt = 0, 0
    fmt_idx, frm_idx = 1, 1
    for intf in dev[0]:
        if intf.bInterfaceNumber == VC_INTF and intf.bAlternateSetting == 0:
            vc_extra = bytes(getattr(intf, "extra_descriptors", b"") or b"")
            if len(vc_extra) >= 11 and vc_extra[1] == 0x24 and vc_extra[2] == 0x01:
                parsed_clk = struct.unpack_from("<I", vc_extra, 7)[0]
                if parsed_clk > 0:
                    clock_hz = int(parsed_clk)
            continue
        if intf.bInterfaceNumber != VS_INTF:
            continue
        if intf.bAlternateSetting == 0:
            extra = bytes(getattr(intf, "extra_descriptors", b"") or b"")
            i, cur_fmt, is_mjpg = 0, None, False
            while i < len(extra):
                blen = extra[i]
                if blen < 3 or i + blen > len(extra):
                    break
                btype, bsub = extra[i + 1], extra[i + 2]
                if btype == 0x24:
                    if bsub == 0x06:
                        cur_fmt, is_mjpg = extra[i + 3], True
                    elif bsub in (0x04, 0x10):
                        cur_fmt, is_mjpg = extra[i + 3], False
                    elif bsub == 0x07 and is_mjpg and cur_fmt is not None and blen >= 9:
                        w, h = struct.unpack_from("<HH", extra, i + 5)
                        if (w, h) == (1280, 960):
                            fmt_idx, frm_idx = cur_fmt, extra[i + 3]
                i += blen
            continue
        for ep in intf:
            if ep.bEndpointAddress == EP_ISO_IN and (ep.bmAttributes & 3) == 1:
                mps = int(ep.wMaxPacketSize)
                per_uframe = (mps & 0x7FF) * (((mps >> 11) & 3) + 1)
                if per_uframe <= max_payload_bytes and per_uframe > best_pkt:
                    best_alt, best_pkt = int(intf.bAlternateSetting), per_uframe
    if best_alt == 0:
        raise CaptureError(f"No DECXIN Isochronous alt-setting <= {max_payload_bytes} B/uframe found")
    return best_alt, best_pkt, fmt_idx, frm_idx, clock_hz


class _CameraState:
    def __init__(self, sdk_id: int, dev_ptr: C.c_void_p, bus: int, addr: int, ports: tuple[int, ...], bcd: int):
        self.sdk_id = sdk_id
        self.dev_ptr = dev_ptr
        self.bus = bus
        self.addr = addr
        self.ports = ports
        self.bcd = bcd
        self.usb_path = f"{bus}-{'.'.join(str(p) for p in ports)}" if ports else f"{bus}-addr{addr}"
        self.location = f"libusb:{self.usb_path}"
        self.handle: C.c_void_p | None = None
        self.ctrl_lock = threading.Lock()
        self.width = 1280
        self.height = 960
        self.fps = 120.0
        self.alt_setting = 7
        self.packet_size = 1280
        self.fmt_idx = 1
        self.frm_idx = 1
        self.clock_hz = 48_000_000
        self.streaming = False
        self.sequence = 0
        self.queue: queue.Queue[RawFrame] = queue.Queue(maxsize=64)
        self.cur_buf = bytearray()
        self.cur_fid: int | None = None
        self.cur_pts: int | None = None
        self.cur_err = False
        self.frame_done = False
        self.last_pts: int | None = None
        self.pts_unwrapped = 0
        self.pts_origin_ns: int | None = None
        self.transfers: list[C.c_void_p] = []
        self.buffers: list[Any] = []
        self.transfer_views: dict[int, tuple[memoryview, memoryview]] = {}
        self.cb_ref: Any = None
        self.active_transfers = 0


class WindowsLibusbDecxinSdk:
    """Windows libusb/libusbK DECXIN SDK with Isochronous payload cap (default 1280 B/uframe)."""

    def __init__(self, max_payload_bytes: int = DEFAULT_MAX_PAYLOAD_BYTES):
        self.max_payload_bytes = int(max_payload_bytes)
        self.lib = _load_libusb()
        self.lib.libusb_get_device_descriptor.argtypes = [C.c_void_p, C.POINTER(_LibusbDeviceDescriptor)]
        self.lib.libusb_get_device_descriptor.restype = C.c_int

        self.ctx = C.c_void_p()
        rc = self.lib.libusb_init(C.byref(self.ctx))
        if rc != LIBUSB_SUCCESS:
            raise CaptureError(f"libusb_init failed: {rc}")

        self._open = True
        self._cams: dict[int, _CameraState] = {}
        self._enumerate()
        self.device_count = len(self._cams)

        self._event_stop = threading.Event()
        self._event_thread: threading.Thread | None = None
        self._event_lock = threading.Lock()

    def _err(self, rc: int, action: str) -> None:
        if rc < 0:
            msg = self.lib.libusb_strerror(rc)
            text = msg.decode("utf-8", "replace") if msg else str(rc)
            raise CaptureError(f"DECXIN libusb {action} failed: {text} ({rc})")

    def _enumerate(self) -> None:
        dev_list = C.POINTER(C.c_void_p)()
        cnt = self.lib.libusb_get_device_list(self.ctx, C.byref(dev_list))
        if cnt < 0:
            self._err(int(cnt), "get_device_list")
        found: list[tuple[int, tuple[int, ...], int, C.c_void_p, int]] = []
        try:
            for i in range(cnt):
                dev = dev_list[i]
                desc = _LibusbDeviceDescriptor()
                if self.lib.libusb_get_device_descriptor(dev, C.byref(desc)) != 0:
                    continue
                if (int(desc.idVendor), int(desc.idProduct)) != (VENDOR_ID, PRODUCT_ID):
                    continue
                bus = int(self.lib.libusb_get_bus_number(dev))
                addr = int(self.lib.libusb_get_device_address(dev))
                port_arr = (C.c_uint8 * 8)()
                nports = self.lib.libusb_get_port_numbers(dev, port_arr, 8)
                ports = tuple(int(port_arr[k]) for k in range(max(0, nports)))
                self.lib.libusb_ref_device(dev)
                found.append((bus, ports, addr, dev, int(desc.bcdDevice)))
        finally:
            self.lib.libusb_free_device_list(dev_list, 1)
        found.sort(key=lambda x: (x[0], x[1], x[2]))
        for idx, (bus, ports, addr, dev, bcd) in enumerate(found):
            self._cams[idx] = _CameraState(idx, dev, bus, addr, ports, bcd)

    def _ensure_event_thread(self) -> None:
        with self._event_lock:
            if self._event_thread is not None and self._event_thread.is_alive():
                return
            self._event_stop.clear()
            self._event_thread = threading.Thread(target=self._event_loop, name="decxin-libusb-events", daemon=True)
            self._event_thread.start()

    def _event_loop(self) -> None:
        try:
            k32 = C.windll.kernel32
            k32.SetThreadPriority(k32.GetCurrentThread(), 2)  # THREAD_PRIORITY_HIGHEST
        except Exception:
            pass
        tv = _Timeval(0, 50_000)  # 50 ms
        completed = C.c_int(0)
        while not self._event_stop.is_set():
            self.lib.libusb_handle_events_timeout_completed(self.ctx, C.byref(tv), C.byref(completed))

    def _cam(self, sdk_id: int) -> _CameraState:
        cam = self._cams.get(sdk_id)
        if cam is None:
            raise CaptureError(f"Unknown DECXIN sdk_id={sdk_id}")
        return cam

    def _ensure_handle(self, cam: _CameraState) -> C.c_void_p:
        if cam.handle is None:
            h = C.c_void_p()
            rc = self.lib.libusb_open(cam.dev_ptr, C.byref(h))
            self._err(rc, f"open({cam.location})")
            try:
                self._err(self.lib.libusb_claim_interface(h, VC_INTF), "claim VC")
                self._err(self.lib.libusb_claim_interface(h, VS_INTF), "claim VS")
            except Exception:
                self.lib.libusb_close(h)
                raise
            cam.handle = h
        return cam.handle

    def _ctrl_get(self, cam: _CameraState, bm_req: int, b_req: int, w_val: int, w_idx: int, length: int) -> bytes:
        h = self._ensure_handle(cam)
        buf = (C.c_uint8 * length)()
        with cam.ctrl_lock:
            rc = self.lib.libusb_control_transfer(h, bm_req, b_req, w_val, w_idx, buf, length, 2000)
        self._err(rc, f"ctrl_get(req=0x{b_req:02x}, wVal=0x{w_val:04x}, wIdx=0x{w_idx:04x})")
        return bytes(buf[:rc])

    def _ctrl_set(self, cam: _CameraState, bm_req: int, b_req: int, w_val: int, w_idx: int, payload: bytes) -> None:
        h = self._ensure_handle(cam)
        buf = (C.c_uint8 * len(payload)).from_buffer_copy(payload)
        with cam.ctrl_lock:
            rc = self.lib.libusb_control_transfer(h, bm_req, b_req, w_val, w_idx, buf, len(payload), 2000)
        self._err(rc, f"ctrl_set(req=0x{b_req:02x}, wVal=0x{w_val:04x}, wIdx=0x{w_idx:04x})")

    def _read_xu_config(self, cam: _CameraState) -> list[int]:
        raw = self._ctrl_get(cam, 0xA1, UVC_GET_CUR, XU_CONFIG_SELECTOR << 8, (XU_UNIT_ID << 8) | VC_INTF, XU_CONFIG_LEN)
        if len(raw) < XU_CONFIG_LEN:
            raise CaptureError(f"DECXIN XU config short read: {len(raw)} bytes")
        return list(struct.unpack(">16I", raw[:XU_CONFIG_LEN]))

    def _write_xu_config(self, cam: _CameraState, words: list[int]) -> None:
        payload = struct.pack(">16I", *words[:16])
        self._ctrl_set(cam, 0x21, UVC_SET_CUR, XU_CONFIG_SELECTOR << 8, (XU_UNIT_ID << 8) | VC_INTF, payload)

    def devices(self) -> list[dict[str, Any]]:
        return [
            {
                "sdk_id": cam.sdk_id,
                "vid": VENDOR_ID,
                "pid": PRODUCT_ID,
                "bcd_device": cam.bcd,
                "product": "DECXIN CAMERA",
                "manufacturer": "DECXIN",
                "serial": "",
                "location": cam.location,
                "usb_path": cam.usb_path,
                "bus": cam.bus,
                "address": cam.addr,
                "backend": "windows-libusbk",
                "max_payload_bytes": self.max_payload_bytes,
            }
            for cam in self._cams.values()
        ]

    def find(self, location: str) -> dict[str, Any]:
        rows = self.devices()
        target = str(location or "").strip()
        low = target.lower()
        if low.startswith(("decxin:", "nori:")):
            rest = target.split(":", 1)[1].strip()
            if rest.isdigit():
                idx = int(rest)
                if 0 <= idx < len(rows):
                    return rows[idx]
                raise CaptureError(f"DECXIN index {idx} out of range (found {len(rows)})")
        for r in rows:
            if r["location"].lower() == low or r["usb_path"].lower() == low:
                return r
        if low in ("auto", "decxin", "decxin camera") and len(rows) == 1:
            return rows[0]
        raise CaptureError(f"expected one DECXIN libusbK camera matching {location!r}, found {len(rows)}: {[r['location'] for r in rows]}")

    def video_modes(self, sdk_id: int) -> list[tuple[int, int, int, float]]:
        self._cam(sdk_id)
        return [
            (MEDIA_MJPG, 1280, 960, 120.0),
            (MEDIA_MJPG, 1280, 960, 60.0),
            (MEDIA_MJPG, 1280, 960, 30.0),
        ]

    def video_init(self, sdk_id: int, width: int, height: int, fps: float) -> None:
        cam = self._cam(sdk_id)
        self._ensure_handle(cam)
        alt, pkt_sz, fmt_idx, frm_idx, clock_hz = _pick_iso_alt_setting(cam.bus, cam.addr, self.max_payload_bytes)
        cam.width, cam.height, cam.fps = int(width), int(height), float(fps)
        cam.alt_setting, cam.packet_size = alt, pkt_sz
        cam.fmt_idx, cam.frm_idx, cam.clock_hz = fmt_idx, frm_idx, clock_hz
        self._err(self.lib.libusb_set_interface_alt_setting(cam.handle, VS_INTF, 0), "set_alt(0)")

    def video_uninit(self, sdk_id: int) -> None:
        cam = self._cam(sdk_id)
        if cam.streaming:
            self.video_stop(sdk_id)
        if cam.handle is not None:
            for intf in (VS_INTF, VC_INTF):
                try:
                    self.lib.libusb_release_interface(cam.handle, intf)
                except Exception:
                    pass
            self.lib.libusb_close(cam.handle)
            cam.handle = None

    def get_trigger_mode(self, sdk_id: int) -> int:
        cam = self._cam(sdk_id)
        return int(self._read_xu_config(cam)[1])

    def set_trigger_mode(self, sdk_id: int, mode: int) -> int:
        cam = self._cam(sdk_id)
        words = self._read_xu_config(cam)
        words[0] = 1
        words[1] = int(mode)
        self._write_xu_config(cam, words)
        return self.get_trigger_mode(sdk_id)

    def get_exposure_auto(self, sdk_id: int) -> int:
        cam = self._cam(sdk_id)
        val = self._ctrl_get(cam, 0xA1, UVC_GET_CUR, CT_AE_MODE_CONTROL << 8, (CT_UNIT_ID << 8) | VC_INTF, 1)[0]
        if val == 0x01:
            return EXPOSURE_MANUAL
        if val in (0x02, 0x08):
            return EXPOSURE_APERTURE_PRIORITY
        return int(val)

    def set_exposure_auto(self, sdk_id: int, mode: int) -> int:
        cam = self._cam(sdk_id)
        ae_val = 0x01 if int(mode) == EXPOSURE_MANUAL else 0x08
        self._ctrl_set(cam, 0x21, UVC_SET_CUR, CT_AE_MODE_CONTROL << 8, (CT_UNIT_ID << 8) | VC_INTF, bytes([ae_val]))
        return self.get_exposure_auto(sdk_id)

    def get_shutter_us(self, sdk_id: int) -> int:
        cam = self._cam(sdk_id)
        return int(self._read_xu_config(cam)[4])

    def set_shutter_us(self, sdk_id: int, exposure_us: int) -> int:
        cam = self._cam(sdk_id)
        words = self._read_xu_config(cam)
        words[0] = 1
        words[4] = int(exposure_us)
        self._write_xu_config(cam, words)
        return self.get_shutter_us(sdk_id)

    def _emit_frame(self, cam: _CameraState, raw: bytes, err: bool, uvc_pts: int | None) -> None:
        problem = None
        payload = b""
        if err:
            problem = "UVC_PAYLOAD_ERR"
        elif len(raw) < 4 or raw[:2] != b"\xff\xd8" or raw[-2:] != b"\xff\xd9":
            problem = "incomplete MJPEG frame"
        else:
            payload = raw
        if problem is not None and cam.sequence == 0:
            # Drop pre-sync UVC_PAYLOAD_ERR / incomplete startup fragments before the first
            # valid MJPEG frame (matches WindowsNoriSdk and avoids sub-period startup timestamps).
            return
        now = host_time_ns()
        cam.sequence += 1
        if uvc_pts is not None and cam.clock_hz > 0:
            if cam.last_pts is None:
                cam.last_pts = uvc_pts
                cam.pts_unwrapped = 0
                cam.pts_origin_ns = now
            else:
                delta_ticks = (uvc_pts - cam.last_pts) & 0xFFFFFFFF
                cam.pts_unwrapped += delta_ticks
                cam.last_pts = uvc_pts
                pred_ns = int(cam.pts_origin_ns) + (cam.pts_unwrapped * 1_000_000_000) // cam.clock_hz
                # Slow PLL to host QPC eliminates crystal ppm drift over long recordings
                # while keeping per-frame jitter < 0.05 ms.
                pll_err = now - pred_ns
                if -50_000_000 <= pll_err <= 50_000_000:
                    cam.pts_origin_ns = int(cam.pts_origin_ns) + int(pll_err * 0.002)
            driver_ts_ns = int(cam.pts_origin_ns) + (cam.pts_unwrapped * 1_000_000_000) // cam.clock_hz
            ts_clock = "uvc_device_pts"
            ts_source = "start_of_exposure"
        else:
            driver_ts_ns = now
            ts_clock = "winusb_qpc"
            ts_source = "libusbk_iso_eof"
        frame = RawFrame(
            payload=payload,
            sequence=cam.sequence,
            received_monotonic_ns=now,
            driver_timestamp_ns=driver_ts_ns,
            driver_timestamp_clock=ts_clock,
            driver_timestamp_source=ts_source,
            flags=1 if problem else 0,
            width=cam.width,
            height=cam.height,
            sdk_frame_time_us=driver_ts_ns // 1000,
            problem=problem,
        )
        try:
            cam.queue.put_nowait(frame)
        except queue.Full:
            pass

    def _make_callback(self, cam: _CameraState):
        iter_desc = struct.Struct("<IIi").iter_unpack
        unpack_u32 = struct.Struct("<I").unpack_from
        pkt_stride = cam.packet_size
        views = cam.transfer_views

        def _cb(transfer_ptr: int) -> None:
            tr = C.cast(transfer_ptr, C.POINTER(_LibusbTransferHeader)).contents
            if cam.streaming and tr.status == LIBUSB_TRANSFER_COMPLETED:
                pair = views.get(int(transfer_ptr))
                if pair is not None:
                    buf_mv, desc_mv = pair
                    cur_buf = cam.cur_buf
                    cur_fid = cam.cur_fid
                    cur_pts = cam.cur_pts
                    cur_err = cam.cur_err
                    frame_done = cam.frame_done

                    off = 0
                    for _length, alen, status in iter_desc(desc_mv):
                        if status == 0 and alen >= 2:
                            hdr_len = buf_mv[off]
                            if 2 <= hdr_len <= alen:
                                bfh = buf_mv[off + 1]
                                fid = bfh & 0x01
                                if cur_fid is not None and fid != cur_fid:
                                    if not frame_done and cur_buf:
                                        self._emit_frame(cam, bytes(cur_buf), cur_err, cur_pts)
                                    cur_buf.clear()
                                    cur_pts = None
                                    cur_err = False
                                    frame_done = False

                                cur_fid = fid
                                if not frame_done:
                                    if cur_pts is None and (bfh & 0x04) and hdr_len >= 6:
                                        cur_pts = unpack_u32(buf_mv, off + 2)[0]
                                    if bfh & 0x40:
                                        cur_err = True
                                    if alen > hdr_len:
                                        cur_buf.extend(buf_mv[off + hdr_len : off + alen])
                                    if (bfh & 0x02) and cur_buf:
                                        self._emit_frame(cam, bytes(cur_buf), cur_err, cur_pts)
                                        cur_buf.clear()
                                        cur_pts = None
                                        cur_err = False
                                        frame_done = True
                        off += pkt_stride

                    cam.cur_fid = cur_fid
                    cam.cur_pts = cur_pts
                    cam.cur_err = cur_err
                    cam.frame_done = frame_done

            if cam.streaming:
                rc = self.lib.libusb_submit_transfer(transfer_ptr)
                if rc != LIBUSB_SUCCESS:
                    cam.active_transfers -= 1
            else:
                cam.active_transfers -= 1

        return _TRANSFER_CB_TYPE(_cb)

    def video_start(self, sdk_id: int) -> None:
        cam = self._cam(sdk_id)
        h = self._ensure_handle(cam)
        cam.sequence = 0
        cam.cur_buf.clear()
        cam.cur_fid = None
        cam.cur_pts = None
        cam.cur_err = False
        cam.frame_done = False
        cam.last_pts = None
        cam.pts_unwrapped = 0
        cam.pts_origin_ns = None
        while not cam.queue.empty():
            try:
                cam.queue.get_nowait()
            except queue.Empty:
                break

        # Negotiate UVC VS_PROBE -> VS_COMMIT for MJPEG 1280x960 @ requested fps
        interval = round(10_000_000 / cam.fps) if cam.fps > 0 else 83333
        probe = None
        for plen in (26, 34):
            try:
                got = self._ctrl_get(cam, 0xA1, UVC_GET_DEF, VS_PROBE_CONTROL << 8, VS_INTF, plen)
                if len(got) in (26, 34):
                    probe = bytearray(got)
                    break
            except Exception:
                continue
        if probe is None:
            probe = bytearray(26)
        struct.pack_into("<HBBI", probe, 0, 1, cam.fmt_idx, cam.frm_idx, interval)
        self._ctrl_set(cam, 0x21, UVC_SET_CUR, VS_PROBE_CONTROL << 8, VS_INTF, bytes(probe))
        neg = bytearray(self._ctrl_get(cam, 0xA1, UVC_GET_CUR, VS_PROBE_CONTROL << 8, VS_INTF, len(probe)))
        self._ctrl_set(cam, 0x21, UVC_SET_CUR, VS_COMMIT_CONTROL << 8, VS_INTF, bytes(neg))

        # Select the bandwidth-capped Isochronous alt-setting (e.g. alt=7 -> 1280 B/uframe)!
        self._err(
            self.lib.libusb_set_interface_alt_setting(h, VS_INTF, cam.alt_setting),
            f"set_alt({cam.alt_setting}, {cam.packet_size} B/uframe)",
        )

        self._ensure_event_thread()
        cam.cb_ref = self._make_callback(cam)
        cam.streaming = True
        cam.transfers = []
        cam.buffers = []
        cam.transfer_views.clear()
        cam.active_transfers = 0

        total_len = ISO_PACKETS_PER_TRANSFER * cam.packet_size
        desc_bytes = ISO_PACKETS_PER_TRANSFER * C.sizeof(_IsoPacketDesc)
        for _ in range(NUM_ISO_TRANSFERS):
            t_ptr = self.lib.libusb_alloc_transfer(ISO_PACKETS_PER_TRANSFER)
            if not t_ptr:
                raise CaptureError("libusb_alloc_transfer failed")
            buf = (C.c_uint8 * total_len)()
            tr = C.cast(t_ptr, C.POINTER(_LibusbTransferHeader)).contents
            tr.dev_handle = h
            tr.flags = 0
            tr.endpoint = EP_ISO_IN
            tr.type = LIBUSB_TRANSFER_TYPE_ISOCHRONOUS
            tr.timeout = 2000
            tr.length = total_len
            tr.callback = C.cast(cam.cb_ref, C.c_void_p)
            tr.user_data = None
            tr.buffer = C.cast(buf, C.c_void_p)
            tr.num_iso_packets = ISO_PACKETS_PER_TRANSFER
            descs = C.cast(t_ptr + _ISO_DESC_OFFSET, C.POINTER(_IsoPacketDesc))
            for k in range(ISO_PACKETS_PER_TRANSFER):
                descs[k].length = cam.packet_size
            desc_raw = (C.c_uint8 * desc_bytes).from_address(int(t_ptr) + _ISO_DESC_OFFSET)
            cam.transfer_views[int(t_ptr)] = (memoryview(buf).cast("B"), memoryview(desc_raw).cast("B"))
            cam.transfers.append(t_ptr)
            cam.buffers.append((buf, desc_raw))
            cam.active_transfers += 1
            rc = self.lib.libusb_submit_transfer(t_ptr)
            if rc != LIBUSB_SUCCESS:
                cam.active_transfers -= 1
                self.video_stop(sdk_id)
                self._err(rc, f"submit_iso_transfer(alt={cam.alt_setting})")

    def video_stop(self, sdk_id: int) -> None:
        cam = self._cam(sdk_id)
        cam.streaming = False
        for t_ptr in cam.transfers:
            try:
                self.lib.libusb_cancel_transfer(t_ptr)
            except Exception:
                pass
        deadline = time.monotonic() + 1.0
        while cam.active_transfers > 0 and time.monotonic() < deadline:
            time.sleep(0.01)
        for t_ptr in cam.transfers:
            try:
                self.lib.libusb_free_transfer(t_ptr)
            except Exception:
                pass
        cam.transfers.clear()
        cam.buffers.clear()
        cam.transfer_views.clear()
        cam.cb_ref = None
        if cam.handle is not None:
            try:
                self.lib.libusb_set_interface_alt_setting(cam.handle, VS_INTF, 0)
            except Exception:
                pass

    def read_frame(self, sdk_id: int, timeout_s: float) -> RawFrame | None:
        cam = self._cam(sdk_id)
        try:
            return cam.queue.get(timeout=max(0.0, float(timeout_s)))
        except queue.Empty:
            return None

    def close(self) -> None:
        if not self._open:
            return
        self._open = False
        for sdk_id in list(self._cams):
            try:
                self.video_uninit(sdk_id)
            except Exception:
                pass
        self._event_stop.set()
        if self._event_thread is not None:
            self._event_thread.join(timeout=1.0)
            self._event_thread = None
        for cam in self._cams.values():
            try:
                self.lib.libusb_unref_device(cam.dev_ptr)
            except Exception:
                pass
        self._cams.clear()
        if self.ctx:
            self.lib.libusb_exit(self.ctx)
            self.ctx = C.c_void_p()
