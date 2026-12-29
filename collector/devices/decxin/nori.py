"""ctypes binding of the vendor SDK for DECXIN cameras (Nori Xvision 10.00.06).

The SDK is one process-wide object: ``Nori_Xvision_Init`` enumerates every
camera and hands out device ids that are only valid until ``UnInit``. Both wrist
cameras therefore share one ``NoriSdk`` session, reference-counted through
``shared_session()``.

The two cameras report the same serial number and an empty device path, so a
camera is selected by its physical USB location (``usb-0000:0a:00.0-4.2``), the
same string the kernel puts in the V4L2 ``bus_info``. It is resolved from the
configured video node through sysfs, without opening the node.

Declarations follow vendor/nori/include/Nori_Xvision_API (Nori_Public.h,
Nori_Xvision_API.h). Frame payloads are copied out byte-exact before the SDK
buffer is released.
"""
from __future__ import annotations

import ctypes as C
from dataclasses import dataclass
import os
from pathlib import Path
import platform
import sys
import threading
import time
from typing import Any

from ...core.packet import CaptureError
from ...platforms.clock import host_now_and_mono_offset_ns
from ..ego_yctc.v4l2 import (BUF_ERROR, Buffer, TIMESTAMP_MASK, TIMESTAMP_MONOTONIC,
                             TIMESTAMP_SOURCE_MASK, TIMESTAMP_SOURCE_SOE)

VENDOR_ID, PRODUCT_ID = 0x1BCF, 0x2D4F
NORI_OK = 0
NORI_USB_DEVICE = 0x0001
MAX_PATH = 0x100
MEDIA_MJPG = 0x47504A4D
TRIGGER_NONE, TRIGGER_SOFTWARE, TRIGGER_HARDWARE, TRIGGER_COMMAND = 0, 1, 2, 3
CID_EXPOSURE_AUTO = 0x009A0901
EXPOSURE_MANUAL, EXPOSURE_APERTURE_PRIORITY = 1, 3
MAX_PAYLOAD = 16 * 1024 * 1024

VENDOR_DIR = Path(__file__).resolve().parents[3] / "vendor" / "nori"


def default_library() -> Path:
    if sys.platform == "win32":
        from ...platforms.windows.nori import default_library as win_default_library
        return win_default_library()
    machine = {"amd64": "x86_64", "arm64": "aarch64"}.get(platform.machine().lower(),
                                                          platform.machine().lower())
    return VENDOR_DIR / "lib" / machine / "libNori_Xvision_Std.so"


class VideoInfo(C.Structure):
    _fields_ = [("u_Format", C.c_uint32), ("u_Width", C.c_uint32),
                ("u_Height", C.c_uint32), ("f_Fps", C.c_float)]


class Timeval32(C.Structure):
    _fields_ = [("tv_sec", C.c_int32), ("tv_usec", C.c_int32)]


class FrameBufferData(C.Structure):
    # __attribute__((packed, aligned(4))) in the vendor header
    _pack_ = 4
    _fields_ = [("PixFormat", VideoInfo), ("Frame_Time", Timeval32),
                ("pBufAddr", C.c_void_p), ("buff_Length", C.c_uint32),
                ("buff_Offset", C.c_uint32), ("index", C.c_uint32),
                ("buffer", Buffer)]


class DeviceInfo(C.Structure):
    _fields_ = [("idVendor", C.c_ushort), ("idProduct", C.c_ushort), ("bcdDevice", C.c_ushort),
                ("iManufacturer", C.c_ubyte * MAX_PATH), ("iProduct", C.c_ubyte * MAX_PATH),
                ("iSerialNumber", C.c_ubyte * MAX_PATH), ("bcdUSB", C.c_ushort),
                ("deviceID", C.c_char * MAX_PATH), ("device", C.c_char * MAX_PATH),
                ("busnum", C.c_uint32), ("devnum", C.c_uint32),
                ("location", C.c_char * MAX_PATH), ("Reserved", C.c_uint32)]


class VersionInfo(C.Structure):
    _fields_ = [("SDKVersion", C.c_ubyte * MAX_PATH), ("DeviceType", C.c_ubyte * MAX_PATH),
                ("ISPVersion", C.c_ubyte * MAX_PATH), ("FPGAVersion", C.c_ubyte * MAX_PATH)]


def _text(value: Any) -> str:
    return bytes(value).split(b"\0", 1)[0].decode("utf-8", "replace")


@dataclass(frozen=True)
class RawFrame:
    payload: bytes              # empty when the buffer is unusable (see ``problem``)
    sequence: int
    received_monotonic_ns: int
    driver_timestamp_ns: int
    driver_timestamp_clock: str
    driver_timestamp_source: str
    flags: int
    width: int
    height: int
    sdk_frame_time_us: int
    problem: str | None = None


def usb_location(video_node: str, sysfs_root: str | Path = "/sys") -> dict[str, str]:
    """Physical USB location of a video node, read from sysfs only (or normalized on Windows)."""
    if sys.platform == "win32" and str(sysfs_root) == "/sys":
        from ...platforms.windows.nori import usb_location as win_usb_location
        return win_usb_location(video_node)
    real = Path(os.path.realpath(video_node))
    link = Path(sysfs_root) / "class" / "video4linux" / real.name / "device"
    usb = None
    if link.exists():
        for parent in [link.resolve(), *link.resolve().parents]:
            if (parent / "idVendor").is_file() and (parent / "idProduct").is_file():
                usb = parent
                break
    elif "/by-path/" in str(video_node):
        import re
        match = re.search(r"pci-([^/]+)-usb-0:([^:]+):", Path(video_node).name)
        usb_root = Path(sysfs_root) / "bus" / "usb" / "devices"
        if match and usb_root.is_dir():
            pci, port = match.group(1), match.group(2)
            for candidate in sorted(usb_root.iterdir()):
                if ":" in candidate.name or not candidate.name.endswith("-" + port):
                    continue
                resolved = candidate.resolve()
                if pci in resolved.parts and (resolved / "idVendor").is_file() and (resolved / "idProduct").is_file():
                    usb = resolved
                    break
    if usb is None:
        if not link.exists():
            raise CaptureError(f"{video_node}: not a video node known to sysfs")
        raise CaptureError(f"{video_node}: no USB device above it in sysfs")
    read = lambda name: (usb / name).read_text().strip()
    if (int(read("idVendor"), 16), int(read("idProduct"), 16)) != (VENDOR_ID, PRODUCT_ID):
        raise CaptureError(f"{video_node}: not a DECXIN camera "
                           f"({read('idVendor')}:{read('idProduct')})")
    devpath = read("devpath")
    for parent in usb.parents:
        if parent.name.startswith("usb") and parent.name[3:].isdigit():
            return {"location": f"usb-{parent.parent.name}-{devpath}",
                    "usb_port": f"{read('busnum')}-{devpath}", "video_node": str(real)}
    raise CaptureError(f"{video_node}: cannot find its USB controller in sysfs")


class NoriSdk:
    """One initialised SDK. Methods raise CaptureError on any non-zero return."""

    def __init__(self, library: str | Path | None = None):
        path = Path(library) if library else default_library()
        if not path.is_file():
            raise CaptureError(f"DECXIN SDK library not found: {path}")
        self.library_path = str(path)
        lib = self.lib = C.CDLL(self.library_path, mode=os.RTLD_NOW | os.RTLD_LOCAL)
        u32, p = C.c_uint32, C.POINTER
        for name, arguments in {
            "Init": [u32, p(u32)], "UnInit": [],
            "GetDeviceInfo": [u32, p(DeviceInfo)], "GetVersion": [u32, p(VersionInfo)],
            "GetDeviceVideoInfoSize": [u32, p(u32)],
            "GetDeviceVideoInfo": [u32, u32, p(VideoInfo)],
            "DeviceVideoInit": [u32, VideoInfo], "DeviceVideoUnInit": [u32],
            "VideoStart": [u32], "VideoStop": [u32],
            "FreeFrameBuff": [u32, p(FrameBufferData)],
            "GetTriggerMode": [u32, p(C.c_int)], "SetTriggerMode": [u32, C.c_int],
            "GetProcessingUnitControl": [u32, C.c_int32] + [p(C.c_int32)] * 6,
            "SetProcessingUnitControl": [u32, C.c_int32, C.c_int32],
            "GetSensorShutter": [u32, p(u32)], "SetSensorShutter": [u32, u32],
        }.items():
            function = getattr(lib, "Nori_Xvision_" + name)
            function.argtypes, function.restype = arguments, u32
        lib.Nori_Xvision_GetFrameBuff.argtypes = [u32, C.c_bool, u32]
        lib.Nori_Xvision_GetFrameBuff.restype = p(FrameBufferData)
        count = u32(0)
        self._check(lib.Nori_Xvision_Init(NORI_USB_DEVICE, C.byref(count)), "Init")
        self.device_count = count.value
        self._open = True

    @staticmethod
    def _check(code: int, action: str) -> None:
        if code != NORI_OK:
            raise CaptureError(f"DECXIN SDK {action} failed: rc=0x{code:X}")

    def close(self) -> None:
        if self._open:
            self._open = False
            self._check(self.lib.Nori_Xvision_UnInit(), "UnInit")

    # -- enumeration -------------------------------------------------------
    def devices(self) -> list[dict[str, Any]]:
        rows = []
        for index in range(self.device_count):
            info, version = DeviceInfo(), VersionInfo()
            self._check(self.lib.Nori_Xvision_GetDeviceInfo(index, C.byref(info)), "GetDeviceInfo")
            self._check(self.lib.Nori_Xvision_GetVersion(index, C.byref(version)), "GetVersion")
            rows.append({"sdk_id": index, "vid": info.idVendor, "pid": info.idProduct,
                         "bcd_device": info.bcdDevice, "product": _text(info.iProduct),
                         "manufacturer": _text(info.iManufacturer),
                         "serial": _text(info.iSerialNumber), "location": _text(info.location),
                         "sdk_version": _text(version.SDKVersion),
                         "device_type": _text(version.DeviceType),
                         "isp_version": _text(version.ISPVersion)})
        return rows

    def find(self, location: str) -> dict[str, Any]:
        matches = [row for row in self.devices()
                   if (row["vid"], row["pid"]) == (VENDOR_ID, PRODUCT_ID)
                   and row["location"] == location]
        if len(matches) != 1:
            raise CaptureError(f"expected one DECXIN camera at {location}, SDK reports "
                               f"{len(matches)} (of {self.device_count} devices)")
        return matches[0]

    # -- configuration -----------------------------------------------------
    def video_modes(self, sdk_id: int) -> list[tuple[int, int, int, float]]:
        count = C.c_uint32(0)
        self._check(self.lib.Nori_Xvision_GetDeviceVideoInfoSize(sdk_id, C.byref(count)),
                    "GetDeviceVideoInfoSize")
        if count.value > 10000:
            raise CaptureError("DECXIN SDK returned an invalid video mode count")
        modes = []
        for index in range(count.value):
            info = VideoInfo()
            self._check(self.lib.Nori_Xvision_GetDeviceVideoInfo(sdk_id, index, C.byref(info)),
                        "GetDeviceVideoInfo")
            modes.append((info.u_Format, info.u_Width, info.u_Height, float(info.f_Fps)))
        return modes

    def video_init(self, sdk_id: int, width: int, height: int, fps: float) -> None:
        self._check(self.lib.Nori_Xvision_DeviceVideoInit(
            sdk_id, VideoInfo(MEDIA_MJPG, width, height, fps)), "DeviceVideoInit")

    def video_uninit(self, sdk_id: int) -> None:
        self._check(self.lib.Nori_Xvision_DeviceVideoUnInit(sdk_id), "DeviceVideoUnInit")

    def get_trigger_mode(self, sdk_id: int) -> int:
        value = C.c_int(-1)
        self._check(self.lib.Nori_Xvision_GetTriggerMode(sdk_id, C.byref(value)), "GetTriggerMode")
        return value.value

    def set_trigger_mode(self, sdk_id: int, mode: int) -> int:
        self._check(self.lib.Nori_Xvision_SetTriggerMode(sdk_id, mode), "SetTriggerMode")
        return self.get_trigger_mode(sdk_id)

    def get_exposure_auto(self, sdk_id: int) -> int:
        values = [C.c_int32(0) for _ in range(6)]
        self._check(self.lib.Nori_Xvision_GetProcessingUnitControl(
            sdk_id, CID_EXPOSURE_AUTO, *(C.byref(v) for v in values)), "read exposure mode")
        return values[0].value

    def set_exposure_auto(self, sdk_id: int, mode: int) -> int:
        self._check(self.lib.Nori_Xvision_SetProcessingUnitControl(
            sdk_id, CID_EXPOSURE_AUTO, mode), "set exposure mode")
        return self.get_exposure_auto(sdk_id)

    def get_shutter_us(self, sdk_id: int) -> int:
        value = C.c_uint32(0)
        self._check(self.lib.Nori_Xvision_GetSensorShutter(sdk_id, C.byref(value)), "GetSensorShutter")
        return value.value

    def set_shutter_us(self, sdk_id: int, exposure_us: int) -> int:
        self._check(self.lib.Nori_Xvision_SetSensorShutter(sdk_id, exposure_us), "SetSensorShutter")
        return self.get_shutter_us(sdk_id)

    # -- streaming ---------------------------------------------------------
    def video_start(self, sdk_id: int) -> None:
        self._check(self.lib.Nori_Xvision_VideoStart(sdk_id), "VideoStart")

    def video_stop(self, sdk_id: int) -> None:
        self._check(self.lib.Nori_Xvision_VideoStop(sdk_id), "VideoStop")

    def read_frame(self, sdk_id: int, timeout_s: float) -> RawFrame | None:
        """Next frame, or None when none arrived in time (normal while no
        trigger pulse is being sent). Bad buffers come back with an empty
        payload and ``problem`` set; the device layer decides what they mean."""
        wait_ms = max(0, int(timeout_s * 1000))
        pointer = self.lib.Nori_Xvision_GetFrameBuff(sdk_id, wait_ms > 0, wait_ms)
        if not pointer:
            return None
        received, mono_offset = host_now_and_mono_offset_ns()
        try:
            frame = pointer.contents
            buffer, length = frame.buffer, int(frame.buff_Length)
            problem = None
            payload = b""
            if buffer.flags & BUF_ERROR:
                problem = "V4L2_BUF_FLAG_ERROR"
            elif not frame.pBufAddr or not 4 <= length <= MAX_PAYLOAD or frame.buff_Offset:
                problem = f"invalid SDK buffer (length={length}, offset={frame.buff_Offset})"
            elif frame.PixFormat.u_Format != MEDIA_MJPG:
                problem = f"unexpected pixel format 0x{frame.PixFormat.u_Format:08x}"
            else:
                payload = C.string_at(frame.pBufAddr, length)
                if payload[:2] != b"\xff\xd8" or payload[-2:] != b"\xff\xd9":
                    problem, payload = "incomplete MJPEG frame", b""
            flags = int(buffer.flags)
            clock = "monotonic" if flags & TIMESTAMP_MASK == TIMESTAMP_MONOTONIC else "unknown"
            bits = flags & TIMESTAMP_SOURCE_MASK
            source = ("start_of_exposure" if bits == TIMESTAMP_SOURCE_SOE
                      else "end_of_frame" if bits == 0 else "unknown")
            driver_ns = (int(buffer.timestamp.tv_sec) * 1_000_000_000
                         + int(buffer.timestamp.tv_usec) * 1000)
            if clock == "monotonic" and driver_ns > 0:
                driver_ns += mono_offset
            return RawFrame(
                payload=payload, sequence=int(buffer.sequence), received_monotonic_ns=received,
                driver_timestamp_ns=driver_ns,
                driver_timestamp_clock=clock, driver_timestamp_source=source, flags=flags,
                width=int(frame.PixFormat.u_Width), height=int(frame.PixFormat.u_Height),
                sdk_frame_time_us=int(frame.Frame_Time.tv_sec) * 1_000_000
                + int(frame.Frame_Time.tv_usec), problem=problem)
        finally:
            self._check(self.lib.Nori_Xvision_FreeFrameBuff(sdk_id, pointer), "FreeFrameBuff")


_LOCK = threading.Lock()
_SESSION: list[Any] = [None, 0, None]      # sdk, users, library path


def shared_session(library: str | Path | None = None) -> NoriSdk:
    """Acquire the process-wide SDK session (Init on first use)."""
    with _LOCK:
        backend = os.environ.get("COLLECTOR_DECXIN_BACKEND", "libuvc").strip().lower()
        use_linux_libuvc = (
            sys.platform.startswith("linux")
            and library is None
            and backend != "nori"
        )
        wanted = "linux-libuvc" if use_linux_libuvc else (str(Path(library)) if library else str(default_library()))
        if _SESSION[0] is None:
            if sys.platform == "win32":
                from ...platforms.windows.libusb_decxin import WindowsLibusbDecxinSdk, is_libusbk_decxin_present
                if library is None and is_libusbk_decxin_present():
                    _SESSION[0], _SESSION[2] = WindowsLibusbDecxinSdk(), wanted
                else:
                    from ...platforms.windows.nori import WindowsNoriSdk
                    _SESSION[0], _SESSION[2] = WindowsNoriSdk(wanted), wanted
            elif use_linux_libuvc:
                from ...platforms.linux.libuvc_decxin import DEFAULT_MAX_PAYLOAD_BYTES, LinuxLibuvcDecxinSdk
                cap = int(os.environ.get("COLLECTOR_DECXIN_MAX_PAYLOAD", str(DEFAULT_MAX_PAYLOAD_BYTES)))
                _SESSION[0], _SESSION[2] = LinuxLibuvcDecxinSdk(max_payload_bytes=cap), wanted
            else:
                _SESSION[0], _SESSION[2] = NoriSdk(wanted), wanted
        elif _SESSION[2] != wanted:
            raise CaptureError("DECXIN cameras in one recording must use the same SDK library")
        _SESSION[1] += 1
        return _SESSION[0]


def release_session(sdk: NoriSdk) -> None:
    """Give the session back; UnInit when the last camera has released it."""
    with _LOCK:
        if _SESSION[0] is not sdk:
            return
        _SESSION[1] -= 1
        if _SESSION[1] <= 0:
            _SESSION[0], _SESSION[1], _SESSION[2] = None, 0, None
            sdk.close()
