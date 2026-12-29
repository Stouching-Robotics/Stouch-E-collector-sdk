"""Windows ctypes binding for DECXIN cameras (Nori_Xvision_API_x64.dll).

Implements the exact interface of ``collector.devices.decxin.nori.NoriSdk`` so
``Decxin`` and ``Session`` run identically on Windows without modifying Linux code.
"""
from __future__ import annotations

import ctypes as C
from pathlib import Path
import platform
from typing import Any

from ..clock import host_time_ns
from ...core.packet import CaptureError
from ...devices.decxin.nori import (
    EXPOSURE_APERTURE_PRIORITY,
    EXPOSURE_MANUAL,
    MAX_PAYLOAD,
    MEDIA_MJPG,
    NORI_OK,
    NORI_USB_DEVICE,
    PRODUCT_ID,
    RawFrame,
    VENDOR_ID,
)

WIN_MAX_PATH = 260
CAMERA_CONTROL_EXPOSURE = 4
CAMERA_CONTROL_FLAGS_AUTO = 0x0001
CAMERA_CONTROL_FLAGS_MANUAL = 0x0002

VENDOR_DIR = Path(__file__).resolve().parents[3] / "vendor" / "nori"


def default_library() -> Path:
    machine = {"amd64": "windows-x86_64", "x86_64": "windows-x86_64"}.get(
        platform.machine().lower(), f"windows-{platform.machine().lower()}"
    )
    return VENDOR_DIR / "lib" / machine / "Nori_Xvision_API_x64.dll"


class _FILETIME(C.Structure):
    _fields_ = [("dwLowDateTime", C.c_uint32), ("dwHighDateTime", C.c_uint32)]


class _VideoInfo(C.Structure):
    _fields_ = [
        ("u_Format", C.c_uint32),
        ("u_Width", C.c_uint32),
        ("u_Height", C.c_uint32),
        ("f_Fps", C.c_float),
    ]


class _PixFormatInfo(C.Structure):
    _fields_ = [
        ("f_Fps", C.c_float),
        ("u_Format", C.c_uint32),
        ("u_Width", C.c_uint32),
        ("u_Height", C.c_uint32),
    ]


class _FrameBufferOut(C.Structure):
    _fields_ = [
        ("pBufAddr", C.c_void_p),
        ("u_FrameLen", C.c_uint32),
        ("u_FrameNum", C.c_uint64),
        ("Frame_Time", _FILETIME),
        ("PixFormat", _PixFormatInfo),
        ("capacity", C.c_uint32),
    ]


class _DeviceInfo(C.Structure):
    _fields_ = [
        ("idVendor", C.c_ushort),
        ("idProduct", C.c_ushort),
        ("bcdDevice", C.c_ushort),
        ("iManufacturer", C.c_ubyte * WIN_MAX_PATH),
        ("iProduct", C.c_ubyte * WIN_MAX_PATH),
        ("iSerialNumber", C.c_ubyte * WIN_MAX_PATH),
        ("bcdUSB", C.c_ulong),
        ("portNum", C.c_ushort),
        ("DevNum", C.c_ushort),
        ("hubName", C.c_ubyte * WIN_MAX_PATH),
        ("PDO", C.c_ubyte * WIN_MAX_PATH),
        ("deviceID", C.c_ubyte * WIN_MAX_PATH),
        ("friendlyName", C.c_ubyte * WIN_MAX_PATH),
        ("Reserved", C.c_ushort),
    ]


class _VersionInfo(C.Structure):
    _fields_ = [
        ("SDKVersion", C.c_ubyte * WIN_MAX_PATH),
        ("DeviceType", C.c_ubyte * WIN_MAX_PATH),
        ("ISPVersion", C.c_ubyte * WIN_MAX_PATH),
        ("FPGAVersion", C.c_ubyte * WIN_MAX_PATH),
    ]


def _text(buf: Any) -> str:
    raw = bytes(buf).split(b"\0", 1)[0]
    try:
        return raw.decode("mbcs")
    except UnicodeDecodeError:
        return raw.decode("utf-8", "replace")


def usb_location(device: str) -> dict[str, str]:
    """Normalize a Windows DECXIN device identifier without touching Linux sysfs."""
    cleaned = str(device or "").strip()
    if not cleaned:
        raise CaptureError("DECXIN Windows device identifier must not be empty")
    return {"location": cleaned, "usb_port": cleaned, "video_node": cleaned}


class WindowsNoriSdk:
    """Windows Nori Xvision SDK session matching the Linux NoriSdk interface."""

    def __init__(self, library: str | Path | None = None):
        if C.sizeof(C.c_void_p) != 8:
            raise CaptureError("64-bit Python is required to load Nori_Xvision_API_x64.dll")
        path = Path(library) if library else default_library()
        if not path.is_file():
            raise CaptureError(f"DECXIN Windows SDK library not found: {path}")
        self.library_path = str(path)
        lib = self.lib = C.WinDLL(self.library_path)
        u32, p = C.c_uint32, C.POINTER
        for name, argtypes in {
            "Init": [u32, p(u32)],
            "UnInit": [],
            "GetDeviceInfo": [u32, p(_DeviceInfo)],
            "GetVersion": [u32, p(_VersionInfo)],
            "GetDeviceVideoInfoSize": [u32, p(u32)],
            "GetDeviceVideoInfo": [u32, u32, p(_VideoInfo)],
            "DeviceVideoInit": [u32, _VideoInfo],
            "DeviceVideoUnInit": [u32],
            "VideoStart": [u32],
            "VideoStop": [u32],
            "GetFrameBuff": [u32, p(p(_FrameBufferOut)), u32],
            "FreeFrameBuff": [u32, p(_FrameBufferOut)],
            "GetTriggerMode": [u32, p(C.c_int)],
            "SetTriggerMode": [u32, C.c_int],
            "GetCameraTerminalControl": [u32, C.c_int] + [p(C.c_long)] * 7,
            "SetCameraTerminalControl": [u32, C.c_int, C.c_long, C.c_long],
            "GetSensorShutter": [u32, p(u32)],
            "SetSensorShutter": [u32, u32],
        }.items():
            fn = getattr(lib, "Nori_Xvision_" + name)
            fn.argtypes, fn.restype = argtypes, u32
        count = u32(0)
        self._check(lib.Nori_Xvision_Init(NORI_USB_DEVICE, C.byref(count)), "Init")
        self.device_count = int(count.value)
        self._open = True

    @staticmethod
    def _check(code: int, action: str) -> None:
        if code != NORI_OK:
            raise CaptureError(f"DECXIN Windows SDK {action} failed: rc=0x{code:X}")

    def close(self) -> None:
        if self._open:
            self._open = False
            self._check(self.lib.Nori_Xvision_UnInit(), "UnInit")

    def devices(self) -> list[dict[str, Any]]:
        rows: list[dict[str, Any]] = []
        for index in range(self.device_count):
            info = _DeviceInfo()
            self._check(self.lib.Nori_Xvision_GetDeviceInfo(index, C.byref(info)), "GetDeviceInfo")
            version = _VersionInfo()
            v_ok = self.lib.Nori_Xvision_GetVersion(index, C.byref(version)) == NORI_OK
            rows.append({
                "sdk_id": index,
                "vid": int(info.idVendor),
                "pid": int(info.idProduct),
                "bcd_device": int(info.bcdDevice),
                "product": _text(info.iProduct),
                "manufacturer": _text(info.iManufacturer),
                "serial": _text(info.iSerialNumber),
                "location": _text(info.deviceID),
                "pdo": _text(info.PDO),
                "friendly_name": _text(info.friendlyName),
                "hub_name": _text(info.hubName),
                "port_num": int(info.portNum),
                "dev_num": int(info.DevNum),
                "sdk_version": _text(version.SDKVersion) if v_ok else "",
                "device_type": _text(version.DeviceType) if v_ok else "",
                "isp_version": _text(version.ISPVersion) if v_ok else "",
            })
        return rows

    def find(self, location: str) -> dict[str, Any]:
        candidates = [row for row in self.devices() if (row["vid"], row["pid"]) == (VENDOR_ID, PRODUCT_ID)]
        target = str(location or "").strip()
        low = target.lower()
        if low.startswith(("decxin:", "nori:")):
            rest = target.split(":", 1)[1].strip()
            if rest.isdigit():
                idx = int(rest)
                if 0 <= idx < len(candidates):
                    return candidates[idx]
                raise CaptureError(f"DECXIN index {idx} out of range (found {len(candidates)})")
        exact = [r for r in candidates if r["location"].lower() == low or r["pdo"].lower() == low]
        if len(exact) == 1:
            return exact[0]
        # Match normalized PnP instance id (backslash -> hash) or substring
        norm = low.replace("\\", "#")
        sub = [r for r in candidates if norm and (norm in r["location"].lower() or norm in r["pdo"].lower())]
        if len(sub) == 1:
            return sub[0]
        if low in ("auto", "decxin", "decxin camera") and len(candidates) == 1:
            return candidates[0]
        raise CaptureError(
            f"expected one DECXIN camera matching {location!r}, SDK reports "
            f"{len(candidates)} DECXIN device(s) (of {self.device_count} total)"
        )

    def video_modes(self, sdk_id: int) -> list[tuple[int, int, int, float]]:
        count = C.c_uint32(0)
        self._check(self.lib.Nori_Xvision_GetDeviceVideoInfoSize(sdk_id, C.byref(count)), "GetDeviceVideoInfoSize")
        if count.value > 10000:
            raise CaptureError("DECXIN Windows SDK returned an invalid video mode count")
        modes = []
        for idx in range(count.value):
            info = _VideoInfo()
            self._check(self.lib.Nori_Xvision_GetDeviceVideoInfo(sdk_id, idx, C.byref(info)), "GetDeviceVideoInfo")
            modes.append((int(info.u_Format), int(info.u_Width), int(info.u_Height), float(info.f_Fps)))
        return modes

    def video_init(self, sdk_id: int, width: int, height: int, fps: float) -> None:
        self._check(
            self.lib.Nori_Xvision_DeviceVideoInit(sdk_id, _VideoInfo(MEDIA_MJPG, width, height, float(fps))),
            "DeviceVideoInit",
        )

    def video_uninit(self, sdk_id: int) -> None:
        self._check(self.lib.Nori_Xvision_DeviceVideoUnInit(sdk_id), "DeviceVideoUnInit")

    def get_trigger_mode(self, sdk_id: int) -> int:
        value = C.c_int(-1)
        self._check(self.lib.Nori_Xvision_GetTriggerMode(sdk_id, C.byref(value)), "GetTriggerMode")
        return int(value.value)

    def set_trigger_mode(self, sdk_id: int, mode: int) -> int:
        self._check(self.lib.Nori_Xvision_SetTriggerMode(sdk_id, int(mode)), "SetTriggerMode")
        return self.get_trigger_mode(sdk_id)

    def get_exposure_auto(self, sdk_id: int) -> int:
        vals = [C.c_long(0) for _ in range(7)]
        self._check(
            self.lib.Nori_Xvision_GetCameraTerminalControl(
                sdk_id, CAMERA_CONTROL_EXPOSURE, *(C.byref(v) for v in vals)
            ),
            "read exposure mode",
        )
        flags = int(vals[1].value)
        if flags & CAMERA_CONTROL_FLAGS_MANUAL:
            return EXPOSURE_MANUAL
        if flags & CAMERA_CONTROL_FLAGS_AUTO:
            return EXPOSURE_APERTURE_PRIORITY
        return flags

    def set_exposure_auto(self, sdk_id: int, mode: int) -> int:
        vals = [C.c_long(0) for _ in range(7)]
        self._check(
            self.lib.Nori_Xvision_GetCameraTerminalControl(
                sdk_id, CAMERA_CONTROL_EXPOSURE, *(C.byref(v) for v in vals)
            ),
            "read exposure before set",
        )
        win_flags = CAMERA_CONTROL_FLAGS_MANUAL if mode == EXPOSURE_MANUAL else CAMERA_CONTROL_FLAGS_AUTO
        self._check(
            self.lib.Nori_Xvision_SetCameraTerminalControl(sdk_id, CAMERA_CONTROL_EXPOSURE, vals[0].value, win_flags),
            "set exposure mode",
        )
        return self.get_exposure_auto(sdk_id)

    def get_shutter_us(self, sdk_id: int) -> int:
        value = C.c_uint32(0)
        self._check(self.lib.Nori_Xvision_GetSensorShutter(sdk_id, C.byref(value)), "GetSensorShutter")
        return int(value.value)

    def set_shutter_us(self, sdk_id: int, exposure_us: int) -> int:
        self._check(self.lib.Nori_Xvision_SetSensorShutter(sdk_id, int(exposure_us)), "SetSensorShutter")
        return self.get_shutter_us(sdk_id)

    def video_start(self, sdk_id: int) -> None:
        self._check(self.lib.Nori_Xvision_VideoStart(sdk_id), "VideoStart")

    def video_stop(self, sdk_id: int) -> None:
        self._check(self.lib.Nori_Xvision_VideoStop(sdk_id), "VideoStop")

    def read_frame(self, sdk_id: int, timeout_s: float) -> RawFrame | None:
        wait_ms = max(0, int(timeout_s * 1000))
        pointer = C.POINTER(_FrameBufferOut)()
        rc = self.lib.Nori_Xvision_GetFrameBuff(sdk_id, C.byref(pointer), wait_ms)
        if rc != NORI_OK or not pointer:
            return None
        received = host_time_ns()
        try:
            frame = pointer.contents
            length = int(frame.u_FrameLen)
            problem = None
            payload = b""
            if not frame.pBufAddr or not 4 <= length <= MAX_PAYLOAD:
                problem = f"invalid Windows SDK buffer (length={length})"
            elif int(frame.PixFormat.u_Format) != MEDIA_MJPG:
                problem = f"unexpected pixel format 0x{int(frame.PixFormat.u_Format):08x}"
            else:
                payload = C.string_at(frame.pBufAddr, length)
                if payload[:2] != b"\xff\xd8" or payload[-2:] != b"\xff\xd9":
                    problem, payload = "incomplete MJPEG frame", b""
            ft_100ns = (int(frame.Frame_Time.dwHighDateTime) << 32) | int(frame.Frame_Time.dwLowDateTime)
            driver_ts_ns = ft_100ns * 100 if ft_100ns > 0 else received
            return RawFrame(
                payload=payload,
                sequence=int(frame.u_FrameNum),
                received_monotonic_ns=received,
                driver_timestamp_ns=driver_ts_ns,
                driver_timestamp_clock="windows_filetime" if ft_100ns > 0 else "winusb_qpc",
                driver_timestamp_source="nori_frame_time" if ft_100ns > 0 else "host_receive",
                flags=0,
                width=int(frame.PixFormat.u_Width),
                height=int(frame.PixFormat.u_Height),
                sdk_frame_time_us=ft_100ns // 10,
                problem=problem,
            )
        finally:
            self._check(self.lib.Nori_Xvision_FreeFrameBuff(sdk_id, pointer), "FreeFrameBuff")
