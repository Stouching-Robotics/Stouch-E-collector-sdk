"""Windows read-only Sonix SPI Flash reader for Sightac tactile cameras (0C45:636F).

Supports two Windows driver modes transparently:
  1. libusbK (preferred for dual Sightac + DECXIN on one USB 2.0 hub): reads Flash
     directly via Sonix UVC XU6 (unit=3, sel=1/6) over libusb.
  2. usbvideo (fallback): reads Flash via vendor SonixCamera.dll (DirectShow/KS).
"""
from __future__ import annotations

import ctypes as C
from pathlib import Path
import struct
import subprocess
from typing import Any

from ...core.packet import CaptureError

SIGHTAC_VID = 0x0C45
SIGHTAC_PID = 0x636F
VC_INTF = 0
XU_UNIT_ID = 3
XU_SEL_ASIC = 1
XU_SEL_XU6 = 6
UVC_SET_CUR = 0x01
UVC_GET_CUR = 0x81

_DLL_PATH = Path(__file__).resolve().parents[3] / "vendor" / "sonix" / "windows-x86_64" / "SonixCamera.dll"


def is_libusbk_sightac_present() -> bool:
    from .usb import has_present_usb_service
    return has_present_usb_service("VID_0C45&PID_636F&MI_00", "libusbk")


def _usb_path(dev: Any) -> str:
    bus = int(getattr(dev, "bus", 0) or 0)
    ports = tuple(getattr(dev, "port_numbers", ()) or ())
    if ports:
        return f"{bus}-{'.'.join(str(p) for p in ports)}"
    return f"{bus}-addr{int(getattr(dev, 'address', 0) or 0)}"


def _resolve_libusb_sightac(device: str) -> Any:
    import libusb_package
    import usb.core

    backend = libusb_package.get_libusb1_backend()
    devs = list(usb.core.find(find_all=True, idVendor=SIGHTAC_VID, idProduct=SIGHTAC_PID, backend=backend) or [])
    target = str(device or "").strip()
    for prefix in ("libusb-tactile:", "libusb:", "sightac:"):
        if target.lower().startswith(prefix):
            target = target[len(prefix):].strip()
            break
    for d in devs:
        if _usb_path(d).lower() == target.lower():
            return d
    if target.isdigit():
        idx = int(target)
        devs.sort(key=_usb_path)
        if 0 <= idx < len(devs):
            return devs[idx]
    raise CaptureError(f"{device}: Sightac libusbK device not found (available: {[_usb_path(d) for d in devs]})")


def _xu_write_asic(dev: Any, reg: int, val: int) -> None:
    payload = struct.pack("<HBB", reg & 0xFFFF, val & 0xFF, 0)
    dev.ctrl_transfer(0x21, UVC_SET_CUR, XU_SEL_ASIC << 8, (XU_UNIT_ID << 8) | VC_INTF, payload, timeout=2000)


def _stop_xu6(dev: Any) -> None:
    for reg in range(0x0337, 0x033D):
        _xu_write_asic(dev, reg, 0)


def _read_flash_libusb(device: str, regions: dict[str, tuple[int, int]]) -> dict[str, bytes]:
    import usb.util

    dev = _resolve_libusb_sightac(device)
    usb.util.claim_interface(dev, VC_INTF)
    try:
        out: dict[str, bytes] = {}
        for name, (address, size) in regions.items():
            _stop_xu6(dev)
            chunk = 64
            # SetReadInfo_SFXU6 header (12 bytes padded to 64 bytes)
            hdr = bytearray(64)
            struct.pack_into("<I", hdr, 0, int(address))
            hdr[4] = 0x80
            hdr[5] = chunk
            struct.pack_into("<I", hdr, 6, int(size))
            hdr[10] = 0x0B
            hdr[11] = 0x01
            dev.ctrl_transfer(0x21, UVC_SET_CUR, XU_SEL_XU6 << 8, (XU_UNIT_ID << 8) | VC_INTF, bytes(hdr), timeout=2000)

            buf = bytearray()
            while len(buf) < size:
                raw = bytes(dev.ctrl_transfer(0xA1, UVC_GET_CUR, XU_SEL_XU6 << 8, (XU_UNIT_ID << 8) | VC_INTF, 64, timeout=2000))
                if not raw:
                    raise CaptureError(f"{device}: Sonix XU6 Flash read returned 0 bytes at 0x{address + len(buf):x}")
                need = min(len(raw), size - len(buf))
                buf.extend(raw[:need])
            _stop_xu6(dev)
            out[name] = bytes(buf)
        return out
    finally:
        try:
            usb.util.release_interface(dev, VC_INTF)
        except Exception:
            pass
        usb.util.dispose_resources(dev)


class _ScDevice(C.Structure):
    _fields_ = [
        ("chipID", C.c_uint8),
        ("devName", C.c_wchar * 256),
        ("devPath", C.c_wchar * 256),
        ("devLocation", C.c_wchar * 50),
    ]


def enum_dll_sightac_paths() -> list[str]:
    if not _DLL_PATH.is_file():
        return []
    lib = C.WinDLL(str(_DLL_PATH))
    lib.SonixCam_Init.argtypes = []
    lib.SonixCam_Init.restype = C.c_bool
    lib.SonixCam_EnumCameras.argtypes = [C.POINTER(C.c_uint), C.POINTER(_ScDevice), C.c_uint]
    lib.SonixCam_EnumCameras.restype = C.c_bool
    if not lib.SonixCam_Init():
        return []
    cnt = C.c_uint(0)
    devs = (_ScDevice * 16)()
    if not lib.SonixCam_EnumCameras(C.byref(cnt), devs, 16):
        return []
    return [devs[i].devPath for i in range(cnt.value) if "vid_0c45&pid_636f" in devs[i].devPath.lower()]


def _read_flash_dll(device: str, regions: dict[str, tuple[int, int]]) -> dict[str, bytes]:
    if not _DLL_PATH.is_file():
        raise CaptureError(f"SonixCamera.dll not found at {_DLL_PATH}")
    lib = C.WinDLL(str(_DLL_PATH))
    lib.SonixCam_Init.argtypes = []
    lib.SonixCam_Init.restype = C.c_bool
    lib.SonixCam_EnumCameras.argtypes = [C.POINTER(C.c_uint), C.POINTER(_ScDevice), C.c_uint]
    lib.SonixCam_EnumCameras.restype = C.c_bool
    lib.SonixCam_ReadFromSF.argtypes = [C.POINTER(_ScDevice), C.c_uint, C.POINTER(C.c_ubyte), C.c_uint]
    lib.SonixCam_ReadFromSF.restype = C.c_bool
    if not lib.SonixCam_Init():
        raise CaptureError(f"{device}: SonixCam_Init failed")
    cnt = C.c_uint(0)
    devs = (_ScDevice * 16)()
    if not lib.SonixCam_EnumCameras(C.byref(cnt), devs, 16):
        raise CaptureError(f"{device}: SonixCam_EnumCameras failed")

    low = str(device or "").strip().lower()
    target = None
    for i in range(cnt.value):
        p = devs[i].devPath.lower()
        if "vid_0c45&pid_636f" in p and (p == low or low in p):
            target = devs[i]
            break
    if target is None:
        raise CaptureError(f"{device}: Sightac device not found in SonixCamera.dll")

    out: dict[str, bytes] = {}
    for name, (address, size) in regions.items():
        buf = (C.c_ubyte * size)()
        if not lib.SonixCam_ReadFromSF(C.byref(target), int(address), buf, int(size)):
            raise CaptureError(f"{device}: SonixCam_ReadFromSF failed at 0x{address:x}")
        out[name] = bytes(buf)
    return out


def read_flash(device: str, regions: dict[str, tuple[int, int]]) -> dict[str, bytes]:
    text = str(device or "").strip().lower()
    if text.startswith(("libusb-tactile:", "libusb:", "sightac:")) or is_libusbk_sightac_present():
        return _read_flash_libusb(device, regions)
    return _read_flash_dll(device, regions)
