"""Windows USB helpers: no-op kernel lease and fast SetupAPI PnP service queries."""
from __future__ import annotations

import ctypes as C
from ctypes import wintypes as W


class _SP_DEVINFO_DATA(C.Structure):
    _fields_ = [
        ("cbSize", W.DWORD),
        ("ClassGuid", C.c_byte * 16),
        ("DevInst", W.DWORD),
        ("Reserved", C.c_void_p),
    ]


_DIGCF_PRESENT = 0x00000002
_DIGCF_ALLCLASSES = 0x00000004
_SPDRP_SERVICE = 0x00000004
_INVALID_HANDLE_VALUE = C.c_void_p(-1).value


def present_usb_services() -> list[tuple[str, str]]:
    """Return (instance_id, service_name) pairs for all currently present USB devices (~3 ms)."""
    try:
        setupapi = C.WinDLL("setupapi", use_last_error=True)
        setupapi.SetupDiGetClassDevsW.argtypes = [C.c_void_p, W.LPCWSTR, W.HWND, W.DWORD]
        setupapi.SetupDiGetClassDevsW.restype = C.c_void_p
        setupapi.SetupDiEnumDeviceInfo.argtypes = [C.c_void_p, W.DWORD, C.POINTER(_SP_DEVINFO_DATA)]
        setupapi.SetupDiEnumDeviceInfo.restype = W.BOOL
        setupapi.SetupDiGetDeviceInstanceIdW.argtypes = [
            C.c_void_p, C.POINTER(_SP_DEVINFO_DATA), W.LPWSTR, W.DWORD, C.POINTER(W.DWORD),
        ]
        setupapi.SetupDiGetDeviceInstanceIdW.restype = W.BOOL
        setupapi.SetupDiGetDeviceRegistryPropertyW.argtypes = [
            C.c_void_p, C.POINTER(_SP_DEVINFO_DATA), W.DWORD,
            C.POINTER(W.DWORD), C.c_void_p, W.DWORD, C.POINTER(W.DWORD),
        ]
        setupapi.SetupDiGetDeviceRegistryPropertyW.restype = W.BOOL
        setupapi.SetupDiDestroyDeviceInfoList.argtypes = [C.c_void_p]
        setupapi.SetupDiDestroyDeviceInfoList.restype = W.BOOL

        handle = setupapi.SetupDiGetClassDevsW(None, "USB", None, _DIGCF_ALLCLASSES | _DIGCF_PRESENT)
        if not handle or handle == _INVALID_HANDLE_VALUE:
            return []
        try:
            info = _SP_DEVINFO_DATA()
            info.cbSize = C.sizeof(_SP_DEVINFO_DATA)
            id_buf = C.create_unicode_buffer(512)
            svc_buf = C.create_unicode_buffer(256)
            rows: list[tuple[str, str]] = []
            idx = 0
            while setupapi.SetupDiEnumDeviceInfo(handle, idx, C.byref(info)):
                idx += 1
                if setupapi.SetupDiGetDeviceInstanceIdW(handle, C.byref(info), id_buf, 512, None):
                    svc = ""
                    if setupapi.SetupDiGetDeviceRegistryPropertyW(
                        handle, C.byref(info), _SPDRP_SERVICE, None, svc_buf, 512, None
                    ):
                        svc = svc_buf.value
                    rows.append((id_buf.value, svc))
            return rows
        finally:
            setupapi.SetupDiDestroyDeviceInfoList(handle)
    except Exception:
        return []


def has_present_usb_service(instance_substring: str, service_name: str) -> bool:
    """Return True if any currently present USB device matching instance_substring uses service_name."""
    needle = instance_substring.upper()
    target = service_name.lower()
    return any(needle in inst.upper() and svc.strip().lower() == target for inst, svc in present_usb_services())


class WindowsKernelDriverLease:
    def __init__(self, usb_path: str):
        self.usb_path = usb_path

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        return False

    def release(self) -> None:
        return None
