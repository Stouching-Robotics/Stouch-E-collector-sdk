"""Per-capture high-resolution wait; no system-wide timer-period changes."""
import ctypes as C
from ctypes import wintypes as W


class PollTimer:
    def __init__(self):
        self.api = C.WinDLL('kernel32', use_last_error=True)
        self.api.CreateWaitableTimerExW.argtypes = [C.c_void_p, W.LPCWSTR, W.DWORD, W.DWORD]
        self.api.CreateWaitableTimerExW.restype = W.HANDLE
        self.api.SetWaitableTimer.argtypes = [W.HANDLE, C.POINTER(C.c_int64), W.LONG,
                                             C.c_void_p, C.c_void_p, W.BOOL]
        self.api.SetWaitableTimer.restype = W.BOOL
        self.api.WaitForSingleObject.argtypes = [W.HANDLE, W.DWORD]
        self.api.WaitForSingleObject.restype = W.DWORD
        self.api.CloseHandle.argtypes = [W.HANDLE]
        self.api.CloseHandle.restype = W.BOOL
        self.handle = self.api.CreateWaitableTimerExW(None, None, 0x2, 0x1F0003)
        if not self.handle:
            raise C.WinError(C.get_last_error())

    def wait(self, seconds):
        due = C.c_int64(-max(1, round(seconds * 10_000_000)))
        if not self.api.SetWaitableTimer(self.handle, C.byref(due), 0, None, None, False):
            raise C.WinError(C.get_last_error())
        if self.api.WaitForSingleObject(self.handle, 0xFFFFFFFF) != 0:
            raise C.WinError(C.get_last_error())

    def close(self):
        self.api.CloseHandle(self.handle)
