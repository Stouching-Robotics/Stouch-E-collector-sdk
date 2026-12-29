"""Unit tests for Windows platform backends and strict OS layering."""
from __future__ import annotations

import struct
import sys
from types import SimpleNamespace

import pytest

from collector.platforms import camera, usb as platform_usb
from collector.platforms.windows import winusb_ego
from collector.platforms.windows.ego import DirectShowH264Capture, WindowsYctcControl
from collector.platforms.windows.nori import WindowsNoriSdk, usb_location as win_usb_location
from collector.platforms.windows.usb import WindowsKernelDriverLease
from collector.devices.decxin import nori


def test_windows_and_linux_camera_dispatch_layering(monkeypatch):
    monkeypatch.setattr(sys, "platform", "win32")
    assert type(camera.ego_capture("winusb:2:4", 3200, 1200, 30, 32)) is winusb_ego.WinUsbH264Capture
    assert type(camera.ego_control("winusb:2:4", "vendor.py")) is winusb_ego.WinUsbYctcControl
    assert type(camera.ego_capture("dshow:UVC Camera 1", 3200, 1200, 30, 32)) is DirectShowH264Capture
    assert type(camera.ego_control("dshow:UVC Camera 1", "vendor.py")) is WindowsYctcControl
    assert type(platform_usb.kernel_driver_lease("2-1")) is WindowsKernelDriverLease
    assert nori.default_library().name == "Nori_Xvision_API_x64.dll"
    assert win_usb_location("decxin:0")["location"] == "decxin:0"

    monkeypatch.setattr(sys, "platform", "linux")
    from collector.devices.ego_yctc.v4l2 import V4l2H264Capture
    from collector.devices.ego_yctc.control import YctcControl
    assert type(camera.ego_capture("/dev/video0", 3200, 1200, 30, 32)) is V4l2H264Capture
    assert type(camera.ego_control("/dev/video0", "vendor.py")) is YctcControl
    assert nori.default_library().name == "libNori_Xvision_Std.so"


class _FakeWinUsbHandle:
    def __init__(self, bulk_chunks: list[bytes]):
        self.key = (2, 4)
        self.serial = "TEST-SN-01"
        self.dev = object()
        self.mode = 2
        self.exp_max = 1000
        self.exp_min = 1000
        self.probe_bytes = bytearray(34)
        struct.pack_into("<HBBI", self.probe_bytes, 0, 1, 1, 1, 333333)
        struct.pack_into("<II", self.probe_bytes, 18, 1048576, 32768)
        self.commits: list[bytes] = []
        self.halts = 0
        self._chunks = list(bulk_chunks)

    def ctrl_get(self, bm_req_type, b_req, w_val, w_idx, length, timeout_ms=2000):
        selector = (w_val >> 8) & 0xFF
        if bm_req_type == 0xA1 and w_idx == winusb_ego.VS_INTF:
            return bytes(self.probe_bytes[:length])
        if selector == winusb_ego.SELECTOR_OUTPUT_MODE:
            return bytes([self.mode])
        if selector == winusb_ego.SELECTOR_EXPOSURE_TIME:
            return struct.pack("<II", self.exp_max, self.exp_min)
        if selector == winusb_ego.SELECTOR_CALIB_INFO:
            return struct.pack("<HHII", 2, 1, 0x12345678, 2053) + b"\x00\x00\x00\x00"
        raise AssertionError(f"unexpected ctrl_get: {bm_req_type:#x} {b_req:#x} {w_val:#x} {w_idx:#x}")

    def ctrl_set(self, bm_req_type, b_req, w_val, w_idx, payload, timeout_ms=2000):
        selector = (w_val >> 8) & 0xFF
        if bm_req_type == 0x21 and w_idx == winusb_ego.VS_INTF:
            if selector == winusb_ego.VS_PROBE_CONTROL:
                self.probe_bytes[:len(payload)] = payload
            elif selector == winusb_ego.VS_COMMIT_CONTROL:
                self.commits.append(bytes(payload))
            return len(payload)
        if selector == winusb_ego.SELECTOR_OUTPUT_MODE:
            self.mode = payload[0]
            return 1
        if selector == winusb_ego.SELECTOR_EXPOSURE_TIME:
            self.exp_max, self.exp_min = struct.unpack("<II", payload[:8])
            return 8
        raise AssertionError(f"unexpected ctrl_set: {bm_req_type:#x} {b_req:#x} {w_val:#x} {w_idx:#x}")

    def clear_halt_in(self):
        self.halts += 1

    def bulk_read(self, size, timeout_ms=500):
        import usb.core
        if self._chunks:
            return self._chunks.pop(0)
        raise usb.core.USBTimeoutError("timeout")


def test_winusb_control_and_capture_reassembles_split_idr_frame(monkeypatch):
    # Frame 0: split across 3 bulk transfers (SEI, SPS/PPS, IDR+EOF) with FID=0
    # Frame 1: single bulk transfer with FID=1 + EOF
    # Frame 2: ERR bit set -> empty payload with flags=1
    hdr = lambda fid, eof=False, err=False: bytes([12, (fid & 1) | (2 if eof else 0) | (0x40 if err else 0)]) + b"\x00" * 10
    chunks = [
        hdr(0, False) + b"\x00\x00\x00\x01\x06sei",
        hdr(0, False) + b"\x00\x00\x00\x01\x07sps\x00\x00\x00\x01\x08pps",
        hdr(0, True) + b"\x00\x00\x00\x01\x05idr",
        hdr(1, True) + b"\x00\x00\x00\x01\x01pframe",
        hdr(0, True, err=True) + b"\x00\x00\x00\x01\x01bad",
    ]
    fake = _FakeWinUsbHandle(chunks)
    monkeypatch.setattr(winusb_ego, "_acquire_handle", lambda dev: fake)
    monkeypatch.setattr(winusb_ego, "_release_handle", lambda h: None)
    monkeypatch.setattr(winusb_ego, "_find_h264_format_and_frame", lambda dev, w, h: (1, 1, 333333))

    ctrl = winusb_ego.WinUsbYctcControl("winusb:2:4", "unused.py")
    assert ctrl.set_output_mode("internal")["mode"] == 1
    assert ctrl.set_fixed_exposure_us(2000)["min_us"] == 2000
    assert ctrl.calib_info()["payload_crc32"] == 0x12345678

    cap = winusb_ego.WinUsbH264Capture("winusb:2:4", 3200, 1200, 30)
    prep = cap.prepare()
    assert prep["backend"] == "windows-winusb"
    assert prep["width"] == 3200 and prep["height"] == 1200
    cap.start()
    assert cap._read_size == 32768
    try:
        f0 = cap.read(1.0)
        f1 = cap.read(1.0)
        f2 = cap.read(1.0)
        assert f0 is not None and f0.sequence == 0 and f0.flags == 0
        assert f0.payload == b"\x00\x00\x00\x01\x06sei\x00\x00\x00\x01\x07sps\x00\x00\x00\x01\x08pps\x00\x00\x00\x01\x05idr"
        assert f1 is not None and f1.sequence == 1 and f1.payload == b"\x00\x00\x00\x01\x01pframe"
        assert f2 is not None and f2.sequence == 2 and f2.payload == b"" and f2.flags == 1
    finally:
        cap.close()
    assert len(fake.commits) == 1
    assert fake.halts >= 2  # clear before commit + clear on close


def test_windows_nori_find_matching():
    sdk = object.__new__(WindowsNoriSdk)
    sdk.device_count = 1
    sdk.devices = lambda: [{
        "sdk_id": 0, "vid": 0x1BCF, "pid": 0x2D4F,
        "location": r"\\?\usb#vid_1bcf&pid_2d4f#01.00.00#{a5dcbf10-6530-11d2-901f-00c04fb951ed}",
        "pdo": r"\Device\USBPDO-7", "friendly_name": "DECXIN CAMERA",
    }]
    assert sdk.find("decxin:0")["sdk_id"] == 0
    assert sdk.find("auto")["sdk_id"] == 0
    assert sdk.find(r"USB\VID_1BCF&PID_2D4F")["sdk_id"] == 0
