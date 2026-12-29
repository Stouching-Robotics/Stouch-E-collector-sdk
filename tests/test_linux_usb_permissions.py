"""Tests for Linux USB driver lease restore and clear USB permission errors."""
from __future__ import annotations

import os
from pathlib import Path
from unittest import mock

import pytest

from collector.core.packet import CaptureError
from collector.platforms.linux.libuvc_decxin import LinuxLibuvcDecxinSdk
from collector.platforms.linux.usb import KernelDriverLease
from collector.transports.libuvc import LibuvcCapture


def _make_fake_usb_tree(tmp_path: Path, *, with_driver: bool = True) -> Path:
    usb = tmp_path / "3-1"
    usb.mkdir()
    (usb / "busnum").write_text("3\n", encoding="ascii")
    (usb / "devnum").write_text("11\n", encoding="ascii")
    iface = usb / "3-1:1.0"
    iface.mkdir()
    (iface / "bInterfaceNumber").write_text("00\n", encoding="ascii")
    drv_target = tmp_path / "uvcvideo"
    drv_target.mkdir()
    if with_driver:
        (iface / "driver").symlink_to(drv_target)
    return usb


def test_restore_skips_os_open_when_drivers_still_bound(tmp_path: Path):
    usb = _make_fake_usb_tree(tmp_path, with_driver=True)
    lease = KernelDriverLease(usb)
    assert lease.device == "/dev/bus/usb/003/011"
    with mock.patch("collector.platforms.linux.usb.os.open") as mocked_open:
        lease.restore()
    mocked_open.assert_not_called()


def test_restore_reports_actionable_permission_error_when_driver_missing(tmp_path: Path):
    usb = _make_fake_usb_tree(tmp_path, with_driver=True)
    lease = KernelDriverLease(usb)
    # Simulate kernel driver detached during capture
    (usb / "3-1:1.0" / "driver").unlink()
    with mock.patch("collector.platforms.linux.usb.os.open", side_effect=PermissionError(13, "权限不够", lease.device)):
        with pytest.raises(CaptureError, match="USB 设备权限不足"):
            lease.restore()


def test_libuvc_access_error_gives_chinese_hint():
    cap = LibuvcCapture("/dev/video0")
    with pytest.raises(RuntimeError, match="setup_usb_permissions.sh"):
        cap.check(-3, "open")
    with pytest.raises(CaptureError, match="setup_usb_permissions.sh"):
        LinuxLibuvcDecxinSdk._check(-3, "open(3-1)")
