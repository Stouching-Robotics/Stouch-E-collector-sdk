"""Unit tests for LibuvcCapture USB topology altselection and -51 negotiation retry."""
from __future__ import annotations

import os
from pathlib import Path
from unittest import mock

import pytest

from collector.transports.libuvc import (
    LibuvcCapture,
    _scoped_sonix_alt_env,
    recommend_sonix_alt,
)


def _mk_usb_dev(usb_devices: Path, name: str, vid: str, pid: str) -> Path:
    d = usb_devices / name
    d.mkdir(parents=True, exist_ok=True)
    (d / "idVendor").write_text(f"{vid}\n")
    (d / "idProduct").write_text(f"{pid}\n")
    return d


def test_recommend_sonix_alt_single_gripper_xhci(tmp_path: Path):
    usb_devices = tmp_path / "bus" / "usb" / "devices"
    _mk_usb_dev(usb_devices, "usb1", "1d6b", "0002")
    (usb_devices / "usb1" / "product").write_text("xHCI Host Controller\n")
    left = _mk_usb_dev(usb_devices, "1-3.3", "0c45", "636f")
    _mk_usb_dev(usb_devices, "1-3.4", "0c45", "636f")
    _mk_usb_dev(usb_devices, "1-3.2.2", "1bcf", "2d4f")

    assert recommend_sonix_alt(left, sysfs_root=tmp_path) == 4


def test_recommend_sonix_alt_dual_gripper_separate_xhci_root_ports(tmp_path: Path):
    usb_devices = tmp_path / "bus" / "usb" / "devices"
    _mk_usb_dev(usb_devices, "usb1", "1d6b", "0002")
    (usb_devices / "usb1" / "product").write_text("xHCI Host Controller\n")
    g1_left = _mk_usb_dev(usb_devices, "1-3.3", "0c45", "636f")
    _mk_usb_dev(usb_devices, "1-3.4", "0c45", "636f")
    g2_left = _mk_usb_dev(usb_devices, "1-4.3", "0c45", "636f")
    _mk_usb_dev(usb_devices, "1-4.4", "0c45", "636f")

    assert recommend_sonix_alt(g1_left, sysfs_root=tmp_path) == 4
    assert recommend_sonix_alt(g2_left, sysfs_root=tmp_path) == 4


def test_recommend_sonix_alt_dual_gripper_same_xhci_root_port(tmp_path: Path):
    usb_devices = tmp_path / "bus" / "usb" / "devices"
    _mk_usb_dev(usb_devices, "usb1", "1d6b", "0002")
    (usb_devices / "usb1" / "product").write_text("xHCI Host Controller\n")
    g1_left = _mk_usb_dev(usb_devices, "1-3.1.3", "0c45", "636f")
    _mk_usb_dev(usb_devices, "1-3.1.4", "0c45", "636f")
    _mk_usb_dev(usb_devices, "1-3.2.3", "0c45", "636f")
    _mk_usb_dev(usb_devices, "1-3.2.4", "0c45", "636f")

    assert recommend_sonix_alt(g1_left, sysfs_root=tmp_path) == 3


def test_recommend_sonix_alt_ehci_shared_bus(tmp_path: Path):
    usb_devices = tmp_path / "bus" / "usb" / "devices"
    _mk_usb_dev(usb_devices, "usb1", "1d6b", "0002")
    (usb_devices / "usb1" / "product").write_text("EHCI Host Controller\n")
    g1_left = _mk_usb_dev(usb_devices, "1-1.3", "0c45", "636f")
    _mk_usb_dev(usb_devices, "1-1.4", "0c45", "636f")
    _mk_usb_dev(usb_devices, "1-2.3", "0c45", "636f")

    assert recommend_sonix_alt(g1_left, sysfs_root=tmp_path) == 3


def test_recommend_sonix_alt_non_sonix_returns_none(tmp_path: Path):
    usb_devices = tmp_path / "bus" / "usb" / "devices"
    rgb = _mk_usb_dev(usb_devices, "1-3.2.2", "1bcf", "2d4f")
    assert recommend_sonix_alt(rgb, sysfs_root=tmp_path) is None


def test_scoped_sonix_alt_env_sets_restores_and_respects_override(monkeypatch):
    monkeypatch.delenv("LIBUVC_SONIX_ALT", raising=False)
    with _scoped_sonix_alt_env(3):
        assert os.environ.get("LIBUVC_SONIX_ALT") == "3"
    assert "LIBUVC_SONIX_ALT" not in os.environ

    with _scoped_sonix_alt_env(4):
        assert "LIBUVC_SONIX_ALT" not in os.environ

    monkeypatch.setenv("LIBUVC_SONIX_ALT", "4")
    with _scoped_sonix_alt_env(3):
        assert os.environ.get("LIBUVC_SONIX_ALT") == "4"
    assert os.environ.get("LIBUVC_SONIX_ALT") == "4"


def test_negotiate_mjpeg_mode_retries_on_minus_51():
    cap = LibuvcCapture("/dev/video0")
    cap._MODE_RETRY_DELAY_S = 0.0
    fake_lib = mock.MagicMock()
    fake_lib.uvc_get_stream_ctrl_format_size.side_effect = [-51, -51, 0]
    cap.lib = fake_lib

    cap._negotiate_mjpeg_mode()
    assert fake_lib.uvc_get_stream_ctrl_format_size.call_count == 3


def test_negotiate_mjpeg_mode_fails_fast_on_other_error():
    cap = LibuvcCapture("/dev/video0")
    cap._MODE_RETRY_DELAY_S = 0.0
    fake_lib = mock.MagicMock()
    fake_lib.uvc_get_stream_ctrl_format_size.return_value = -4
    cap.lib = fake_lib

    with pytest.raises(RuntimeError, match="libuvc MJPEG mode: -4"):
        cap._negotiate_mjpeg_mode()
    assert fake_lib.uvc_get_stream_ctrl_format_size.call_count == 1


def test_negotiate_mjpeg_mode_raises_after_exhausting_minus_51():
    cap = LibuvcCapture("/dev/video0")
    cap._MODE_RETRY_DELAY_S = 0.0
    fake_lib = mock.MagicMock()
    fake_lib.uvc_get_stream_ctrl_format_size.return_value = -51
    cap.lib = fake_lib

    with pytest.raises(RuntimeError, match="libuvc MJPEG mode: -51"):
        cap._negotiate_mjpeg_mode()
    assert fake_lib.uvc_get_stream_ctrl_format_size.call_count == cap._MODE_RETRY_ATTEMPTS
