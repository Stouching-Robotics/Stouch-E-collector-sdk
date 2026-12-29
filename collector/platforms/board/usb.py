"""Embedded Linux USB topology resolution and kernel driver handoff.

Handles both PCI-hosted (x86_64) and platform-bus-hosted (ARM/SoC) USB paths,
including udev ``by-path`` names with ``-usb-0:`` or ``-usbv2-0:``, bare sysfs
USB port names (``1-1.4``), and safe ``drivers_probe`` re-binding to ``uvcvideo``
after libuvc detaches an interface.
"""
from __future__ import annotations

from pathlib import Path
import os
import re
import time

from ...core.packet import CaptureError

_BY_PATH_RE = re.compile(r'^(?:pci|platform)-(.+?)-usb(?:v2)?-0:([^:]+):')
_USB_PORT_RE = re.compile(r'^\d+-\d+(?:\.\d+)*$')


def _read_hex(device_dir: Path, name: str) -> int | None:
    target = device_dir / name
    if not target.is_file():
        return None
    try:
        return int(target.read_text().strip(), 16)
    except (OSError, ValueError):
        return None


def resolve_usb_device(device: str, *, sysfs_root: str | Path = '/sys') -> Path:
    """Resolve a video node, udev by-path, or USB port spec to its sysfs USB device dir.

    Works even when ``uvcvideo`` is currently detached (so ``/dev/videoN`` or
    the ``by-path`` symlink no longer exists), as long as the controller and
    port can be parsed from the path string.
    """
    sysfs = Path(sysfs_root)
    usb_devices = sysfs / 'bus' / 'usb' / 'devices'
    text = str(device).strip()
    if text.startswith('usb:'):
        text = text[4:]

    # 1. Direct sysfs USB device path or bare USB port name (e.g. "1-1.4").
    direct = Path(text)
    if (direct / 'busnum').is_file() and (direct / 'devnum').is_file():
        return direct.resolve()
    if _USB_PORT_RE.fullmatch(text):
        candidate = usb_devices / text
        if (candidate / 'busnum').is_file() and (candidate / 'devnum').is_file():
            return candidate.resolve()
        raise CaptureError(f'{device}: USB device not found in {usb_devices}')

    # 2. udev /dev/v4l/by-path/... (supports both pci-* and platform-*, -usb-0: and -usbv2-0:).
    if '/by-path/' in text:
        name = Path(text).name
        match = _BY_PATH_RE.match(name)
        if match:
            controller, port = match.group(1), match.group(2)
            if usb_devices.is_dir():
                for candidate in sorted(usb_devices.iterdir()):
                    if ':' in candidate.name or not candidate.name.endswith('-' + port):
                        continue
                    resolved = candidate.resolve()
                    if controller in resolved.parts:
                        return resolved
        # Fall through to symlink resolution if the node currently exists.

    # 3. Concrete /dev/videoN node (or existing symlink to one).
    node = Path(os.path.realpath(text))
    link = sysfs / 'class' / 'video4linux' / node.name / 'device'
    if not link.exists():
        raise CaptureError(f'{device}: cannot resolve video node to a USB device in {sysfs}')
    resolved = link.resolve()
    for parent in (resolved, *resolved.parents):
        if (parent / 'busnum').is_file() and (parent / 'devnum').is_file():
            return parent
    raise CaptureError(f'{device}: no USB parent found above {resolved}')


def video_node_for_usb(usb_path: str | Path, *, interface_suffix: str = '1.0',
                       sysfs_root: str | Path = '/sys') -> str | None:
    """Return the capture ``/dev/videoN`` (index 0) bound to a USB device interface."""
    sysfs = Path(sysfs_root)
    usb = Path(usb_path).resolve()
    iface_name = f'{usb.name}:{interface_suffix}'
    v4l_dir = sysfs / 'class' / 'video4linux'
    if not v4l_dir.is_dir():
        return None
    for entry in sorted(v4l_dir.glob('video*')):
        idx_file = entry / 'index'
        dev_link = entry / 'device'
        if not idx_file.is_file() or not dev_link.exists():
            continue
        try:
            if int(idx_file.read_text().strip()) != 0:
                continue
        except (OSError, ValueError):
            continue
        target = dev_link.resolve()
        if target.name == iface_name or usb in target.parents:
            return '/dev/' + entry.name
    return None


def _driver_name(driver_link: Path) -> str | None:
    if not driver_link.exists():
        return None
    return driver_link.resolve().name


def ensure_uvcvideo_bound(usb_path: str | Path, *, expected_vid: int, expected_pid: int,
                          interface_suffix: str = '1.0',
                          sysfs_root: str | Path = '/sys',
                          timeout_s: float = 1.0) -> bool:
    """Ensure the specified USB interface is bound to ``uvcvideo`` before control SDK access.

    Mirrors the validated ``decxin_usb_handoff.c`` safety rules:
    - Verifies ``idVendor`` and ``idProduct`` strictly before writing sysfs.
    - Never hijacks an interface owned by a different kernel driver.
    - Uses ``/sys/bus/usb/drivers_probe`` (no USB reset / re-enumeration) when
      the interface was left detached after a ``libuvc`` session.

    Returns True if ``drivers_probe`` was triggered to restore binding, False if
    ``uvcvideo`` was already bound.
    """
    sysfs = Path(sysfs_root)
    usb = resolve_usb_device(str(usb_path), sysfs_root=sysfs)
    vid = _read_hex(usb, 'idVendor')
    pid = _read_hex(usb, 'idProduct')
    if (vid, pid) != (expected_vid, expected_pid):
        raise CaptureError(
            f'{usb.name}: USB identity {vid:#06x}:{pid:#06x} does not match '
            f'expected {expected_vid:#06x}:{expected_pid:#06x}; refusing driver handoff'
            if vid is not None and pid is not None else
            f'{usb.name}: unable to read USB VID/PID; refusing driver handoff'
        )
    interface = f'{usb.name}:{interface_suffix}'
    driver_link = usb / interface / 'driver'
    current = _driver_name(driver_link)
    if current == 'uvcvideo':
        return False
    if current is not None:
        raise CaptureError(
            f'{interface}: interface is bound to {current!r}, not uvcvideo; refusing hijack'
        )
    probe = sysfs / 'bus' / 'usb' / 'drivers_probe'
    try:
        with probe.open('wb') as handle:
            handle.write(interface.encode('ascii'))
    except OSError as exc:
        raise CaptureError(f'{interface}: failed to trigger drivers_probe: {exc}') from exc

    deadline = time.monotonic() + max(0.05, float(timeout_s))
    while True:
        current = _driver_name(driver_link)
        if current == 'uvcvideo':
            return True
        if current is not None:
            raise CaptureError(f'{interface}: rebound to unexpected driver {current!r}')
        if time.monotonic() >= deadline:
            raise CaptureError(f'{interface}: uvcvideo driver did not bind within {timeout_s:g}s')
        time.sleep(0.02)
