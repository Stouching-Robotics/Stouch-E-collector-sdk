"""Restore only the kernel interfaces displaced by this capture after USB close."""
import fcntl
import os
from pathlib import Path
import struct
import time

from ...core.packet import CaptureError

_IOCTL = struct.Struct('@iiP')  # struct usbdevfs_ioctl, linux/usbdevice_fs.h
USBDEVFS_IOCTL = (3<<30)|(_IOCTL.size<<16)|(ord('U')<<8)|18
USBDEVFS_CONNECT = (ord('U')<<8)|23


class KernelDriverLease:
    def __init__(self, usb_path):
        usb = Path(usb_path).resolve(strict=True)
        bus,address = int((usb/'busnum').read_text()),int((usb/'devnum').read_text())
        self.device = f'/dev/bus/usb/{bus:03d}/{address:03d}'
        self.interfaces = []
        for path in sorted(usb.glob(usb.name+':*')):
            driver = path/'driver'
            if driver.exists():
                self.interfaces.append((path,int((path/'bInterfaceNumber').read_text(),16),driver.resolve().name))

    def restore(self):
        if not self.interfaces:
            return
        missing = [(p, idx, exp) for p, idx, exp in self.interfaces if not (p / 'driver').exists()]
        if not missing:
            return
        try:
            fd = os.open(self.device, os.O_RDWR | os.O_CLOEXEC)
        except PermissionError as exc:
            raise CaptureError(
                f"USB 设备权限不足（{self.device}）：请在「查找设备」中点击「配置 USB 权限」或运行 sudo ./setup_usb_permissions.sh 后重试"
            ) from exc
        try:
            errors = []
            for path, index, expected in missing:
                driver = path / 'driver'
                if not driver.exists():
                    # libuvc's early attach returns BUSY while its USB handle is
                    # open. Restore after uvc_close/uvc_exit released that handle.
                    try:
                        fcntl.ioctl(fd, USBDEVFS_IOCTL, bytearray(_IOCTL.pack(index, USBDEVFS_CONNECT, 0)), True)
                    except OSError:
                        pass
                if not driver.exists():
                    probe = Path('/sys/bus/usb/drivers_probe')
                    if probe.exists():
                        try:
                            probe.write_bytes(path.name.encode('ascii'))
                        except OSError:
                            pass
                deadline = time.monotonic() + 0.5
                while not driver.exists() and time.monotonic() < deadline:
                    time.sleep(0.02)
                if not driver.exists() or driver.resolve().name != expected:
                    errors.append(f'{path.name}: expected kernel driver {expected} after capture close')
            if errors:
                raise CaptureError('; '.join(errors))
        finally:
            os.close(fd)
