"""OS-specific ownership of kernel USB interfaces used by native capture."""
import sys


def kernel_driver_lease(usb_path):
    if sys.platform.startswith('linux'):
        from .linux.usb import KernelDriverLease
        return KernelDriverLease(usb_path)
    if sys.platform == 'win32':
        from .windows.usb import WindowsKernelDriverLease
        return WindowsKernelDriverLease(usb_path)
    raise NotImplementedError(f'kernel USB driver ownership is not implemented for {sys.platform}')
