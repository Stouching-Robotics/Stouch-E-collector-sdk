"""Select camera I/O without importing another platform's runtime libraries."""
import os
import sys


def ego_capture(device, width, height, fps, buffer_count):
    if sys.platform == 'win32':
        from .windows.winusb_ego import WinUsbH264Capture, is_winusb_yctc
        if is_winusb_yctc(device):
            return WinUsbH264Capture(device, width, height, fps, buffer_count=buffer_count)
        from .windows.ego import DirectShowH264Capture
        return DirectShowH264Capture(device, width, height, fps, buffer_count=buffer_count)
    if sys.platform.startswith('linux'):
        from ..devices.ego_yctc.v4l2 import V4l2H264Capture
        return V4l2H264Capture(device, width, height, fps, buffer_count=buffer_count)
    raise NotImplementedError(f'ego capture is not implemented for {sys.platform}')


def ego_control(device, sdk_script):
    if sys.platform == 'win32':
        from .windows.winusb_ego import WinUsbYctcControl, is_winusb_yctc
        if is_winusb_yctc(device):
            return WinUsbYctcControl(device, sdk_script)
        from .windows.ego import WindowsYctcControl
        return WindowsYctcControl(device, sdk_script)
    if sys.platform.startswith('linux'):
        from ..devices.ego_yctc.control import YctcControl
        return YctcControl(device, sdk_script)
    raise NotImplementedError(f'ego control is not implemented for {sys.platform}')


def tactile_capture(device, width=640, height=480, fps=30):
    if sys.platform == 'win32':
        from .windows.tactile import WindowsLibusbTactileCapture
        return WindowsLibusbTactileCapture(device, width, height, fps)
    if sys.platform.startswith('linux'):
        from ..transports.libuvc import LibuvcCapture
        return LibuvcCapture(device, width, height, fps)
    raise NotImplementedError(f'tactile capture is not implemented for {sys.platform}')


def decxin_backend(requested='auto'):
    if requested not in ('auto', 'nori', 'nori_control_libuvc'):
        raise ValueError("DECXIN backend must be 'auto', 'nori', or 'nori_control_libuvc'")
    if requested != 'auto':
        return requested
    env_req = os.environ.get('COLLECTOR_DECXIN_BACKEND', '').strip().lower()
    if env_req in ('nori', 'nori_control_libuvc'):
        return env_req
    if sys.platform.startswith('linux'):
        from .board import current_board
        board = current_board()
        if board is not None:
            return board.decxin_backend()
    return 'nori'


def decxin_capture(*, name, device, width, height, mode_fps, sync_mode, exposure_us,
                   backend='auto', sdk_library=None, sysfs_root='/sys',
                   location=None, sdk=None):
    if sdk is not None:
        return None
    selected = decxin_backend(backend)
    if not sys.platform.startswith('linux'):
        if selected == 'nori':
            return None
        raise NotImplementedError(f'DECXIN backend {selected!r} is only supported on Linux')
    from .board import current_board
    board = current_board()
    if board is not None:
        custom = board.create_decxin_capture(
            name=name, device=device, width=width, height=height,
            mode_fps=mode_fps, sync_mode=sync_mode, exposure_us=exposure_us,
            backend=selected, sdk_library=sdk_library, sysfs_root=sysfs_root,
            location=location, sdk=sdk,
        )
        if custom is not None:
            return custom
    if selected == 'nori':
        return None
    from .board.models.rv1126b.decxin import DecxinHybridCapture
    return DecxinHybridCapture(
        name=name, device=device, width=width, height=height,
        mode_fps=mode_fps, sync_mode=sync_mode, exposure_us=exposure_us,
        sdk_library=sdk_library, sysfs_root=sysfs_root, location=location,
    )
