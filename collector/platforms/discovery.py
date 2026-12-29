"""Operating-system boundary for discovery; never imports another OS backend."""
import sys


def inventory():
    if sys.platform.startswith('linux'):
        from .linux.discovery import inventory as read
        return read()
    if sys.platform == 'win32':
        from .windows.discovery import inventory as read
        return read()
    raise NotImplementedError(f'USB topology discovery is not implemented for {sys.platform}')


def sightac_flash(device, regions):
    if sys.platform.startswith('linux'):
        from .board import current_board, normalize_arch
        board = current_board()
        if (board is not None and board.sightac_flash_backend() == 'uvc_xu') or normalize_arch() != 'x86_64':
            from .board.sonix_xu import read_flash
            return read_flash(device, regions)
        from .linux.sonix import read_flash
        return read_flash(device, regions)
    if sys.platform == 'win32':
        from .windows.sonix import read_flash
        return read_flash(device, regions)
    raise NotImplementedError(f'Sightac Flash reads are not implemented for {sys.platform}')
