"""Read-only Sonix SDK binding isolated from capture handles and C stdout."""
import ctypes as C
from pathlib import Path
import json
import os
import subprocess
import sys

from ...core.packet import CaptureError

_LIBRARY = Path(__file__).resolve().parents[3]/'vendor/sonix/linux-x86_64/libSonixCamera.so'


def read_flash(device, regions):
    # The vendor library owns global state and writes to C stdout. Keep both
    # inside one short-lived helper; it never touches the capture process's fds.
    try:
        result = subprocess.run([sys.executable,'-m',__name__,device,json.dumps(regions)],
                                capture_output=True,text=True,timeout=15)
    except subprocess.TimeoutExpired as exc:
        raise CaptureError(f'{device}: Sonix Flash read timed out after 15s') from exc
    if result.returncode:
        raise CaptureError(f'{device}: Sonix Flash helper failed: {result.stderr.strip()}')
    return {name:bytes.fromhex(data) for name,data in json.loads(result.stdout).items()}


def _read_flash(device, regions):
    path = Path(device).resolve(strict=True)
    index = int(path.name.removeprefix('video'))
    lib = C.CDLL(str(_LIBRARY))
    lib.SonixCam_Init.argtypes = [C.c_int]
    lib.SonixCam_Init.restype = C.c_bool
    lib.SonixCam_UnInit.argtypes = []
    lib.SonixCam_UnInit.restype = C.c_bool
    lib.SonixCam_SerialFlashRead.argtypes = [C.c_long,C.POINTER(C.c_ubyte),C.c_long]
    lib.SonixCam_SerialFlashRead.restype = C.c_bool
    if not lib.SonixCam_Init(index):
        raise CaptureError(f'{device}: Sonix Flash channel could not be opened')
    try:
        result = {}
        for name,(address,size) in regions.items():
            data = bytearray()
            for offset in range(0,size,8):
                buffer = (C.c_ubyte*8)()
                if not lib.SonixCam_SerialFlashRead(address+offset,buffer,8):
                    raise CaptureError(f'{device}: Flash read failed at 0x{address+offset:x}')
                data.extend(buffer)
            result[name] = bytes(data)
        return result
    finally:
        if not lib.SonixCam_UnInit():
            raise CaptureError(f'{device}: Sonix Flash channel could not be closed')


if __name__ == '__main__':
    output = os.dup(1)
    os.dup2(2,1)
    try:
        banks = _read_flash(sys.argv[1],json.loads(sys.argv[2]))
        C.CDLL(None).fflush(None)
        with os.fdopen(output,'w') as stream:
            json.dump({name:data.hex() for name,data in banks.items()},stream)
    except BaseException:
        C.CDLL(None).fflush(None)
        os.close(output)
        raise
