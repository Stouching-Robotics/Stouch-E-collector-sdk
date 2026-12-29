"""ESP32 persisted stereo binding; QF is a read-only command."""
import time

from ...core.packet import CaptureError
from ...transports.serial import SerialTransport


def read_stereo_binding(port, timeout_s=2.0):
    transport = SerialTransport(port)
    transport.open()
    try:
        transport.write(b'QF\r\n')
        pending = bytearray()
        deadline = time.monotonic()+timeout_s
        while time.monotonic() < deadline:
            pending.extend(transport.read(4096,min(0.1,max(0,deadline-time.monotonic()))))
            while b'\n' in pending:
                line,_,remaining = pending.partition(b'\n')
                pending = bytearray(remaining)
                if line.startswith(b'FAYS_SERIAL:'):
                    serial = line.split(b':',1)[1].strip().decode('ascii')
                    if not serial:
                        raise CaptureError(f'{port}: ESP32 stereo binding is empty')
                    return serial
                if line.startswith(b'ERR '):
                    raise CaptureError(f'{port}: {line.decode("ascii",errors="replace")}')
        raise CaptureError(f'{port}: no QF stereo-binding response in {timeout_s:g}s')
    finally:
        transport.close()
