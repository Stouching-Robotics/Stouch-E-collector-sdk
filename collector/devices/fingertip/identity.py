"""Identify the shared STM32 wire shell by a ping, without starting acquisition."""
import struct
import time

from ...core.packet import CaptureError
from ...platforms.clock import host_time_ns
from ...transports.serial import SerialTransport
from . import protocol


def read_identity(port, timeout_s=1.5):
    transport = SerialTransport(port)
    transport.open()
    parser = protocol.FrameParser()
    challenge = struct.pack('<HQ',0,host_time_ns()//1000)
    try:
        deadline = time.monotonic()+timeout_s
        retry_at=0
        while time.monotonic() < deadline:
            if time.monotonic()>=retry_at:
                transport.write(protocol.ping_request(challenge))
                retry_at=time.monotonic()+0.3
            for frame in parser.feed(transport.read(4096,0.05)):
                if frame.kind != protocol.TYPE_PING_ACK or not frame.payload.startswith(challenge):
                    continue
                family = frame.version[:2]
                if family in ((0, 0), (0, 2)):
                    kind = 'fingertip'
                elif family in ((1, 2), (1, 4), (2, 0)):
                    kind = 'glove'
                else:
                    raise CaptureError(f'{port}: unrecognized STM32 firmware {frame.version_text}')
                return {'type':kind,'firmware':frame.version_text,'side':protocol.side_from_version(frame.version)}
        raise CaptureError(f'{port}: no valid STM32 ping response in {timeout_s:g}s')
    finally:
        transport.close()
