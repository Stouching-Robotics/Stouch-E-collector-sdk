"""Architecture-independent Linux UVC XU Sightac/Sonix Flash reader.

Implements the validated Sonix XU protocol (identical to RV1126 tactile_flash.cpp)
using standard Linux ``UVCIOC_CTRL_QUERY`` ioctls on ``/dev/videoN``. Requires no
vendor shared library, so it works identically on aarch64, arm32, and x86_64.
"""
from __future__ import annotations

import ctypes as C
import fcntl
import os
from typing import Callable

from ...core.packet import CaptureError

UVC_SET_CUR = 0x01
UVC_GET_CUR = 0x81

# Validated Sonix chip ID allowlist; never issue Flash reads to unknown devices.
_KNOWN_SONIX_CHIPS = frozenset({
    0x00, 0x01, 0x04, 0x15, 0x16, 0x22, 0x23, 0x25, 0x32, 0x33,
    0x56, 0x70, 0x71, 0x75, 0x76, 0x83, 0x85, 0x86, 0x87, 0x88,
    0x89, 0x90, 0x92, 0x98, 0x99,
})

_MAX_FLASH_ADDRESS = 0x50000
_CHUNK_BYTES = 8


class _UvcXuControlQuery(C.Structure):
    _fields_ = [
        ('unit', C.c_uint8),
        ('selector', C.c_uint8),
        ('query', C.c_uint8),
        ('size', C.c_uint16),
        ('data', C.c_void_p),
    ]


# _IOWR('u', 0x21, struct uvc_xu_control_query)
UVCIOC_CTRL_QUERY = (3 << 30) | (C.sizeof(_UvcXuControlQuery) << 16) | (ord('u') << 8) | 0x21

XuQueryFn = Callable[[int, int, int, bytearray], bool]


def _make_ioctl_query(fd: int) -> XuQueryFn:
    def _query(unit: int, selector: int, req: int, buf: bytearray) -> bool:
        raw = (C.c_uint8 * len(buf)).from_buffer(buf)
        struct = _UvcXuControlQuery(
            unit=unit,
            selector=selector,
            query=req,
            size=len(buf),
            data=C.addressof(raw),
        )
        try:
            fcntl.ioctl(fd, UVCIOC_CTRL_QUERY, struct, True)
            return True
        except OSError:
            return False
    return _query


class _SonixXuReader:
    def __init__(self, query: XuQueryFn):
        self.query = query
        self.unit = 3

    def write_register(self, address: int, value: int) -> bool:
        buf = bytearray([address & 0xFF, (address >> 8) & 0xFF, value & 0xFF, 0])
        return self.query(self.unit, 1, UVC_SET_CUR, buf)

    def read_register(self, address: int) -> int | None:
        buf = bytearray([address & 0xFF, (address >> 8) & 0xFF, 0, 0xFF])
        if not self.query(self.unit, 1, UVC_SET_CUR, buf):
            return None
        if not self.query(self.unit, 1, UVC_GET_CUR, buf):
            return None
        return buf[2]

    def find_unit(self) -> bool:
        for unit in (3, 4):
            self.unit = unit
            value = self.read_register(0x101F)
            if value is None:
                continue
            if value == 0xAA:
                a = self.read_register(0x80F0)
                b = self.read_register(0x80F1)
                c = self.read_register(0x80F3)
                if a is None or b is None or c is None:
                    continue
                value = a
            if value in _KNOWN_SONIX_CHIPS:
                return True
        return False

    def prepare(self) -> bool:
        return (
            self.find_unit()
            and self.write_register(0x8045, 10)
            and self.write_register(0x8E10, 1)
        )

    def read_block(self, address: int, length: int) -> bytes | None:
        if length <= 0 or length > 64 or address < 0 or address + length > _MAX_FLASH_ADDRESS:
            return None
        for offset in range(4):
            if not self.write_register(0x337 + offset, 0) or not self.write_register(0x33B + offset, 0):
                return None
        if not self.write_register(0x335, 0):
            return None
        buf = bytearray(64)
        end = address + length
        for index in range(4):
            buf[index] = (address >> (index * 8)) & 0xFF
            buf[6 + index] = (end >> (index * 8)) & 0xFF
        buf[4] = 0x80
        buf[5] = length
        buf[10] = 0x0B
        buf[11] = 1
        if not self.query(self.unit, 6, UVC_SET_CUR, buf):
            return None
        if not self.query(self.unit, 6, UVC_GET_CUR, buf):
            return None
        return bytes(buf[:length])


def read_flash(device: str, regions: dict[str, tuple[int, int]], *,
               query: XuQueryFn | None = None) -> dict[str, bytes]:
    """Read raw Flash regions from a Sonix/Sightac camera via Linux UVC XU ioctl."""
    fd = None
    if query is None:
        try:
            fd = os.open(device, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC)
        except OSError as exc:
            raise CaptureError(f'{device}: cannot open Sightac UVC XU node: {exc}') from exc
        query = _make_ioctl_query(fd)
    try:
        reader = _SonixXuReader(query)
        if not reader.prepare():
            raise CaptureError(f'{device}: Sonix UVC XU chip probe or flash prepare failed')
        result: dict[str, bytes] = {}
        for name, (address, size) in regions.items():
            data = bytearray()
            offset = 0
            while offset < size:
                step = min(_CHUNK_BYTES, size - offset)
                chunk = reader.read_block(address + offset, step)
                if chunk is None:
                    raise CaptureError(f'{device}: Sightac UVC XU flash read failed at 0x{address + offset:x}')
                data.extend(chunk)
                offset += step
            result[name] = bytes(data)
        return result
    finally:
        if fd is not None:
            os.close(fd)
