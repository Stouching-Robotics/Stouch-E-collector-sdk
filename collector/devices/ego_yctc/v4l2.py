"""YCTC control and frame-preserving Linux V4L2 H.264 acquisition.

Adapted from yctc-decxin-sync-capture 0.2.0.dev3 (adapters/yctc.py). The only
behavioural change is in V4l2H264Capture.read(): bad buffers are returned, not
raised.

The UVC kernel buffer is the capture boundary: no decoder or UI participates in
recording. V4L2 source sequence and driver timestamps are retained verbatim;
only valid camera SEI fields are labelled as exposure/trigger information.
The ctypes declarations follow Linux include/uapi/linux/videodev2.h.
"""
from __future__ import annotations

import ctypes as C
from dataclasses import asdict, dataclass
import errno
import json
import mmap
import os
from pathlib import Path
import select
import subprocess
import sys
import threading
import time
from typing import Any, Callable



from .control import YctcError, YctcControl
from ...platforms.clock import host_now_and_mono_offset_ns, host_time_ns


U32 = C.c_uint32


class Capability(C.Structure):
    _fields_ = [("driver", C.c_char * 16), ("card", C.c_char * 32),
                ("bus_info", C.c_char * 32), ("version", U32),
                ("capabilities", U32), ("device_caps", U32), ("reserved", U32 * 3)]


class PixelFormat(C.Structure):
    _fields_ = [(name, U32) for name in (
        "width", "height", "pixelformat", "field", "bytesperline", "sizeimage",
        "colorspace", "priv", "flags", "ycbcr_enc", "quantization", "xfer_func")]


class FormatUnion(C.Union):
    # v4l2_format's window member contains pointers; preserve native alignment.
    _fields_ = [("pix", PixelFormat), ("raw", C.c_ubyte * 200), ("alignment", C.c_void_p)]


class Format(C.Structure):
    _fields_ = [("type", U32), ("fmt", FormatUnion)]


class Fraction(C.Structure):
    _fields_ = [("numerator", U32), ("denominator", U32)]


class CaptureParameters(C.Structure):
    _fields_ = [("capability", U32), ("capturemode", U32),
                ("timeperframe", Fraction), ("extendedmode", U32),
                ("readbuffers", U32), ("reserved", U32 * 4)]


class ParametersUnion(C.Union):
    _fields_ = [("capture", CaptureParameters), ("raw", C.c_ubyte * 200)]


class StreamParameters(C.Structure):
    _fields_ = [("type", U32), ("parm", ParametersUnion)]


class RequestBuffers(C.Structure):
    _fields_ = [("count", U32), ("type", U32), ("memory", U32),
                ("capabilities", U32), ("flags", C.c_uint8),
                ("reserved", C.c_uint8 * 3)]


class Timeval(C.Structure):
    _fields_ = [("tv_sec", C.c_long), ("tv_usec", C.c_long)]


class Timecode(C.Structure):
    _fields_ = [("type", U32), ("flags", U32), ("frames", C.c_uint8),
                ("seconds", C.c_uint8), ("minutes", C.c_uint8),
                ("hours", C.c_uint8), ("userbits", C.c_uint8 * 4)]


class BufferMemory(C.Union):
    _fields_ = [("offset", U32), ("userptr", C.c_ulong),
                ("planes", C.c_void_p), ("fd", C.c_int32)]


class Buffer(C.Structure):
    _fields_ = [("index", U32), ("type", U32), ("bytesused", U32),
                ("flags", U32), ("field", U32), ("timestamp", Timeval),
                ("timecode", Timecode), ("sequence", U32), ("memory", U32),
                ("m", BufferMemory), ("length", U32), ("reserved2", U32),
                ("request_fd", C.c_int32)]


def _ioc(direction: int, number: int, data_type: Any) -> int:
    return (direction << 30) | (C.sizeof(data_type) << 16) | (ord("V") << 8) | number


VIDIOC_QUERYCAP = _ioc(2, 0, Capability)
VIDIOC_S_FMT = _ioc(3, 5, Format)
VIDIOC_REQBUFS = _ioc(3, 8, RequestBuffers)
VIDIOC_QUERYBUF = _ioc(3, 9, Buffer)
VIDIOC_QBUF = _ioc(3, 15, Buffer)
VIDIOC_DQBUF = _ioc(3, 17, Buffer)
VIDIOC_STREAMON = _ioc(1, 18, C.c_int)
VIDIOC_STREAMOFF = _ioc(1, 19, C.c_int)
VIDIOC_S_PARM = _ioc(3, 22, StreamParameters)
CAPTURE = 1
MEMORY_MMAP = 1
CAP_STREAMING = 0x04000000
CAP_DEVICE_CAPS = 0x80000000
H264 = int.from_bytes(b"H264", "little")
BUF_ERROR = 0x00000040
TIMESTAMP_MASK = 0x0000E000
TIMESTAMP_MONOTONIC = 0x00002000
TIMESTAMP_SOURCE_MASK = 0x00070000
TIMESTAMP_SOURCE_SOE = 0x00010000


class LinuxV4l2System:
    """Injectable syscall boundary; tests never need a camera or privileged fd."""

    @staticmethod
    def open(path: str) -> int:
        return os.open(path, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC)

    close = staticmethod(os.close)
    monotonic_ns = staticmethod(host_time_ns)
    host_now_and_mono_offset_ns = staticmethod(host_now_and_mono_offset_ns)

    @staticmethod
    def ioctl(fd: int, request: int, value: Any) -> None:
        import fcntl
        data = bytearray(C.string_at(C.addressof(value), C.sizeof(value)))
        while True:
            try:
                fcntl.ioctl(fd, request, data, True)
                break
            except InterruptedError:
                continue
        C.memmove(C.addressof(value), bytes(data), len(data))

    @staticmethod
    def map_buffer(fd: int, length: int, offset: int) -> mmap.mmap:
        return mmap.mmap(fd, length, flags=mmap.MAP_SHARED,
                         prot=mmap.PROT_READ | mmap.PROT_WRITE, offset=offset)

    @staticmethod
    def wait_readable(fd: int, timeout_s: float) -> bool:
        ready, _, _ = select.select([fd], [], [], timeout_s)
        return bool(ready)


@dataclass(frozen=True)
class RawV4l2Frame:
    payload: bytes
    sequence: int
    received_monotonic_ns: int
    driver_timestamp_ns: int
    driver_timestamp_clock: str
    driver_timestamp_source: str
    flags: int


class V4l2H264Capture:
    """Single-plane UVC MMAP capture. One dequeue becomes one immutable packet."""

    def __init__(self, device: str, width: int, height: int, fps: int = 30,
                 *, buffer_count: int = 32, system: Any = None):
        if min(width, height, fps) <= 0 or buffer_count < 2:
            raise ValueError("Positive dimensions/fps and at least two buffers required")
        self.device, self.width, self.height, self.fps = device, width, height, fps
        self.buffer_count = buffer_count
        self.system = system or LinuxV4l2System()
        self.fd: int | None = None
        self.buffers: list[Any] = []
        self.streaming = False
        self.capabilities: dict[str, Any] = {}

    def _ioctl(self, request: int, value: Any) -> None:
        if self.fd is None:
            raise YctcError("V4L2 device is not open")
        self.system.ioctl(self.fd, request, value)

    @staticmethod
    def _buffer(index: int = 0) -> Buffer:
        value = Buffer()
        value.index, value.type, value.memory = index, CAPTURE, MEMORY_MMAP
        return value

    def prepare(self) -> dict[str, Any]:
        if self.fd is not None:
            raise YctcError("V4L2 capture already prepared")
        self.fd = self.system.open(self.device)
        try:
            capability = Capability()
            self._ioctl(VIDIOC_QUERYCAP, capability)
            caps = capability.device_caps if capability.capabilities & CAP_DEVICE_CAPS else capability.capabilities
            if caps & (CAPTURE | CAP_STREAMING) != CAPTURE | CAP_STREAMING:
                raise YctcError("YCTC node must support single-plane capture and streaming")
            fmt = Format()
            fmt.type = CAPTURE
            fmt.fmt.pix.width, fmt.fmt.pix.height = self.width, self.height
            fmt.fmt.pix.pixelformat = H264
            self._ioctl(VIDIOC_S_FMT, fmt)
            if (fmt.fmt.pix.width, fmt.fmt.pix.height, fmt.fmt.pix.pixelformat) != (self.width, self.height, H264):
                raise YctcError("Camera rejected requested H264 resolution")
            parameters = StreamParameters()
            parameters.type = CAPTURE
            parameters.parm.capture.timeperframe.numerator = 1
            parameters.parm.capture.timeperframe.denominator = self.fps
            self._ioctl(VIDIOC_S_PARM, parameters)
            interval = parameters.parm.capture.timeperframe
            if not interval.numerator or interval.denominator != self.fps * interval.numerator:
                raise YctcError("YCTC rejected requested frame rate")
            requested = RequestBuffers()
            requested.count, requested.type, requested.memory = self.buffer_count, CAPTURE, MEMORY_MMAP
            self._ioctl(VIDIOC_REQBUFS, requested)
            if requested.count < 2 or requested.count > 1024:
                raise YctcError(f"Unexpected V4L2 buffer count: {requested.count}")
            for index in range(requested.count):
                buffer = self._buffer(index)
                self._ioctl(VIDIOC_QUERYBUF, buffer)
                if not buffer.length:
                    raise YctcError("V4L2 returned an empty buffer")
                self.buffers.append(self.system.map_buffer(self.fd, buffer.length, buffer.m.offset))
                self._ioctl(VIDIOC_QBUF, buffer)
            self.capabilities = {
                "device": self.device, "driver": bytes(capability.driver).decode(errors="replace"),
                "card": bytes(capability.card).decode(errors="replace"),
                "bus_info": bytes(capability.bus_info).decode(errors="replace"),
                "width": self.width, "height": self.height, "fps": self.fps,
                "encoding": "h264", "buffer_count": len(self.buffers),
            }
            return dict(self.capabilities)
        except BaseException:
            self.close()
            raise

    def start(self) -> None:
        if self.fd is None or not self.buffers:
            raise YctcError("Prepare YCTC capture before starting")
        if self.streaming:
            raise YctcError("YCTC capture already running")
        self._ioctl(VIDIOC_STREAMON, C.c_int(CAPTURE))
        self.streaming = True

    def read(self, timeout_s: float = 0.5) -> RawV4l2Frame | None:
        if not self.streaming or self.fd is None:
            raise YctcError("YCTC capture is not running")
        if timeout_s < 0:
            raise ValueError("Timeout must be nonnegative")
        if not self.system.wait_readable(self.fd, timeout_s):
            return None
        buffer = self._buffer()
        try:
            self._ioctl(VIDIOC_DQBUF, buffer)
        except OSError as exc:
            if exc.errno == errno.EAGAIN:
                return None
            raise
        if hasattr(self.system, "host_now_and_mono_offset_ns"):
            received_ns, mono_offset_ns = self.system.host_now_and_mono_offset_ns()
        else:
            received_ns, mono_offset_ns = self.system.monotonic_ns(), 0
        try:
            if buffer.index >= len(self.buffers):
                raise YctcError("V4L2 returned an invalid buffer index")
            mapped = self.buffers[buffer.index]
            if buffer.bytesused > len(mapped):
                raise YctcError("V4L2 bytesused exceeds mapped buffer size")
            # Error-flagged or empty buffers are returned (with an empty payload)
            # instead of raised: the device layer counts them during start-up and
            # records the count in the manifest, and treats them as fatal later.
            bad = bool(buffer.flags & BUF_ERROR) or not buffer.bytesused
            payload = b"" if bad else bytes(mapped[:buffer.bytesused])
            driver_ns = int(buffer.timestamp.tv_sec) * 1_000_000_000 + int(buffer.timestamp.tv_usec) * 1000
            clock = "monotonic" if buffer.flags & TIMESTAMP_MASK == TIMESTAMP_MONOTONIC else "unknown"
            if clock == "monotonic" and driver_ns > 0 and mono_offset_ns:
                driver_ns += mono_offset_ns
            source_bits = buffer.flags & TIMESTAMP_SOURCE_MASK
            source = "start_of_exposure" if source_bits == TIMESTAMP_SOURCE_SOE else ("end_of_frame" if source_bits == 0 else "unknown")
            return RawV4l2Frame(payload, int(buffer.sequence), received_ns,
                                driver_ns, clock, source, int(buffer.flags))
        finally:
            # Copy the payload before requeue; consumers never reference live mmap.
            self._ioctl(VIDIOC_QBUF, self._buffer(int(buffer.index)))

    def close(self) -> None:
        errors: list[Exception] = []
        if self.fd is not None and self.streaming:
            try:
                self._ioctl(VIDIOC_STREAMOFF, C.c_int(CAPTURE))
            except Exception as exc:
                errors.append(exc)
        self.streaming = False
        for mapped in self.buffers:
            try:
                mapped.close()
            except Exception as exc:
                errors.append(exc)
        self.buffers.clear()
        if self.fd is not None:
            try:
                self.system.close(self.fd)
            except Exception as exc:
                errors.append(exc)
            self.fd = None
        if errors:
            raise YctcError("YCTC cleanup failed: " + "; ".join(str(e) for e in errors))
