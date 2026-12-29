"""Deterministic worker, UVC polling and disk failure regressions, no hardware."""
import ctypes as C
import errno
import os
from pathlib import Path
import threading
from types import SimpleNamespace

import pytest

from collector.core import pipe_io
from collector.storage import durability
from collector.transports.libuvc import Frame, LibuvcCapture


@pytest.mark.skipif(os.name == "nt", reason="POSIX pipes")
def test_short_writes_would_block_and_interrupt(monkeypatch):
    read_fd, write_fd = os.pipe()
    original = os.write
    try:
        with os.fdopen(write_fd, "wb", buffering=0) as stream:
            writer = pipe_io.PipeWriter(SimpleNamespace(stdin=stream), "test", .5)
            attempts = iter((InterruptedError, BlockingIOError))

            def short(fd, view):
                if fd != write_fd:
                    return original(fd, view)
                exc = next(attempts, None)
                if exc:
                    raise exc()
                return original(fd, view[:3])

            monkeypatch.setattr(pipe_io.os, "write", short)
            writer.write_all(b"record one")
            writer.write_all(b"record two")
            assert os.read(read_fd, 20) == b"record onerecord two"
            with pytest.raises(TimeoutError, match="stalled"):
                writer.write_all(b"x" * 2_000_000)
            with pytest.raises(BrokenPipeError):
                writer.write_all(b"cannot append")
    finally:
        os.close(read_fd)


def test_blocking_pipe_short_write_timeout_and_kill(monkeypatch):
    # Also exercise the Windows path on POSIX, without changing os.name.
    monkeypatch.setattr(pipe_io, "_WINDOWS", True)
    received = bytearray()
    killed = threading.Event()

    def write(data):
        if data[0] == 0:
            killed.wait(3)
            return 0
        received.extend(data[:2])
        return len(data[:2])

    proc = SimpleNamespace(stdin=SimpleNamespace(write=write, close=lambda: None), kill=killed.set)
    writer = pipe_io.PipeWriter(proc, "mock", .1)
    try:
        writer.write_all(b"abcdefgh")
        assert received == b"abcdefgh"
        with pytest.raises(TimeoutError, match="stalled"):
            writer.write_all(b"\0")
        assert killed.is_set()
    finally:
        writer.close()


@pytest.mark.parametrize("result", [None, 0])
def test_no_write_progress_is_not_success(result):
    with pytest.raises(BrokenPipeError):
        pipe_io._blocking_write_all(SimpleNamespace(write=lambda data: result), b"payload")


@pytest.mark.parametrize("seconds,expected", [(0, -1), (-1, -1), (1e-7, -1),
                                              (1e-6, 1), (.05, 50000), (2500, 2**31 - 1)])
def test_uvc_poll_and_null_buffer(seconds, expected):
    from collector.platforms.linux.libuvc_decxin import LinuxLibuvcDecxinSdk
    calls = []
    null_frame = Frame(data=None, data_bytes=123)

    def poll(stream, ptr, timeout):
        calls.append(timeout)
        return -7

    cam = LibuvcCapture("virtual")
    cam.lib = SimpleNamespace(uvc_stream_get_frame=poll)
    assert cam.read(seconds) is None and not calls
    cam.started = True
    assert cam.read(seconds) is None and not calls
    cam.stream = C.c_void_p(1)
    assert cam.read(seconds) is None
    sdk = object.__new__(LinuxLibuvcDecxinSdk)
    sdk.lib = cam.lib
    sdk._cam = lambda _: SimpleNamespace(stream=cam.stream, streaming=True, lock=cam.lock)
    assert sdk.read_frame(1, seconds) is None
    assert calls == [expected, expected]

    def invalid(stream, ptr, timeout):
        C.cast(ptr, C.POINTER(C.POINTER(Frame)))[0] = C.pointer(null_frame)
        return 0

    cam.lib.uvc_stream_get_frame = invalid
    assert cam.read(seconds) is None


@pytest.mark.parametrize("code", [errno.EIO, errno.ENOSPC, errno.EINVAL])
def test_regular_file_fsync_errors_keep_path_and_errno(tmp_path, monkeypatch, code):
    def fail(fd):
        raise OSError(code, os.strerror(code))

    path = tmp_path / "frames.csv"
    monkeypatch.setattr(durability.os, "fsync", fail)
    with path.open("wb") as handle, pytest.raises(OSError) as raised:
        durability.flush_file(handle)
    assert raised.value.errno == code and str(path) in str(raised.value)
    with pytest.raises(OSError) as raised:
        durability.sync_path(path)
    assert raised.value.errno == code
    if os.name != "nt" and hasattr(os, "O_DIRECTORY"):
        if code == errno.EINVAL:
            durability.sync_path(tmp_path, directory=True)
        else:
            with pytest.raises(OSError):
                durability.sync_path(tmp_path, directory=True)


@pytest.mark.parametrize("code", [errno.EIO, errno.ENOSPC])
def test_failed_hand_sync_fails_recording(tmp_path, fast, quiet_log, monkeypatch, code):
    pytest.importorskip("pyarrow")
    from collector.core.session import run_session
    from collector.devices.glove.device import Glove
    from collector.devices.glove.simfw import SimGloveTransport
    from collector.devices.sim import SimSource

    real_sync = durability._sync

    def fail_parquet(fd, path, **kwargs):
        if Path(path).name == "data.parquet":
            raise OSError(code, os.strerror(code), str(path))
        return real_sync(fd, path, **kwargs)

    monkeypatch.setattr(durability, "_sync", fail_parquet)
    module = Glove("left", side="left", transport=SimGloveTransport(side="left"), settle_s=.01, probe_s=.5)
    manifest = run_session([SimSource(hz=60), module], tmp_path / "take", duration_s=.14,
                           settings=fast, log=quiet_log, storage={"format": "both", "video": False,
                                                                "isolate_writers": False})
    assert manifest["status"] == manifest["reference"]["status"] == "failed"
    assert any(f"Errno {code}" in err and "data.parquet" in err for err in manifest["errors"])
