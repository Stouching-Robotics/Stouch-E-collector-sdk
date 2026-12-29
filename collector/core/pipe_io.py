"""Deadline-bound writes to a single producer's unbuffered subprocess pipe."""
from __future__ import annotations

import os
import select
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeout

_WINDOWS = os.name == "nt"


def _blocking_write_all(stream, data):
    remaining = memoryview(data)
    while remaining:
        try:
            count = stream.write(remaining)
        except InterruptedError:
            continue
        if not count or count < 0:
            raise BrokenPipeError("worker pipe made no write progress")
        remaining = remaining[count:]


class PipeWriter:
    """Never continue a framed protocol after a partial message timed out."""

    def __init__(self, process: subprocess.Popen, name: str, timeout_s: float):
        self.process = process
        self.name = name
        self.timeout_s = timeout_s
        self.failed = False
        self._executor = None
        if _WINDOWS:
            # Windows select() only supports sockets. Reuse one writer per child.
            self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="pipe-write")
        else:
            self._fd = process.stdin.fileno()
            os.set_blocking(self._fd, False)

    def write_all(self, data, check=None):
        if self.failed:
            raise BrokenPipeError(f"{self.name} pipe already failed")
        if not data:
            return
        try:
            if self._executor is not None:
                if check:
                    check()
                future = self._executor.submit(_blocking_write_all, self.process.stdin, data)
                try:
                    future.result(timeout=self.timeout_s)
                except FutureTimeout:
                    # Closing the read end breaks the blocking WriteFile in the writer.
                    self.process.kill()
                    raise TimeoutError(f"{self.name} input pipe stalled") from None
                return
            deadline = time.monotonic() + self.timeout_s
            view = memoryview(data)
            while view:
                if check:
                    check()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f"{self.name} input pipe stalled")
                try:
                    if not select.select([], [self._fd], [], min(0.1, remaining))[1]:
                        continue
                    count = os.write(self._fd, view)
                except (BlockingIOError, InterruptedError):
                    continue
                if count <= 0:
                    raise BrokenPipeError(f"{self.name} pipe made no write progress")
                view = view[count:]
        except BrokenPipeError:
            self.failed = True
            if check:
                try:
                    self.process.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    pass
                check()  # Include the worker's stderr if it has exited.
            raise
        except Exception:
            self.failed = True
            raise

    def close(self):
        if self._executor is not None:
            self._executor.shutdown(wait=False, cancel_futures=True)
        self.process.stdin.close()
