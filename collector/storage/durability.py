"""Storage barriers shared by the reference writers and their child processes."""
from __future__ import annotations

import errno
import os


def _sync(fd, path, *, directory=False):
    try:
        os.fsync(fd)
    except OSError as exc:
        # Some filesystems do not support fsync on directory descriptors.
        if directory and exc.errno in (errno.EINVAL, errno.ENOTSUP, errno.ENOSYS):
            return
        raise OSError(exc.errno, f"fsync failed: {exc.strerror or exc}", str(path)) from exc


def flush_file(handle, *, sync=True):
    try:
        handle.flush()
    except OSError as exc:
        raise OSError(exc.errno, f"flush failed: {exc.strerror or exc}", str(handle.name)) from exc
    if sync:
        _sync(handle.fileno(), handle.name)


def sync_path(path, *, directory=False):
    """Sync a closed worker output. Windows _commit requires a writable file."""
    if directory and (os.name == "nt" or not hasattr(os, "O_DIRECTORY")):
        return
    flags = os.O_RDWR if os.name == "nt" else os.O_RDONLY
    fd = os.open(path, flags | (os.O_DIRECTORY if directory else 0))
    try:
        _sync(fd, path, directory=directory)
    finally:
        os.close(fd)


def close_all(handles):
    """Close every descriptor even if one close reports a delayed I/O error."""
    failure = None
    for handle in handles:
        if not handle.closed:
            try:
                handle.close()
            except OSError as exc:
                if failure is None:
                    failure = exc
    if failure is not None:
        raise failure
