"""Episode writer: raw payloads appended verbatim plus a per-packet index.

Layout (docs/01 section 4):

    episode/
      manifest.json
      events.jsonl
      streams/<stream>/data.<ext>
      streams/<stream>/index.jsonl

One thread owns the writer. Payload bytes are never re-encoded or trimmed and
timestamps are written exactly as received.
"""
from __future__ import annotations

from ..platforms.clock import host_time_ns

from contextlib import contextmanager
import json
import hashlib
import os
from pathlib import Path
import threading
import time
from typing import Any
import zlib

from .device import StreamSpec
from .packet import Packet

SCHEMA = "collector-episode/1"
_EXTENSIONS = {"h264": "h264", "mjpeg": "mjpeg"}


def atomic_json(path: Path, value: Any) -> None:
    temporary = path.with_name(path.name + ".tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def data_filename(spec: StreamSpec) -> str:
    return "data." + (spec.extension or _EXTENSIONS.get(spec.encoding, "bin"))


def atomic_json_records(path,value,key,lines):
    """Embed a JSONL spool as an array without loading the recording into RAM."""
    temporary=path.with_name(path.name+'.tmp')
    with temporary.open('w',encoding='utf-8',buffering=262144) as handle:
        handle.write('{')
        for name,item in value.items():
            handle.write(json.dumps(name)+':'+json.dumps(item,ensure_ascii=False)+',\n')
        handle.write(json.dumps(key)+':[')
        first=True
        for line in lines:
            if not line.strip():continue
            if not first:handle.write(',\n')
            handle.write(line.strip());first=False
        handle.write(']}\n');handle.flush();os.fsync(handle.fileno())
    os.replace(temporary,path)


class EpisodeWriter:
    def __init__(self, root: Path, *, manifest: dict[str, Any],
                 streams: list[StreamSpec], flush_interval_s: float = 1.0,
                 write_payloads: bool = True, create_root: bool = True,
                 indexed_streams: set[str] | None = None, fsync_on_close: bool = True):
        self.root = Path(root)
        if create_root:self.root.mkdir(parents=True, exist_ok=False)
        self.write_payloads=write_payloads
        self.fsync_on_close=fsync_on_close
        self.specs = {spec.name: spec for spec in streams}
        if len(self.specs) != len(streams):
            raise ValueError("duplicate stream names")
        self.indexed_streams = set(self.specs) if indexed_streams is None else set(indexed_streams)
        self.flush_interval_s = flush_interval_s
        self._data: dict[str, Any] = {}
        self._index: dict[str, Any] = {}
        self._offset = dict.fromkeys(self.specs, 0)
        self.counts = dict.fromkeys(self.specs, 0)
        self.phase_counts: dict[str, dict[str, int]] = {name: {} for name in self.specs}
        self.closed = False
        self._last_flush = time.monotonic()
        self.manifest = {
            "schema": SCHEMA, "status": "recording",
            "started_wall_ns": time.time_ns(),
            "started_monotonic_ns": host_time_ns(),
            "time_semantics": {
                "host_ns": "host CLOCK_MONOTONIC at receipt; not an exposure time",
                "device_ts": "device value, unmodified; unit and domain named by device_clock",
                "trigger_id": "sync source trigger number; null when the device has none",
                "sync_ns": "derived host CLOCK_MONOTONIC sample/exposure estimate; final values in sync/ timelines",
            },
            **manifest,
        }
        try:
            atomic_json(self.root / "manifest.json", self.manifest)
            for name, spec in self.specs.items():
                if write_payloads or name in self.indexed_streams:
                    directory = self.root / "streams" / name
                    directory.mkdir(parents=True)
                    if write_payloads:self._data[name] = (directory / data_filename(spec)).open("xb", buffering=262144)
                    if name in self.indexed_streams:
                        self._index[name] = (directory / "index.jsonl").open("x", encoding="utf-8", buffering=262144)
            self._events = (self.root / "events.jsonl").open("x", encoding="utf-8")
        except BaseException:
            self._close_files()
            raise

    def _files(self):
        return [*self._data.values(), *self._index.values(),
                *([self._events] if hasattr(self, "_events") else [])]

    def _close_files(self) -> list[str]:
        problems = []
        for stream in self._files():
            try:
                stream.flush()
                if self.fsync_on_close:
                    os.fsync(stream.fileno())
            except (OSError, ValueError) as exc:
                problems.append(str(exc))
            finally:
                try:
                    stream.close()
                except OSError as exc:
                    problems.append(str(exc))
        return problems

    def archive_calibrations(self, device: str, assets) -> None:
        entries = []
        for asset in assets:
            relative = Path('calib') / device / asset.name
            if relative.is_absolute() or '..' in relative.parts:
                raise ValueError('calibration asset path must stay inside episode/calib')
            path = self.root / relative
            path.parent.mkdir(parents=True,exist_ok=True)
            with path.open('xb') as stream:
                stream.write(asset.data)
                stream.flush()
                os.fsync(stream.fileno())
            entries.append({'path':relative.as_posix(),'format':asset.format,'source':asset.source,
                            'identity':asset.identity,'version':asset.version,'bytes':len(asset.data),
                            'sha256':hashlib.sha256(asset.data).hexdigest()})
        if entries:
            self.manifest.setdefault('calibrations',{})[device] = entries
            atomic_json(self.root/'manifest.json',self.manifest)

    def append(self, packet: Packet, *, phase: str) -> dict[str, Any]:
        name = packet.stream
        if name not in self.specs:
            raise ValueError(f"undeclared stream: {name}")
        if packet.encoding != self.specs[name].encoding:
            raise ValueError(f"{name}: encoding {packet.encoding!r} does not match "
                             f"declared {self.specs[name].encoding!r}")
        if self.write_payloads:self._data[name].write(packet.payload)
        idx_handle = self._index.get(name)
        if idx_handle is not None:
            row = {
                "index": self.counts[name], "seq": packet.seq, "host_ns": packet.host_ns,
                "device_ts": packet.device_ts, "device_clock": packet.device_clock,
                "trigger_id": packet.trigger_id, "phase": phase,
                "sync_ns": packet.sync_ns,
                "offset": self._offset[name], "length": len(packet.payload),
                "crc32": zlib.crc32(packet.payload) if self.write_payloads else 0,
                "meta": packet.meta,
            }
            idx_handle.write(json.dumps(row, ensure_ascii=False) + "\n")
        else:
            row = None
        self._offset[name] += len(packet.payload)
        self.counts[name] += 1
        self.phase_counts[name][phase] = self.phase_counts[name].get(phase, 0) + 1
        now = time.monotonic()
        if now - self._last_flush >= self.flush_interval_s:
            self.flush()
            self._last_flush = now
        return row

    def flush(self) -> None:
        for stream in self._files():
            stream.flush()

    def event(self, kind: str, **values: Any) -> None:
        self._events.write(json.dumps(
            {"kind": kind, "host_ns": host_time_ns(), **values}, ensure_ascii=False) + "\n")
        self._events.flush()

    def finish(self, *, errors: list[str], extra: dict[str, Any]) -> dict[str, Any]:
        if self.closed:
            return self.manifest
        errors = list(errors) + self._close_files()
        self.manifest.update({
            "status": "failed" if errors else "complete",
            "finished_wall_ns": time.time_ns(),
            "finished_monotonic_ns": host_time_ns(),
            "counts": self.counts, "phase_counts": self.phase_counts,
            "errors": errors, **extra,
        })
        atomic_json(self.root / "manifest.json", self.manifest)
        self.closed = True
        return self.manifest


def native_root(episode: Path) -> Path:
    episode=Path(episode)
    if not (episode/'manifest.json').exists() and (episode/'raw/manifest.json').is_file():
        return episode/'raw'
    return episode


def load_manifest(episode: Path) -> dict[str, Any]:
    episode=native_root(episode)
    path=episode/'manifest.json'
    if path.is_file():return json.loads(path.read_text(encoding='utf-8'))
    reference=episode/'reference' if (episode/'reference').is_dir() else episode
    candidates=[reference/'ego/yctc/meta.json',*sorted(reference.glob('*/meta.json')),
                *sorted(reference.glob('*/*/meta.json')),reference/'session.json']
    for candidate in candidates:
        if candidate.is_file():
            value=json.loads(candidate.read_text(encoding='utf-8'))
            if 'capture' in value:return value['capture']
    raise FileNotFoundError(f'no completed capture metadata found under {episode}')


def stream_dir(episode: Path, stream: str) -> Path:
    root=native_root(episode)
    if not (root/'streams').is_dir():
        raise ValueError('this output has no SDK raw streams; select output_format="raw" or "both" for raw Episode readers')
    return root / "streams" / stream


_INDEX_CACHE = threading.local()


@contextmanager
def index_cache(episode: Path):
    """Cache parsed stream index.jsonl rows within one finalization pass to avoid repeated json.loads()."""
    root = native_root(Path(episode)).resolve()
    stack = getattr(_INDEX_CACHE, "stack", None)
    if stack is None:
        stack = []
        _INDEX_CACHE.stack = stack
    entry = (root, {})
    stack.append(entry)
    try:
        yield entry[1]
    finally:
        stack.pop()


def load_index(episode: Path, stream: str) -> list[dict[str, Any]]:
    root = native_root(Path(episode)).resolve()
    stack = getattr(_INDEX_CACHE, "stack", None)
    if stack:
        for cached_root, store in reversed(stack):
            if cached_root == root:
                rows = store.get(stream)
                if rows is None:
                    with (stream_dir(episode, stream) / "index.jsonl").open(encoding="utf-8", buffering=262144) as handle:
                        rows = [json.loads(line) for line in handle if line.strip()]
                    store[stream] = rows
                return rows
    with (stream_dir(episode, stream) / "index.jsonl").open(encoding="utf-8", buffering=262144) as handle:
        return [json.loads(line) for line in handle if line.strip()]


def data_path(episode: Path, stream: str) -> Path:
    files = sorted(stream_dir(episode, stream).glob("data.*"))
    if len(files) != 1:
        raise ValueError(f"{stream}: expected exactly one data file, found {len(files)}")
    return files[0]


def read_payload(handle, row: dict[str, Any], *, verify: bool = True) -> bytes:
    offset, length = row["offset"], row["length"]
    if type(offset) is not int or type(length) is not int or offset < 0 or length <= 0:
        raise ValueError("invalid index extent")
    handle.seek(offset)
    data = handle.read(length)
    if len(data) != length or (verify and zlib.crc32(data) != row["crc32"]):
        raise ValueError(f"payload integrity check failed at index {row.get('index')}")
    return data
