"""Runs recordings in a background thread for any front end (GUI, BLE service).

No Qt here. Front ends call start()/stop() and poll snapshot(); the optional
``on_change`` callback fires from the worker thread whenever something changed.
"""
from __future__ import annotations

from collections import deque
from dataclasses import replace
from pathlib import Path
import secrets
import threading
import time
from typing import Any, Callable

from ..core import registry
from ..core.bus import PreviewHub
from ..core.inspect import inspect_episode
from ..core.profile import Profile, validate_combination
from ..sdk import acquire_baselines as sdk_acquire_baselines, record as sdk_record
from ..storage.config import ReferenceConfig
from ..storage.layout import configured_path

IDLE, BASELINING, STARTING, RECORDING, STOPPING = "idle", "baselining", "starting", "recording", "stopping"
UNLIMITED_S = 86400.0


class Busy(RuntimeError):
    pass


def describe_profile(profile: Profile) -> dict[str, Any]:
    """Device rows and combination verdict for display. Opens no hardware."""
    rows, specs, problem = [], [], None
    try:
        for entry in profile.devices:
            device = registry.create(entry.type, entry.name, entry.options)
            specs.append(device.spec)
            rows.append({"name": entry.name, "type": device.spec.type, "sync": device.spec.sync,
                         "streams": [s.name for s in device.spec.streams]})
        validate_combination(specs)
    except Exception as exc:
        problem = str(exc)
    return {"devices": rows, "valid": problem is None, "problem": problem}


class RecordingController:
    def __init__(self, root: str | Path = "captures", *, preview: PreviewHub | None = None,
                 on_change: Callable[[], None] | None = None, verify_payloads: bool = False):
        self.root = Path(root)
        self.preview = preview
        self.on_change = on_change
        self.verify_payloads = verify_payloads
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._cancel = threading.Event()
        self._state = IDLE
        self._stage = ""
        self._counts: dict[str, int] = {}
        self._elapsed = 0.0
        self._software_sync = None
        self._episode: Path | None = None
        self._manifest: dict[str, Any] | None = None
        self._report: dict[str, Any] | None = None
        self._error: str | None = None
        self._baselines: dict[str, dict[str, Any]] = {}
        self._last_action = ""
        self._log: deque[str] = deque(maxlen=500)
        self._log_total = 0

    # ---- front-end API -------------------------------------------------
    def clear_baselines(self) -> None:
        with self._lock:
            self._baselines = {}
        self._changed()

    def acquire_baselines(self, profile: Profile, *, samples: int | None = None) -> None:
        config = ReferenceConfig.parse(profile.storage)
        count = config.baseline_samples if samples is None else int(samples)
        with self._lock:
            if self._state != IDLE:
                raise Busy(f"controller is {self._state}")
            self._state, self._stage = BASELINING, "baseline"
            self._error = None
            self._last_action = "baseline"
            self._cancel = threading.Event()
            self._thread = threading.Thread(
                target=self._run_baseline, args=(profile, count, self._cancel),
                name="baseline", daemon=True)
            self._thread.start()
        self._changed()

    def start(self, profile: Profile, *, seconds: float | None = None,
              output: str | Path | None = None, output_format=None, raw_output=None,
              reference_output=None, diagnostics_output=None,
              acquire_baseline: bool | None = None,
              baselines: dict[str, dict[str, Any]] | None = None) -> Path:
        if any(value is not None for value in (output_format,raw_output,reference_output,diagnostics_output)):
            storage=ReferenceConfig.parse(profile.storage).as_dict()
            if output_format is not None:
                storage.update(format=output_format,enabled=output_format!='raw')
                if output_format=='raw':storage['reference_path']=None
                if output_format=='reference':storage['raw_path']=None
            for key,value in [('raw_path',raw_output),('reference_path',reference_output),
                              ('diagnostics_path',diagnostics_output)]:
                if value is not None:storage[key]=str(value)
            profile=replace(profile,storage=ReferenceConfig.parse(storage).as_dict())
        with self._lock:
            if self._state != IDLE:
                raise Busy(f"controller is {self._state}")
            if isinstance(self.preview, PreviewHub):
                self.preview.reset()
            episode = Path(output) if output else self.root / (
                f"episode_{time.strftime('%Y%m%d_%H%M%S')}_{secrets.token_hex(2)}")
            config = ReferenceConfig.parse(profile.storage)
            primary = config.reference_path if config.format == "reference" else config.raw_path
            destination = configured_path(episode.resolve().parent, primary) if primary else episode
            self._state, self._stage = STARTING, "prepare"
            self._counts, self._elapsed, self._software_sync = {}, 0.0, None
            self._episode, self._manifest, self._report, self._error = destination, None, None, None
            self._last_action = "record"
            self._cancel = threading.Event()
            self._thread = threading.Thread(
                target=self._run,
                args=(profile, episode, seconds or UNLIMITED_S, self._cancel, acquire_baseline, baselines),
                name="recording", daemon=True)
            self._thread.start()
        self._changed()
        return destination

    def stop(self) -> None:
        with self._lock:
            if self._state in (BASELINING, STARTING, RECORDING):
                self._state = STOPPING
                self._cancel.set()
        self._changed()

    def wait(self, timeout: float | None = None) -> bool:
        thread = self._thread
        if thread is not None:
            thread.join(timeout)
            return not thread.is_alive()
        return True

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {"state": self._state, "stage": self._stage, "counts": dict(self._counts),
                    "elapsed_s": self._elapsed, "software_sync": self._software_sync,
                    "episode": str(self._episode) if self._episode else None,
                    "manifest": self._manifest, "report": self._report, "error": self._error,
                    "baselines": dict(self._baselines), "last_action": self._last_action,
                    "log_total": self._log_total}

    def log_tail(self, since_total: int) -> list[str]:
        with self._lock:
            missing = self._log_total - since_total
            return list(self._log)[-missing:] if missing > 0 else []

    # ---- worker --------------------------------------------------------
    def _changed(self) -> None:
        if self.on_change is not None:
            try:
                self.on_change()
            except Exception:
                pass

    def _append_log(self, line: str) -> None:
        with self._lock:
            self._log.append(line)
            self._log_total += 1

    def _notify(self, kind: str, data: dict[str, Any]) -> None:
        with self._lock:
            if kind == "counts":
                self._counts, self._elapsed = data["counts"], data["elapsed_s"]
                self._software_sync = data.get("software_sync")
            elif kind == "baselines":
                self._baselines = dict(data.get("baselines") or {})
            elif kind == "stage":
                self._stage = data["stage"]
                if data["stage"] == "recording" and self._state == STARTING:
                    self._state = RECORDING
                elif data["stage"] == "stopping" and self._state != STOPPING:
                    self._state = STOPPING
                if "counts" in data:
                    self._counts = data["counts"]
        self._changed()

    def _run_baseline(self, profile: Profile, samples: int, cancel: threading.Event) -> None:
        baselines = None
        error = None
        try:
            baselines = sdk_acquire_baselines(profile, samples=samples, cancel=cancel, log=self._append_log)
        except Exception as exc:
            error = f"{type(exc).__name__}: {exc}"
            self._append_log(f"[ERROR] {error}")
        with self._lock:
            if baselines is not None:
                self._baselines = dict(baselines)
            self._error = error
            self._state, self._stage = IDLE, "baseline_done"
        self._changed()

    def _run(self, profile: Profile, episode: Path, seconds: float, cancel: threading.Event,
             acquire_baseline: bool | None, baselines: dict[str, dict[str, Any]] | None) -> None:
        manifest = report = error = None
        try:
            manifest = sdk_record(profile, episode, duration_s=seconds, cancel=cancel,
                                  log=self._append_log, preview=self.preview, notify=self._notify,
                                  acquire_baseline=acquire_baseline, baselines=baselines)
            # OutputLayout may reserve a configured directory outside the generated take.
            report = inspect_episode(self._episode, verify_payloads=self.verify_payloads)
        except Exception as exc:
            error = f"{type(exc).__name__}: {exc}"
            self._append_log(f"[ERROR] {error}")
        with self._lock:
            self._manifest, self._report, self._error = manifest, report, error
            if manifest is not None:
                self._counts = dict(manifest.get("counts", {}))
                self._software_sync = manifest.get("software_sync")
            self._state, self._stage = IDLE, "finished"
        self._changed()
