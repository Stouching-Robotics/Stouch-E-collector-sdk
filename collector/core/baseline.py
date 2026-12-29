"""SDK-level unloaded baseline acquisition for gloves and fingertips.

Runs completely BEFORE run_session() starts so recording startup silence,
trigger counters, and sync timelines are never disturbed. For hardware-triggered
fingertips, temporarily streams the sync source (e.g. ego_yctc) as a trigger
pulse generator, then stops and restores external mode before returning.
"""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import statistics
import threading
import time
from typing import Any, Callable

from .device import Device, SYNC_SOURCE
from .packet import CaptureError
from .profile import Profile
from . import registry
from ..devices.fingertip import protocol as F
from ..devices.glove import protocol as G


def _build_devices_for_baseline(profile: Profile) -> list[Device]:
    devices: list[Device] = []
    for entry in profile.devices:
        if entry.type in ("glove", "sim_glove", "fingertip", "sim_fingertip"):
            devices.append(registry.create(entry.type, entry.name, dict(entry.options)))
        elif entry.type in ("ego_yctc", "sim_source"):
            opts = dict(entry.options)
            if entry.type == "ego_yctc":
                # Avoid an extra warmup burst when opening temporarily for baseline pulses.
                opts["warmup"] = False
            devices.append(registry.create(entry.type, entry.name, opts))
    return devices


def _drain_source(source: Device, stop_event: threading.Event, errors: list[str]) -> None:
    while not stop_event.is_set():
        try:
            source.read(0.1)
        except TimeoutError:
            continue
        except EOFError:
            return
        except Exception as exc:
            if not stop_event.is_set():
                errors.append(f"{source.name}: {exc}")
            return


def _collect_hand_samples(device: Device, target_samples: int, deadline: float,
                          stop_event: threading.Event, out: dict[str, Any],
                          errors: list[str]) -> None:
    kind = device.spec.type
    collected: list[list[int]] = []
    try:
        while not stop_event.is_set() and len(collected) < target_samples and time.monotonic() < deadline:
            try:
                packet = device.read(0.1)
            except TimeoutError:
                continue
            except EOFError:
                break
            if packet.encoding not in ("stouch_g_frame", "stouch_c_frame"):
                continue
            try:
                frame = F.parse_frame(packet.payload)
            except Exception:
                continue
            if frame.kind != F.TYPE_PRESSURE:
                continue
            values = (G.unpack_pressure(frame.payload)[0] if kind == "glove"
                      else F.unpack_pressure(frame.payload, version=frame.version))
            collected.append(values)
    except Exception as exc:
        errors.append(f"{device.name}: baseline read failed: {exc}")
    out[device.name] = collected


def _summarize_baseline(device: Device, prep: dict[str, Any], samples: list[list[int]],
                        trigger_source: str | None) -> dict[str, Any]:
    kind = device.spec.type
    expected_points = G.PRESSURE_COUNT if kind == "glove" else F.PRESSURE_COUNT
    if not samples:
        raise CaptureError(f"{device.name}: failed to acquire unloaded baseline (0 pressure frames received)")
    if any(len(row) != expected_points for row in samples):
        raise CaptureError(f"{device.name}: unexpected pressure vector length during baseline acquisition")
    cols = list(zip(*samples))
    medians = [round(float(statistics.median(col)), 2) for col in cols]
    means = [round(float(statistics.fmean(col)), 2) for col in cols]
    mins = [int(min(col)) for col in cols]
    maxs = [int(max(col)) for col in cols]
    return {
        "available": True,
        "kind": kind,
        "device": device.name,
        "side": prep.get("side") or getattr(device, "side", None),
        "firmware": prep.get("firmware", ""),
        "serial": prep.get("usb_serial") or prep.get("serial") or "",
        "points": expected_points,
        "samples": len(samples),
        "method": "median",
        "baseline": medians,
        "mean": means,
        "min": mins,
        "max": maxs,
        "acquired_at_ms": time.time_ns() // 1_000_000,
        "source": "sdk_pre_capture_unloaded",
        "trigger_source": trigger_source if kind == "fingertip" else None,
    }


def acquire_baselines(profile_or_devices: Profile | str | Path | list[Device], *,
                      samples: int = 30, timeout_s: float = 6.0, settle_s: float = 0.2,
                      cancel: threading.Event | None = None,
                      log: Callable[[str], None] = print) -> dict[str, dict[str, Any]]:
    """Acquire unloaded pressure baselines for all gloves and fingertips in a profile or device list.

    Runs outside of run_session() and cleanly closes all devices before returning.
    For fingertips, temporarily starts the sync source (e.g. ego_yctc) to emit trigger
    pulses, then stops it and restores external trigger mode before returning.
    """
    if isinstance(samples, bool) or not isinstance(samples, int) or not 1 <= samples <= 600:
        raise ValueError("baseline samples must be an integer within 1..600")
    if isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float)) or timeout_s <= 0:
        raise ValueError("baseline timeout_s must be positive")

    if isinstance(profile_or_devices, (str, Path)):
        profile = Profile.load(profile_or_devices)
        devices = _build_devices_for_baseline(profile)
    elif isinstance(profile_or_devices, Profile):
        devices = _build_devices_for_baseline(profile_or_devices)
    else:
        devices = list(profile_or_devices)

    hands = [d for d in devices if d.spec.type in ("glove", "fingertip")]
    if not hands:
        return {}
    needs_trigger = any(d.spec.type == "fingertip" for d in hands)
    source = next((d for d in devices if d.spec.sync == SYNC_SOURCE), None) if needs_trigger else None

    log(f"[baseline] acquiring unloaded baseline ({samples} frames) for {[d.name for d in hands]}"
        + (f" using temporary trigger source {source.name}" if source is not None else ""))

    prepared: list[Device] = []
    started: list[Device] = []
    prep_reports: dict[str, dict[str, Any]] = {}
    stop_event = threading.Event()
    source_stop = threading.Event()
    collected: dict[str, list[list[int]]] = {}
    errors: list[str] = []
    threads: list[threading.Thread] = []
    source_thread: threading.Thread | None = None

    try:
        # Prepare source first (if needed for fingertip pulses), then hands.
        for device in ([source] if source is not None else []) + hands:
            prep_reports[device.name] = device.prepare()
            prepared.append(device)
        # Start hand devices before trigger source so fingertips catch pulses cleanly.
        for device in hands:
            device.start()
            started.append(device)
        if source is not None:
            source.start()
            started.append(source)
            source_thread = threading.Thread(
                target=_drain_source, args=(source, source_stop, errors),
                name=f"baseline-src-{source.name}", daemon=True)
            source_thread.start()

        deadline = time.monotonic() + timeout_s
        for device in hands:
            t = threading.Thread(
                target=_collect_hand_samples,
                args=(device, samples, deadline, stop_event, collected, errors),
                name=f"baseline-{device.name}", daemon=True)
            t.start()
            threads.append(t)

        while any(t.is_alive() for t in threads):
            if cancel is not None and cancel.is_set():
                stop_event.set()
                break
            time.sleep(0.01)
        for t in threads:
            t.join(timeout=2.0)
    finally:
        stop_event.set()
        source_stop.set()
        # Always stop trigger source first so hardware returns to external/silent mode.
        if source is not None and source in prepared:
            try:
                source.stop()
            except Exception as exc:
                errors.append(f"{source.name}: baseline stop failed: {exc}")
        if source_thread is not None:
            source_thread.join(timeout=2.0)
        for device in hands:
            if device in prepared:
                try:
                    device.stop()
                except Exception as exc:
                    errors.append(f"{device.name}: baseline stop failed: {exc}")
        if source is not None and settle_s > 0:
            time.sleep(settle_s)

    if cancel is not None and cancel.is_set():
        raise CaptureError("baseline acquisition cancelled")
    if errors:
        raise CaptureError("; ".join(errors))

    results: dict[str, dict[str, Any]] = {}
    for device in hands:
        got = collected.get(device.name, [])
        if len(got) < samples:
            hint = "（指套采集基线需要 Ego 触发源或外部脉冲）" if device.spec.type == "fingertip" and source is None else ""
            raise CaptureError(
                f"{device.name}: baseline timed out ({len(got)}/{samples} pressure frames){hint}")
        results[device.name] = _summarize_baseline(
            device, prep_reports.get(device.name, {}), got, source.name if source is not None else None)
    log(f"[baseline] acquired for {list(results)}")
    return results
