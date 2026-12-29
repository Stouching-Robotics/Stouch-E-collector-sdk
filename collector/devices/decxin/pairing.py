"""Offline pairing check: ego frame (trigger P) <-> DECXIN frame of pulse P.

DECXIN frames carry no trigger number. Their pulse number is derived from the
driver sequence number, anchored on the first buffer the camera delivers after
the sync source starts:

    P = sequence - (sequence of that first buffer) + FIRST_PULSE,  FIRST_PULSE = 2

Measured on 2026-11-17 (SDK 10.00.06, ISP 134) with a millisecond stopwatch
visible to all three cameras: in every pulse burst the first DECXIN image shows
the same instant as the ego frame with trigger number 2; the ego frame with
trigger number 1 has no DECXIN partner. This held for the first burst after
VideoStart and for later bursts with the DECXIN stream left running (three
bursts, first buffers at sequence 2, 52 and 102).

The absolute sequence number is not used: right after VideoStart the first
delivered buffer happens to have sequence 2, so "sequence == P" is true there,
but only by coincidence, and it is false as soon as the stream is not restarted
for a recording.

Because the anchor is a start-up property, it is cross-checked on every episode
with timing: the driver timestamps of a correctly paired ego/DECXIN frame differ
by a constant (ego is later: exposure, H.264 encoding and transfer). An episode
shifted by one frame moves that constant by one frame period.

This verifies a finished episode and never modifies it.
"""
from __future__ import annotations

from pathlib import Path
import statistics
from typing import Any

from ...core.recorder import load_index, load_manifest
from ...core.sync import TriggerCounter
from ...core.exposure import exposure_accepted


def inspect_hardware(root, source_stream, rgb_stream, *, first_buffer, first_trigger,
                     source_exposure_us, expected_driver_delta_ms=None, tolerance_ms=16.667):
    source = load_index(root, source_stream)
    rgb = load_index(root, rgb_stream)
    errors = []
    if first_buffer is None or not source or not rgb:
        return {'passed': False, 'errors': ['hardware stream has no source/RGB first buffer'],
                'pairing_method': 'trigger_id', 'source_frames':len(source), 'rgb_frames':len(rgb)}
    first_seq = first_buffer['seq']
    counter=TriggerCounter(first_buffer,first_trigger,30)
    mapped,hidden,remapped = {},[],0
    for row in rgb:
        counted=counter.update(row['seq'],row['meta']['driver_ts_ns'])
        mapped[counted['trigger_id']]=row
        hidden.extend(counted['hidden_missing'])
        remapped+=int(row['meta']['source_trigger_id']!=counted['trigger_id'])
    if len(mapped) != len(rgb):
        errors.append('duplicate RGB sequence numbers')
    first_good = min(mapped)
    last_good = max(mapped)
    pairs, startup_missing, interior_missing, settled = [], [], [], []
    for camera in source:
        trigger = camera['trigger_id']
        frame = mapped.get(trigger)
        if frame is None:
            (startup_missing if trigger < first_good else interior_missing).append(trigger)
            continue
        delta = (frame['meta']['driver_ts_ns']-camera['meta']['driver_ts_ns'])/1e6
        pairs.append(delta)
        exposure = camera['meta']['left_exposure_us']
        if exposure_accepted(exposure):
            settled.append(delta)
    if interior_missing:
        errors.append(f'{len(interior_missing)} source triggers missing RGB after startup')
    if not settled:
        errors.append('no settled-exposure driver timing pairs')
    timing = None
    if settled:
        median = statistics.median(settled)
        deviation = max(abs(v-median) for v in settled)
        timing = {'pairs':len(settled), 'min_ms':min(settled), 'median_ms':median,
                  'max_ms':max(settled), 'max_deviation_ms':deviation,
                  'reference_ms':expected_driver_delta_ms, 'tolerance_ms':tolerance_ms,
                  'meaning':'RGB minus stereo driver receipt timestamps; not exposure offset'}
        if deviation > tolerance_ms:
            errors.append('driver timestamp excursion exceeds tolerance')
        if expected_driver_delta_ms is not None and abs(median-expected_driver_delta_ms) > tolerance_ms:
            errors.append('driver timestamp relation differs from validated startup mapping')
    return {'passed':not errors, 'errors':errors, 'pairing_method':'trigger_id',
            'first_rgb_trigger':first_trigger, 'first_rgb_buffer_seq':first_seq,
            'first_source_trigger':source[0]['trigger_id'], 'last_source_trigger':source[-1]['trigger_id'],
            'source_frames':len(source), 'rgb_frames':len(rgb), 'paired_frames':len(pairs),
            'startup_source_without_rgb':startup_missing, 'missing_after_startup':interior_missing,
            'hidden_trigger_gaps':hidden,'capture_trigger_ids_corrected':remapped,
            'rgb_before_source':sum(p<source[0]['trigger_id'] for p in mapped),
            'rgb_after_source':sum(p>source[-1]['trigger_id'] for p in mapped),
            'driver_timing':timing,
            'rule':'P2 startup anchor; advance by external pulse periods measured in driver SOE timestamps'}

# DECXIN minus ego driver timestamp for the same pulse, measured 2026-11-17 on
# ego 3200x1200 H.264 30 fps / DECXIN 1280x960 MJPEG, both on one USB 2.0 hub:
# median -136.9 ms over 20 recordings x 2 cameras (range -137.5 .. -136.5);
# within a run about +-3 ms, up to -10 ms on the long-exposure frames P1/P2.
MEASURED_DRIVER_DIFF_MS = -136.9


FIRST_PULSE = 2     # ego trigger number of the camera's first buffer in a burst


def default_sequence_offset(manifest: dict[str, Any], device: str) -> int:
    """sequence - P, from the first buffer (good or bad) seen after the source started."""
    first = (manifest.get("device_reports", {}).get(device, {}).get("startup") or {}).get("first_buffer")
    if not first:
        raise ValueError(f"{device}: the manifest has no first-buffer record; "
                         "give the sequence offset explicitly")
    first_pulse = first.get("first_trigger") if type(first.get("first_trigger")) is int else FIRST_PULSE
    return first["seq"] - first_pulse


def _check(checks: list, name: str, ok: bool | None, detail: Any = None) -> None:
    checks.append({"check": name, "result": "skip" if ok is None else ("pass" if ok else "FAIL"),
                   "detail": detail})


def _spread(values: list[float]) -> dict[str, float]:
    return {"min": min(values), "median": statistics.median(values), "max": max(values)}


def pair_camera(episode: str | Path, device: str, *, camera_stream: str | None = None,
                sequence_offset: int | None = None, expected_diff_ms: float | None = None,
                tolerance_ms: float | None = None, max_head_pulses: int = 5,
                max_tail_pulses: int = 10) -> dict[str, Any]:
    episode = Path(episode)
    manifest = load_manifest(episode)
    if camera_stream is None:
        camera_stream = next((name for name, info in manifest["streams"].items()
                              if info.get("pairing") == "source"), None)
    if camera_stream is None:
        raise ValueError("episode has no sync source stream")
    stream = next((name for name, info in manifest["streams"].items()
                   if info.get("device") == device), None)
    if stream is None:
        raise ValueError(f"episode has no stream of device {device!r}")
    ego, wrist = load_index(episode, camera_stream), load_index(episode, stream)
    anchored = sequence_offset is None
    if anchored:
        sequence_offset = default_sequence_offset(manifest, device)
    hz = manifest["streams"][camera_stream].get("nominal_hz")
    period_ms = 1000.0 / hz if hz else None
    if tolerance_ms is None:
        tolerance_ms = period_ms / 2 if period_ms else 16.0
    checks: list[dict[str, Any]] = []
    summary: dict[str, Any] = {"ego_frames": len(ego), "device_frames": len(wrist),
                               "sequence_offset": sequence_offset,
                               "sequence_offset_from": "first buffer after source start"
                               if anchored else "given"}

    quiet = manifest.get("startup", {}).get("pre_source_quiet")
    _check(checks, "camera proven silent before the sync source started",
           bool(quiet) and quiet.get("quiet") is True and stream not in quiet.get("streams_with_data", []),
           quiet)
    early = [row["index"] for row in wrist if row.get("phase") == "pre"]
    _check(checks, "no frame saved before the sync source started", not early, early[:5])
    triggers = [row["trigger_id"] for row in ego]
    _check(checks, "every ego frame has a trigger number", bool(ego) and None not in triggers)
    jumps = [(a, b) for a, b in zip(triggers, triggers[1:]) if a is None or b is None or b - a != 1]
    _check(checks, "ego trigger numbers continuous", not jumps, jumps[:5])
    gaps = [(a["seq"], b["seq"]) for a, b in zip(wrist, wrist[1:]) if b["seq"] - a["seq"] != 1]
    _check(checks, "camera driver sequence continuous", bool(wrist) and not gaps, gaps[:5])

    by_pulse = {row["seq"] - sequence_offset: row for row in wrist}
    pairs, missing = [], []
    for row in ego:
        trigger = row["trigger_id"]
        other = by_pulse.get(trigger)
        if other is None:
            missing.append(trigger)
            continue
        pair = {"trigger_id": trigger, "ego_index": row["index"], "device_index": other["index"],
                "device_seq": other["seq"],
                "host_diff_ms": (other["host_ns"] - row["host_ns"]) / 1e6}
        a, b = row["meta"].get("driver_ts_ns"), other["meta"].get("driver_ts_ns")
        if a is not None and b is not None:
            pair["driver_diff_ms"] = (b - a) / 1e6
        pairs.append(pair)
    summary["paired"] = len(pairs)
    known = [t for t in triggers if t is not None]
    if known and wrist:
        first_pulse, last_pulse = wrist[0]["seq"] - sequence_offset, wrist[-1]["seq"] - sequence_offset
        head = [t for t in missing if t is not None and t < first_pulse]
        holes = [t for t in missing if t is not None and t >= first_pulse]
        tail = last_pulse - known[-1]
        summary.update(ego_first_trigger=known[0], ego_last_trigger=known[-1],
                       device_first_pulse=first_pulse, device_last_pulse=last_pulse,
                       ego_frames_before_first_device_frame=len(head),
                       device_frames_after_last_ego_frame=tail)
        _check(checks, "every ego frame from the camera's first frame on has a partner",
               bool(pairs) and not holes, {"missing": len(holes), "first": holes[:5]})
        _check(checks, f"at most {max_head_pulses} ego frames before the camera's first frame",
               len(head) <= max_head_pulses, {"count": len(head), "triggers": head[:8]})
        _check(checks, f"camera frame count consistent with ego (0..{max_tail_pulses} after its last frame)",
               0 <= tail <= max_tail_pulses, {"after_last_ego_frame": tail})
    else:
        _check(checks, "both streams have frames", False)

    basis = "driver" if pairs and all("driver_diff_ms" in p for p in pairs) else "host"
    key = f"{basis}_diff_ms"
    if pairs:
        values = [p[key] for p in pairs]
        spread = _spread(values)
        summary["timing_basis"] = basis
        summary[key] = spread
        if basis == "driver":
            summary["host_diff_ms"] = _spread([p["host_diff_ms"] for p in pairs])
        off = [(p["trigger_id"], round(p[key] - spread["median"], 3)) for p in pairs
               if abs(p[key] - spread["median"]) > tolerance_ms]
        _check(checks, f"camera - ego {basis} time difference stable within {tolerance_ms:.1f} ms "
                       "of its median (no slip during recording)", not off,
               {"outliers": len(off), "first": off[:5], **spread})
        if expected_diff_ms is None:
            _check(checks, f"median {basis} time difference matches the expected value", None,
                   "no expected value given")
        else:
            deviation = spread["median"] - expected_diff_ms
            detail = {"median_ms": spread["median"], "expected_ms": expected_diff_ms,
                      "deviation_ms": deviation}
            if period_ms:
                detail["deviation_frames"] = round(deviation / period_ms, 2)
            _check(checks, f"median {basis} time difference within {tolerance_ms:.1f} ms of the "
                           "expected value (start-up not shifted by a frame)",
                   abs(deviation) <= tolerance_ms, detail)
    failed = [c for c in checks if c["result"] == "FAIL"]
    return {"episode": str(episode), "device": device, "stream": stream,
            "camera_stream": camera_stream, "passed": not failed, "checks": checks,
            "summary": summary, "pairs": pairs}


def cross_check(reports: list[dict[str, Any]], tolerance_ms: float) -> dict[str, Any] | None:
    """Two wrist cameras against each other: same pulse, arrival time difference."""
    if len(reports) != 2:
        return None
    first, second = ({p["trigger_id"]: p for p in r["pairs"]} for r in reports)
    common = sorted(set(first) & set(second))
    if not common:
        return {"check": "wrist cameras against each other", "result": "FAIL",
                "detail": "no pulse has a frame from both cameras"}
    key = "driver_diff_ms" if all("driver_diff_ms" in first[t] and "driver_diff_ms" in second[t]
                                  for t in common) else "host_diff_ms"
    values = [first[t][key] - second[t][key] for t in common]
    worst = max(abs(v) for v in values)
    return {"check": f"the two wrist cameras agree within {tolerance_ms:.1f} ms on every pulse",
            "result": "pass" if worst <= tolerance_ms else "FAIL",
            "detail": {"pulses": len(common), "basis": key, **_spread(values)}}
