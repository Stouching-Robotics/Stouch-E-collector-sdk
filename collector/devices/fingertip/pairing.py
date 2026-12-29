"""Offline pairing check: camera frame (trigger P) <-> fingertip pulse P <->
the pressure frame sampled on that pulse's edge.

This verifies the sync of a finished episode; it does not modify it. Building
aligned datasets is the post-processing system's job.

Checks (docs/02 section 2.1, docs/04 T3.x):
  1. the fingertip saw the start of the burst (first report has period 0)
  2. pulse reports are consecutive (no missed report)
  3. consecutive edges are one frame period apart, within a tolerance
  4. every camera frame's trigger number has a pulse report
  5. exactly one pressure frame carries that pulse's edge time
  6. the pulse count is consistent with the camera's first and last trigger
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

from ...core.recorder import load_index, load_manifest
from . import protocol as P


def _check(checks: list, name: str, ok: bool, detail: Any = None) -> None:
    checks.append({"check": name, "result": "pass" if ok else "FAIL", "detail": detail})


def pair_episode(episode: str | Path, device: str, *, camera_stream: str | None = None,
                 tolerance_us: int = 3000, max_tail_pulses: int = 10) -> dict[str, Any]:
    episode = Path(episode)
    manifest = load_manifest(episode)
    if camera_stream is None:
        camera_stream = next((name for name, info in manifest["streams"].items()
                              if info.get("pairing") == "source"), None)
    if camera_stream is None:
        raise ValueError("episode has no sync source stream")
    camera = load_index(episode, camera_stream)
    raw_pulses = load_index(episode, f"{device}/pulses")
    pulses = [row for row in raw_pulses if not row["meta"].get("rejected_pulse")]
    rejected_pulses = len(raw_pulses) - len(pulses)
    frames = load_index(episode, f"{device}/frames")
    hz = manifest["streams"][camera_stream].get("nominal_hz")
    period_us = round(1e6 / hz) if hz else None
    checks: list[dict[str, Any]] = []

    firmware = (manifest.get("device_reports", {}).get(device, {}).get("prepare") or {}).get("firmware")
    layout = P.timestamp_layout(firmware) if firmware else P.LAYOUT_UNKNOWN
    _check(checks, "firmware puts the sync edge time on pressure frames (0.2.171/172, 0.0.171/172, 0.0.121/122/131/132/151/152)",
           layout == P.LAYOUT_ABSOLUTE, {"firmware": firmware, "timestamp_layout": layout})
    _check(checks, "fingertip delivered sync pulse reports", bool(pulses), {"reports": len(pulses)})
    first = pulses[0] if pulses else None
    _check(checks, "fingertip saw the start of the pulse burst",
           bool(first) and first["meta"].get("period_us") == 0 and first["trigger_id"] == 1,
           None if first is None else {"first_period_us": first["meta"].get("period_us"),
                                       "first_burst_index": first["trigger_id"]})
    indices = [row["trigger_id"] for row in pulses]
    jumps = [(a, b) for a, b in zip(indices, indices[1:]) if a is None or b is None or b - a != 1]
    _check(checks, "pulse reports consecutive", not jumps and None not in indices, jumps[:5])
    edges = [row["meta"].get("edge_us") for row in pulses]
    if period_us and all(edge is not None for edge in edges):
        off = [(indices[i + 1], (b - a) & 0xFFFFFFFF) for i, (a, b) in enumerate(zip(edges, edges[1:]))
               if abs(((b - a) & 0xFFFFFFFF) - period_us) > tolerance_us]
        _check(checks, f"edge spacing = one frame period ({period_us} us) within {tolerance_us} us",
               not off, off[:5])

    by_index = {row["trigger_id"]: row for row in pulses if row["trigger_id"] is not None}
    pressure_at: dict[int, list[int]] = {}
    for row in frames:
        if row["meta"].get("kind") == "pressure":
            pressure_at.setdefault(row["device_ts"], []).append(row["index"])
    pairs, no_pulse, no_sample, ambiguous = [], [], [], []
    for row in camera:
        trigger = row["trigger_id"]
        pulse = by_index.get(trigger)
        if pulse is None:
            no_pulse.append(trigger)
            continue
        matches = pressure_at.get(pulse["meta"].get("edge_us"), [])
        if len(matches) == 1:
            pairs.append({"camera_index": row["index"], "trigger_id": trigger,
                          "edge_us": pulse["meta"]["edge_us"], "pulse_index": pulse["index"],
                          "pressure_index": matches[0],
                          "host_lead_ms": (row["host_ns"] - pulse["host_ns"]) / 1e6})
        elif matches:
            ambiguous.append(trigger)
        else:
            no_sample.append(trigger)
    _check(checks, "every camera frame has a pulse report with its trigger number",
           not no_pulse, {"missing": len(no_pulse), "first": no_pulse[:5]})
    _check(checks, "exactly one pressure frame on each paired edge",
           not no_sample and not ambiguous,
           {"none": len(no_sample), "several": len(ambiguous), "first": (no_sample + ambiguous)[:5]})
    triggers = [row["trigger_id"] for row in camera if row["trigger_id"] is not None]
    summary: dict[str, Any] = {"camera_frames": len(camera), "paired": len(pairs),
                               "pulse_reports": len(pulses), "rejected_pulses": rejected_pulses}
    if triggers and pulses and None not in indices:
        before, after = triggers[0] - 1, indices[-1] - triggers[-1]
        summary.update(pulses_before_first_frame=before, pulses_after_last_frame=after)
        _check(checks, f"pulse count consistent with camera (0..{max_tail_pulses} after last frame)",
               0 <= after <= max_tail_pulses, {"before_first_frame": before, "after_last_frame": after})
    if pairs:
        leads = sorted(p["host_lead_ms"] for p in pairs)
        summary["camera_arrives_after_pulse_ms"] = {
            "min": leads[0], "median": leads[len(leads) // 2], "max": leads[-1]}
    failed = [c for c in checks if c["result"] == "FAIL"]
    return {"episode": str(episode), "device": device, "camera_stream": camera_stream,
            "passed": not failed, "checks": checks, "summary": summary, "pairs": pairs}
