"""Offline timing report for a glove episode. Read-only.

The glove has no sync line, so there is no pairing to check. What can be
checked from the recording itself:
  * no frame is missing (timestamp intervals per stream, wire counter)
  * the device clock can be mapped onto the host clock: each ping reply gives
    one sample (host midpoint of send/receive, device midpoint of t2/t3); a
    straight line is fitted and its residuals and the drift are reported.

The mapping only relates the glove's clock to the host's monotonic clock. How
far a pressure value lags the physical touch, and how the host clock relates to
camera exposure, are NOT answered here; they need an external reference (a tap
seen by the camera, or an LED driven by the firmware).
"""
from __future__ import annotations

from pathlib import Path
import statistics
from typing import Any

from ...core.recorder import data_path, load_index, load_manifest, read_payload
from . import protocol as P
from .device import IntervalTracker

MASK = 0xFFFFFFFF


def _check(checks: list, name: str, ok: bool | None, detail: Any = None) -> None:
    checks.append({"check": name, "result": "skip" if ok is None else ("pass" if ok else "FAIL"),
                   "detail": detail})


def unwrap(values: list[int]) -> list[int]:
    """32-bit device timestamps -> monotonically usable values (handles wrap)."""
    out, base, previous = [], 0, None
    for value in values:
        if previous is not None:
            delta = (value - previous) & MASK
            if delta >= 0x80000000:
                delta -= 1 << 32
            base += delta
        else:
            base = value
        out.append(base)
        previous = value
    return out


def _fit(xs: list[float], ys: list[float]) -> tuple[float, float]:
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx if sxx else 1.0
    return slope, my - slope * mx


def _spread(values: list[float]) -> dict[str, float]:
    return {"min": min(values), "median": statistics.median(values), "max": max(values)}


def _check_raw_frames(episode: Path, device: str, checks: list) -> None:
    """Compare saved indexes to the wire bytes, including ping timestamps."""
    for kind in ("pressure", "imu", "aux"):
        stream = f"{device}/{kind}"
        rows = load_index(episode, stream)
        bad = []
        with data_path(episode, stream).open("rb") as handle:
            for row in rows:
                frame = P.parse_frame(read_payload(handle, row))
                matches = (row["device_ts"] == frame.timestamp_us
                           and row["meta"]["wire_seq"] == frame.seq_raw
                           and row["meta"]["kind"] == P.KIND_NAMES.get(frame.kind, f"type_{frame.kind}"))
                if frame.kind == P.TYPE_PING_ACK:
                    ack = P.parse_ping_ack(frame.payload)
                    matches = matches and ack is not None and all(
                        row["meta"].get(key) == value for key, value in (
                            ("ping_seq", ack.seq), ("t1_us", ack.t1_us),
                            ("t2_us", ack.t2_us), ("t3_us", ack.t3_us)))
                if not matches:
                    bad.append(row["index"])
        _check(checks, f"{kind}: index timestamps and metadata equal raw wire frames",
               not bad, {"frames": len(rows), "mismatches": len(bad), "first": bad[:5]})


def _clock_fit(host_mid: list[float], device_mid: list[float],
               round_trip: list[float]) -> dict[str, Any]:
    origin = host_mid[0]
    slope, intercept = _fit([x - origin for x in host_mid], device_mid)
    residual = [(y - (slope * (x - origin) + intercept)) / 1e3
                for x, y in zip(host_mid, device_mid)]
    return {
        "device_us_per_host_us": slope, "drift_ppm": (slope - 1) * 1e6,
        "device_us_at_host_us": {"host_us": origin, "device_us": intercept},
        "span_s": (host_mid[-1] - host_mid[0]) / 1e6,
        "round_trip_ms": _spread(round_trip),
        "residual_ms": {**_spread(residual),
                        "rms": (sum(r * r for r in residual) / len(residual)) ** 0.5}}


def clock_report(episode: str | Path, device: str, *, residual_tolerance_ms: float = 5.0,
                 min_pings: int = 3, window_s: float | None = None) -> dict[str, Any]:
    if window_s is not None and window_s <= 0:
        raise ValueError("clock window must be positive")
    episode = Path(episode)
    manifest = load_manifest(episode)
    report = (manifest.get("device_reports", {}).get(device, {}) or {})
    startup = report.get("startup") or report.get("stop") or {}
    checks: list[dict[str, Any]] = []
    summary: dict[str, Any] = {"firmware": (report.get("prepare") or {}).get("firmware")}

    for kind, period in (("pressure", P.PRESSURE_PERIOD_US), ("imu", P.IMU_PERIOD_US)):
        rows = load_index(episode, f"{device}/{kind}")
        if len(rows) < 2:
            _check(checks, f"{kind}: frames recorded", False, {"frames": len(rows)})
            continue
        stamps = unwrap([row["device_ts"] for row in rows])
        intervals = [b - a for a, b in zip(stamps, stamps[1:])]
        gaps = []
        jitter_events = 0
        pressure = IntervalTracker(P.TYPE_PRESSURE) if kind == "pressure" else None
        for i, interval in enumerate(intervals):
            if interval <= 0:
                gaps.append((rows[i + 1]["index"], interval))
                if pressure is not None:
                    pressure = IntervalTracker(P.TYPE_PRESSURE)
            elif pressure is not None:
                recovered, confirmed = pressure.observe(rows[i + 1]["index"], interval)
                gaps.extend(confirmed)
                if recovered is not None:
                    jitter_events += 1
            elif interval > period * 2.5:
                gaps.append((rows[i + 1]["index"], interval))
            elif interval > period * 1.5:
                if i + 1 < len(intervals) and interval + intervals[i + 1] <= period * 2.5:
                    jitter_events += 1
                elif (
                    i + 2 < len(intervals)
                    and interval + intervals[i + 1] < period * 2.85
                    and interval + intervals[i + 1] + intervals[i + 2] <= period * 3.5
                ):
                    jitter_events += 1
                else:
                    gaps.append((rows[i + 1]["index"], interval))
        if pressure is not None and pressure.pending is not None:
            gaps.append(pressure.pending)
        host = [row["host_ns"] / 1e3 for row in rows]
        span_device, span_host = stamps[-1] - stamps[0], host[-1] - host[0]
        summary[kind] = {
            "frames": len(rows), "interval_us": _spread(intervals),
            "jitter_events": jitter_events,
            "hz_on_device_clock": (len(rows) - 1) * 1e6 / span_device if span_device else None,
            "hz_on_host_clock": (len(rows) - 1) * 1e6 / span_host if span_host else None,
            "host_arrival_interval_ms": _spread([(b - a) / 1e3 for a, b in zip(host, host[1:])])}
        _check(checks, f"{kind}: no frame missing (every interval within 1.5 periods of {period} us)",
               not gaps, {"gaps": len(gaps), "jitter_events": jitter_events, "first": gaps[:5]})
    _check(checks, "wire counter continuous (nothing lost between glove and host)",
           startup.get("wire_sequence_gaps", 0) == 0 if startup else None,
           {"gaps": startup.get("wire_sequence_gaps")} if startup else "no device report")

    pings = [row for row in load_index(episode, f"{device}/aux")
             if row["meta"].get("kind") == "ping_ack" and "t1_us" in row["meta"]]
    sent = startup.get("pings_sent")
    summary["pings"] = {"sent": sent, "answered": len(pings)}
    _check(checks, f"at least {min_pings} ping replies to map the device clock",
           len(pings) >= min_pings, summary["pings"])
    if len(pings) >= min_pings:
        t2 = unwrap([row["meta"]["t2_us"] for row in pings])
        hold = [(row["meta"]["t3_us"] - row["meta"]["t2_us"]) & MASK for row in pings]
        host_mid = [(row["meta"]["t1_us"] + row["host_ns"] / 1e3) / 2 for row in pings]
        device_mid = [a + h / 2 for a, h in zip(t2, hold)]
        round_trip = [(row["host_ns"] / 1e3 - row["meta"]["t1_us"] - h) / 1e3
                      for row, h in zip(pings, hold)]
        summary["clock"] = _clock_fit(host_mid, device_mid, round_trip)
        residual = summary["clock"]["residual_ms"]
        worst = max(abs(residual["min"]), abs(residual["max"]))
        _check(checks, f"ping samples fit one straight line within {residual_tolerance_ms:g} ms",
               worst <= residual_tolerance_ms if window_s is None else None,
               {"worst_ms": worst, "within_tolerance": worst <= residual_tolerance_ms})
        if window_s is not None:
            summary["clock_model"] = "piecewise_linear"
            summary["window_s"] = window_s
            groups: dict[int, list[int]] = {}
            for i, stamp in enumerate(host_mid):
                groups.setdefault(int((stamp - host_mid[0]) / (window_s * 1e6)), []).append(i)
            # Keep a short end-of-recording tail in the preceding fit, so
            # every ping contributes without inventing an underdetermined fit.
            if len(groups) > 1 and len(groups[max(groups)]) < min_pings:
                tail = groups.pop(max(groups))
                groups[max(groups)].extend(tail)
            segments = []
            for number, indexes in groups.items():
                model = {"window": number, "samples": len(indexes),
                         "first_ping": pings[indexes[0]]["meta"]["ping_seq"],
                         "last_ping": pings[indexes[-1]]["meta"]["ping_seq"]}
                enough = len(indexes) >= min_pings
                _check(checks, f"clock window {number}: at least {min_pings} ping replies",
                       enough, {"samples": len(indexes)})
                if enough:
                    model.update(_clock_fit([host_mid[i] for i in indexes],
                                            [device_mid[i] for i in indexes],
                                            [round_trip[i] for i in indexes]))
                    residual = model["residual_ms"]
                    worst = max(abs(residual["min"]), abs(residual["max"]))
                    _check(checks, f"clock window {number}: fit within {residual_tolerance_ms:g} ms",
                           worst <= residual_tolerance_ms, {"worst_ms": worst})
                segments.append(model)
            summary["clock_segments"] = segments
        else:
            summary["clock_model"] = "linear"
    summary["discarded_at_start"] = startup.get("discarded_at_start")
    _check_raw_frames(episode, device, checks)
    failed = [c for c in checks if c["result"] == "FAIL"]
    return {"episode": str(episode), "device": device, "passed": not failed,
            "checks": checks, "summary": summary}
