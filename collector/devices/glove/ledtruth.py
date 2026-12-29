"""Optical clock calibration for GLD1 glove firmware; never changes raw data.

Host arrival and ping clocks only locate the search region. The RGB sequence
observed by the camera determines the mapping, with blocked cross-validation.
The result measures LED timing, not the mechanical response of a pressure cell.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

from ...core.recorder import data_path, load_index, load_manifest, read_payload
from . import protocol as P
from .timing import MASK, unwrap


def _classify(values, codes, keep, classes=None):
    import numpy as np
    classes = np.unique(codes) if classes is None else classes
    fold = (np.arange(len(values)) // 16) % 2
    decoded = np.full(len(values), -1, dtype=int)
    for train_fold in (0, 1):
        train = keep & (fold == train_fold)
        test = keep & (fold != train_fold)
        counts = np.bincount(codes[train], minlength=8)[classes]
        if np.any(counts < 3) or not test.any():
            return 0.0, decoded
        centres = np.stack([np.bincount(codes[train], weights=values[train, c],
                                       minlength=8)[classes] / counts for c in range(values.shape[1])], axis=1)
        distances = ((values[test, None, :] - centres[None, :, :]) ** 2).sum(axis=2)
        decoded[test] = classes[distances.argmin(axis=1)]
    return float((decoded[keep] == codes[keep]).mean()), decoded


def roi_features(image):
    """Retain the RGB dies' spatial footprint instead of blending the whole lamp."""
    import numpy as np
    return np.concatenate([patch.mean(axis=(0, 1))
                           for row in np.array_split(image, 4, axis=0)
                           for patch in np.array_split(row, 4, axis=1)])


def fit_light(camera_us, rough_device_us, values, event_before_us, event_after_us,
              event_codes, exposure_us, *, search_us=500000, min_agreement=0.98):
    """Fit the optical sequence near a coarse clock estimate (arrays, no I/O)."""
    import numpy as np
    camera = np.asarray(camera_us, dtype=float)
    rough = np.asarray(rough_device_us, dtype=float)
    values = np.asarray(values, dtype=float)
    before = np.asarray(event_before_us, dtype=float)
    after = np.asarray(event_after_us, dtype=float)
    colours = np.asarray(event_codes, dtype=int)
    classes = np.unique(colours)
    half_exposure = np.asarray(exposure_us, dtype=float) / 2
    centred = camera - camera.mean()
    base_slope = float(np.polyfit(centred, rough - rough.mean(), 1)[0])

    def evaluate(offset, correction):
        mapped = rough + offset + correction * centred
        indexes = np.searchsorted(before, mapped, side="right") - 1
        safe = np.clip(indexes, 0, len(before) - 2)
        keep = ((indexes >= 0) & (indexes < len(before) - 1)
                & (mapped - half_exposure > after[safe])
                & (mapped + half_exposure < before[safe + 1]))
        if keep.sum() < 128:
            return 0.0, keep, np.full(len(camera), -1), colours[safe]
        codes = colours[safe]
        score, decoded = _classify(values, codes, keep, classes)
        return score, keep, decoded, codes

    candidates = []
    for offset in range(-search_us, search_us + 1, 2000):
        score, *_ = evaluate(offset, 0.0)
        candidates.append((score, float(offset), 0.0))
    coarse = max(candidates)
    for correction in np.arange(-0.001, 0.001001, 0.0001):
        for offset in np.arange(coarse[1] - 12000, coarse[1] + 12001, 1000):
            score, *_ = evaluate(offset, correction)
            candidates.append((score, float(offset), float(correction)))
    refined = max(candidates)
    fine = []
    for correction in np.arange(refined[2] - 0.0001, refined[2] + 0.0001001, 0.00002):
        for offset in np.arange(refined[1] - 2000, refined[1] + 2001, 100):
            score, *_ = evaluate(offset, correction)
            fine.append((score, float(offset), float(correction)))
    top = max(r[0] for r in fine)
    plateau = [r for r in fine if r[0] >= top - 0.001]
    chosen = sorted(plateau, key=lambda r: (r[1], r[2]))[len(plateau) // 2]
    score, keep, decoded, codes = evaluate(chosen[1], chosen[2])
    aliases = [r[0] for r in candidates if abs(r[1] - chosen[1]) > 35000]
    return {"passed": score >= min_agreement and max(aliases, default=0) < score - 0.1,
            "agreement": score, "rgb_palette": classes.tolist(), "runner_up_outside_35ms": max(aliases, default=0),
            "frames": len(camera), "usable_frames": int(keep.sum()),
            "excluded_transition_or_tail_frames": int((~keep).sum()),
            "wrong_frame_indexes": np.flatnonzero(keep & (decoded != codes)).tolist(),
            "offset_us": chosen[1], "slope_correction_ppm": chosen[2] * 1e6,
            "near_best_offset_us": [min(r[1] for r in plateau), max(r[1] for r in plateau)],
            "device_us_per_camera_us": base_slope + chosen[2],
            "device_us_at_camera_us": {"camera_us": float(camera.mean()),
                                       "device_us": float(rough.mean() + chosen[1])},
            "meaning": "Optical LED clock mapping; pressure/contact latency is not measured."}


def truth_report(episode: str | Path, device: str, roi: tuple[int, int, int, int],
                 *, window_s=60.0, track_roi=False) -> dict[str, Any]:
    import av
    import numpy as np
    if window_s <= 0:
        raise ValueError("optical clock window must be positive")
    episode = Path(episode)
    manifest = load_manifest(episode)
    source = next(d for d in manifest["devices"] if d["sync"] == "source")
    stream = next(s for s in source["streams"] if manifest["streams"][s]["encoding"] == "h264")
    camera_rows = load_index(episode, stream)
    aux = load_index(episode, f"{device}/aux")
    stamps = unwrap([r["device_ts"] for r in aux])
    events, pings = [], []
    with data_path(episode, f"{device}/aux").open("rb") as handle:
        for row, stamp in zip(aux, stamps):
            frame = P.parse_frame(read_payload(handle, row))
            event = P.parse_led_event(frame.payload) if frame.kind == P.TYPE_DIAGNOSTIC else None
            if event is not None:
                events.append((event.event, stamp, stamp + ((event.after_us - event.before_us) & MASK),
                               event.rgb, event.dropped))
            if frame.kind == P.TYPE_PING_ACK:
                ack = P.parse_ping_ack(frame.payload)
                if ack is not None:
                    hold = (ack.t3_us - ack.t2_us) & MASK
                    pings.append(((ack.t1_us + row["host_ns"] / 1000) / 2, stamp - hold / 2))
    problems = []
    if manifest["status"] != "complete": problems.append("recording is not complete")
    if len(events) < 64: problems.append(f"only {len(events)} GLD1 events; need 64")
    if len(pings) < 3: problems.append(f"only {len(pings)} ping replies; need 3")
    if any(b[0] - a[0] != 1 for a, b in zip(events, events[1:])):
        problems.append("GLD1 event counter has gaps")
    if events and events[-1][4] != events[0][4]: problems.append("diagnostic reports dropped during capture")
    if problems:
        return {"episode": str(episode), "device": device, "passed": False, "errors": problems}
    x, y, width, height = roi
    if min(x, y) < 0 or min(width, height) < 4:
        raise ValueError("ROI must have non-negative origin and be at least 4 x 4 pixels")
    values = []
    decoded_frames = 0
    tracking_failed = False
    tracker = None
    if track_roi:
        from .tracking import RoiTracker, TrackingLost
        tracker = RoiTracker(roi)
    with av.open(str(data_path(episode, stream))) as video:
        video.streams.video[0].thread_type = "AUTO"
        for frame in video.decode(video=0):
            decoded_frames += 1
            if tracking_failed:
                continue
            if x + width > frame.width // 2 or y + height > frame.height:
                raise ValueError("ROI must stay within the left camera image")
            rgb = frame.to_ndarray(format="rgb24")
            if tracker is not None:
                try:
                    x, y, width, height = tracker.update(rgb)
                except TrackingLost as exc:
                    problems.append(str(exc))
                    tracking_failed = True
                    continue
            values.append(roi_features(rgb[y:y+height, x:x+width]))
    undecodable_prefix = 0
    raw_camera_packets = len(camera_rows)
    if decoded_frames != len(camera_rows):
        from ..ego_yctc.sei import has_idr
        with data_path(episode, stream).open('rb') as handle:
            for row in camera_rows:
                if has_idr(read_payload(handle, row)):
                    break
                undecodable_prefix += 1
        camera_rows = camera_rows[undecodable_prefix:]
    if decoded_frames != len(camera_rows):
        return {"episode": str(episode), "device": device, "passed": False,
                "errors": [f"decoded {decoded_frames} pictures for {len(camera_rows)} indexes"]}
    all_camera_frames = len(camera_rows)
    camera_rows = camera_rows[:len(values)]
    if len(camera_rows) < 128:
        return {"episode": str(episode), "device": device, "passed": False,
                "errors": problems + ["fewer than 128 tracked pictures"],
                "analyzed_camera_frames": len(camera_rows), "decoded_camera_frames": decoded_frames}
    exposure = np.array([r["meta"]["left_exposure_us"] for r in camera_rows], dtype=float)
    camera = np.array([r["device_ts"] for r in camera_rows], dtype=float) + exposure / 2
    host = np.array([r["host_ns"] / 1000 for r in camera_rows])
    events = np.asarray(events, dtype=float)
    pings = np.asarray(pings, dtype=float)
    segments = []
    bucket = ((camera - camera[0]) / (window_s * 1e6)).astype(int)
    groups = [np.flatnonzero(bucket == number) for number in np.unique(bucket)]
    if len(groups) > 1 and len(groups[-1]) < 128:
        tail = groups.pop()
        groups[-1] = np.concatenate((groups[-1], tail))
    for window, selected in enumerate(groups):
        if len(selected) < 128:
            problems.append(f"window {window}: fewer than 128 pictures for optical verification")
            continue
        e, h = camera[selected], host[selected]
        use = (pings[:, 0] >= h.min() - 1000000) & (pings[:, 0] <= h.max() + 1000000)
        if use.sum() < 3:
            problems.append(f"window {window}: fewer than 3 ping replies")
            continue
        hs, hi = np.polyfit(e - e.mean(), h - h.mean(), 1)
        ds, di = np.polyfit(pings[use, 0] - h.mean(), pings[use, 1], 1)
        rough = ds * (hs * (e - e.mean()) + hi) + di
        report = fit_light(e, rough, np.asarray(values)[selected], events[:, 1], events[:, 2],
                           events[:, 3].astype(int), exposure[selected])
        report["window"] = int(window)
        report["span_s"] = float((e[-1] - e[0]) / 1e6)
        report["first_camera_index"] = int(camera_rows[int(selected[0])]['index'])
        report["last_camera_index"] = int(camera_rows[int(selected[-1])]['index'])
        report["camera_receive_delay_ms"] = -report["offset_us"] / ds / 1000
        segments.append(report)
    return {"episode": str(episode), "device": device, "passed": bool(segments) and not problems
            and all(r["passed"] for r in segments), "errors": problems, "roi": list(roi),
            "events": len(events), "nominal_window_s": window_s, "windows": segments,
            "analyzed_camera_frames": len(values), "decoded_camera_frames": all_camera_frames,
            "raw_camera_packets": raw_camera_packets, "undecodable_prefix_frames": undecodable_prefix,
            "tracking": tracker.summary() if tracker is not None else None}
