"""Light truth for the fingertip sync pairing (calibration firmware LEDCAL2).

The LEDCAL2 firmware (firmware/fingertip_ledcal2) shows a pseudo-random 3-bit
word per sync pulse on the board's RGB lamp:

  red, green  switch to word(n+1) half a period after edge n, so a camera
              exposure within half a period of edge m sees word(m)
  blue        switches to word(n+1) at edge n + step/32 of a period, where
              step = (n >> 5) & 31 changes every 32 pulses; which pulses' blue
              bit a frame shows therefore tells where the exposure sits
              relative to the edge

The ego camera films the lamps. For every camera frame the collector's pairing
claims a pulse count (frame trigger P <-> pulse report P <-> firmware count n).
This module reads the lamp in the pictures and checks that claim against what
the lamp really showed. It needs numpy; decoding the video needs PyAV.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any, Iterable

SEEDS = {"left": 0x243F6A88, "right": 0x85A308D3}
STEPS = 32            # blue switch time: 32 steps across one period
BLOCK_SHIFT = 5       # the step changes every 32 pulses
FIRST_CODED_BURST_INDEX = 3   # edge 1 has no period, edge 2 schedules word(3)
CHANNELS = ("red", "green", "blue")


def led_word(pulse: int, side: str) -> int:
    """The 3-bit word for a pulse count; bit 0 red, bit 1 green, bit 2 blue.
    Must stay identical to ledcal_word() in the firmware patch."""
    x = (pulse ^ SEEDS[side]) & 0xFFFFFFFF
    x ^= x >> 16
    x = (x * 0x85EBCA6B) & 0xFFFFFFFF
    x ^= x >> 13
    x = (x * 0xC2B2AE35) & 0xFFFFFFFF
    x ^= x >> 16
    return x & 7


def led_bit(pulse: int, side: str, channel: int) -> int:
    return (led_word(pulse, side) >> channel) & 1


def switch_offset_us(pulse: int, channel: int, period_us: int) -> int:
    """How long after edge `pulse` the channel switches to word(pulse + 1)."""
    if channel != 2:
        return period_us // 2
    return (period_us // STEPS) * ((pulse >> BLOCK_SHIFT) & (STEPS - 1))


def shown_bit(count: int, tau_us: float, side: str, channel: int, period_us: int) -> int:
    """What the lamp shows at time edge(count) + tau_us (firmware model)."""
    for k in (count + 1, count, count - 1, count - 2):
        if tau_us >= (k - count) * period_us + switch_offset_us(k, channel, period_us):
            return led_bit(k + 1, side, channel)
    return led_bit(count - 2, side, channel)


# ---------------------------------------------------------------- analysis

def _fold_split(n: int, block: int = 16):
    import numpy as np
    fold = (np.arange(n) // block) % 2
    return fold == 0, fold == 1


def _readout_agreement(values, bits) -> float:
    """Fit bit ~ linear(values) on half of the frames, test on the other half
    (both ways). A wrong hypothesis about which bit a frame shows cannot
    generalise because the words are pseudo-random."""
    import numpy as np
    n = len(bits)
    design = np.column_stack([values, np.ones(n)])
    target = np.asarray(bits, dtype=np.float64)
    right = 0
    for train, test in (_fold_split(n), _fold_split(n)[::-1]):
        if target[train].min() == target[train].max():
            return 0.5
        weights, *_ = np.linalg.lstsq(design[train], target[train], rcond=None)
        right += int(((design[test] @ weights > 0.5) == (target[test] > 0.5)).sum())
    return right / n


def _decode(values, bits):
    """Per-frame decision with a readout fitted on all frames."""
    import numpy as np
    design = np.column_stack([values, np.ones(len(bits))])
    target = np.asarray(bits, dtype=np.float64)
    weights, *_ = np.linalg.lstsq(design, target, rcond=None)
    return (design @ weights > 0.5).astype(int)


def analyze(frames, triggers: list[int], counts: list[int | None], side: str, *,
            period_us: int = 33333, lags: Iterable[int] = range(-6, 7),
            min_agreement: float = 0.98) -> dict[str, Any]:
    """frames: uint8 array (N, H, W, 3), one picture per camera frame.
    triggers[i]: the frame's trigger number (for reporting).
    counts[i]: the firmware pulse count the collector paired with frame i, or
    None when the frame must be left out (no pulse report, start of burst)."""
    import numpy as np
    lags = list(lags)
    keep = np.array([c is not None for c in counts])
    if keep.sum() < 128:
        return {"passed": False, "error": f"only {int(keep.sum())} usable frames; need at least 128"}
    used_counts = np.array([c for c in counts if c is not None], dtype=np.int64)
    used_triggers = [t for t, c in zip(triggers, counts) if c is not None]
    stack = frames[keep]
    n, height, width, _ = stack.shape

    # 1. find the lamp: the pixel whose red and green planes follow the
    #    predicted red and green bits best, over all candidate lags
    score = np.zeros((len(lags), height * width), dtype=np.float32)
    for channel in (0, 1):
        plane = stack[..., channel].reshape(n, -1).astype(np.float32)
        plane -= plane.mean(axis=0)
        norm = np.sqrt((plane ** 2).sum(axis=0)) + 1e-6
        for row, lag in enumerate(lags):
            bits = np.array([led_bit(int(c) + lag, side, channel) for c in used_counts], dtype=np.float32)
            bits -= bits.mean()
            score[row] += (bits @ plane) / (norm * (np.sqrt((bits ** 2).sum()) + 1e-6)) / 2
        del plane
    best_lag_row, best_pixel = np.unravel_index(int(score.argmax()), score.shape)
    peak = float(score[best_lag_row, best_pixel])
    row, col = divmod(int(best_pixel), width)
    r0, r1, c0, c1 = max(row - 2, 0), min(row + 3, height), max(col - 2, 0), min(col + 3, width)
    local = score[best_lag_row].reshape(height, width)[r0:r1, c0:c1]
    mask = local >= 0.6 * peak
    values = stack[:, r0:r1, c0:c1, :].astype(np.float64)[:, mask, :].mean(axis=1)   # (n, 3)

    # 2. which pulse does each frame show? (red and green, each on its own)
    numbering: dict[str, Any] = {}
    for channel in (0, 1):
        table = {lag: round(_readout_agreement(
            values, [led_bit(int(c) + lag, side, channel) for c in used_counts]), 4) for lag in lags}
        best = max(table, key=table.get)
        numbering[CHANNELS[channel]] = {"best_lag": best, "agreement": table[best],
                                        "runner_up": max(v for k, v in table.items() if k != best)}
    lag_r, lag_g = numbering["red"]["best_lag"], numbering["green"]["best_lag"]
    wrong: list[int] = []
    if lag_r == lag_g:
        for channel in (0, 1):
            bits = np.array([led_bit(int(c) + lag_r, side, channel) for c in used_counts])
            wrong += [used_triggers[i] for i in np.nonzero(_decode(values, bits) != bits)[0]]
    wrong = sorted(set(wrong))

    # 3. where is the exposure relative to the edge? (blue)
    truth = used_counts + lag_r
    grid = [period_us * k // (2 * STEPS) for k in range(-STEPS, STEPS + 1)]   # half-step grid
    tau_table = {tau: _readout_agreement(
        values, [shown_bit(int(c), tau + 1, side, 2, period_us) for c in truth]) for tau in grid}
    top = max(tau_table.values())
    good = sorted(t for t, v in tau_table.items() if v >= top - 0.005)
    steps_seen = sorted({int((c >> BLOCK_SHIFT) & (STEPS - 1)) for c in truth})
    blue = {"agreement": round(top, 4),
            "exposure_after_edge_us": [good[0], good[-1] + period_us // (2 * STEPS)],
            "steps_seen": len(steps_seen), "steps_total": STEPS,
            "complete": len(steps_seen) == STEPS}

    numbering_ok = (lag_r == lag_g == 0 and numbering["red"]["agreement"] >= min_agreement
                    and numbering["green"]["agreement"] >= min_agreement)
    return {
        "passed": bool(numbering_ok),
        "side": side, "frames_used": int(n),
        "triggers": [used_triggers[0], used_triggers[-1]],
        "lamp": {"row": row, "column": col, "pixels": int(mask.sum()), "correlation": round(peak, 3)},
        "numbering": numbering,
        "lamp_minus_collector": lag_r if lag_r == lag_g else None,
        "frames_disagreeing": {"count": len(wrong), "first": wrong[:10]},
        "blue": blue,
    }


# ---------------------------------------------------------------- episode

def load_frames(video: Path, *, pool: int = 8, eye_width: int | None = None):
    """Decode the ego H.264 stream; keep the left eye, mean-pooled by `pool`."""
    import av
    import numpy as np
    pictures = []
    with av.open(str(video), format="h264") as container:
        for frame in container.decode(video=0):
            image = frame.to_ndarray(format="rgb24")
            if eye_width:
                image = image[:, :eye_width]
            h, w = image.shape[0] // pool * pool, image.shape[1] // pool * pool
            pooled = image[:h, :w].reshape(h // pool, pool, w // pool, pool, 3).mean(axis=(1, 3))
            pictures.append(np.rint(pooled).astype(np.uint8))
    return np.stack(pictures)


def truth_report(episode: str | Path, devices: list[str] | None = None, *, pool: int = 8) -> dict[str, Any]:
    from ...core.recorder import data_path, load_index, load_manifest
    from . import protocol as P
    episode = Path(episode)
    manifest = load_manifest(episode)
    source = next(name for name, info in manifest["streams"].items() if info.get("pairing") == "source")
    camera = load_index(episode, source)
    reports = manifest.get("device_reports", {})
    names = devices or [d["name"] for d in manifest["devices"] if d["type"] == "fingertip"]
    hz = manifest["streams"][source].get("nominal_hz") or 30
    period_us = round(1e6 / hz)
    width = (reports.get(manifest["streams"][source]["device"], {}).get("prepare", {})
             .get("capture", {}).get("width"))
    frames = load_frames(data_path(episode, source), pool=pool, eye_width=width // 2 if width else None)
    result: dict[str, Any] = {"episode": str(episode), "camera_frames": len(camera),
                              "decoded_pictures": int(len(frames)), "pool": pool, "devices": {}}
    if len(frames) != len(camera):
        result["passed"] = False
        result["error"] = "decoded picture count differs from the camera index"
        return result
    triggers = [row["trigger_id"] for row in camera]
    for name in names:
        prepare = reports.get(name, {}).get("prepare") or {}
        version = prepare.get("firmware")
        side = P.side_from_version(tuple(int(p) for p in version.split("."))) if version else None
        if side not in SEEDS:
            result["devices"][name] = {"passed": False, "error": f"cannot tell left/right from firmware {version}"}
            continue
        by_burst = {row["trigger_id"]: row["meta"].get("count")
                    for row in load_index(episode, f"{name}/pulses")}
        counts = [by_burst.get(t) if t is not None and t >= FIRST_CODED_BURST_INDEX else None
                  for t in triggers]
        result["devices"][name] = analyze(frames, triggers, counts, side, period_us=period_us)
    result["passed"] = bool(result["devices"]) and all(r.get("passed") for r in result["devices"].values())
    return result
