#!/usr/bin/env python3
"""T1.3: compare a logic-analyzer pulse list with one recorded episode.

The analyzer CSV needs one row per pulse (header row allowed), e.g. the
``d0_pulse_edges.csv`` format with the rising-edge time in milliseconds in a
column named ``rising_ms``.

Expected relation, assuming analyzer and recording cover the same stream start:

    pulses = (first_trigger - 1) + saved_frames + pulses_after_last_frame

Pass: pulses_after_last_frame is between 0 and --max-tail, and the median pulse
period matches the recorded frame period.
"""
import argparse
import csv
from pathlib import Path
import statistics
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from collector.core.recorder import load_index, load_manifest  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("episode", type=Path)
    parser.add_argument("edges_csv", type=Path)
    parser.add_argument("--stream", default="ego/stereo")
    parser.add_argument("--column", default="rising_ms")
    parser.add_argument("--max-tail", type=int, default=10)
    args = parser.parse_args()

    with args.edges_csv.open(newline="") as handle:
        rising = [float(row[args.column]) for row in csv.DictReader(handle) if row.get(args.column)]
    rows = load_index(args.episode, args.stream)
    triggers = [r["trigger_id"] for r in rows]
    if not rows or any(t is None for t in triggers):
        print("FAIL: episode has frames without a trigger number")
        return 1
    first, last, frames = triggers[0], triggers[-1], len(rows)
    pulses = len(rising)
    before = first - 1
    tail = pulses - before - frames
    period_ms = statistics.median(b - a for a, b in zip(rising, rising[1:])) if pulses > 1 else None
    hz = load_manifest(args.episode)["streams"][args.stream].get("nominal_hz")
    print(f"analyzer pulses          : {pulses}")
    print(f"saved frames             : {frames}  (trigger {first}..{last})")
    print(f"pulses before first frame: {before}")
    print(f"pulses after last frame  : {tail}")
    if period_ms:
        print(f"median pulse period      : {period_ms:.5f} ms ({1000 / period_ms:.4f} Hz), nominal {hz} Hz")
    problems = []
    if last - first + 1 != frames:
        problems.append("trigger numbers are not continuous")
    if not 0 <= tail <= args.max_tail:
        problems.append(f"pulses after last frame = {tail}, expected 0..{args.max_tail}")
    if period_ms and hz and abs(1000 / period_ms - hz) / hz > 0.005:
        problems.append("pulse rate differs from the nominal frame rate by more than 0.5%")
    print("=> " + ("PASS" if not problems else "FAIL: " + "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
