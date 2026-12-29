"""Side-by-side pictures of paired frames, for the stopwatch test (T5.2).

For each chosen ego trigger number P this writes one PNG: ego left eye, then
each wrist camera's frame of pulse P (see collector/devices/decxin/pairing.py), so a
millisecond stopwatch visible to all cameras can be read off one picture.
Reading the numbers is done by a person; this tool only puts the frames together.

Needs ffmpeg on PATH. Read-only on the episode.

    python tools/pair_sheet.py captures/t5_2 --pulses 30,150,270 --rotate180
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from collector.core.recorder import data_path, load_index, load_manifest, read_payload  # noqa: E402
from collector.devices.decxin.pairing import default_sequence_offset  # noqa: E402


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("episode", type=Path)
    parser.add_argument("--pulses", help="comma-separated trigger numbers; default: 6 spread evenly")
    parser.add_argument("--out", type=Path, help="output directory; default <episode>/pair_sheet")
    parser.add_argument("--sequence-offset", type=int, default=None,
                        help="driver sequence - trigger number; default: anchored on each camera's first buffer")
    parser.add_argument("--rotate180", action="store_true", help="turn every picture upside down")
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--crop", action="append", default=[], metavar="DEVICE=W:H:X:Y",
                        help="crop one view before scaling (ffmpeg crop syntax, source pixels; "
                             "DEVICE is ego or a wrist camera name); repeatable")
    args = parser.parse_args(argv)
    manifest = load_manifest(args.episode)
    source = next(n for n, i in manifest["streams"].items() if i.get("pairing") == "source")
    wrists = {i["device"]: n for n, i in manifest["streams"].items() if i.get("encoding") == "mjpeg"}
    if not wrists:
        print("no MJPEG camera stream in this episode")
        return 1
    crops = dict(item.split("=", 1) for item in args.crop)
    ego = load_index(args.episode, source)
    by_trigger = {row["trigger_id"]: row for row in ego}
    offsets = {name: default_sequence_offset(manifest, name) if args.sequence_offset is None
               else args.sequence_offset for name in wrists}
    tables = {name: {row["seq"] - offsets[name]: row for row in load_index(args.episode, stream)}
              for name, stream in wrists.items()}
    common = sorted(t for t in by_trigger if all(t in table for table in tables.values()))
    if not common:
        print("no pulse has a frame from every camera")
        return 1
    if args.pulses:
        pulses = [int(p) for p in args.pulses.split(",")]
        missing = [p for p in pulses if p not in common]
        if missing:
            print(f"not available from every camera: {missing} (available {common[0]}..{common[-1]})")
            return 1
    else:
        pulses = [common[round(i * (len(common) - 1) / 5)] for i in range(6)]
    out = args.out or args.episode / "pair_sheet"
    out.mkdir(parents=True, exist_ok=True)
    turn = "transpose=2,transpose=2," if args.rotate180 else ""

    def view(name: str, default: str = "") -> str:
        crop = crops.get(name, default)
        return (f"crop={crop}," if crop else "") + f"{turn}scale=-2:{args.height}"

    with tempfile.TemporaryDirectory() as work:
        for pulse in pulses:
            inputs, filters = [], []
            # the ego frame: decode up to that picture and keep only it
            index = by_trigger[pulse]["index"]
            inputs += ["-i", str(data_path(args.episode, source))]
            width = manifest["device_reports"].get(manifest["streams"][source]["device"], {}) \
                .get("prepare", {}).get("capture", {}).get("width")
            left_eye = f"{width // 2}:ih:0:0" if width else "iw/2:ih:0:0"
            filters.append(f"[0:v]select='eq(n\\,{index})',{view('ego', left_eye)}[v0]")
            for number, (name, stream) in enumerate(wrists.items(), start=1):
                row = tables[name][pulse]
                with data_path(args.episode, stream).open("rb") as handle:
                    picture = Path(work) / f"{name}_{pulse}.jpg"
                    picture.write_bytes(read_payload(handle, row))
                inputs += ["-i", str(picture)]
                filters.append(f"[{number}:v]{view(name)}[v{number}]")
            count = len(wrists) + 1
            filters.append("".join(f"[v{i}]" for i in range(count)) + f"hstack={count}[o]")
            target = out / f"pulse_{pulse:06d}.png"
            subprocess.run(["ffmpeg", "-loglevel", "error", "-y", *inputs, "-filter_complex",
                            ";".join(filters), "-map", "[o]", "-frames:v", "1", "-update", "1",
                            str(target)], check=True)
            print(json.dumps({"pulse": pulse, "ego_index": index,
                              **{name: tables[name][pulse]["seq"] for name in wrists},
                              "picture": str(target)}, ensure_ascii=False))
    print(f"order in each picture: ego (left eye) | " + " | ".join(wrists))
    return 0


if __name__ == "__main__":
    sys.exit(main())
