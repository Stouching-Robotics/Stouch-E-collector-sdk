"""Command line: record, inspect, repeat, types."""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import secrets
import signal
import sys
import threading
import time

from ..core import registry
from ..core.inspect import inspect_episode
from ..core.profile import Profile
from ..core.recorder import atomic_json
from ..sdk import record as sdk_record


def _episode_dir(root: Path) -> Path:
    stamp = time.strftime("%Y%m%d_%H%M%S")
    return root / f"episode_{stamp}_{secrets.token_hex(2)}"


def _record(profile: Profile, output: Path, seconds: float, cancel: threading.Event) -> dict:
    return sdk_record(profile, output, duration_s=seconds, cancel=cancel)


def _print_report(report: dict) -> None:
    for check in report["checks"]:
        detail = "" if check["detail"] in (None, [], {}) else f"  {json.dumps(check['detail'], ensure_ascii=False)}"
        print(f"  [{check['result']:>4}] {check['check']}{detail}")
    print(f"=> {'PASS' if report['passed'] else 'FAIL'}  {report['episode']}")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="collector")
    sub = parser.add_subparsers(dest="command", required=True)

    record = sub.add_parser("record", help="record one episode")
    record.add_argument("--profile", required=True, type=Path)
    record.add_argument("--output", type=Path, help="episode directory (must not exist)")
    record.add_argument("--root", type=Path, default=Path("captures"))
    record.add_argument("--seconds", type=float, default=10.0)
    record.add_argument('--reference',action='store_true',help='alias for --output-format reference')
    record.add_argument('--output-format',choices=['reference','raw','both'],help='default: reference only')
    record.add_argument('--raw-output',type=Path,help='separate raw destination; requires raw/both')
    record.add_argument('--reference-output',type=Path,help='separate reference destination')
    record.add_argument('--diagnostics-output',type=Path,help='optional separate SDK diagnostics destination')
    record.add_argument('--codec-backend',choices=['auto','ffmpeg','mpp'])
    record.add_argument('--hardware',choices=['auto','software','required'])
    record.add_argument('--encoder-path',help='recording encoder ID from list_encode_paths() (e.g. auto/rkmpp/h264_nvenc/libx264)')
    record.add_argument('--retain-h264',action=argparse.BooleanOptionalAction,default=None,
                        help='also retain original video.h264 next to MP4 (default off)')
    record.add_argument('--glove-compensation-ms',type=float,help='reference host_time.csv adjustment; default 100 ms')
    record.add_argument('--acquire-baseline',action=argparse.BooleanOptionalAction,default=None,
                        help='acquire unloaded glove/fingertip pressure baselines before recording starts')
    record.add_argument('--baseline-samples',type=int,default=None,
                        help='number of pressure frames per hand device for unloaded baseline (default 30)')

    inspect = sub.add_parser("inspect", help="check an episode against the common criteria")
    inspect.add_argument("episode", type=Path)
    inspect.add_argument("--no-verify", action="store_true", help="skip payload checksums")
    inspect.add_argument("--fps-tolerance", type=float, default=0.005)
    inspect.add_argument("--json", action="store_true")

    repeat = sub.add_parser("repeat", help="record N episodes and check each (tests T1.1 etc.)")
    repeat.add_argument("--profile", required=True, type=Path)
    repeat.add_argument("--root", type=Path, default=Path("captures"))
    repeat.add_argument("--seconds", type=float, default=10.0)
    repeat.add_argument("--count", type=int, default=10)
    repeat.add_argument("--fps-tolerance", type=float, default=0.005)

    pair = sub.add_parser("pair", help="check ego <-> fingertip / wrist camera pairing")
    pair.add_argument("episode", type=Path)
    pair.add_argument("--device", action="append",
                      help="device name; default: every fingertip and wrist camera in the episode")
    pair.add_argument("--tolerance-us", type=int, default=3000, help="fingertip edge spacing")
    pair.add_argument("--expected-diff-ms", type=float, default=None,
                      help="wrist camera: expected camera - ego time difference; default: the "
                           "value measured on the reference rig when driver timestamps exist")
    pair.add_argument("--no-expected-diff", action="store_true",
                      help="wrist camera: only check that the time difference is stable")
    pair.add_argument("--tolerance-ms", type=float, default=None,
                      help="wrist camera: allowed time deviation; default half a frame period")
    pair.add_argument("--sequence-offset", type=int, default=None,
                      help="wrist camera: driver sequence of pulse P is P + offset; default: "
                           "anchored on the camera's first buffer after the source started (= P2)")
    pair.add_argument("--write", type=Path, help="write the pair table as JSON lines")

    synchronize = sub.add_parser("sync", help="generate SDK synchronized timelines for an existing episode")
    synchronize.add_argument("episode", type=Path)
    synchronize.add_argument("--profile", required=True, type=Path)

    clock = sub.add_parser("clock", help="glove timing report: missing frames, device clock fit")
    clock.add_argument("episode", type=Path)
    clock.add_argument("--device", action="append", help="default: every glove in the episode")
    clock.add_argument("--residual-tolerance-ms", type=float, default=5.0)
    clock.add_argument("--window-seconds", type=float, default=None,
                       help="check separate clock fits per window; default: one fit for the episode")

    glove_truth = sub.add_parser("glove-ledtruth", help="GLD1 glove RGB optical clock calibration")
    glove_truth.add_argument("episode", type=Path)
    glove_truth.add_argument("--device", required=True)
    glove_truth.add_argument("--roi", type=int, nargs=4, required=True,
                             metavar=("X", "Y", "WIDTH", "HEIGHT"),
                             help="lamp ROI in the left eye image, full resolution")
    glove_truth.add_argument("--window-seconds", type=float, default=60)
    glove_truth.add_argument("--track-roi", action="store_true",
                             help="follow board texture if the lamp moves")

    truth = sub.add_parser("ledtruth", help="fingertip LEDCAL2 firmware: check the pairing against "
                                             "the lamp code seen by the ego camera")
    truth.add_argument("episode", type=Path)
    truth.add_argument("--device", action="append", help="default: every fingertip in the episode")
    truth.add_argument("--pool", type=int, default=8, help="picture is mean-pooled by this factor")

    sub.add_parser("types", help="list device types")
    codecs=sub.add_parser('codecs',help='inspect FFmpeg or board MPP runtime capabilities')
    codecs.add_argument('--backend',choices=['auto','ffmpeg','mpp'],default='auto')
    board=sub.add_parser('board',help='inspect detected embedded board adaptation layer and defaults')
    board.add_argument('--probe',action='store_true',help='also run live board media backend probe')
    board.add_argument('--json',action='store_true',help='print machine-readable JSON')
    discovery = sub.add_parser("devices", help="discover connected logical devices from hardware")
    discovery.add_argument("--json", action="store_true", help="include physical USB topology and identities")

    sei = sub.add_parser("sei", help="decode YCTC SEI from original Annex-B H.264 into JSONL")
    sei.add_argument("input", type=Path)
    sei.add_argument("--output", type=Path, help="default: print JSONL to stdout")
    args = parser.parse_args(argv)

    cancel = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(number, lambda *_: cancel.set())
        except ValueError:
            pass  # not the main thread

    if args.command=='codecs':
        from ..media.capabilities import inspect_codecs
        result=inspect_codecs(args.backend)
        print(json.dumps(result,ensure_ascii=False,indent=2))
        return 0 if result['available'] else 1

    if args.command=='board':
        from ..platforms.board import current_board, normalize_arch, read_device_tree_compatible
        adapter=current_board()
        if adapter is None:
            payload={
                'board_detected':False,
                'arch':normalize_arch(),
                'compatible':list(read_device_tree_compatible()),
                'mode':'pc',
            }
        else:
            payload={'board_detected':True,**adapter.summary()}
            if args.probe:
                payload['media_probe']=adapter.probe_media()
        if args.json:
            print(json.dumps(payload,ensure_ascii=False,indent=2))
        else:
            if not payload['board_detected']:
                print(f"mode: pc ({payload['arch']})")
            else:
                print(f"board: {payload['model']} ({payload['display_name']})")
                print(f"  arch: {payload['arch']}")
                print(f"  codec: {payload['storage_defaults']['codec_backend']} ({payload['storage_defaults']['hardware_mode']})")
                print(f"  decxin_backend: {payload['decxin_backend']}")
                print(f"  sightac_flash_backend: {payload['sightac_flash_backend']}")
                print(f"  queue: {payload['storage_defaults']['queue_capacity']} pkts / {payload['storage_defaults']['queue_bytes'] // (1024*1024)} MiB")
                if 'media_probe' in payload:
                    print(f"  media_probe: available={payload['media_probe'].get('available')}")
        if args.probe and payload.get('board_detected') and not payload.get('media_probe',{}).get('available'):
            return 1
        return 0

    if args.command == "devices":
        from ..sdk import discover_devices
        report = discover_devices()
        if args.json:
            print(json.dumps(report,ensure_ascii=False,indent=2))
        else:
            for item in report['devices']:
                print(f"{item['type']}  {item['id']}  USB={item['usb_path']}")
            for issue in report['issues']:
                print('ERROR: '+json.dumps(issue,ensure_ascii=False),file=sys.stderr)
        return 1 if report['issues'] else 0

    if args.command == "types":
        print("\n".join(registry.known_types()))
        return 0

    if args.command == "sei":
        from ..devices.ego_yctc.sei import iter_annex_b_sei
        output = args.output.open("w", encoding="utf-8") if args.output else sys.stdout
        count = 0
        try:
            with args.input.open("rb") as source:
                for count, (offset, record) in enumerate(iter_annex_b_sei(source), 1):
                    row = {"index": count - 1, "nal_offset": offset, **asdict(record)}
                    output.write(json.dumps(row, ensure_ascii=False) + "\n")
        finally:
            if args.output:
                output.close()
        print(f"YCTC SEI records: {count}", file=sys.stderr)
        return 0 if count else 1

    if args.command == "inspect":
        report = inspect_episode(args.episode, verify_payloads=not args.no_verify,
                                 fps_tolerance=args.fps_tolerance)
        if args.json:
            print(json.dumps(report, ensure_ascii=False, indent=2))
        else:
            _print_report(report)
        return 0 if report["passed"] else 1

    if args.command == "pair":
        from ..core.recorder import load_manifest
        from ..devices.decxin.pairing import (MEASURED_DRIVER_DIFF_MS, cross_check, pair_camera)
        from ..devices.fingertip.pairing import pair_episode
        kinds = {d["name"]: d["type"] for d in load_manifest(args.episode)["devices"]}
        names = args.device or [n for n, kind in kinds.items() if kind in ("fingertip", "decxin")]
        unknown = [n for n in names if kinds.get(n) not in ("fingertip", "decxin")]
        if not names or unknown:
            print(f"not a fingertip or wrist camera in this episode: {unknown}" if unknown
                  else "no fingertip or wrist camera in this episode")
            return 1
        ok, table, cameras = True, [], []
        for name in names:
            if kinds[name] == "fingertip":
                report = pair_episode(args.episode, name, tolerance_us=args.tolerance_us)
            else:
                report = pair_camera(args.episode, name, sequence_offset=args.sequence_offset,
                                     tolerance_ms=args.tolerance_ms)
                expected = args.expected_diff_ms
                if expected is None and not args.no_expected_diff \
                        and report["summary"].get("timing_basis") == "driver":
                    expected = MEASURED_DRIVER_DIFF_MS
                if expected is not None and not args.no_expected_diff:
                    report = pair_camera(args.episode, name, sequence_offset=args.sequence_offset,
                                         tolerance_ms=args.tolerance_ms, expected_diff_ms=expected)
                cameras.append(report)
            print(f"--- {name}")
            _print_report({**report, "episode": f"{report['episode']} [{name}]"})
            print("  " + json.dumps(report["summary"], ensure_ascii=False))
            ok = ok and report["passed"]
            table += [{"device": name, **row} for row in report["pairs"]]
        if len(cameras) == 2:
            hz = load_manifest(args.episode)["streams"][cameras[0]["camera_stream"]].get("nominal_hz")
            cross = cross_check(cameras, args.tolerance_ms or (500.0 / hz if hz else 16.0))
            print("--- wrist cameras against each other")
            print(f"  [{cross['result']:>4}] {cross['check']}  {json.dumps(cross['detail'], ensure_ascii=False)}")
            ok = ok and cross["result"] == "pass"
        if args.write:
            args.write.write_text("".join(json.dumps(row) + "\n" for row in table), encoding="utf-8")
        return 0 if ok else 1

    if args.command == "glove-ledtruth":
        from ..devices.glove.ledtruth import truth_report
        report = truth_report(args.episode, args.device, tuple(args.roi),
                              window_s=args.window_seconds, track_roi=args.track_roi)
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0 if report["passed"] else 1

    if args.command == "ledtruth":
        from ..devices.fingertip.ledtruth import truth_report
        report = truth_report(args.episode, args.device, pool=args.pool)
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0 if report["passed"] else 1

    if args.command == "sync":
        from ..sdk import synchronize_episode
        report = synchronize_episode(args.episode, args.profile)
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0 if report["status"] == "ready" else 1

    if args.command == "clock":
        from ..core.recorder import load_manifest
        from ..devices.glove.timing import clock_report
        gloves = [d["name"] for d in load_manifest(args.episode)["devices"] if d["type"] == "glove"]
        names = args.device or gloves
        unknown = [n for n in names if n not in gloves]
        if not names or unknown:
            print(f"not a glove in this episode: {unknown}" if unknown
                  else "no glove in this episode")
            return 1
        ok = True
        for name in names:
            report = clock_report(args.episode, name,
                                  residual_tolerance_ms=args.residual_tolerance_ms,
                                  window_s=args.window_seconds)
            print(f"--- {name}")
            _print_report({**report, "episode": f"{report['episode']} [{name}]"})
            print("  " + json.dumps(report["summary"], ensure_ascii=False))
            ok = ok and report["passed"]
        return 0 if ok else 1

    profile = Profile.load(args.profile)
    if args.command == "record":
        if (args.reference or args.output_format or args.raw_output or args.reference_output
                or args.diagnostics_output or args.codec_backend or args.hardware
                or args.encoder_path is not None
                or args.glove_compensation_ms is not None or args.retain_h264 is not None
                or args.acquire_baseline is not None or args.baseline_samples is not None):
            from ..storage.config import ReferenceConfig
            value=ReferenceConfig.parse(profile.storage).as_dict()
            chosen=args.output_format or ('reference' if args.reference else None)
            if chosen:
                value.update(format=chosen,enabled=chosen!='raw')
                if chosen=='raw':value['reference_path']=None
                if chosen=='reference':value['raw_path']=None
            for key,setting in [('backend',args.codec_backend),('hardware',args.hardware),
                                ('encoder_path',args.encoder_path),
                                ('retain_h264',args.retain_h264),
                                ('glove_compensation_ms',args.glove_compensation_ms),
                                ('acquire_baseline',args.acquire_baseline),
                                ('baseline_samples',args.baseline_samples),
                                ('raw_path',str(args.raw_output) if args.raw_output else None),
                                ('reference_path',str(args.reference_output) if args.reference_output else None),
                                ('diagnostics_path',str(args.diagnostics_output) if args.diagnostics_output else None)]:
                if setting is not None:value[key]=setting
            profile.storage=ReferenceConfig.parse(value).as_dict()
            if args.encoder_path is not None and profile.storage['encoder_path'] != 'auto':
                if profile.storage['format'] == 'raw':
                    parser.error('--encoder-path requires reference or both output')
                from ..sdk import list_encode_paths
                choices = [o['id'] for o in list_encode_paths()['options'] if o.get('available')]
                if profile.storage['encoder_path'] not in choices:
                    parser.error('unavailable --encoder-path, choose from ' + ', '.join(choices))
        output = args.output or _episode_dir(args.root)
        output.parent.mkdir(parents=True, exist_ok=True)
        manifest = _record(profile, output, args.seconds, cancel)
        return 0 if manifest["status"] == "complete" else 1

    # repeat
    args.root.mkdir(parents=True, exist_ok=True)
    rows = []
    for number in range(1, args.count + 1):
        if cancel.is_set():
            break
        output = _episode_dir(args.root)
        print(f"\n===== run {number}/{args.count}: {output} =====")
        _record(profile, output, args.seconds, cancel)
        report = inspect_episode(output, fps_tolerance=args.fps_tolerance)
        _print_report(report)
        rows.append({"episode": str(output), "passed": report["passed"],
                     "first_packets": report["first_packets"],
                     "failed_checks": [c["check"] for c in report["checks"] if c["result"] == "FAIL"]})
    firsts = {json.dumps({s: v.get("trigger_id") for s, v in row["first_packets"].items()},
                         sort_keys=True) for row in rows}
    summary = {"runs": len(rows), "requested": args.count,
               "all_passed": bool(rows) and len(rows) == args.count and all(r["passed"] for r in rows),
               "first_trigger_identical_across_runs": len(firsts) == 1,
               "first_trigger_variants": sorted(firsts), "episodes": rows}
    path = args.root / f"repeat_summary_{time.strftime('%Y%m%d_%H%M%S')}.json"
    atomic_json(path, summary)
    print(f"\nsummary: {path}\n  runs passed: {sum(r['passed'] for r in rows)}/{args.count}"
          f"\n  first trigger identical across runs: {summary['first_trigger_identical_across_runs']}")
    return 0 if summary["all_passed"] and summary["first_trigger_identical_across_runs"] else 1


if __name__ == "__main__":
    sys.exit(main())
