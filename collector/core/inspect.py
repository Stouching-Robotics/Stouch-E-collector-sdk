"""Offline checks of a finished episode against the common pass criteria
(docs/04 section 2). Read-only."""
from __future__ import annotations

from pathlib import Path
from typing import Any

from .recorder import data_path, load_index, load_manifest, read_payload,native_root


def _check(checks: list, name: str, ok: bool | None, detail: Any = None) -> None:
    checks.append({"check": name, "result": "skip" if ok is None else ("pass" if ok else "FAIL"),
                   "detail": detail})


def inspect_episode(episode: str | Path, *, verify_payloads: bool = True,
                    fps_tolerance: float = 0.005, min_fps_seconds: float = 3.0) -> dict[str, Any]:
    episode = Path(episode)
    manifest = load_manifest(episode)
    if manifest['schema']=='collector-reference/1':
        return inspect_reference(episode,manifest)
    episode=native_root(episode)
    checks: list[dict[str, Any]] = []
    _check(checks, "status complete", manifest.get("status") == "complete", manifest.get("status"))
    _check(checks, "no errors", not manifest.get("errors"), manifest.get("errors"))
    first = manifest.get("startup", {}).get("first_packets", {})
    has_source = manifest.get("combination", {}).get("has_source", True)
    expected = {name for name, info in manifest["streams"].items()
                if has_source or not info.get("silent_without_pulses")}
    _check(checks, "start-up record for every stream", expected <= set(first),
           {"missing": sorted(expected - set(first))})
    streams: dict[str, Any] = {}
    for name, info in manifest["streams"].items():
        rows = load_index(episode, name)
        report: dict[str, Any] = {"count": len(rows)}
        _check(checks, f"{name}: count matches manifest",
               manifest.get("counts", {}).get(name) == len(rows),
               {"manifest": manifest.get("counts", {}).get(name), "index": len(rows)})
        gaps = [(a["seq"], b["seq"]) for a, b in zip(rows, rows[1:])
                if (b["seq"] - a["seq"]) & 0xFFFFFFFF != 1]
        if info.get("seq_contiguous", True):
            report["seq_gaps"] = gaps[:20]
            _check(checks, f"{name}: driver sequence continuous", not gaps, gaps[:5])
        expected, extent_ok = 0, True
        for position, row in enumerate(rows):
            if row["index"] != position or row["offset"] != expected or row["length"] <= 0:
                extent_ok = False
                break
            expected += row["length"]
        size = data_path(episode, name).stat().st_size
        _check(checks, f"{name}: index extents contiguous and cover the data file",
               extent_ok and size == expected, {"data_bytes": size, "indexed_bytes": expected})
        if verify_payloads and extent_ok:
            bad = 0
            with data_path(episode, name).open("rb") as handle:
                for row in rows:
                    try:
                        read_payload(handle, row)
                    except ValueError:
                        bad += 1
            _check(checks, f"{name}: payload checksums", bad == 0, {"bad": bad})
        triggers = [r["trigger_id"] for r in rows if r["trigger_id"] is not None]
        if triggers:
            jumps = [(a, b) for a, b in zip(triggers, triggers[1:]) if (b - a) & 0xFFFFFFFF != 1]
            report.update(first_trigger=triggers[0], last_trigger=triggers[-1],
                          trigger_gaps=jumps[:20])
            _check(checks, f"{name}: every packet has a trigger number",
                   len(triggers) == len(rows), {"with": len(triggers), "total": len(rows)})
            _check(checks, f"{name}: trigger numbers continuous", not jumps, jumps[:5])
        running = [r for r in rows if r.get("phase") == "run"]
        hz = info.get("nominal_hz")
        if len(running) >= 2:
            span = (running[-1]["host_ns"] - running[0]["host_ns"]) / 1e9
            measured = (len(running) - 1) / span if span > 0 else None
            report.update(run_seconds=span, run_hz=measured)
            if hz and measured and span >= min_fps_seconds:
                deviation = abs(measured - hz) / hz
                report["hz_deviation"] = deviation
                allowed = info.get("rate_tolerance") or fps_tolerance
                _check(checks, f"{name}: rate within {allowed:.1%} of {hz:g} Hz",
                       deviation <= allowed, {"measured_hz": measured})
            elif hz:
                _check(checks, f"{name}: rate", None, f"run span {span:.2f}s too short to judge")
        streams[name] = report
    for device, report in manifest.get("device_reports", {}).items():
        startup = report.get("startup") or {}
        if "skipped_bad_buffers" in startup:
            _check(checks, f"{device}: skipped start-up buffers recorded", True,
                   {"skipped": startup["skipped_bad_buffers"],
                    "first_good_frame": startup.get("first_good_frame")})
        exposure = startup.get("exposure") or {}
        if exposure.get("requested_us") is not None and exposure.get("first_us") is not None:
            description=(f'{device}: measured exposure within 0..{exposure["max_allowed_us"]} us after startup'
                         if 'max_allowed_us' in exposure else
                         f'{device}: measured exposure reached the requested value and stayed there')
            _check(checks, description,
                   exposure.get("reached_at_seq") is not None
                   and not exposure.get("frames_off_after_reached"), exposure)
    failed = [c for c in checks if c["result"] == "FAIL"]
    return {"episode": str(episode), "passed": not failed, "failed": len(failed),
            "checks": checks, "streams": streams,
            "first_packets": first}


def inspect_reference(episode,manifest):
    """Fast reference-layout checks. Never pretend raw index CRCs were retained."""
    import csv,json
    import pyarrow.parquet as pq
    root=Path(episode)
    if (root/'reference').is_dir():root=root/'reference'
    checks=[];streams={}
    _check(checks,'status complete',manifest['status']=='complete',manifest['status'])
    _check(checks,'no errors',not manifest['errors'],manifest['errors'])
    _check(checks,'reference writer complete',manifest.get('reference',{}).get('status')=='complete')
    for path in sorted(root.glob('*/*/meta.json')):
        value=json.loads(path.read_text())
        if 'video' not in value:continue
        video=value['video'];name=video['source_stream']
        with (path.parent/value['frames_csv']).open() as handle:
            rows=sum(1 for _ in csv.DictReader(handle)) if value['frames_csv'].endswith('.csv') else sum(1 for _ in handle)
        window=value.get('recording_window')
        count=(window['saved'] if isinstance(window,dict) and window.get('enabled')
               else manifest['counts'].get(name))
        _check(checks,f'{name}: frame table count matches capture',rows==count==video['frames'])
        if video['available']:
            media=path.parent/video['file']
            _check(checks,f'{name}: video closed with matching output count',
                media.is_file() and media.stat().st_size>0 and video.get('closed') is True
                and video.get('packets_out')==count)
        streams[name]={'count':count}
    for path in sorted(root.glob('*/session.json')):
        value=json.loads(path.read_text())
        if 'parquet_file' not in value:continue
        parquet=pq.ParquetFile(path.parent/value['parquet_file'])
        _check(checks,f'{path.parent.name}: parquet row count',parquet.metadata.num_rows==value['rows'])
        raw=path.parent/value['raw_stream']
        _check(checks,f'{path.parent.name}: original transport bytes',
               raw.is_file() and raw.stat().st_size==value['raw_bytes'])
    _check(checks,'SDK raw-index checksum verification',None,'raw indexes were not selected; reference writer checks and original transport bytes are retained')
    failed=[check for check in checks if check['result']=='FAIL']
    return {'episode':str(episode),'passed':not failed,'failed':len(failed),'checks':checks,
            'streams':streams,'first_packets':manifest.get('startup',{}).get('first_packets',{})}
