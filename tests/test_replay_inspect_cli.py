"""A4 (replay reproduces a recording), inspection of damaged episodes, CLI."""
import json
import threading
import time

from collector.apps import cli
from collector.core.inspect import inspect_episode
from collector.core.recorder import data_path, load_index, load_manifest
from conftest import raw_session as run_session
from collector.devices.replay import ReplayDevice
from collector.devices.sim import SimModule, SimSource


def replay_all(episode, out, names, fast, log):
    devices = [ReplayDevice(name, episode=episode) for name in names]
    cancel = threading.Event()

    def watch():
        while not all(d.exhausted for d in devices):
            time.sleep(0.005)
        time.sleep(0.2)                 # let the writer drain
        cancel.set()
    threading.Thread(target=watch, daemon=True).start()
    return run_session(devices, out, duration_s=60, settings=fast, cancel=cancel, log=log)


def strip(rows):
    return [{k: v for k, v in row.items() if k != "phase"} for row in rows]


def test_replay_reproduces_data_and_index(tmp_path, fast, quiet_log):
    original = tmp_path / "original"
    run_session([SimSource(hz=200), SimModule("left", hz=200)], original, duration_s=0.5,
                settings=fast, log=quiet_log)
    copy = tmp_path / "copy"
    manifest = replay_all(original, copy, ["ego", "left"], fast, quiet_log)
    assert manifest["status"] == "complete", manifest["errors"]
    for stream in ("ego/stereo", "left/data"):
        wanted = [r for r in load_index(original, stream) if r["phase"] == "run"]
        got = load_index(copy, stream)
        assert [r["seq"] for r in got] == [r["seq"] for r in wanted]
        assert [(r["host_ns"], r["device_ts"], r["trigger_id"], r["crc32"], r["length"]) for r in got] == \
               [(r["host_ns"], r["device_ts"], r["trigger_id"], r["crc32"], r["length"]) for r in wanted]
    # The source has no post-phase packets, so its data file must match byte for byte.
    assert data_path(copy, "ego/stereo").read_bytes() == data_path(original, "ego/stereo").read_bytes()
    assert load_manifest(copy)["streams"]["ego/stereo"]["pairing"] == "source"


def good_episode(tmp_path, fast, log):
    out = tmp_path / "ep"
    run_session([SimSource(hz=200)], out, duration_s=0.4, settings=fast, log=log)
    return out


def failed(report):
    return [c["check"] for c in report["checks"] if c["result"] == "FAIL"]


def test_inspection_detects_corrupted_payload(tmp_path, fast, quiet_log):
    out = good_episode(tmp_path, fast, quiet_log)
    path = data_path(out, "ego/stereo")
    raw = bytearray(path.read_bytes())
    raw[100] ^= 0xFF
    path.write_bytes(raw)
    assert failed(inspect_episode(out)) == ["ego/stereo: payload checksums"]


def test_inspection_detects_truncated_data_and_edited_index(tmp_path, fast, quiet_log):
    out = good_episode(tmp_path, fast, quiet_log)
    path = data_path(out, "ego/stereo")
    path.write_bytes(path.read_bytes()[:-10])
    assert "ego/stereo: index extents contiguous and cover the data file" in failed(inspect_episode(out))

    out2 = good_episode(tmp_path / "second", fast, quiet_log)
    index = out2 / "streams" / "ego/stereo" / "index.jsonl"
    lines = index.read_text().splitlines()
    del lines[7]
    index.write_text("\n".join(lines) + "\n")
    problems = failed(inspect_episode(out2))
    assert "ego/stereo: driver sequence continuous" in problems
    assert "ego/stereo: count matches manifest" in problems


def test_inspection_rate_check(tmp_path, fast, quiet_log):
    out = good_episode(tmp_path, fast, quiet_log)
    # Declared 200 Hz; force the check on this short take with a loose and a tight bound.
    assert inspect_episode(out, min_fps_seconds=0, fps_tolerance=0.2)["passed"]
    manifest_path = out / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    manifest["streams"]["ego/stereo"]["nominal_hz"] = 30.0
    manifest_path.write_text(json.dumps(manifest))
    report = inspect_episode(out, min_fps_seconds=0, fps_tolerance=0.2)
    assert failed(report) == ["ego/stereo: rate within 20.0% of 30 Hz"]


def test_cli_record_inspect_repeat(tmp_path, capsys):
    profile = tmp_path / "profile.json"
    profile.write_text(json.dumps({
        "storage": {"format": "raw"},
        "devices": [{"type": "sim_source", "name": "ego", "options": {"hz": 200}},
                    {"type": "sim_module", "name": "left", "options": {"hz": 200}},
                    {"type": "sim_module", "name": "right", "options": {"hz": 200}}],
        "settings": {"quiet_s": 0.1, "drain_s": 0.1, "flush_interval_s": 0.05}}))
    out = tmp_path / "ep"
    assert cli.main(["record", "--profile", str(profile), "--output", str(out),
                     "--seconds", "0.4"]) == 0
    assert cli.main(["inspect", str(out)]) == 0
    assert "=> PASS" in capsys.readouterr().out
    assert cli.main(["repeat", "--profile", str(profile), "--root", str(tmp_path / "runs"),
                     "--seconds", "0.3", "--count", "2"]) == 0
    summary = json.loads(next((tmp_path / "runs").glob("repeat_summary_*.json")).read_text())
    assert summary["all_passed"] and summary["first_trigger_identical_across_runs"]
    assert cli.main(["types"]) == 0
    assert "ego_yctc" in capsys.readouterr().out


def test_cli_inspect_fails_on_failed_episode(tmp_path, fast, quiet_log):
    out = tmp_path / "ep"
    run_session([SimSource(drop_seq=5)], out, duration_s=0.3, settings=fast, log=quiet_log)
    assert cli.main(["inspect", str(out)]) == 1
