"""A2, A3, A5: session ordering, failure handling, preview isolation."""
import json
import threading
import time

import pytest

from collector.core.bus import LatestSlot
from collector.core.inspect import inspect_episode
from collector.core.profile import Settings
from collector.core.recorder import load_index, load_manifest
from conftest import raw_session as run_session
from collector.devices.sim import SimModule, SimSource


def events(path):
    with (path / "events.jsonl").open() as handle:
        return [json.loads(line) for line in handle]


def test_ego_alone_records_and_passes_inspection(tmp_path, fast, quiet_log):
    out = tmp_path / "ep"
    manifest = run_session([SimSource(hz=200)], out, duration_s=0.5, settings=fast, log=quiet_log)
    assert manifest["status"] == "complete" and manifest["errors"] == []
    rows = load_index(out, "ego/stereo")
    assert 60 <= len(rows) <= 130
    assert rows[0]["trigger_id"] == 1 and rows[0]["seq"] == 0
    assert manifest["startup"]["first_packets"]["ego/stereo"]["trigger_id"] == 1
    assert inspect_episode(out)["passed"]


def test_source_starts_last_and_stops_first(tmp_path, fast, quiet_log):
    order = []
    ego, left, right = SimSource(), SimModule("left"), SimModule("right")
    for device in (ego, left, right):
        for method in ("prepare", "start", "stop"):
            original = getattr(device, method)
            def wrapped(original=original, tag=f"{device.name}.{method}"):
                order.append(tag)
                return original()
            setattr(device, method, wrapped)
    manifest = run_session([left, ego, right], tmp_path / "ep", duration_s=0.3,
                           settings=fast, log=quiet_log)
    assert manifest["status"] == "complete", manifest["errors"]
    assert order.index("ego.prepare") < order.index("left.prepare")
    assert max(order.index("left.start"), order.index("right.start")) < order.index("ego.start")
    assert order.index("ego.stop") < min(order.index("left.stop"), order.index("right.stop"))
    assert manifest["startup"]["pre_source_quiet"]["streams_with_data"] == []
    # Triggered modules produced nothing before the source ran.
    assert all(r["phase"] != "pre" for r in load_index(tmp_path / "ep", "left/data"))


def test_data_before_source_start_fails_the_take(tmp_path, fast, quiet_log):
    leaky = SimModule("left", leak_before_source=True)
    manifest = run_session([SimSource(), leaky], tmp_path / "ep", duration_s=0.3,
                           settings=fast, log=quiet_log)
    assert manifest["status"] == "failed"
    assert any("before the sync source started" in e for e in manifest["errors"])
    # The source was never started.
    assert "start" not in manifest["device_reports"]["ego"]


def test_free_running_module_keeps_its_prefix(tmp_path, fast, quiet_log):
    glove = SimModule("glove", triggered=False)
    manifest = run_session([SimSource(), glove], tmp_path / "ep", duration_s=0.3,
                           settings=fast, log=quiet_log)
    assert manifest["status"] == "complete", manifest["errors"]
    assert "pre_source_quiet" not in manifest["startup"]


def test_module_standalone(tmp_path, fast, quiet_log):
    manifest = run_session([SimModule("glove", triggered=False)], tmp_path / "ep",
                           duration_s=0.3, settings=fast, log=quiet_log)
    assert manifest["status"] == "complete", manifest["errors"]
    assert manifest["combination"]["has_source"] is False


def test_sequence_gap_is_recorded_and_fails_but_keeps_data(tmp_path, fast, quiet_log):
    out = tmp_path / "ep"
    manifest = run_session([SimSource(drop_seq=10)], out, duration_s=0.4,
                           settings=fast, log=quiet_log)
    assert manifest["status"] == "failed"
    assert any("sequence discontinuity 9 -> 11" in e for e in manifest["errors"])
    gap = [e for e in events(out) if e["kind"] == "seq_gap"]
    assert gap and gap[0]["previous"] == 9 and gap[0]["seq"] == 11
    assert len(load_index(out, "ego/stereo")) > 20      # recording continued
    report = inspect_episode(out)
    assert not report["passed"]
    assert any(c["check"].endswith("driver sequence continuous") and c["result"] == "FAIL"
               for c in report["checks"])


def test_fail_fast_on_gap_aborts_immediately_and_notifies(tmp_path, fast, quiet_log):
    out = tmp_path / "ep_fast_fail"
    fast_abort = Settings(**{**fast.__dict__, "fail_fast_on_gap": True})
    seen_errors: list[dict] = []
    manifest = run_session(
        [SimSource(drop_seq=10)],
        out,
        duration_s=5.0,
        settings=fast_abort,
        log=quiet_log,
        notify=lambda kind, data: seen_errors.append(data) if kind == "error" else None,
    )
    assert manifest["status"] == "failed"
    assert any("sequence discontinuity 9 -> 11" in e for e in manifest["errors"])
    assert any("sequence discontinuity 9 -> 11" in e["message"] and e["fatal"] is True for e in seen_errors)
    # Aborted promptly instead of running for the full 5.0 s (~150 frames)
    assert len(load_index(out, "ego/stereo")) < 40


def test_device_fault_keeps_received_data(tmp_path, fast, quiet_log):
    out = tmp_path / "ep"
    manifest = run_session([SimSource(fail_at=15)], out, duration_s=2.0,
                           settings=fast, log=quiet_log)
    assert manifest["status"] == "failed"
    assert any("injected device fault" in e for e in manifest["errors"])
    assert len(load_index(out, "ego/stereo")) == 15
    assert load_manifest(out)["counts"]["ego/stereo"] == 15


def test_stream_going_silent_fails(tmp_path, fast, quiet_log):
    manifest = run_session([SimSource(limit=5)], tmp_path / "ep", duration_s=5.0,
                           settings=fast, log=quiet_log)
    assert manifest["status"] == "failed"
    assert any("no data for" in e for e in manifest["errors"])


def test_missing_first_packet_fails(tmp_path, fast, quiet_log):
    manifest = run_session([SimSource(limit=0)], tmp_path / "ep", duration_s=1.0,
                           settings=fast, log=quiet_log)
    assert manifest["status"] == "failed"
    assert any("no first packet" in e for e in manifest["errors"])


def test_required_first_trigger_mismatch_fails(tmp_path, fast, quiet_log):
    ego = SimSource(first_trigger=17, require_first_trigger=1)
    manifest = run_session([ego], tmp_path / "ep", duration_s=0.5, settings=fast, log=quiet_log)
    assert manifest["status"] == "failed"
    assert any("first trigger is 17, required 1" in e for e in manifest["errors"])
    # The fact is still in the manifest.
    assert manifest["startup"]["first_packets"]["ego/stereo"]["trigger_id"] == 17


def test_first_trigger_recorded_when_not_required(tmp_path, fast, quiet_log):
    manifest = run_session([SimSource(first_trigger=17)], tmp_path / "ep", duration_s=0.3,
                           settings=fast, log=quiet_log)
    assert manifest["status"] == "complete"
    assert manifest["startup"]["first_packets"]["ego/stereo"]["trigger_id"] == 17


def test_cancel_stops_early_and_saves(tmp_path, fast, quiet_log):
    cancel = threading.Event()
    threading.Timer(0.3, cancel.set).start()
    began = time.monotonic()
    manifest = run_session([SimSource()], tmp_path / "ep", duration_s=30, settings=fast,
                           cancel=cancel, log=quiet_log)
    assert time.monotonic() - began < 5
    assert manifest["status"] == "complete" and manifest["startup"]["cancelled"] is True


def test_queue_full_fails_instead_of_dropping_silently(tmp_path, quiet_log, monkeypatch):
    settings = Settings(queue_capacity=4, quiet_s=0, drain_s=0, flush_interval_s=0.05,
                        first_packet_timeout_s=2, no_data_timeout_s=2)
    from collector.core import recorder
    original = recorder.EpisodeWriter.append
    def slow(self, packet, *, phase):
        time.sleep(0.05)
        return original(self, packet, phase=phase)
    monkeypatch.setattr(recorder.EpisodeWriter, "append", slow)
    manifest = run_session([SimSource(hz=500)], tmp_path / "ep", duration_s=1.0,
                           settings=settings, log=quiet_log)
    assert manifest["status"] == "failed"
    assert any("recording queue full" in e for e in manifest["errors"])


def test_existing_output_directory_is_refused(tmp_path, fast, quiet_log):
    (tmp_path / "ep").mkdir()
    with pytest.raises(FileExistsError):
        run_session([SimSource()], tmp_path / "ep", duration_s=0.2, settings=fast, log=quiet_log)


def test_preview_never_slows_recording(tmp_path, fast, quiet_log):
    """A5: nobody drains the preview slot; recording is unaffected."""
    slot = LatestSlot()
    out = tmp_path / "ep"
    manifest = run_session([SimSource(hz=200)], out, duration_s=0.5, settings=fast,
                           log=quiet_log, preview=slot)
    assert manifest["status"] == "complete"
    count = manifest["counts"]["ego/stereo"]
    assert slot.dropped["ego/stereo"] == count - 1
    newest = slot.take("ego/stereo")
    assert newest.seq == load_index(out, "ego/stereo")[-1]["seq"]


def test_prepare_failure_stops_everything_and_reports(tmp_path, fast, quiet_log):
    ego, left = SimSource(), SimModule("left")
    def broken():
        raise RuntimeError("cannot open")
    left.prepare = broken
    manifest = run_session([ego, left], tmp_path / "ep", duration_s=0.3,
                           settings=fast, log=quiet_log)
    assert manifest["status"] == "failed"
    assert any("cannot open" in e for e in manifest["errors"])
    assert "stop" in ego.calls and "start" not in ego.calls


def test_post_phase_sequence_gap_does_not_fail_complete_run(tmp_path, fast, quiet_log):
    from collector.core.device import Device, DeviceSpec, StreamSpec
    from collector.core.packet import Packet

    class TeardownGapFollower(Device):
        def __init__(self):
            self.spec = DeviceSpec(
                type="umi",
                standalone=False,
                sync="none",
                streams=(StreamSpec("umi1/tactile_left", "mjpeg", 30, seq_contiguous=True),),
            )
            self.name = "umi1"
            self._seq = 0
            self._stopping = False
            self._emitted_post_gap = False

        def prepare(self):
            return {}

        def start(self):
            return {}

        def read(self, timeout):
            if self._stopping:
                if not self._emitted_post_gap:
                    self._emitted_post_gap = True
                    self._seq += 2  # Simulate 1 frame lost during USB teardown.
                    return Packet("umi1/tactile_left", self._seq, time.monotonic_ns(), b"\xff\xd8\xff\xd9", "mjpeg")
                raise EOFError(self.name)
            time.sleep(0.015)
            seq = self._seq
            self._seq += 1
            return Packet("umi1/tactile_left", seq, time.monotonic_ns(), b"\xff\xd8\xff\xd9", "mjpeg")

        def stop(self):
            self._stopping = True
            time.sleep(0.05)
            return {}

    out = tmp_path / "ep_post_gap"
    manifest = run_session([SimSource(), TeardownGapFollower()], out, duration_s=0.3,
                           settings=fast, log=quiet_log)
    assert manifest["status"] == "complete", manifest["errors"]
    assert manifest["errors"] == []
    assert inspect_episode(out)["passed"] is True
    gap = [e for e in events(out) if e["kind"] == "seq_gap"]
    assert gap and gap[0].get("ignored_in_post") is True


def test_source_stops_before_software_followers_so_window_tail_matches(tmp_path, fast, quiet_log):
    from collector.core.device import DeviceSpec, StreamSpec

    stop_order = []

    class OrderedSource(SimSource):
        def stop(self):
            stop_order.append(self.name)
            return super().stop()

    class OrderedFollower(SimModule):
        def __init__(self, name):
            super().__init__(name)
            self.spec = DeviceSpec(
                type="umi",
                standalone=False,
                sync="none",
                streams=(StreamSpec(f"{name}/data", "simraw", 30, seq_contiguous=True),),
            )

        def stop(self):
            stop_order.append(self.name)
            return super().stop()

    ego, umi = OrderedSource(), OrderedFollower("umi1")
    manifest = run_session([ego, umi], tmp_path / "ep_order", duration_s=0.3,
                           settings=fast, log=quiet_log)
    assert manifest["status"] == "complete", manifest["errors"]
    assert stop_order == ["ego", "umi1"]
