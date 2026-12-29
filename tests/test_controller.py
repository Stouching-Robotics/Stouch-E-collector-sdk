"""Front-end controller and preview routing (no Qt)."""
from pathlib import Path
import time

import pytest

from collector.apps.controller import (Busy, IDLE, RECORDING, RecordingController,
                                       describe_profile)
from collector.core.bus import PreviewHub, PreviewQueue
from collector.core.packet import Packet
from collector.core.profile import Profile

SETTINGS = {"quiet_s": 0.1, "drain_s": 0.1, "flush_interval_s": 0.05,
            "first_packet_timeout_s": 2, "no_data_timeout_s": 1}


def profile(*devices):
    return Profile.from_dict({"devices": list(devices), "settings": SETTINGS,
                              "storage": {"format": "raw"}})


EGO = {"type": "sim_source", "name": "ego", "options": {"hz": 200}}
LEFT = {"type": "sim_module", "name": "left", "options": {"hz": 200}}


def wait_for(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return False


def test_start_record_stop_and_report(tmp_path):
    changes = []
    controller = RecordingController(tmp_path, on_change=lambda: changes.append(1))
    episode = controller.start(profile(EGO, LEFT))
    assert wait_for(lambda: controller.snapshot()["state"] == RECORDING)
    assert wait_for(lambda: controller.snapshot()["counts"].get("ego/stereo", 0) > 20)
    with pytest.raises(Busy):
        controller.start(profile(EGO))
    controller.stop()
    assert controller.wait(10)
    snapshot = controller.snapshot()
    assert snapshot["state"] == IDLE and snapshot["error"] is None
    assert snapshot["manifest"]["status"] == "complete"
    assert snapshot["report"]["passed"] and snapshot["episode"] == str(episode)
    assert changes and any("[saved]" in line for line in controller.log_tail(0))


def test_timed_recording_ends_by_itself(tmp_path):
    controller = RecordingController(tmp_path)
    controller.start(profile(EGO), seconds=0.3)
    assert controller.wait(10)
    assert controller.snapshot()["manifest"]["status"] == "complete"


def test_repeated_start_stop_leaves_no_thread_and_makes_separate_episodes(tmp_path):
    """T2.3 in miniature."""
    import threading
    controller = RecordingController(tmp_path)
    before = threading.active_count()
    episodes = set()
    for _ in range(8):
        episodes.add(controller.start(profile(EGO, LEFT)))
        assert wait_for(lambda: controller.snapshot()["state"] == RECORDING)
        controller.stop()
        assert controller.wait(10)
        assert controller.snapshot()["manifest"]["status"] == "complete"
    assert len(episodes) == 8 and all(e.is_dir() for e in episodes)
    assert wait_for(lambda: threading.active_count() <= before)


def test_invalid_profile_reports_error_and_returns_to_idle(tmp_path):
    controller = RecordingController(tmp_path)
    controller.start(profile({"type": "no_such_device", "name": "x"}))
    assert controller.wait(5)
    snapshot = controller.snapshot()
    assert snapshot["state"] == IDLE and "unknown device type" in snapshot["error"]
    controller.start(profile(EGO), seconds=0.2)       # still usable afterwards
    assert controller.wait(10) and controller.snapshot()["error"] is None


def test_failed_take_is_reported(tmp_path):
    controller = RecordingController(tmp_path)
    controller.start(profile({"type": "sim_source", "name": "ego",
                              "options": {"hz": 200, "drop_seq": 5}}), seconds=0.3)
    assert controller.wait(10)
    snapshot = controller.snapshot()
    assert snapshot["manifest"]["status"] == "failed" and not snapshot["report"]["passed"]


def test_describe_profile():
    info = describe_profile(profile(EGO, LEFT))
    assert info["valid"] and [d["name"] for d in info["devices"]] == ["ego", "left"]
    assert info["devices"][0]["streams"] == ["ego/stereo"]
    bad = describe_profile(profile(LEFT, {"type": "sim_module", "name": "x",
                                          "options": {"type_name": "other"}}))
    assert not bad["valid"] and "mixed" in bad["problem"]


def packet(stream, seq, encoding):
    return Packet(stream=stream, seq=seq, host_ns=seq, payload=b"x", encoding=encoding)


def test_preview_queue_drops_whole_backlog_and_flags_discontinuity():
    queue = PreviewQueue(capacity=3)
    for seq in range(3):
        queue.put(packet("ego/stereo", seq, "h264"))
    packets, broken = queue.drain("ego/stereo")
    assert [p.seq for p in packets] == [0, 1, 2] and broken is False
    for seq in range(3, 8):                    # consumer is stuck
        queue.put(packet("ego/stereo", seq, "h264"))
    packets, broken = queue.drain("ego/stereo")
    assert [p.seq for p in packets] == [6, 7] and broken is True
    assert queue.dropped["ego/stereo"] == 3
    assert queue.drain("ego/stereo") == ([], False)


def test_preview_hub_routes_by_encoding():
    hub = PreviewHub(capacity=10)
    for seq in range(4):
        hub.put(packet("ego/stereo", seq, "h264"))
        hub.put(packet("wrist/rgb", seq, "mjpeg"))
    assert [p.seq for p in hub.fetch("ego/stereo")[0]] == [0, 1, 2, 3]
    assert [p.seq for p in hub.fetch("wrist/rgb")[0]] == [3]       # newest only
    assert hub.snapshot()["wrist/rgb"] == {"encoding": "mjpeg", "count": 4, "seq": 3,
                                          "trigger_id": None, "generation": 0}
    assert hub.fetch("unknown") == ([], False)


@pytest.mark.parametrize("raw", [True, False])
def test_controller_uses_actual_destination_and_preserves_existing_take(tmp_path, raw, monkeypatch):
    config = profile(EGO)
    if not raw:
        pytest.importorskip("pyarrow")
        from collector.core import registry
        from collector.devices.glove.device import Glove
        from collector.devices.glove.simfw import SimGloveTransport

        config = profile({"type": "glove", "name": "left"})
        monkeypatch.setattr(registry, "create", lambda *_: Glove(
            "left", side="left", transport=SimGloveTransport(side="left"), settle_s=.01, probe_s=.5))
    controller = RecordingController(tmp_path / "out")
    destination = tmp_path / "custom" if raw else tmp_path / "out" / "chosen"
    kwargs = ({"raw_output": str(destination)} if raw else
              {"output_format": "reference", "reference_output": "chosen"})
    take = controller.start(config, seconds=.22, **kwargs)
    assert controller.wait(10)
    result = controller.snapshot()
    assert take == destination == Path(result["episode"])
    assert result["error"] is None and result["report"]["passed"], result
    before = {p: p.stat().st_mtime_ns for p in destination.rglob("*")}
    controller.start(config, seconds=.22, **kwargs)
    assert controller.wait(10)
    assert "already exists" in controller.snapshot()["error"]
    assert before and before == {p: p.stat().st_mtime_ns for p in destination.rglob("*")}
