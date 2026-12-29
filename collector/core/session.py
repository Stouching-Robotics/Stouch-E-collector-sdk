"""One recording: validate, start in the right order, record, drain, stop.

Order with a sync source (ego):
  1. prepare every device (no data, no pulses)
  2. start the followers and prove the pulse-driven ones stay silent
  3. start the source; every stream must deliver a first packet
  4. record for the requested duration
  5. stop the source first, drain the followers, then stop them

Without a source the devices are simply started, recorded and stopped.

Whatever happens, data already received stays on disk and the manifest says
what went wrong. Start-up facts (first trigger number, first driver sequence,
skipped buffers) are always written to the manifest.
"""
from __future__ import annotations

from ..platforms.clock import host_time_ns

from dataclasses import asdict
from pathlib import Path
import os
import platform
import queue
import threading
import time
from typing import Any, Callable

from .. import __version__
from .device import Device, SYNC_SOURCE
from .packet import CaptureError
from .profile import Settings, validate_combination
from .recorder import EpisodeWriter
from .sync import SyncService
from .buffers import BudgetQueue

PHASE_PRE, PHASE_RUN, PHASE_POST = "pre", "run", "post"


def _describe(devices: list[Device]) -> tuple[list[dict], dict[str, dict]]:
    device_rows, stream_rows = [], {}
    for device in devices:
        spec = device.spec
        row = {"name": device.name, "type": spec.type, "sync": spec.sync,
               "standalone": spec.standalone, "streams": [s.name for s in spec.streams]}
        if (umi_owner := spec.notes.get('umi_owner')) is not None:
            row['umi_owner'] = umi_owner
        device_rows.append(row)
        for stream in spec.streams:
            if stream.name in stream_rows:
                raise ValueError(f"duplicate stream name: {stream.name}")
            stream_rows[stream.name] = {
                "device": device.name, "encoding": stream.encoding,
                "nominal_hz": stream.nominal_hz, "pairing": stream.pairing,
                "device_clock": stream.device_clock,
                "silent_without_pulses": stream.silent_without_pulses,
                "seq_contiguous": stream.seq_contiguous,
                "rate_tolerance": stream.rate_tolerance}
    return device_rows, stream_rows


def run_session(devices: list[Device], output: Path, *, duration_s: float,
                settings: Settings | None = None,
                cancel: threading.Event | None = None,
                log: Callable[[str], None] = print,
                preview: Any = None,
                software_sync: dict[str, Any] | None = None,
                storage: dict[str, Any] | None = None,
                compensation: Any = None,
                baselines: dict[str, Any] | None = None,
                notify: Callable[[str, dict[str, Any]], None] | None = None) -> dict[str, Any]:
    """preview: any object with a non-blocking ``put(packet)`` (see bus.py).
    notify(kind, data): optional progress callback; kinds are "stage"
    (prepare / modules / source / recording / stopping / finished) and "counts".
    It is called from the session thread and must not block."""
    settings = (settings or Settings()).validate()
    from ..storage.config import ReferenceConfig
    from ..storage.layout import OutputLayout
    storage=ReferenceConfig.parse(storage)
    storage.preflight()
    if isinstance(duration_s, bool) or not 0 < duration_s <= 86400:
        raise ValueError("duration must be within (0, 86400] seconds")
    names = [device.name for device in devices]
    if len(set(names)) != len(names):
        raise ValueError("device names must be unique")
    resources=[Path(path).resolve() for device in devices
               for path in device.spec.notes.get('capture_resources',[])]
    if len(set(resources))!=len(resources):
        raise ValueError('the same capture resource cannot be opened twice in one recording')
    combination = validate_combination(device.spec for device in devices)
    device_rows, stream_rows = _describe(devices)
    if storage.format=='reference':
        for device in devices:
            if device.spec.type in ('glove','fingertip'):continue
            unsupported=[s.name for s in device.spec.streams
                         if s.encoding not in ('h264','mjpeg','esp32_state')]
            if unsupported:
                raise ValueError(f'no reference writer for {unsupported}; explicitly select raw output')
    synchronizer = SyncService(devices, software_sync) if software_sync is not None else None
    synchronization_configured = False
    source = next((d for d in devices if d.spec.sync == SYNC_SOURCE), None)
    followers = [d for d in devices if d is not source]
    if synchronizer is not None:
        for stream,owner in synchronizer.owners.items():
            stream_rows[stream]["software_sync"] = {"clock":owner,"axis":"host_monotonic_sample_ns"}
    all_streams = list(stream_rows)
    silent = [name for name, row in stream_rows.items()
              if row["silent_without_pulses"] and row["device"] != (source.name if source else None)]
    # Streams that only carry data while a sync source pulses cannot be expected
    # to deliver when there is no source in this recording.
    expected = [name for name, row in stream_rows.items()
                if source is not None or not row["silent_without_pulses"]]
    cancel = cancel or threading.Event()

    layout=OutputLayout(output,storage).reserve()
    need_all_indexes = (layout.raw is not None) or (layout.diagnostics is not None) or (synchronizer is not None)
    if need_all_indexes:
        indexed_streams = None
    else:
        indexed_streams = set()
        needs_source = False
        for device in devices:
            if type(device).finalize_episode is not Device.finalize_episode:
                indexed_streams.update(s.name for s in device.spec.streams)
                needs_source = True
        if needs_source and source is not None:
            indexed_streams.update(s.name for s in source.spec.streams)
    writer = EpisodeWriter(
        layout.native,write_payloads=layout.raw is not None,create_root=False,
        indexed_streams=indexed_streams,
        fsync_on_close=(layout.raw is not None or layout.diagnostics is not None),
        manifest={"devices": device_rows, "streams": stream_rows, "combination": combination,
                  'output':layout.report(),
                  "settings": asdict(settings),
                  # Suggested corrections are only ever written down here; captured
                  # timestamps are never changed (see each device's notes).
                  "compensation": {d.name: d.spec.notes["compensation"] for d in devices
                                   if "compensation" in d.spec.notes},
                  "software": {"collector": __version__, "python": platform.python_version(),
                               "platform": platform.platform()},
                  **({"baselines": {
                      name: {k: item.get(k) for k in ("available", "kind", "samples", "points", "method", "trigger_source", "acquired_at_ms")}
                      for name, item in baselines.items() if isinstance(item, dict)
                  }} if baselines else {})},
        streams=[s for d in devices for s in d.spec.streams],
        flush_interval_s=settings.flush_interval_s)

    errors: list[str] = []
    reports: dict[str, Any] = {name: {} for name in names}
    errors_lock, state_lock = threading.Lock(), threading.Lock()
    halt, writer_done = threading.Event(), threading.Event()
    stopping = threading.Event()
    inbox=BudgetQueue(settings.queue_capacity,settings.queue_bytes,lambda item:len(item[0].payload))
    reference=None
    if storage.enabled:
        from ..storage.reference import ReferenceSink
        reference=ReferenceSink(layout.reference,devices,writer.manifest,storage,compensation,
            native_root=writer.root,raw_payloads=layout.raw is not None,
            diagnostics_root=layout.diagnostics,baselines=baselines,software_sync=software_sync)
    reference_failed=False
    phase = [PHASE_PRE]
    last_seen: dict[str, float] = {}
    first_run: dict[str, dict[str, Any]] = {}
    first_any: dict[str, dict[str, Any]] = {}
    threads: list[threading.Thread] = []
    started: list[Device] = []
    # The transport and stream format determine eligibility, not the board
    # or take name. Packet capture is opt-in, frame integrity checks are not.
    wrists = trace = None
    if any(d.spec.type == 'decxin' for d in devices):
        from .wrist_trace import Trace
        capture = os.environ.get("COLLECTOR_WRIST_DIAGNOSTICS") == "1"
        wrists = Trace(output, log, capture=capture)
        if capture:
            trace = wrists

    def tell(kind: str, **data: Any) -> None:
        if notify is not None:
            try:
                notify(kind, data)
            except Exception as exc:        # a broken observer must not stop recording
                log(f"[notify failed] {exc}")

    def fail(message: Any, *, fatal: bool = True) -> None:
        is_new = False
        with errors_lock:
            text = str(message)
            if text not in errors:
                errors.append(text)
                log(f"[ERROR] {text}")
                is_new = True
        if is_new and trace is not None:
            trace.trigger(text)
        if is_new:
            tell("error", message=text, fatal=fatal)
        if fatal:
            halt.set()

    def consume() -> None:
        nonlocal reference_failed
        last_seq: dict[str, int] = {}
        last_trigger: dict[str, int] = {}
        pending_warnings: dict[str, tuple[int, str]] = {}
        try:
            while not writer_done.is_set() or not inbox.empty():
                try:
                    packet, packet_phase = inbox.get(timeout=0.05)
                except queue.Empty:
                    continue
                try:
                    name = packet.stream
                    previous = last_seq.get(name)
                    if (
                        packet_phase == PHASE_POST
                        and stream_rows[name]["seq_contiguous"]
                        and previous is not None
                        and (packet.seq - previous) & 0xFFFFFFFF != 1
                    ):
                        writer.event(
                            "seq_gap",
                            stream=name,
                            previous=previous,
                            seq=packet.seq,
                            phase=packet_phase,
                            ignored_in_post=True,
                        )
                        continue
                    if synchronizer is not None:
                        packet = synchronizer.observe(packet)
                    writer.append(packet, phase=packet_phase)
                    if reference is not None and not reference_failed:
                        try:reference.submit(packet)
                        except Exception as exc:
                            reference_failed=True
                            fail(f'reference write failed: {exc}')
                    if preview is not None:
                        if synchronizer is not None:
                            synchronizer.preview(packet, preview)
                        else:
                            preview.put(packet)
                    last_seq[name] = packet.seq
                    if (stream_rows[name]["seq_contiguous"] and previous is not None
                            and (packet.seq - previous) & 0xFFFFFFFF != 1):
                        writer.event("seq_gap", stream=name, previous=previous, seq=packet.seq)
                        fail(f"{name}: sequence discontinuity {previous} -> {packet.seq}",
                             fatal=settings.fail_fast_on_gap)
                    if packet.trigger_id is not None:
                        before = last_trigger.get(name)
                        last_trigger[name] = packet.trigger_id
                        if before is not None and (packet.trigger_id - before) & 0xFFFFFFFF != 1:
                            writer.event("trigger_gap", stream=name, previous=before,
                                         trigger_id=packet.trigger_id)
                            if packet_phase != PHASE_POST:
                                fail(f"{name}: trigger discontinuity {before} -> {packet.trigger_id}",
                                     fatal=settings.fail_fast_on_gap)
                    # Drain packets may resolve an earlier gap, but a new gap during
                    # teardown alone must not fail an otherwise complete recording.
                    confirmed = "missing_before" in packet.meta and name in pending_warnings
                    if confirmed or "jitter_compensated_us" in packet.meta:
                        pending_warnings.pop(name, None)
                    pending = packet.meta.get("pending_integrity_warning")
                    if pending and packet_phase != PHASE_POST:
                        pending_warnings[name] = (packet.seq, pending)
                    for warning in packet.meta.get("integrity_warnings", ()):
                        writer.event("integrity", stream=name, seq=packet.seq, warning=warning)
                        if packet_phase != PHASE_POST or confirmed:
                            fail(f"{name}: integrity warning at seq {packet.seq}: {warning}",
                                 fatal=settings.fail_fast_on_gap)
                finally:
                    inbox.task_done()
            for name, (seq, pending) in pending_warnings.items():
                warning = f"{pending}: still unrecovered at stop"
                writer.event("integrity", stream=name, seq=seq, warning=warning)
                fail(f"{name}: integrity warning at seq {seq}: {warning}", fatal=False)
        except BaseException as exc:
            fail(f"disk writer failed: {exc}")

    disk = threading.Thread(target=consume, name="episode-writer", daemon=True)
    disk.start()

    def read_device(device: Device) -> None:
        allowed = {s.name for s in device.spec.streams}
        try:
            while True:
                try:
                    packet = device.read(0.1)
                except TimeoutError:
                    if trace is not None:
                        trace.poll_early()
                    continue
                except EOFError:
                    if stopping.is_set():
                        return
                    raise CaptureError("device ended unexpectedly")
                if packet.stream not in allowed:
                    raise CaptureError(f"undeclared stream {packet.stream!r}")
                if trace is not None:
                    trace.observe(packet)
                    if halt.is_set():
                        # The diagnostic tail must never enter the formal recording.
                        continue
                with state_lock:
                    current = phase[0]
                    last_seen[packet.stream] = time.monotonic()
                    summary = {"seq": packet.seq, "trigger_id": packet.trigger_id,
                               "host_ns": packet.host_ns, "phase": current}
                    first_any.setdefault(packet.stream, summary)
                    if current == PHASE_RUN:
                        first_run.setdefault(packet.stream, summary)
                    try:
                        inbox.put_nowait((packet, current))
                    except queue.Full:
                        fail(f"{packet.stream}: recording queue full; packet seq "
                             f"{packet.seq} not persisted")
                        return
        except BaseException as exc:
            fail(f"{device.name}: acquisition failed: {exc}")

    def launch(device: Device) -> None:
        thread = threading.Thread(target=read_device, args=(device,),
                                  name=f"read-{device.name}", daemon=True)
        thread.start()
        threads.append(thread)

    def wait_quiet(interval: float, streams: list[str], *, cleanup: bool = False) -> dict[str, Any]:
        began = time.monotonic()
        deadline = began + max(5.0, interval * 3)
        while cleanup or not (halt.is_set() or cancel.is_set()):
            now = time.monotonic()
            with state_lock:
                newest = max([began, *(last_seen.get(s, began) for s in streams)])
            if now - newest >= interval:
                return {"quiet": True, "required_s": interval, "waited_s": now - began}
            if now >= deadline:
                break
            time.sleep(0.01)
        return {"quiet": False, "required_s": interval, "waited_s": time.monotonic() - began}

    def stale_check(since: float) -> None:
        now = time.monotonic()
        with state_lock:
            stale = [s for s in expected
                     if now - max(since, last_seen.get(s, since)) > settings.no_data_timeout_s]
        for name in stale:
            fail(f"{name}: no data for {settings.no_data_timeout_s:g}s")

    def start_device(device: Device) -> None:
        if reference is not None:reference.arm(device.name)
        reports[device.name]["start"] = device.start()
        started.append(device)
        launch(device)

    session: dict[str, Any] = {}
    try:
        log("[1/4] prepare devices")
        tell("stage", stage="prepare")
        for device in ([source] if source else []) + followers:
            reports[device.name]["prepare"] = device.prepare()
            if wrists is not None:
                wrists.attach(device)
            writer.archive_calibrations(device.name, device.calibration_assets())
        if trace is not None:
            trace.start_watch(source)
        if reference is not None:reference.configure(reports)
        if synchronizer is not None:
            synchronizer.configure(reports)
            synchronization_configured = True
        if source is None:
            with state_lock:
                phase[0] = PHASE_RUN
        log("[2/4] start modules" + (" and check they stay silent" if source and silent else ""))
        tell("stage", stage="modules")
        for device in followers:
            start_device(device)
        if source is not None:
            if silent and settings.quiet_s:
                session["pre_source_quiet"] = wait_quiet(settings.quiet_s, silent)
                with state_lock:
                    early = sorted(s for s in silent if s in last_seen)
                session["pre_source_quiet"]["streams_with_data"] = early
                if early:
                    raise CaptureError(
                        f"data arrived before the sync source started: {early}; "
                        "trigger isolation is not established")
                if not session["pre_source_quiet"]["quiet"]:
                    raise CaptureError("cancelled or failed before the sync source started")
            log("[3/4] start sync source")
            tell("stage", stage="source")
            with state_lock:
                phase[0] = PHASE_RUN
            start_device(source)
        began = time.monotonic()
        while not (halt.is_set() or cancel.is_set()):
            with state_lock:
                missing = [s for s in expected if s not in first_run]
            if not missing:
                break
            if time.monotonic() - began > settings.first_packet_timeout_s:
                raise CaptureError(f"no first packet from: {missing}")
            time.sleep(0.005)
        with state_lock:
            session["first_packets"] = {s: dict(first_run[s]) for s in all_streams if s in first_run}
        if halt.is_set() or cancel.is_set():
            raise CaptureError("cancelled or failed before every stream delivered")
        if source is not None and source.spec.require_first_trigger is not None:
            reference_stream = source.spec.streams[0].name
            got = first_run[reference_stream]["trigger_id"]
            if got != source.spec.require_first_trigger:
                raise CaptureError(
                    f"{reference_stream}: first trigger is {got}, required "
                    f"{source.spec.require_first_trigger}; index pairing would be invalid")
        clock = last_log = last_tell = time.monotonic()
        tell("stage", stage="recording")
        session["duration_clock"] = {"requested_s": duration_s,
                                     "started_monotonic_ns": host_time_ns(),
                                     "start_condition": "every stream delivered a first packet"}
        while time.monotonic() - clock < duration_s and not (halt.is_set() or cancel.is_set()):
            if reference is not None:reference.check()
            stale_check(clock)
            now = time.monotonic()
            if now - last_tell >= 0.25:
                tell("counts", counts=dict(writer.counts), elapsed_s=now - clock,
                     software_sync=synchronizer.status() if synchronizer is not None else None)
                last_tell = now
            if now - last_log >= 1:
                log(f"[record] {dict(writer.counts)}")
                last_log = now
            time.sleep(0.05)
    except KeyboardInterrupt:
        cancel.set()
    except BaseException as exc:
        fail(exc)
    finally:
        if trace is not None:
            trace.stop_watch()
        log("[4/4] stop and flush")
        tell("stage", stage="stopping")
        with state_lock:
            phase[0] = PHASE_POST
        if trace is not None and halt.is_set() and started:
            # Stop normal delivery immediately. The still-running readers serve
            # only the bounded diagnostic ring; user cancellation wins.
            trace.wait_tail(cancel)
        stopping.set()
        if source is not None:
            try:
                reports[source.name]["stop"] = source.stop()
            except Exception as exc:
                fail(f"{source.name}: stop failed: {exc}")
            if silent and source in started:
                session["post_source_quiet"] = wait_quiet(settings.drain_s, silent, cleanup=True)
        for device in followers:
            try:
                reports[device.name]["stop"] = device.stop()
            except Exception as exc:
                fail(f"{device.name}: stop failed: {exc}")
        for thread in threads:
            thread.join(timeout=5)
            if thread.is_alive():
                fail(f"{thread.name} did not stop")
        for device in devices:
            try:
                reports[device.name]["startup"] = device.startup_report()
            except Exception as exc:
                fail(f"{device.name}: startup report failed: {exc}")
        writer_done.set()
        disk.join(timeout=30)
        if disk.is_alive():
            fail("episode writer could not finish")
        elif not inbox.empty():
            fail(f"{inbox.qsize()} queued packets were not persisted")

    if wrists is not None:
        wrists.report_guards(reports, fail)
    if started:
        for name in expected:
            if writer.phase_counts[name].get(PHASE_RUN, 0) == 0:
                fail(f"{name}: nothing recorded while running", fatal=False)
    with state_lock:
        session["first_packets_any_phase"] = {s: dict(v) for s, v in first_any.items()}
    session["cancelled"] = cancel.is_set()
    writer.flush()
    device_checks = {}
    from .recorder import index_cache
    with index_cache(writer.root):
        for device in devices:
            try:
                check = device.finalize_episode(writer.root, reports)
                if check:
                    device_checks[device.name] = check
                    if not check["passed"]:
                        fail(f"{device.name}: " + "; ".join(check["errors"]), fatal=False)
            except Exception as exc:
                device_checks[device.name] = {"passed": False, "errors": [str(exc)]}
                fail(f"{device.name}: final validation failed: {exc}", fatal=False)
        extra = {"startup": session, "device_reports": reports, "device_checks": device_checks,
                 'recording_buffer':inbox.snapshot()}
        if synchronizer is not None and synchronization_configured:
            writer.flush()
            try:
                extra["software_sync"] = synchronizer.finalize(writer.root,trigger_anchors={
                    clock:anchor for check in device_checks.values()
                    for clock,anchor in check.get('trigger_anchors',{}).items()})
                if extra["software_sync"]["status"] != "ready":
                    fail("software synchronization: " + "; ".join(extra["software_sync"]["errors"]), fatal=False)
            except Exception as exc:
                fail(f"software synchronization failed: {exc}", fatal=False)
                extra["software_sync"] = {"status": "incomplete", "errors": [str(exc)]}
    if reference is not None:
        try:
            # An integrity gap can fail a take without stopping its healthy
            # writers. Preserve the other streams' buffered tail in that case.
            extra['reference']=reference.finish(capture_failed=bool(errors), drain=not halt.is_set())
            if extra['reference']['status']!='complete':
                fail('reference output: '+'; '.join(extra['reference']['errors']),fatal=False)
        except Exception as exc:fail(f'reference finalization failed: {exc}',fatal=False)
    if trace is not None and trace.has_event():
        extra['wrist_diagnostics'] = trace.save(errors, reports, cancel.is_set())
    manifest = writer.finish(errors=errors, extra=extra)
    try:
        if reference is not None:reference.publish(manifest)
    except Exception as exc:
        manifest['status']='failed'
        manifest['errors'].append(f'reference session metadata: {exc}')
        from .recorder import atomic_json
        atomic_json(writer.root/'manifest.json',manifest)
    finally:layout.close()
    log(f"[saved] {output}: status={manifest['status']} counts={manifest['counts']}")
    tell("stage", stage="finished", status=manifest["status"], errors=list(manifest["errors"]),
         counts=dict(manifest["counts"]))
    return manifest
