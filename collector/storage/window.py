"""Online common-window selector before reference MP4, Parquet, and state export.

Hardware devices align by trigger number P (preserving 2 samples per trigger on
fingertip firmware 0.0.151/0.0.152). Software devices align by sync_ns or
receive time minus configured alignment delay on the Ego source time axis.
Packets held while awaiting alignment count against the shared LaneQueue budget.
"""
from __future__ import annotations

from bisect import bisect_left
from collections import OrderedDict, deque
from dataclasses import replace
from itertools import islice
import threading

from ..core.sync import TriggerCounter
from ..devices.fingertip import protocol as F


_REFERENCE_MATCH_FRAMES = 4


def _first_reference_match(frame_times, sample_times, tolerance_ns):
    """Choose the first match in an ordered, maximum-coverage assignment."""
    count = len(sample_times)
    costs = [(0, 0)] * (count + 1)  # Unmatched frames, then total time error.
    for frame_time in reversed(frame_times[1:]):
        row = [(0, 0)] * count + [(costs[count][0] + 1, costs[count][1])]
        for index in range(count - 1, -1, -1):
            missing, error = costs[index]
            best = min((missing + 1, error), row[index + 1])
            distance = abs(sample_times[index] - frame_time)
            if distance <= tolerance_ns:
                missing, error = costs[index + 1]
                best = min(best, (missing, error + distance))
            row[index] = best
        costs = row

    best = (costs[0][0] + 1, costs[0][1])
    match = None
    for index, stamp in enumerate(sample_times):
        distance = abs(stamp - frame_times[0])
        if distance <= tolerance_ns:
            missing, error = costs[index + 1]
            score = (missing, error + distance)
            if score < best or (score == best and match is None):
                best = score
                match = index
    return match


def _synthesize_fingertip_packet(packet, new_ts_us: int):
    """Clone a fingertip wire packet with a shifted uint32 device timestamp and valid CRC."""
    frame = F.parse_frame(packet.payload)
    new_ts = new_ts_us & 0xFFFFFFFF
    raw = F.make_frame(frame.kind, frame.seq_raw, new_ts, frame.payload, version=frame.version)
    meta = dict(packet.meta)
    meta['compensated_pulse'] = True
    return replace(packet, payload=raw, device_ts=new_ts, meta=meta)


class _FingertipTracker:
    """Group fingertip (pressure + IMU) samples by trigger pulse P and phase."""

    def __init__(self, device_name: str, frames_stream: str, pulses_stream: str,
                 *, nominal_hz: float | None = None):
        self.device_name = device_name
        self.frames_stream = frames_stream
        self.pulses_stream = pulses_stream
        self.pulses: OrderedDict[int, dict] = OrderedDict()  # P -> {'edge_us', 'period_us', 'next_edge_us'}
        self.edge_to_p: dict[int, int] = {}
        self.rejected_edges: OrderedDict[int, None] = OrderedDict()
        self.missed_triggers: set[int] = set()
        self.pending_ts: OrderedDict[int, dict] = OrderedDict()  # ts -> {'pressure': pkt, 'imu': pkt}
        # P -> {'phase0': (ts, p_pkt, i_pkt) | None, 'phase1': [(ts, p_pkt, i_pkt), ...]}
        self.by_trigger: OrderedDict[int, dict] = OrderedDict()
        self.unassigned: deque[tuple[int, object, object]] = deque()
        self.max_p: int | None = None
        self.min_p: int | None = None
        self.first_edge_us: int | None = None
        self._last_edge_us: int | None = None
        self._elapsed_us: int = 0
        self.last_pulse_p: int | None = None
        self.latest_phase0_p: int | None = None
        self.last_emitted_p: int | None = None
        self.last_emitted_samples: list[tuple[int, object, object]] | None = None
        self.last_emitted_trigger: int | None = None
        self.nominal_period_us: int = round(1e6 / float(nominal_hz)) if (nominal_hz and nominal_hz > 0) else 33334
        self.nominal_locked: bool = bool(nominal_hz and nominal_hz > 0)
        self.samples_per_trigger: int = 1
        self.received_samples = 0
        self.saved_samples = 0
        self.excluded_before = 0
        self.excluded_after = 0
        self.rejected_pulses = 0
        self.rejected_samples = 0
        self.missed_pulses = 0
        self.compensated_triggers = 0
        self.errors: list[str] = []

    def add_pulse(self, packet) -> None:
        if packet.meta.get('rejected_pulse'):
            r_edge = packet.meta.get('edge_us', packet.device_ts)
            if r_edge is not None:
                self.rejected_edges[r_edge] = None
                if len(self.rejected_edges) > 512:
                    self.rejected_edges.popitem(last=False)
            self.rejected_pulses += 1
            self._resolve()
            return
        p = packet.trigger_id
        edge = packet.meta.get('edge_us', packet.device_ts)
        period = packet.meta.get('period_us')
        if p is None or edge is None:
            return
        slots = packet.meta.get('grid_slots', 1)
        if not self.nominal_locked and slots == 1 and period and 5000 <= period <= 200000:
            self.nominal_period_us = int(period)
            self.nominal_locked = True
        if self.last_pulse_p is not None:
            if self.last_pulse_p in self.pulses:
                self.pulses[self.last_pulse_p]['next_edge_us'] = edge
            if p > self.last_pulse_p + 1:
                for mp in range(self.last_pulse_p + 1, p):
                    self.missed_triggers.add(mp)
                    self.missed_pulses += 1
        if p in self.pulses:
            self.errors.append(f'{self.device_name}: duplicate pulse P{p}')
        self.pulses[p] = {'edge_us': edge, 'period_us': period, 'next_edge_us': None}
        self.edge_to_p[edge] = p
        self.last_pulse_p = p
        if self.min_p is None:
            self.min_p = p
            self.first_edge_us = edge
            self._last_edge_us = edge
            self._elapsed_us = 0
        elif self._last_edge_us is not None:
            step = (edge - self._last_edge_us) & 0xFFFFFFFF
            if step < 2**31:
                self._elapsed_us += step
            self._last_edge_us = edge
        self.max_p = p if self.max_p is None else max(self.max_p, p)
        self._resolve()

    def add_frame(self, packet) -> None:
        kind = packet.meta.get('kind')
        ts = packet.device_ts
        if kind not in ('pressure', 'imu') or ts is None:
            frame = F.parse_frame(packet.payload)
            if frame.kind == F.TYPE_PRESSURE:
                kind = 'pressure'
            elif frame.kind == F.TYPE_IMU:
                kind = 'imu'
            else:
                return
            ts = frame.timestamp_us
        entry = self.pending_ts.setdefault(ts, {})
        entry[kind] = packet
        while self.pending_ts:
            ts, entry = next(iter(self.pending_ts.items()))
            if 'pressure' in entry and 'imu' in entry:
                self.pending_ts.pop(ts)
                self.received_samples += 1
                self.unassigned.append((ts, entry['pressure'], entry['imu']))
            elif len(self.pending_ts) > 64:
                self.pending_ts.pop(ts)
            else:
                break
        self._resolve()

    def _find_phase1_trigger(self, ts: int, *, final: bool = False) -> tuple[int | None, bool]:
        """Find trigger P for a non-edge (phase-1) sample.

        Returns ``(p, rejected)``: ``(int, False)`` when assigned to P,
        ``(None, True)`` when the sample falls inside a closed multi-slot gap
        outside P's valid period and must be discarded, or ``(None, False)``
        when still waiting for the next pulse edge.
        """
        max_phase1 = int(self.nominal_period_us * 1.1)
        for p, info in reversed(self.pulses.items()):
            edge = info['edge_us']
            nxt = info['next_edge_us']
            diff = (ts - edge) & 0xFFFFFFFF
            if nxt is not None:
                span = (nxt - edge) & 0xFFFFFFFF
                if 0 < diff < span:
                    if diff < max_phase1:
                        return p, False
                    return None, True
            elif final:
                if 0 < diff < self.nominal_period_us:
                    return p, False
        return None, False

    def _resolve(self, *, final: bool = False) -> None:
        if not self.unassigned:
            return
        oldest_edge = next(iter(self.pulses.values()))['edge_us'] if self.pulses else None
        remaining: deque[tuple[int, object, object]] = deque()
        while self.unassigned:
            ts, p_pkt, i_pkt = self.unassigned.popleft()
            if ts in self.rejected_edges:
                self.rejected_samples += 1
                continue
            if ts in self.edge_to_p:
                p = self.edge_to_p[ts]
                if self.last_emitted_p is not None and p <= self.last_emitted_p:
                    self.rejected_samples += 1
                    continue
                slot = self.by_trigger.setdefault(p, {'phase0': None, 'phase1': []})
                if slot['phase0'] is None:
                    slot['phase0'] = (ts, p_pkt, i_pkt)
                else:
                    self.rejected_samples += 1
                self.latest_phase0_p = p if self.latest_phase0_p is None else max(self.latest_phase0_p, p)
                continue
            p, rejected = self._find_phase1_trigger(ts, final=final)
            if rejected:
                self.rejected_samples += 1
                continue
            if p is not None:
                if self.last_emitted_p is not None and p <= self.last_emitted_p:
                    self.rejected_samples += 1
                    continue
                self.samples_per_trigger = 2
                self.by_trigger.setdefault(p, {'phase0': None, 'phase1': []})['phase1'].append((ts, p_pkt, i_pkt))
                continue
            # Only classify samples as pre-recording during the initial startup window
            # (while min_p is still retained and well before uint32 half-wrap at ~35m47s).
            if (self.first_edge_us is not None
                    and self.min_p in self.pulses
                    and self._elapsed_us < 2**30):
                before_first = (self.first_edge_us - ts) & 0xFFFFFFFF
                if 0 < before_first < 2**31:
                    self.excluded_before += 1
                    continue
            if final:
                self.excluded_after += 1
                continue
            if oldest_edge is not None and (
                    self.min_p not in self.pulses or self._elapsed_us < 2**30):
                before_oldest = (oldest_edge - ts) & 0xFFFFFFFF
                if 0 < before_oldest < 2**31:
                    self.rejected_samples += 1
                    continue
            remaining.append((ts, p_pkt, i_pkt))
        self.unassigned = remaining

    def pop_trigger_samples(self, p: int) -> list[tuple[object, object]]:
        """Finalize and pop clean, strictly-ordered samples for trigger P."""
        slot = self.by_trigger.pop(p, None)
        self.missed_triggers.discard(p)
        p_info = self.pulses.get(p)
        if slot is not None and slot['phase0'] is not None:
            chosen: list[tuple[int, object, object]] = [slot['phase0']]
            cands = slot['phase1']
            if cands:
                edge = p_info['edge_us'] if p_info is not None else slot['phase0'][0]
                half = self.nominal_period_us // 2
                best = min(cands, key=lambda item: abs(((item[0] - edge) & 0xFFFFFFFF) - half))
                if len(cands) > 1:
                    self.rejected_samples += len(cands) - 1
                chosen.append(best)
            self.last_emitted_p = p
            self.last_emitted_samples = chosen
            self.last_emitted_trigger = p
            return [(p_pkt, i_pkt) for _, p_pkt, i_pkt in chosen]
        if slot is not None and slot['phase1']:
            self.rejected_samples += len(slot['phase1'])
        self.last_emitted_p = p
        if self.last_emitted_samples is not None and self.last_emitted_trigger is not None:
            delta_us = (p - self.last_emitted_trigger) * self.nominal_period_us
            compensated: list[tuple[object, object]] = []
            for ts, p_pkt, i_pkt in self.last_emitted_samples:
                new_ts = (ts + delta_us) & 0xFFFFFFFF
                compensated.append((
                    _synthesize_fingertip_packet(p_pkt, new_ts),
                    _synthesize_fingertip_packet(i_pkt, new_ts),
                ))
            self.compensated_triggers += 1
            return compensated
        return []

    def discard_before(self, start_p: int) -> None:
        """Drop pre-window triggers (< start_p) while preserving exclusion counts."""
        for p in list(self.by_trigger.keys()):
            if p >= start_p:
                continue
            slot = self.by_trigger.pop(p)
            count = (1 if slot['phase0'] is not None else 0) + (1 if slot['phase1'] else 0)
            if len(slot['phase1']) > 1:
                self.rejected_samples += len(slot['phase1']) - 1
            self.excluded_before += count
        for p in list(self.missed_triggers):
            if p < start_p:
                self.missed_triggers.discard(p)

    def discard_after(self, end_p: int) -> None:
        """Drop post-window triggers (> end_p) at finalization."""
        for p in list(self.by_trigger.keys()):
            if p <= end_p:
                continue
            slot = self.by_trigger.pop(p)
            count = (1 if slot['phase0'] is not None else 0) + (1 if slot['phase1'] else 0)
            if len(slot['phase1']) > 1:
                self.rejected_samples += len(slot['phase1']) - 1
            self.excluded_after += count
        for p in list(self.missed_triggers):
            if p > end_p:
                self.missed_triggers.discard(p)

    def prune_before(self, keep_from_p: int) -> None:
        """Drop emitted pulses older than keep_from_p to keep lookup and memory O(1)."""
        while self.pulses:
            oldest_p, info = next(iter(self.pulses.items()))
            if oldest_p >= keep_from_p:
                break
            self.pulses.popitem(last=False)
            edge = info['edge_us']
            if self.edge_to_p.get(edge) == oldest_p:
                del self.edge_to_p[edge]

    def ready_max_p(self) -> int | None:
        """Highest trigger P whose full set of samples (including phase 1) has drained."""
        if self.latest_phase0_p is None or self.min_p is None:
            return None
        ready = self.latest_phase0_p - 1
        return ready if ready >= self.min_p else None

    def flush_final(self) -> None:
        self._resolve(final=True)


class RecordingWindow:
    """Online common-window coordinator shared across all reference streams."""

    def __init__(self, devices, config, lane_queue, emit_callback, prime_callback):
        self.devices = devices
        self.config = config
        self.lane_queue = lane_queue
        self.emit_callback = emit_callback
        self.prime_callback = prime_callback
        self._lock = threading.Lock()

        self.source_stream: str | None = None
        self.hw_streams: dict[str, dict] = {}
        self.sw_streams: dict[str, dict] = {}
        self.matched_streams: dict[str, dict] = {}
        self.fingertips: dict[str, _FingertipTracker] = {}
        self.fingertip_by_stream: dict[str, _FingertipTracker] = {}
        self.active = False

        source_nominal_hz: float | None = None
        for device in devices:
            for stream in device.spec.streams:
                if (stream.pairing == 'source' or device.spec.sync == 'source') and stream.nominal_hz:
                    source_nominal_hz = float(stream.nominal_hz)
                    break
            if source_nominal_hz is not None:
                break
        self.source_nominal_hz = source_nominal_hz

        for device in devices:
            kind = device.spec.type
            sync = device.spec.sync
            if kind == 'fingertip' and sync == 'hw':
                f_stream = next((s.name for s in device.spec.streams if s.name.endswith('/frames')), None)
                p_stream = next((s.name for s in device.spec.streams if s.name.endswith('/pulses')), None)
                if f_stream and p_stream:
                    if source_nominal_hz is not None and hasattr(device, 'set_nominal_hz'):
                        device.set_nominal_hz(source_nominal_hz)
                    tracker = _FingertipTracker(device.name, f_stream, p_stream,
                                                nominal_hz=source_nominal_hz)
                    self.fingertips[device.name] = tracker
                    self.fingertip_by_stream[f_stream] = tracker
                    self.fingertip_by_stream[p_stream] = tracker
                    self.hw_streams[device.name] = {'kind': 'fingertip', 'tracker': tracker}
                continue
            for stream in device.spec.streams:
                if stream.encoding not in ('h264', 'mjpeg', 'esp32_state', 'stouch_g_frame'):
                    continue
                if stream.pairing == 'source' or sync == 'source':
                    self.source_stream = stream.name
                    self.hw_streams[stream.name] = {
                        'kind': 'video_hw', 'encoding': stream.encoding, 'is_source': True,
                        'buffer': deque(), 'min_p': None, 'max_p': None, 'last_emitted_p': None,
                        'received': 0, 'saved': 0, 'excluded_before': 0, 'excluded_after': 0,
                        'primed': 0, 'seen_p': set(), 'pruned_below_p': None,
                    }
                elif (sync == 'hw' and stream.encoding == 'h264') or (
                        sync == 'hw' and stream.encoding == 'mjpeg' and '/tactile_' not in stream.name):
                    self.hw_streams[stream.name] = {
                        'kind': 'video_hw', 'encoding': stream.encoding, 'is_source': False,
                        'device': device, 'pairing': stream.pairing,
                        'nominal_hz': stream.nominal_hz or 30.0, 'trigger_counter': None,
                        'buffer': deque(), 'min_p': None, 'max_p': None, 'last_emitted_p': None,
                        'received': 0, 'saved': 0, 'excluded_before': 0, 'excluded_after': 0,
                        'primed': 0, 'seen_p': set(), 'pruned_below_p': None,
                    }
                else:
                    self.sw_streams[stream.name] = {
                        'kind': 'sw', 'device': device.name, 'device_type': device.spec.type,
                        'encoding': stream.encoding,
                        'buffer': deque(), 'received': 0, 'saved': 0,
                        'excluded_before': 0, 'excluded_after': 0,
                    }
                    if stream.encoding == 'esp32_state':
                        entry = self.sw_streams[stream.name]
                        entry.update(frames=deque(), last_sample=None, last_window_time_ns=None)
                        self.matched_streams[stream.name] = entry

        # Window selection applies when enabled and there is a sync source + >=1 other stream.
        self.active = bool(config.align_window and self.source_stream and (len(self.hw_streams) + len(self.sw_streams) > 1))
        self.start_p: int | None = None
        self.end_p: int | None = None
        source_delay_default = config.alignment_delay_ms
        if self.source_stream and self.source_stream.endswith('/stereo'):
            source_delay_default = config.delay_ms_for('ego/stereo')
        self.source_delay_ms: float = (config.delay_ms_for(self.source_stream, default=source_delay_default)
                                       if self.source_stream else source_delay_default)
        for stream, entry in self.sw_streams.items():
            # During clock warmup, both YCTCs still have the encode + USB
            # delay. Once sync_ns is valid submit() uses it without subtracting twice.
            default_delay = self.source_delay_ms if entry['encoding']=='h264' else 0.0
            entry['delay_ms'] = config.delay_ms_for(stream, entry['device'], default=default_delay)
            entry['first_stamp_ns'] = None
            if entry['encoding']=='h264':
                entry['primed'] = 0
        self._required_sw_h264 = [name for name, entry in self.sw_streams.items()
                                  if entry['encoding'] == 'h264']
        self.source_anchor_ns: int | None = None
        self.source_anchor_dev_ns: int | None = None
        self._source_ps: list[int] = []
        self._source_ts: list[int] = []
        self._last_source_time_ns: int | None = None
        self.window_start_ns: int | None = None
        self.window_end_ns: int | None = None
        self.source_period_ns: int = 33_333_333
        self.errors: list[str] = []

    def _packet_trigger(self, packet, info: dict) -> int | None:
        if packet.trigger_id is not None:
            return packet.trigger_id
        source_p = packet.meta.get('source_trigger_id')
        if source_p is not None:
            return source_p
        if info.get('pairing') == 'index':
            counter = info.get('trigger_counter')
            if counter is None:
                device = info.get('device')
                first_buf = getattr(device, '_first_buffer', None)
                if not isinstance(first_buf, dict) or 'seq' not in first_buf:
                    first_buf = {'seq': packet.seq, 'driver_ts_ns': packet.meta.get('driver_ts_ns', packet.host_ns)}
                if hasattr(device, 'effective_first_trigger'):
                    first_trigger = device.effective_first_trigger(first_buf)
                else:
                    first_trigger = getattr(device, 'first_trigger', 2)
                    if first_trigger is None:
                        first_trigger = 2
                counter = TriggerCounter(first_buf, first_trigger, info.get('nominal_hz', 30.0))
                info['trigger_counter'] = counter
            driver_ts = packet.meta.get('driver_ts_ns')
            if driver_ts is None:
                driver_ts = packet.host_ns
            return counter.update(packet.seq, driver_ts)['trigger_id']
        return None

    def _peek_source_time_ns(self, packet) -> int:
        if packet.sync_ns is not None:
            return packet.sync_ns
        return packet.host_ns - round(self.source_delay_ms * 1e6)

    def _source_time_ns(self, packet) -> int:
        if packet.sync_ns is not None:
            return packet.sync_ns
        dev_us = packet.device_ts
        # Use exposure start (left_exp_start_pts_us) rather than exposure midpoint:
        # YCTC starts streaming with a ~9.4 ms default exposure on frame 0 before
        # switching to fixed 1 ms exposure on frame 1+, so adding exp_us/2 shifts
        # frames 1..N (and window_end_ns) ~4.2 ms earlier than left_exp_start_pts_us.
        dev_ns = (dev_us * 1000) if dev_us is not None else None
        if self.source_anchor_ns is None:
            self.source_anchor_ns = packet.host_ns - round(self.source_delay_ms * 1e6)
            self.source_anchor_dev_ns = dev_ns
            return self.source_anchor_ns
        if dev_ns is not None and self.source_anchor_dev_ns is not None:
            return self.source_anchor_ns + (dev_ns - self.source_anchor_dev_ns)
        return packet.host_ns - round(self.source_delay_ms * 1e6)

    def _hold(self, packet) -> int:
        size = len(packet.payload)
        self.lane_queue.hold_nowait(size)
        return size

    def _release(self, size: int) -> None:
        self.lane_queue.release_hold(size)

    def submit(self, packet) -> None:
        if not self.active:
            self.emit_callback(packet, None)
            return
        with self._lock:
            stream = packet.stream
            if stream in self.fingertip_by_stream:
                tracker = self.fingertip_by_stream[stream]
                if stream == tracker.pulses_stream:
                    tracker.add_pulse(packet)
                elif packet.meta.get('kind') == 'parameter':
                    # Calibration arrives during startup and has no reference trigger.
                    self.emit_callback(packet, None)
                    return
                else:
                    size = self._hold(packet)
                    try:
                        tracker.add_frame(packet)
                    finally:
                        self._release(size)
                self._advance(final=False)
                return
            if stream in self.hw_streams:
                info = self.hw_streams[stream]
                p = self._packet_trigger(packet, info)
                info['received'] += 1
                if p is None:
                    msg = f'{stream}: hardware packet missing trigger_id'
                    if msg not in self.errors:
                        self.errors.append(msg)
                    return
                pruned_below = info['pruned_below_p']
                if p in info['seen_p'] or (pruned_below is not None and p < pruned_below):
                    self.errors.append(f'{stream}: duplicate hardware trigger P{p}')
                    return
                info['seen_p'].add(p)
                if info['min_p'] is None:
                    info['min_p'] = p
                info['max_p'] = p if info['max_p'] is None else max(info['max_p'], p)
                size = self._hold(packet)
                info['buffer'].append((p, packet, size))
                self._advance(final=False)
                return
            if stream in self.sw_streams:
                info = self.sw_streams[stream]
                if info['device_type'] == 'glove' and packet.meta.get('kind') in ('parameter', 'command_ack'):
                    # Device calibration can arrive before the camera starts.
                    self.emit_callback(packet, None)
                    return
                info['received'] += 1
                stamp = (packet.sync_ns if packet.sync_ns is not None
                         else packet.host_ns - round(info['delay_ms'] * 1e6))
                last_stamp = info.get('last_stamp_ns')
                if last_stamp is not None and stamp <= last_stamp:
                    stamp = last_stamp + 1
                info['last_stamp_ns'] = stamp
                if info['first_stamp_ns'] is None:
                    info['first_stamp_ns'] = stamp
                size = self._hold(packet)
                info['buffer'].append((stamp, packet, size))
                self._advance(final=False)
                return
            self.emit_callback(packet, None)

    def _check_start_p(self, *, final: bool = False) -> None:
        if self.start_p is not None:
            return
        mins = []
        for entry in self.hw_streams.values():
            if entry['kind'] == 'fingertip':
                tracker = entry['tracker']
                if tracker.min_p is None:
                    return
                mins.append(tracker.min_p)
            else:
                if entry['min_p'] is None:
                    return
                mins.append(entry['min_p'])
        hw_start = max(mins)
        if self._required_sw_h264 and self.source_stream in self.hw_streams:
            src_buf = self.hw_streams[self.source_stream]['buffer']
            # Wait up to ~5s (150 frames at 30 fps) or 50% of queue byte budget
            # (protects 96 MiB board queues) for free-running follower H.264
            # stereos to deliver their first frame so saved MP4s start aligned.
            qsnap = self.lane_queue.snapshot() if hasattr(self.lane_queue, 'snapshot') else None
            byte_pressure = (bool(qsnap) and qsnap.get('byte_capacity', 0) > 0
                             and qsnap.get('alignment_held_bytes', 0) >= qsnap['byte_capacity'] // 2)
            timed_out = final or len(src_buf) >= 150 or byte_pressure
            first_stamps = [self.sw_streams[n]['first_stamp_ns'] for n in self._required_sw_h264]
            if any(ts is None for ts in first_stamps):
                if not timed_out:
                    return
                self.start_p = hw_start
                return
            target_ns = max(first_stamps)
            half_period = round(0.5e9 / (self.source_nominal_hz or 30.0))
            for p, pkt, _size in src_buf:
                if p < hw_start:
                    continue
                if self._peek_source_time_ns(pkt) >= target_ns - half_period:
                    self.start_p = p
                    return
            if not timed_out:
                return
        self.start_p = hw_start

    def _safe_p(self, *, final: bool) -> int | None:
        maxes = []
        for entry in self.hw_streams.values():
            if entry['kind'] == 'fingertip':
                tracker = entry['tracker']
                mp = tracker.max_p if final else tracker.ready_max_p()
                if mp is None:
                    return None
                maxes.append(mp)
            else:
                if entry['max_p'] is None:
                    return None
                maxes.append(entry['max_p'])
        return min(maxes) if maxes else None

    def _nearest_trigger(self, stamp_ns: int) -> int | None:
        ts = self._source_ts
        if not ts:
            return None
        idx = bisect_left(ts, stamp_ns)
        if idx == 0:
            return self._source_ps[0]
        if idx >= len(ts):
            return self._source_ps[-1]
        if stamp_ns - ts[idx - 1] <= ts[idx] - stamp_ns:
            return self._source_ps[idx - 1]
        return self._source_ps[idx]

    def _assign_reference_trigger(self, entry: dict, stamp_ns: int) -> int | None:
        """Assign reference_trigger_id with half-frame hysteresis for steady video streams.

        Two free-running 30 fps cameras can happen to start ~180 deg out of phase
        (~16.67 ms apart). Without hysteresis, +/-1 ms clock-fit updates oscillate
        across the half-period midpoint and create spurious null holes/duplicates
        in downstream replay. When consecutive frames arrive at ~1 nominal period
        (0.5..1.5 period), keeping last_ref + 1 within a +/-18% period band
        eliminates boundary ping-pong while still preserving burst/duplicate
        packets, real dropped frames, and genuine long-term crystal drift.
        """
        nearest = self._nearest_trigger(stamp_ns)
        if nearest is None or entry.get('encoding') not in ('h264', 'mjpeg'):
            return nearest
        last_ref = entry.get('last_ref_trigger')
        last_stamp = entry.get('last_ref_stamp_ns')
        period_ns = (round(1e9 / self.source_nominal_hz)
                     if self.source_nominal_hz else self.source_period_ns)
        if (last_ref is not None and last_stamp is not None
                and nearest != last_ref + 1
                and 0.5 * period_ns <= (stamp_ns - last_stamp) <= 1.5 * period_ns):
            expected = last_ref + 1
            pos = bisect_left(self._source_ps, expected)
            if pos < len(self._source_ps) and self._source_ps[pos] == expected:
                hysteresis_ns = round(0.18 * period_ns)
                if abs(stamp_ns - self._source_ts[pos]) <= (period_ns // 2) + hysteresis_ns:
                    nearest = expected
        entry['last_ref_trigger'] = nearest
        entry['last_ref_stamp_ns'] = stamp_ns
        return nearest

    def _advance_matched_stream(self, entry: dict, *, final: bool) -> None:
        frames, buf = entry['frames'], entry['buffer']
        tolerance = (round(1e9 / self.source_nominal_hz)
                     if self.source_nominal_hz else self.source_period_ns)
        # The extra source frame leaves room for a sample just after the last frame in the match.
        while frames and (final or len(frames) > _REFERENCE_MATCH_FRAMES):
            trigger, frame_time = frames[0]
            while buf and buf[0][0] < frame_time - tolerance:
                stamp, packet, size = buf.popleft()
                self._release(size)
                if stamp < self.window_start_ns:
                    entry['excluded_before'] += 1
                if entry['saved'] == 0:
                    entry['last_sample'] = packet

            frame_times = [stamp for _, stamp in islice(frames, _REFERENCE_MATCH_FRAMES)]
            sample_times = []
            for stamp, _, _ in buf:
                if stamp > frame_times[-1] + tolerance:
                    break
                sample_times.append(stamp)
            match = _first_reference_match(frame_times, sample_times, tolerance)
            sample_stamp = None
            if match is not None:
                for _ in range(match + 1):
                    sample_stamp, packet, size = buf.popleft()
                    self._release(size)
            else:
                packet = entry['last_sample']
                if packet is None:
                    if not buf:
                        break
                    # When the stream starts late, seed the first output from the first received sample.
                    packet = buf[0][1]

            frames.popleft()
            entry['last_sample'] = packet
            entry['saved'] += 1
            # Report the matched sample's own aligned timestamp (consistent with
            # other software streams) while preserving strict monotonicity if an
            # unmatched slot falls back to holding the previous sample.
            last_wtime = entry.get('last_window_time_ns')
            wtime = sample_stamp if sample_stamp is not None else frame_time
            if last_wtime is not None and wtime <= last_wtime:
                wtime = max(frame_time, last_wtime + 1)
            entry['last_window_time_ns'] = wtime
            meta = {
                'reference_trigger_id': trigger,
                'presentation_ns': max(0, wtime - self.window_start_ns),
                'window_time_ns': wtime,
            }
            self.emit_callback(packet, meta)

    def _prime_h264(self, entry, packet):
        entry['primed'] += 1
        if self.prime_callback is not None:
            self.prime_callback(packet)

    def _advance(self, *, final: bool) -> None:
        if final:
            for tracker in self.fingertips.values():
                tracker.flush_final()
        self._check_start_p(final=final)
        if self.start_p is None:
            return
        limit_p = self._safe_p(final=final)
        if limit_p is None:
            return
        if final:
            self.end_p = limit_p

        # 1. Process source stream first so source_times & window_start_ns / window_end_ns update.
        ordered_hw = sorted(self.hw_streams.items(), key=lambda item: not item[1].get('is_source', False))
        for name, entry in ordered_hw:
            if entry['kind'] == 'fingertip':
                tracker = entry['tracker']
                tracker.discard_before(self.start_p)
                first_p = (self.start_p if tracker.last_emitted_p is None
                           else max(self.start_p, tracker.last_emitted_p + 1))
                for p in range(first_p, limit_p + 1):
                    samples = tracker.pop_trigger_samples(p)
                    for p_pkt, i_pkt in samples:
                        self.emit_callback(p_pkt, None)
                        self.emit_callback(i_pkt, None)
                        tracker.saved_samples += 1
                if final:
                    tracker.discard_after(limit_p)
                tracker.prune_before(limit_p - 64)
                continue
            buf = entry['buffer']
            while buf and (buf[0][0] <= limit_p or final):
                p, packet, size = buf.popleft()
                self._release(size)
                if p < self.start_p:
                    entry['excluded_before'] += 1
                    if entry['encoding'] == 'h264':
                        self._prime_h264(entry, packet)
                    continue
                if p > limit_p:
                    entry['excluded_after'] += 1
                    continue
                if entry['last_emitted_p'] is not None and p != entry['last_emitted_p'] + 1:
                    self.errors.append(f"{name}: hardware trigger gap P{entry['last_emitted_p']} -> P{p} inside common window")
                entry['last_emitted_p'] = p
                if entry.get('is_source'):
                    wtime = self._source_time_ns(packet)
                    if self._last_source_time_ns is not None:
                        if wtime <= self._last_source_time_ns:
                            wtime = self._last_source_time_ns + 1
                        step = wtime - self._last_source_time_ns
                        if 1_000_000 < step < 200_000_000:
                            self.source_period_ns = step
                    self._last_source_time_ns = wtime
                    self._source_ps.append(p)
                    self._source_ts.append(wtime)
                    if len(self._source_ts) > 2048:
                        self._source_ps = self._source_ps[-512:]
                        self._source_ts = self._source_ts[-512:]
                    if self.window_start_ns is None:
                        self.window_start_ns = wtime
                    self.window_end_ns = wtime if self.window_end_ns is None else max(self.window_end_ns, wtime)
                    for matched in self.matched_streams.values():
                        matched['frames'].append((p, wtime))
                entry['saved'] += 1
                wmeta = ({'source_trigger_id': p}
                         if packet.trigger_id is None and packet.meta.get('source_trigger_id') is None
                         else None)
                self.emit_callback(packet, wmeta)
            if len(entry['seen_p']) > 128 and limit_p > 64:
                cutoff = limit_p - 64
                entry['seen_p'] = {x for x in entry['seen_p'] if x >= cutoff}
                entry['pruned_below_p'] = cutoff

        # 2. Process software streams on the source window time axis.
        if self.window_start_ns is None or self.window_end_ns is None:
            return
        # Gripper state streams match nearby samples on either side of the window.
        # Other software streams (including free-running tactile cameras) stay inside
        # the window without duplicating samples, with a 1 ms guard for gloves
        # because host_time.csv converts between monotonic and realtime microseconds.
        glove_guard = 1_000_000 if (self.window_end_ns - self.window_start_ns) > 4_000_000 else 0
        # Pass 2a: forward the complete H.264 prefix in decode order. Gloves
        # only need the last pressure sample before the window.
        for name, entry in self.sw_streams.items():
            if name in self.matched_streams:
                continue
            buf = entry['buffer']
            is_glove = entry.get('device_type') == 'glove'
            win_lo = self.window_start_ns + (glove_guard if is_glove else 0)
            last_prime = None
            while buf and buf[0][0] < win_lo:
                _stamp, packet, size = buf.popleft()
                self._release(size)
                entry['excluded_before'] += 1
                if entry['encoding'] == 'h264':
                    self._prime_h264(entry, packet)
                elif is_glove and name.endswith('/pressure'):
                    last_prime = packet
            if last_prime is not None and self.prime_callback is not None:
                self.prime_callback(last_prime)

        # Pass 2b: emit in-window software packets (and drop trailing packets on final).
        for name, entry in self.sw_streams.items():
            if name in self.matched_streams:
                self._advance_matched_stream(entry, final=final)
                continue
            buf = entry['buffer']
            win_hi = self.window_end_ns - (glove_guard if entry.get('device_type') == 'glove' else 0)
            while buf:
                stamp, packet, size = buf[0]
                if stamp <= win_hi:
                    buf.popleft()
                    self._release(size)
                    entry['saved'] += 1
                    meta = {
                        'reference_trigger_id': self._assign_reference_trigger(entry, stamp),
                        'presentation_ns': max(0, stamp - self.window_start_ns),
                        'window_time_ns': stamp,
                    }
                    self.emit_callback(packet, meta)
                    continue
                if final:
                    buf.popleft()
                    self._release(size)
                    entry['excluded_after'] += 1
                    continue
                break

    def finish(self, *, drain: bool = True) -> dict:
        with self._lock:
            if self.active:
                if drain:
                    self._advance(final=True)
                # Release any remaining held items (e.g., if window never formed or drain skipped on error)
                for entry in self.hw_streams.values():
                    if entry['kind'] != 'fingertip':
                        while entry['buffer']:
                            _, _, size = entry['buffer'].popleft()
                            self._release(size)
                            entry['excluded_after'] += 1
                for entry in self.sw_streams.values():
                    while entry['buffer']:
                        _, _, size = entry['buffer'].popleft()
                        self._release(size)
                        entry['excluded_after'] += 1
                for entry in self.matched_streams.values():
                    entry['frames'].clear()
                    entry['last_sample'] = None
                    entry['last_window_time_ns'] = None
                for tracker in self.fingertips.values():
                    self.errors.extend(tracker.errors)
            return self.report()

    def stream_window(self, stream_or_device: str) -> dict | None:
        if not self.active:
            return None
        base = {
            'enabled': True,
            'start_trigger': self.start_p,
            'end_trigger': self.end_p,
            'source_stream': self.source_stream,
            'source_anchor_ns': self.source_anchor_ns,
            'source_delay_ms': self.source_delay_ms,
            'window_start_ns': self.window_start_ns,
            'window_end_ns': self.window_end_ns,
        }
        if stream_or_device in self.fingertips:
            t = self.fingertips[stream_or_device]
            return {**base, 'alignment': 'hardware_trigger', 'samples_per_trigger': t.samples_per_trigger,
                    'received': t.received_samples, 'saved': t.saved_samples,
                    'excluded_before': t.excluded_before, 'excluded_after': t.excluded_after,
                    'rejected_pulses': t.rejected_pulses, 'rejected_samples': t.rejected_samples,
                    'missed_pulses': t.missed_pulses, 'compensated_triggers': t.compensated_triggers}
        if stream_or_device in self.hw_streams:
            e = self.hw_streams[stream_or_device]
            return {**base, 'alignment': 'hardware_trigger', 'received': e['received'], 'saved': e['saved'],
                    'excluded_before': e['excluded_before'], 'excluded_after': e['excluded_after'],
                    'primed_before_window': e['primed']}
        if stream_or_device in self.sw_streams:
            e = self.sw_streams[stream_or_device]
            return {**base, 'alignment': 'software_time', 'alignment_delay_ms': e['delay_ms'],
                    **({'primed_before_window': e['primed']} if 'primed' in e else {}),
                    'received': e['received'], 'saved': e['saved'],
                    'excluded_before': e['excluded_before'], 'excluded_after': e['excluded_after']}
        for suffix in ('/imu', '/pressure'):
            candidate = f'{stream_or_device}{suffix}'
            if candidate in self.sw_streams:
                e = self.sw_streams[candidate]
                return {**base, 'alignment': 'software_time', 'alignment_delay_ms': e['delay_ms'],
                        'received': e['received'], 'saved': e['saved'],
                        'excluded_before': e['excluded_before'], 'excluded_after': e['excluded_after']}
        return None

    def report(self) -> dict:
        streams = {}
        for key in list(self.hw_streams) + list(self.sw_streams):
            info = self.stream_window(key)
            if info is not None:
                streams[key] = info
        return {
            'enabled': self.active,
            'start_trigger': self.start_p,
            'end_trigger': self.end_p,
            'source_stream': self.source_stream,
            'source_anchor_ns': self.source_anchor_ns,
            'source_delay_ms': self.source_delay_ms,
            'alignment_delay_ms': self.config.alignment_delay_ms,
            'alignment_delays_ms': dict(self.config.alignment_delays_ms),
            'window_start_ns': self.window_start_ns,
            'window_end_ns': self.window_end_ns,
            'streams': streams,
            'errors': list(self.errors),
        }
