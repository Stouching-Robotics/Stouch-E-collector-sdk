"""Software clock synchronization shared by capture, preview and SDK readers.

Raw device/receive timestamps remain untouched. The added sync_ns axis is host
CLOCK_MONOTONIC at the sample/exposure instant, not at USB receipt.
"""
from __future__ import annotations

from bisect import bisect_right
from collections import deque
from dataclasses import replace
from itertools import repeat
import heapq
import json
import math
from pathlib import Path
import statistics

from .device import SYNC_SOURCE
from .recorder import atomic_json, load_index
from .exposure import DEFAULT_MAX_EXPOSURE_US,exposure_accepted

DEFAULT_SOURCE_RECEIVE_DELAY_MS = 112.0
_NOMINAL_EXPOSURE_NS_PER_US = 1000.0
_MIN_HULL_EDGE_US = 500_000


class Counter:
    def __init__(self, bits=32):
        self.modulus = 1 << bits
        self.previous = None
        self.value = 0

    def update(self, raw):
        if self.previous is None:
            self.value = raw
        else:
            delta = (raw-self.previous) % self.modulus
            self.value += delta-self.modulus if delta >= self.modulus//2 else delta
        self.previous = raw
        return self.value


class TriggerCounter:
    """Count external pulse periods even when a camera omits a frame header."""
    def __init__(self, first_buffer, first_trigger, hz):
        self.seq = first_buffer['seq']
        self.driver_ns = first_buffer['driver_ts_ns']
        self.trigger = first_trigger
        self.period_ns = 1e9/hz

    def update(self, seq, driver_ns):
        sequence_steps = (seq-self.seq) & 0xffffffff
        elapsed = driver_ns-self.driver_ns
        if sequence_steps == 0 and elapsed == 0:
            return {'trigger_id':self.trigger,'sequence_steps':0,'pulse_steps':0,'hidden_missing':[]}
        pulse_steps = round(elapsed/self.period_ns)
        if sequence_steps == 0:
            raise ValueError('hardware driver clock contradicts frame sequence advance')
        if pulse_steps < sequence_steps:
            # Allow sub-period USB arrival jitter while monotonic clock still advances;
            # still reject clock reversal or severe sequence conflict.
            if elapsed > 0 and elapsed >= (sequence_steps - 0.85) * self.period_ns:
                pulse_steps = sequence_steps
            else:
                raise ValueError('hardware driver clock contradicts frame sequence advance')
        hidden = list(range(self.trigger+sequence_steps,self.trigger+pulse_steps))
        self.trigger += pulse_steps
        self.seq,self.driver_ns = seq,driver_ns
        return {'trigger_id':self.trigger,'sequence_steps':sequence_steps,
                'pulse_steps':pulse_steps,'hidden_missing':hidden}


def fit_clock(points, tolerance_ns):
    points = list(points)
    if len(points) < 3:
        return {"ready": False, "samples": len(points), "reason": "need three clock anchors"}
    def estimate(values):
        x = statistics.fmean(p[0] for p in values)
        y = statistics.fmean(p[1] for p in values)
        denominator = sum((p[0]-x)**2 for p in values)
        slope = sum((a-x)*(b-y) for a,b in values)/denominator if denominator else 0
        residuals = [b-(y+slope*(a-x)) for a,b in values]
        return x,y,slope,residuals
    # Robust O(N) half-split median slope + median intercept seed so startup bursts
    # or H.264 IDR USB delivery spikes do not tilt the initial regression line.
    half = max(1, len(points) // 2)
    pair_slopes = [
        (points[i + half][1] - points[i][1]) / (points[i + half][0] - points[i][0])
        for i in range(len(points) - half)
        if points[i + half][0] != points[i][0]
    ]
    # USB scheduling / IDR-frame outliers are clock-anchor noise, not missing image frames.
    # Retain at least 75% of anchors; never change the recorded samples.
    min_retained = max(3, math.ceil(0.75 * len(points)))
    retained = points
    if pair_slopes:
        seed_slope = statistics.median(pair_slopes)
        seed_offsets = [b - seed_slope * a for a, b in points]
        seed_med = statistics.median(seed_offsets)
        seeded = [p for p, o in zip(points, seed_offsets) if abs(o - seed_med) <= tolerance_ns]
        if len(seeded) >= min_retained:
            retained = seeded
    x,y,slope,residuals = estimate(retained)
    for _ in range(8):
        # Re-evaluate against all points so points within tolerance of the refined line are kept.
        all_residuals = [b - (y + slope * (a - x)) for a, b in points]
        next_retained = [p for p, e in zip(points, all_residuals) if abs(e) <= tolerance_ns]
        if len(next_retained) < min_retained:
            retained = points
            x, y, slope, residuals = estimate(points)
            break
        if next_retained == retained:
            break
        retained = next_retained
        x, y, slope, residuals = estimate(retained)
    rejected = len(points) - len(retained)
    residual = max(abs(v) for v in residuals)
    return {"ready": slope > 0 and residual <= tolerance_ns, "samples": len(points),
            "used_anchors":len(retained), "rejected_anchors":rejected,
            "device_origin_us": x, "host_origin_ns": y, "ns_per_device_us": slope,
            "residual_max_ns": residual, "host_start_ns": points[0][1],
            "host_end_ns": points[-1][1]}


def _exposure_floor(offsets, tolerance_ns, min_support):
    ordered = sorted(offsets)
    if len(ordered) >= 20:
        # A low quantile keeps the transport baseline without trusting a lone
        # unusually early receipt (even if it is a vertex of the raw hull).
        return ordered[len(ordered) // 20]
    return next((value for i, value in enumerate(ordered[:len(ordered) - min_support + 1])
                 if ordered[i + min_support - 1] - value <= tolerance_ns), ordered[0])


def _exposure_seed_slope(points):
    """Estimate drift from low-delay representatives well separated across the window."""
    span_us = points[-1][0] - points[0][0] if len(points) >= 2 else 0
    if span_us <= 0:
        return _NOMINAL_EXPOSURE_NS_PER_US
    blocks = min(12, max(1, len(points) // 8))
    if blocks < 4:
        if len(points) < 6:
            return _NOMINAL_EXPOSURE_NS_PER_US
        third = max(2, len(points) // 3)
        head = sorted(points[:third], key=lambda p: p[1] - _NOMINAL_EXPOSURE_NS_PER_US * p[0])
        tail = sorted(points[-third:], key=lambda p: p[1] - _NOMINAL_EXPOSURE_NS_PER_US * p[0])
        a, b = head[len(head) // 10], tail[len(tail) // 10]
        return (b[1] - a[1]) / (b[0] - a[0]) if b[0] - a[0] >= span_us / 3 else _NOMINAL_EXPOSURE_NS_PER_US
    representatives = []
    for i in range(blocks):
        block = points[i * len(points) // blocks:(i + 1) * len(points) // blocks]
        block.sort(key=lambda p: p[1] - _NOMINAL_EXPOSURE_NS_PER_US * p[0])
        representatives.append(block[len(block) // 10])
    half = len(representatives) // 2
    min_dx = span_us / 3
    slopes = [
        (b[1] - a[1]) / (b[0] - a[0])
        for a, b in zip(representatives, representatives[half:])
        if b[0] - a[0] >= min_dx
    ]
    return statistics.median(slopes) if slopes else _NOMINAL_EXPOSURE_NS_PER_US


def _exposure_hull_slope(points, max_slope_delta):
    hull = []
    for x, y in points:
        while len(hull) >= 2:
            ax, ay = hull[-2]
            bx, by = hull[-1]
            if (bx - ax) * (y - ay) > (by - ay) * (x - ax):
                break
            hull.pop()
        hull.append((x, y))

    span_us = rise_ns = short_span_us = short_rise_ns = 0
    for (ax, ay), (bx, by) in zip(hull, hull[1:]):
        dx, dy = bx - ax, by - ay
        if abs(dy / dx - _NOMINAL_EXPOSURE_NS_PER_US) > max_slope_delta:
            continue
        if dx >= _MIN_HULL_EDGE_US:
            span_us += dx
            rise_ns += dy
        else:
            short_span_us += dx
            short_rise_ns += dy
    if span_us:
        return rise_ns / span_us
    # Several consecutive shorter edges can cover the whole window on a
    # low-jitter clock. A short edge in isolation carries little information.
    if short_span_us and short_span_us >= min(_MIN_HULL_EDGE_US, (points[-1][0] - points[0][0]) / 2):
        return short_rise_ns / short_span_us
    return None


def fit_clock_lower_hull(points, tolerance_ns, *, max_slope_dev=0.005, continuity_points=None):
    """Fit the supported exposure-time envelope in capture order.

    The inputs already have the configured receive delay subtracted. A late
    USB receipt is evidence about transfer latency, independent of device time.
    """
    points = list(points)
    continuity = points if continuity_points is None else list(continuity_points)
    n = len(points)
    x0, y0 = points[0] if points else (0, 0)
    nominal = _NOMINAL_EXPOSURE_NS_PER_US
    model = {"ready": False, "samples": n, "used_anchors": 0, "rejected_anchors": n,
             "device_origin_us": x0, "host_origin_ns": y0, "ns_per_device_us": nominal,
             "residual_max_ns": None, "host_start_ns": y0,
             "host_end_ns": points[-1][1] if points else y0, "algorithm": "lower_convex_hull"}
    if n < 3:
        return {**model, "reason": "need three clock anchors"}
    if any(next_x <= x for (x, _), (next_x, _) in zip(continuity, continuity[1:])):
        return {**model, "reason": "exposure clock reversed or repeated"}

    shifted = [(x - x0, y - y0) for x, y in points]
    span_us = shifted[-1][0]
    max_slope_delta = max_slope_dev * nominal
    min_support = 2 if n < 8 else max(3, math.ceil(n / 5))
    seed = _exposure_seed_slope(shifted)
    seed_offsets = [y - seed * x for x, y in shifted]
    seed_floor = _exposure_floor(seed_offsets, tolerance_ns, min_support)
    supported = [p for p, o in zip(shifted, seed_offsets) if o >= seed_floor - tolerance_ns]
    slope = _exposure_hull_slope(supported, max_slope_delta)
    if slope is None:
        if span_us >= max(_MIN_HULL_EDGE_US, 2_000_000):
            return {**model, "reason": "no sufficiently long lower hull edge with a plausible slope"}
        # Short startup or tail spans have too little leverage to separate
        # crystal drift from 5 ms USB jitter. Reject a clean impossible rate
        # without rejecting normal transfer jitter.
        observed = shifted[-1][1] / span_us
        if (abs(observed - nominal) > max_slope_delta
                and all(abs(y - observed * x) <= 1_000 for x, y in shifted)):
            return {**model, "reason": "exposure clock slope outside physical range"}
        slope = nominal
    elif span_us >= 2_000_000 and abs(seed - nominal) > max_slope_delta + 2 * tolerance_ns / span_us:
        return {**model, "reason": "exposure clock slope outside physical range"}

    offsets = [y - slope * x for x, y in shifted]
    baseline = _exposure_floor(offsets, tolerance_ns, min_support)
    # An isolated early spike can change two adjacent intervals. Require the
    # phase step to persist on both sides before rejecting a forward jump.
    # Inspect consecutive receipts: online fit samples may skip varying
    # numbers of frames, which is not a change in the device cadence.
    phase_offsets = (offsets if continuity_points is None else
                     [(y - y0) - slope * (x - x0) for x, y in continuity])
    jump_limit_ns = max(40_000_000, 2 * tolerance_ns)
    suffix_min = [0.0] * len(phase_offsets)
    if phase_offsets:
        running_min = phase_offsets[-1]
        for idx in range(len(phase_offsets) - 1, -1, -1):
            if phase_offsets[idx] < running_min:
                running_min = phase_offsets[idx]
            suffix_min[idx] = running_min
    for i in range(3, len(continuity) - 2):
        if abs(phase_offsets[i] - phase_offsets[i - 1]) <= 2 * tolerance_ns:
            continue
        signed_shift = (statistics.median(phase_offsets[i:i + 3])
                        - statistics.median(phase_offsets[i - 3:i]))
        phase_shift = abs(signed_shift)
        if phase_shift <= 2 * tolerance_ns:
            continue
        # A smaller step is diagnostic only if the device interval also jumps
        # while the receipt interval stays near its local cadence. Late-only
        # USB bursts can shift receipts temporarily while leaving device
        # intervals intact and returning to the lower envelope afterward.
        neighbours = (i - 2, i - 1, i + 1, i + 2)
        dx = continuity[i][0] - continuity[i - 1][0]
        dy = continuity[i][1] - continuity[i - 1][1]
        nominal_dx = statistics.median(continuity[j][0] - continuity[j - 1][0] for j in neighbours)
        nominal_dy = statistics.median(continuity[j][1] - continuity[j - 1][1] for j in neighbours)
        device_step = (abs(dx - nominal_dx) * slope > 2 * tolerance_ns
                       and abs(dy - nominal_dy) <= tolerance_ns)
        # Reject immediately on true backward steps below the preceding local
        # envelope (impossible from USB queueing — note that recovering from a
        # +60 ms late burst back to baseline is NOT a backward step!), true
        # device-clock steps, or persistent forward shifts that never return to
        # the lower envelope.
        pre_window = sorted(phase_offsets[max(0, i - 15):i])
        pre_floor = pre_window[min(1, len(pre_window) - 1)]
        post_med = statistics.median(phase_offsets[i:i + 3])
        backward_step = (signed_shift < -jump_limit_ns
                         and post_med < pre_floor - jump_limit_ns)
        persistent_forward = (signed_shift > jump_limit_ns
                              and len(phase_offsets) - i >= 5
                              and suffix_min[i] > baseline + jump_limit_ns)
        if backward_step or device_step or persistent_forward:
            return {**model, "reason": "exposure clock phase jumped"}
    inliers = [(x, offset - baseline) for (x, _), offset in zip(shifted, offsets)
               if 0 <= offset - baseline <= tolerance_ns]
    model.update(used_anchors=len(inliers), rejected_anchors=n - len(inliers),
                 host_origin_ns=y0 + round(baseline), ns_per_device_us=slope,
                 residual_max_ns=max((e for _, e in inliers), default=None))
    if (len(inliers) < min_support
            or (span_us >= _MIN_HULL_EDGE_US and inliers[-1][0] - inliers[0][0] < 0.5 * span_us)):
        return {**model, "reason": "insufficient distributed support near lower envelope"}
    return {**model, "ready": True}


def project(model, device_us):
    origin = model["host_origin_ns"]
    offset = model["ns_per_device_us"] * (device_us - model["device_origin_us"])
    return origin + round(offset) if isinstance(origin, int) else round(origin + offset)


def _fit_nominal_clock(points, tolerance_ns):
    """Fixed nominal-rate (1000 ns/us) robust intercept fit for short online warmup spans.

    Prevents a single delayed startup IDR frame from tilting a 3-point regression
    slope by several percent and freezing a 50-100 ms drift during the first second.
    """
    points = list(points)
    if len(points) < 3:
        return {"ready": False, "samples": len(points), "reason": "need three clock anchors"}
    offsets = [b - 1000.0 * a for a, b in points]
    median_offset = statistics.median(offsets)
    inliers = [(p, o - median_offset) for p, o in zip(points, offsets) if abs(o - median_offset) <= tolerance_ns]
    if len(inliers) < 2:
        residuals = [o - median_offset for o in offsets]
        return {"ready": False, "samples": len(points), "used_anchors": len(inliers),
                "rejected_anchors": len(points) - len(inliers),
                "device_origin_us": points[0][0], "host_origin_ns": points[0][0] * 1000.0 + median_offset,
                "ns_per_device_us": 1000.0, "residual_max_ns": max(abs(e) for e in residuals),
                "host_start_ns": points[0][1], "host_end_ns": points[-1][1]}
    inlier_pts = [p for p, _ in inliers]
    inlier_offset = statistics.fmean(b - 1000.0 * a for a, b in inlier_pts)
    inlier_residuals = [b - (inlier_offset + 1000.0 * a) for a, b in inlier_pts]
    x = statistics.fmean(p[0] for p in inlier_pts)
    y = x * 1000.0 + inlier_offset
    residual = max(abs(e) for e in inlier_residuals)
    return {"ready": residual <= tolerance_ns, "samples": len(points),
            "used_anchors": len(inlier_pts), "rejected_anchors": len(points) - len(inlier_pts),
            "device_origin_us": x, "host_origin_ns": y, "ns_per_device_us": 1000.0,
            "residual_max_ns": residual, "host_start_ns": points[0][1],
            "host_end_ns": points[-1][1]}


class Clock:
    ONLINE_WARMUP_SPAN_NS = 2_000_000_000
    ONLINE_MAX_WARMUP_SLOPE_DEV = 5.0  # ±5000 ppm around 1000 ns/us during warmup
    ONLINE_MAX_FIT_POINTS = 512
    ONLINE_RETRY_INTERVAL_NS = 250_000_000

    def __init__(self, window_ns, tolerance_ns, *, exposure=False):
        self.counter = Counter()
        self.points = deque()
        self.window_ns, self.tolerance_ns = window_ns, tolerance_ns
        self.exposure = exposure
        self.model = {"ready": False, "samples": 0}
        self.fitted_at = 0

    @classmethod
    def _sample_points(cls, points):
        n = len(points)
        if n <= cls.ONLINE_MAX_FIT_POINTS:
            return points
        # Uniform stride preserving both oldest and newest anchors (full window span).
        step = (n - 1) / (cls.ONLINE_MAX_FIT_POINTS - 1)
        pts = list(points)
        return [pts[round(i * step)] for i in range(cls.ONLINE_MAX_FIT_POINTS)]

    def anchor(self, device_us, host_ns):
        reversed_clock = self.exposure and bool(self.points) and device_us <= self.points[-1][0]
        self.points.append((device_us, host_ns))
        while self.points and host_ns-self.points[0][1] > self.window_ns:
            self.points.popleft()
        span_ns = host_ns - self.points[0][1] if len(self.points) >= 2 else 0
        warmup = span_ns < self.ONLINE_WARMUP_SPAN_NS
        interval = self.ONLINE_RETRY_INTERVAL_NS if not self.model.get("ready") else 1_000_000_000
        if reversed_clock or (len(self.points) >= 3 and (warmup or host_ns - self.fitted_at >= interval)):
            sample = self._sample_points(self.points)
            if self.exposure:
                continuity = self.points if sample is not self.points else None
                self.model = fit_clock_lower_hull(sample, self.tolerance_ns, continuity_points=continuity)
                self.fitted_at = host_ns
                return
            fitted = fit_clock(sample, self.tolerance_ns)
            if warmup and (not fitted.get("ready") or abs(fitted.get("ns_per_device_us", 0.0) - 1000.0) > self.ONLINE_MAX_WARMUP_SLOPE_DEV):
                nominal = _fit_nominal_clock(sample, self.tolerance_ns)
                if nominal.get("ready"):
                    fitted = nominal
            self.model = fitted
            self.fitted_at = host_ns


def _index(root, stream):
    return load_index(root, stream)


def _observations(root, streams):
    counter = Counter()
    if len(streams) == 1:
        s = streams[0]
        for row in _index(root, s):
            # Keep a timeline row even when this frame has no valid SEI PTS.
            # Dropping it shifts subsequent packet / saved-video indices.
            yield row, s, counter.update(row['device_ts']) if row['device_ts'] is not None else None
        return
    iters = [zip(_index(root, s), repeat(s)) for s in streams]
    for row, s in heapq.merge(*iters, key=lambda pair: pair[0]['seq']):
        if row['device_ts'] is not None:
            yield row, s, counter.update(row['device_ts'])


def _segments(anchors, window_ns, tolerance_ns, *, exposure=False):
    origin = None
    number = None
    previous, current = [], []
    last_model = None
    last_device_us = None
    fitter = fit_clock_lower_hull if exposure else fit_clock

    def fit_segment(segment):
        nonlocal last_model, last_device_us
        model = fitter(segment, tolerance_ns)
        if exposure and model["ready"] and last_model is not None:
            first_us = segment[0][0]
            if first_us <= last_device_us:
                model.update(ready=False, reason="exposure clock reversed at segment boundary")
            elif last_model["ready"] and abs(project(model, first_us)
                                             - project(last_model, first_us)) > 2 * tolerance_ns:
                model.update(ready=False, reason="exposure clock phase jumped at segment boundary")
        last_model, last_device_us = model, segment[-1][0]
        return model

    for point in anchors:
        # Receipt spikes near a boundary can move from one host bucket to the
        # next and back. Exposure buckets follow the unwrapped device axis.
        coordinate = point[0] * _NOMINAL_EXPOSURE_NS_PER_US if exposure else point[1]
        if origin is None:
            origin = coordinate
        bucket = int((coordinate - origin) // window_ns)
        if exposure and number is not None:
            bucket = max(number, bucket)
        if number is not None and bucket != number:
            if previous:
                yield fit_segment(previous)
            previous, current = current, []
        number = bucket
        current.append(point)
    min_tail_us = min(5_000_000, max(_MIN_HULL_EDGE_US, int(window_ns // 4000)))
    short_tail = (len(current) < 3 or (exposure and current and
                  current[-1][0] - current[0][0] < min_tail_us))
    if previous and short_tail:
        current = previous+current
    elif previous:
        yield fit_segment(previous)
    if current:
        yield fit_segment(current)


class SyncService:
    def __init__(self, devices, config):
        self.config = config
        self.window_ns = int(config.get('window_s',60)*1e9)
        self.tolerance_ns = int(config.get('max_residual_ms',5)*1e6)
        self.pair_tolerance_ns = int(config.get('pair_tolerance_ms',20)*1e6)
        if min(self.window_ns,self.tolerance_ns,self.pair_tolerance_ns) <= 0:
            raise ValueError('software sync windows and tolerances must be positive')
        self.roles = {}
        self.source = next((d.name for d in devices if d.spec.sync==SYNC_SOURCE),None)
        raw_offsets = config.get('device_offsets_ms') or {}
        if not isinstance(raw_offsets, dict):
            raise ValueError('device_offsets_ms must be a mapping')
        device_offsets = {}
        for key, value in raw_offsets.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or abs(value) > 10000:
                raise ValueError(f'invalid sync offset for {key}: must be finite ms within -10000..10000')
            device_offsets[str(key)] = float(value)
        for device in devices:
            definitions = device.spec.notes.get('software_clocks', {})
            if 'software_clock' in device.spec.notes:
                definitions = {device.name:{**device.spec.notes['software_clock'],
                    'streams':[s.name for s in device.spec.streams]}}
            for name,role in definitions.items():
                entry = {**role,'samples':[s.name for s in device.spec.streams
                    if s.name in role['streams'] and s.nominal_hz]}
                if entry['kind']=='exposure':
                    entry['device'] = device.name
                    entry.setdefault('receive_delay_ms', DEFAULT_SOURCE_RECEIVE_DELAY_MS)
                    entry.setdefault('host_anchor', 'host_ns')
                    entry.setdefault('max_exposure_us', DEFAULT_MAX_EXPOSURE_US)
                if name != self.source and entry['kind']!='trigger':
                    offset = None
                    for candidate in [*entry['streams'], name, device.name]:
                        if candidate in device_offsets:
                            offset = device_offsets[candidate]
                            break
                    if offset is not None:
                        entry['user_offset_ms'] = offset
                self.roles[name] = entry
        self.owners = {s:name for name,r in self.roles.items() for s in r['streams']}
        if self.source and self.source not in self.roles:
            raise ValueError('software synchronization needs an exposure clock on the source')
        if not self.roles:
            raise ValueError('selected devices have no software clock contract')
        self.clocks = {name: Clock(self.window_ns, self.tolerance_ns, exposure=role['kind']=='exposure')
                       for name, role in self.roles.items()}
        for name,role in self.roles.items():
            if role['kind'] in ('host','trigger'):
                self.clocks[name].model = {'ready':True,'method':role['kind'],'samples':0}
        self.source_times = {}
        self.source_exposures = {}
        self.latency_ns = 0
        self.calibration = None
        self.host_anchor = "host_ns"
        self.max_exposure_us=DEFAULT_MAX_EXPOSURE_US
        # A second free-running stereo has an exposure clock just like the
        # reference, but is a sample to pair, not a second reference.
        self.history = {s:deque(maxlen=256) for name,r in self.roles.items()
                        if name != self.source for s in r['samples']}

    def configure(self, reports):
        for name, role in self.roles.items():
            if role['kind']!='exposure' or name==self.source:
                continue
            # A source calibration is scoped to its camera fingerprint. Never
            # reuse its delay or driver anchor for a different UMI camera.
            parent = role['device']
            prep = reports.get(parent, {}).get('prepare', {})
            if name != parent:
                prep = prep.get('children', {}).get(name, {}).get('prepare', {})
            if prep.get('capture', {}).get('backend') == 'windows-winusb':
                role['host_anchor'] = 'driver_ts_ns'
            role['max_exposure_us'] = self.config.get('max_exposure_us',
                prep.get('max_exposure_us', DEFAULT_MAX_EXPOSURE_US))
            if not exposure_accepted(role['max_exposure_us'],10000):
                raise ValueError('max_exposure_us must be positive and at most 10000 us')
        if self.source is None:
            return
        self._configure_source(reports)
        self.roles[self.source].update(receive_delay_ms=self.latency_ns/1e6,
                                       host_anchor=self.host_anchor,max_exposure_us=self.max_exposure_us)

    def _configure_source(self, reports):
        calibration = self.config.get('calibration')
        prep = reports[self.source]['prepare']
        capture = prep['capture']
        self.max_exposure_us=self.config.get('max_exposure_us',prep.get('max_exposure_us',DEFAULT_MAX_EXPOSURE_US))
        if not exposure_accepted(self.max_exposure_us,10000):
            raise ValueError('max_exposure_us must be positive and at most 10000 us')
        if calibration is None:
            raw_delay = self.config.get('source_receive_delay_ms')
            delay_ms = float(DEFAULT_SOURCE_RECEIVE_DELAY_MS if raw_delay is None else raw_delay)
            if not math.isfinite(delay_ms) or abs(delay_ms) > 10000:
                raise ValueError('source_receive_delay_ms must be finite ms within -10000..10000')
            self.host_anchor = 'driver_ts_ns' if capture.get('backend') == 'windows-winusb' else 'host_ns'
            self.latency_ns = round(delay_ms * 1e6)
            self.calibration = {'camera_receive_delay_ms': delay_ms,
                                'anchor_delay_ms': delay_ms,
                                'host_anchor': self.host_anchor,
                                'capture': capture,
                                'requested_exposure_us': prep.get('requested_exposure_us'),
                                'parameter_source': 'manual_gui_offset',
                                'absolute_validation': 'user_configured',
                                'exposure_acceptance': {'max_us': self.max_exposure_us,
                                    'policy': 'positive actual exposure <= max; not a measured calibration range'}}
            return
        if capture.get('backend') != calibration['capture'].get('backend'):
            raise ValueError('camera backend does not match the synchronization calibration')
        identity = prep['camera_identity']['payload_crc32']
        if identity != calibration['camera_payload_crc32']:
            raise ValueError('camera calibration fingerprint does not match the device')
        if any(capture[k] != calibration['capture'][k] for k in ('width','height','fps')):
            raise ValueError('camera format does not match the synchronization calibration')
        measurement = calibration['measurements'][str(prep['requested_exposure_us'])]
        self.host_anchor = measurement.get('host_anchor','host_ns')
        self.latency_ns = round(measurement.get('anchor_delay_ms',measurement['camera_receive_delay_ms'])*1e6)
        self.calibration = {**measurement,'camera_payload_crc32':identity,
                            'capture':calibration['capture'],
                            'requested_exposure_us':prep['requested_exposure_us'],
                            'parameter_source':calibration.get('parameter_source','measured_RGB_reference'),
                            'absolute_validation':calibration.get('absolute_validation','reference_measurement'),
                            'exposure_acceptance':{'max_us':self.max_exposure_us,
                                'policy':'positive actual exposure <= max; not a measured calibration range'}}

    def _exposure_valid(self, role, row):
        if role['kind'] != 'exposure':
            return True
        return exposure_accepted(row['meta'].get(role['exposure_meta']),role['max_exposure_us'])

    @staticmethod
    def _exposure_host_ns(role, row):
        key = role['host_anchor']
        received = row['host_ns'] if key=='host_ns' else row['meta'][key]
        return received - round(role['receive_delay_ms'] * 1e6)

    def _sample_us(self, role, row, device_us):
        if device_us is None or not self._exposure_valid(role, row):
            return None
        if role['kind']=='exposure':
            return device_us + row['meta'][role['exposure_meta']] / 2
        return device_us

    def _anchor(self, role, row, device_us):
        if device_us is None:
            return None
        meta = row['meta']
        if role['kind']=='exposure':
            sample_us = self._sample_us(role,row,device_us)
            return (sample_us, self._exposure_host_ns(role,row)) if sample_us is not None else None
        if meta.get('kind')=='ping_ack':
            hold = (meta['t3_us']-meta['t2_us']) & 0xffffffff
            return device_us-hold/2, (meta['t1_us']*1000+row['host_ns'])/2
        return None

    def _host_stamp(self,role,row):
        key=role.get('host_meta','host_ns')
        stamp=row['host_ns'] if key=='host_ns' else row['meta'][key]
        midpoint_us = role.get('exposure_midpoint_us',0)
        if midpoint_us and row['meta'].get('driver_ts_source') != 'start_of_exposure':
            raise ValueError('exposure midpoint correction requires a start-of-exposure driver timestamp')
        return round(stamp+midpoint_us*1000+
                     (role.get('offset_ms',0)+role.get('user_offset_ms',0)-role.get('receive_delay_ms',0))*1e6)

    @staticmethod
    def _trigger_stamp(role, source_stamp, source_exposure_us, row=None):
        if source_stamp is None:
            return None
        exposure_us = role.get('exposure_us')
        if role.get('exposure_meta'):
            exposure_us=(row or {}).get('meta',{}).get(role['exposure_meta'])
            if exposure_us is None:
                return None
        if exposure_us is None:
            return source_stamp
        # Both sensors follow the same edge; retain their different exposure midpoints.
        return round(source_stamp+(exposure_us-source_exposure_us)*500)

    @staticmethod
    def _trigger_id(role,packet):
        return packet.trigger_id if role.get('trigger_field')=='trigger_id' else packet.meta.get('source_trigger_id')

    def observe(self, packet):
        owner = self.owners.get(packet.stream)
        if owner is None:
            return packet
        role,clock = self.roles[owner],self.clocks[owner]
        row={'host_ns':packet.host_ns,'meta':packet.meta}
        if role['kind']=='host':
            stamp=self._host_stamp(role,row)
            return replace(packet,sync_ns=stamp,meta={**packet.meta,'software_sync':
                {'ready':True,'clock':owner,'estimate':'configured_delay','receive_delay_ms':role.get('receive_delay_ms',0),'offset_ms':role.get('offset_ms',0),'exposure_midpoint_us':role.get('exposure_midpoint_us',0)}})
        if role['kind']=='trigger':
            trigger=self._trigger_id(role,packet)
            stamp=self._trigger_stamp(role,self.source_times.get(trigger),self.source_exposures.get(trigger),row)
            return replace(packet,sync_ns=stamp)
        if packet.device_ts is None:
            return packet
        device_us = clock.counter.update(packet.device_ts)
        anchor = self._anchor(role,row,device_us)
        if anchor:clock.anchor(*anchor)
        sample_us = self._sample_us(role,row,device_us)
        model = clock.model
        user_offset_ns = round(role.get('user_offset_ms',0)*1e6)
        stamp = (project(model,sample_us)+user_offset_ns) if model['ready'] and sample_us is not None else None
        if owner==self.source and stamp is not None and packet.trigger_id is not None:
            self.source_times[packet.trigger_id]=stamp
            self.source_exposures[packet.trigger_id]=packet.meta[role['exposure_meta']]
            if len(self.source_times)>300:
                oldest=next(iter(self.source_times))
                self.source_times.pop(oldest);self.source_exposures.pop(oldest)
        meta = {**packet.meta,'software_sync':{'device_us':sample_us,
                'ready':model['ready'],'clock':owner,'estimate':'online'}}
        return replace(packet,sync_ns=stamp,meta=meta)

    def preview(self, packet, target):
        # Never hold/drop H.264 or MJPEG video preview frames: holding H.264 breaks
        # the GOP and holding MJPEG behind a 20 ms online-fit gate causes transient
        # RGB/tactile preview freezes and retains ~100 MB of frames on the writer thread.
        if packet.encoding not in ('h264', 'mjpeg') and packet.stream in self.history and self.source is not None:
            self.history[packet.stream].append(packet)
            return
        target.put(packet)
        if self.owners.get(packet.stream) != self.source:
            return
        for stream,history in self.history.items():
            owner=self.owners[stream];role=self.roles[owner];model=self.clocks[owner].model
            if not model['ready'] or not history:continue
            if role['kind']=='trigger':
                choices=[p for p in history if self._trigger_id(role,p)==packet.trigger_id and packet.trigger_id is not None]
                if choices:
                    exposure=packet.meta[self.roles[self.source]['exposure_meta']]
                    target.put(replace(choices[-1],sync_ns=self._trigger_stamp(role,packet.sync_ns,exposure,{'meta':choices[-1].meta})))
                continue
            if packet.sync_ns is None:
                target.put(history[-1])
                continue
            def timestamp(sample):
                return sample.sync_ns if role['kind']=='host' else project(model,sample.meta['software_sync']['device_us'])+round(role.get('user_offset_ms',0)*1e6)
            sample=min(history,key=lambda p:abs(timestamp(p)-packet.sync_ns))
            stamp=timestamp(sample)
            if abs(stamp-packet.sync_ns)<=self.pair_tolerance_ns:target.put(replace(sample,sync_ns=stamp))

    def status(self):
        models = {n:dict(c.model) for n,c in self.clocks.items()}
        return {'status':'ready' if all(m['ready'] for m in models.values()) else 'warming_up',
                'camera_receive_delay_ms':self.calibration['camera_receive_delay_ms'] if self.calibration else None,
                'anchor_delay_ms':self.latency_ns/1e6,'clocks':models}

    def finalize(self, root, *, trigger_anchors=None):
        root = Path(root)
        directory = root/'sync'
        directory.mkdir(exist_ok=True)
        models,paths,errors = {},{},[]
        unmapped = {}
        timelines_mem = {}
        source_stamps_cache = None
        trigger_anchors = trigger_anchors or {}
        ordered=sorted(self.roles.items(),key=lambda item:item[1]['kind']=='trigger')
        for name,role in ordered:
            if role['kind'] in ('host','trigger'):
                model={'ready':True,'method':role['kind'],'receive_delay_ms':role.get('receive_delay_ms',0),
                       'offset_ms':role.get('offset_ms',0),'exposure_midpoint_us':role.get('exposure_midpoint_us',0),'parameter_source':role.get('parameter_source','configuration'),'exposure_us':role.get('exposure_us'),
                       'timestamp_reference':'follower_exposure_midpoint_on_common_trigger' if role['kind']=='trigger' else 'configured_host_anchor'}
                models[name]=[model]
                source_stamps={}
                counter=None
                if role['kind']=='trigger':
                    if role.get('trigger_field')=='trigger_id':
                        model['trigger_derivation']='unmodified YCTC SEI GPIO trigger counter'
                        model['exposure_meta']=role.get('exposure_meta')
                    else:
                        model['trigger_derivation']='driver sequence plus elapsed external pulse periods'
                        anchor=trigger_anchors.get(name)
                        model['anchor']=anchor
                        if not isinstance(anchor,dict) or any(
                                type(anchor.get(key)) is not int for key in ('seq','driver_ts_ns')):
                            model['ready']=False
                            model['reason']='missing valid first-buffer trigger anchor'
                            errors.append(f'{name}: {model["reason"]}')
                        else:
                            first_p=anchor.get('first_trigger') if type(anchor.get('first_trigger')) is int else role.get('first_trigger',2)
                            counter=TriggerCounter(anchor,first_p if first_p is not None else 2,role['nominal_hz'])
                    if source_stamps_cache is None:
                        reference=self.roles[self.source]['streams'][0]
                        exp_key=self.roles[self.source]['exposure_meta']
                        ref_timeline=timelines_mem.get(reference)
                        if ref_timeline is None:
                            with (root/paths[reference]).open(encoding='utf-8',buffering=262144) as handle:
                                ref_timeline=[json.loads(line) for line in handle if line.strip()]
                        source_stamps_cache={x['trigger_id']:(x['sync_ns'],raw['meta'].get(exp_key))
                                             for x,raw in zip(ref_timeline,_index(root,reference))
                                             if x['trigger_id'] is not None}
                    source_stamps=source_stamps_cache
                for stream in role['streams']:
                    path=directory/(stream+'.jsonl');path.parent.mkdir(parents=True,exist_ok=True)
                    paths[stream]=path.relative_to(root).as_posix();unmapped[stream]=0
                    mem=[]
                    with path.open('w',encoding='utf-8',buffering=262144) as output:
                        for row in _index(root,stream):
                            derived=counter.update(row['seq'],row['meta']['driver_ts_ns']) if counter is not None else None
                            trigger=(derived['trigger_id'] if derived is not None else row['trigger_id'])
                            if role['kind']=='trigger' and not model['ready']:
                                trigger=None  # No anchor: do not invent a pulse ID from saved order.
                            stamp=(self._trigger_stamp(role,*source_stamps.get(trigger,(None,None)),row)
                                   if role['kind']=='trigger' and trigger is not None
                                   else (None if role['kind']=='trigger' else self._host_stamp(role,row)))
                            unmapped[stream]+=int(stamp is None)
                            entry={'index':row['index'],'sync_ns':stamp,'model':0,'trigger_id':trigger}
                            mem.append(entry)
                            output.write(json.dumps(entry,separators=(',',':'))+'\n')
                    timelines_mem[stream]=mem
                continue
            def anchors():
                for row,_stream,device_us in _observations(root,role['streams']):
                    value = self._anchor(role,row,device_us)
                    if value is not None:
                        yield value
            exposure = role['kind'] == 'exposure'
            fitted = list(_segments(anchors(), self.window_ns, self.tolerance_ns, exposure=exposure))
            models[name] = fitted
            if not fitted or not all(m['ready'] for m in fitted):
                errors.append(f'{name}: clock anchors insufficient or residual exceeds tolerance')
            # Select an exposure segment by device time so late receipts near
            # a segment seam cannot put an earlier exposure into the next fit.
            by_device = exposure and all(a['device_origin_us'] < b['device_origin_us']
                                         for a, b in zip(fitted, fitted[1:]))
            key = 'device_origin_us' if by_device else 'host_start_ns'
            starts = [m.get(key, 0) for m in fitted]
            handles = {}
            try:
                for stream in role['streams']:
                    path = directory/(stream+'.jsonl')
                    path.parent.mkdir(parents=True,exist_ok=True)
                    paths[stream] = path.relative_to(root).as_posix()
                    handles[stream] = path.open('w',encoding='utf-8',buffering=262144)
                    unmapped[stream] = 0
                    timelines_mem[stream] = []
                for row,stream_name,device_us in _observations(root,role['streams']):
                    sample_us = self._sample_us(role,row,device_us)
                    if by_device:
                        selection = sample_us if sample_us is not None else device_us
                    else:
                        selection = self._exposure_host_ns(role,row) if exposure else row['host_ns']
                    i = max(0, bisect_right(starts, selection) - 1) if selection is not None else 0
                    model = fitted[i] if fitted else {'ready':False}
                    user_offset_ns = round(role.get('user_offset_ms',0)*1e6)
                    value = {'index':row['index'],'sync_ns':(project(model,sample_us)+user_offset_ns) if model['ready'] and sample_us is not None else None,
                             'model':i,'trigger_id':row['trigger_id']}
                    unmapped[stream_name] += int(value['sync_ns'] is None)
                    timelines_mem[stream_name].append(value)
                    handles[stream_name].write(json.dumps(value,separators=(',',':'))+'\n')
            finally:
                for handle in handles.values():handle.close()
        report = {'status':'ready' if not errors else 'incomplete','errors':errors,
                  'applied':not errors,'raw_timestamps_preserved':True,
                  'clock':'host_monotonic_sample_ns','calibration':self.calibration,
                  'window_s':self.window_ns/1e9,'models':models,'timelines':paths,'unmapped_packets':unmapped,
                  'meaning':'Software estimates of sample/exposure time; mechanical contact delay is not calibrated.'}
        if self.source:
            report.update(self._pair(root,paths,timelines_mem=timelines_mem))
        atomic_json(directory/'models.json',report)
        report['models_path'] = 'sync/models.json'
        return report

    def _pair(self, root, paths, *, timelines_mem=None):
        def timeline(stream, include_untimed=False):
            if timelines_mem is not None and stream in timelines_mem:
                for row in timelines_mem[stream]:
                    if include_untimed or row['sync_ns'] is not None:
                        yield row
                return
            with (root/paths[stream]).open(encoding='utf-8',buffering=262144) as handle:
                for line in handle:
                    row=json.loads(line)
                    if include_untimed or row['sync_ns'] is not None:
                        yield row
        streams = list(self.history)
        wired = {s:self.roles[self.owners[s]]['kind']=='trigger' for s in streams}
        cursors = {s:iter(timeline(s,include_untimed=wired[s])) for s in streams}
        before = dict.fromkeys(streams)
        after = {s:next(cursors[s],None) for s in streams}
        source_stream = self.roles[self.source]['streams'][0]
        matched = dict.fromkeys(streams,0)
        deltas = {stream:{'count':0,'sum_abs_ns':0,'max_abs_ns':0,'min_ns':None,'max_ns':None}
                  for stream in streams}
        frames = timed_frames = 0
        with (root/'sync/frames.jsonl').open('w',encoding='utf-8',buffering=262144) as output:
            for camera in timeline(source_stream,include_untimed=True):
                result = {'camera_stream':source_stream,'camera_index':camera['index'],
                          'trigger_id':camera['trigger_id'],'sync_ns':camera['sync_ns'],'samples':{}}
                for stream in streams:
                    best = None
                    if wired[stream] and camera['trigger_id'] is not None:
                        while after[stream] is not None and (after[stream]['trigger_id'] is None or after[stream]['trigger_id'] < camera['trigger_id']):
                            after[stream] = next(cursors[stream],None)
                        if after[stream] is not None and after[stream]['trigger_id']==camera['trigger_id']:
                            best = after[stream]
                    elif not wired[stream] and camera['sync_ns'] is not None:
                        while after[stream] is not None and after[stream]['sync_ns'] < camera['sync_ns']:
                            before[stream],after[stream] = after[stream],next(cursors[stream],None)
                        choices = [x for x in (before[stream],after[stream]) if x is not None]
                        best = min(choices,key=lambda x:abs(x['sync_ns']-camera['sync_ns'])) if choices else None
                    delta = (best['sync_ns']-camera['sync_ns']
                             if best is not None and best['sync_ns'] is not None and camera['sync_ns'] is not None else None)
                    valid = best is not None and (wired[stream] or abs(delta)<=self.pair_tolerance_ns)
                    result['samples'][stream] = {'index':best['index'],'delta_ns':delta} if valid else None
                    matched[stream] += int(valid)
                    if valid and delta is not None:
                        stats = deltas[stream]
                        stats['count'] += 1
                        stats['sum_abs_ns'] += abs(delta)
                        stats['max_abs_ns'] = max(stats['max_abs_ns'],abs(delta))
                        stats['min_ns'] = delta if stats['min_ns'] is None else min(stats['min_ns'],delta)
                        stats['max_ns'] = delta if stats['max_ns'] is None else max(stats['max_ns'],delta)
                output.write(json.dumps(result,separators=(',',':'))+'\n')
                frames += 1
                timed_frames += int(camera['sync_ns'] is not None)
        pairing_delta = {stream:{
            'paired_frames':matched[stream],'timed_pairs':stats['count'],
            'max_abs_ms':stats['max_abs_ns']/1e6 if stats['count'] else None,
            'mean_abs_ms':stats['sum_abs_ns']/stats['count']/1e6 if stats['count'] else None,
            'min_signed_ms':stats['min_ns']/1e6 if stats['count'] else None,
            'max_signed_ms':stats['max_ns']/1e6 if stats['count'] else None}
            for stream,stats in deltas.items()}
        return {'frames_path':'sync/frames.jsonl','frames':frames,'timed_frames':timed_frames,
                'matched_frames':matched,'pairing_delta_ms':pairing_delta,
                'pairing_methods':{s:'trigger_id' if wired[s] else 'nearest_estimated_timestamp' for s in streams},
                'pairing_delta_basis':'differences of estimated sync_ns; not measured exposure error',
                'pairing_method':'trigger identity for wired streams; nearest timestamp for free-running streams',
                'pair_tolerance_ms':self.pair_tolerance_ns/1e6}
