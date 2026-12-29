"""The host monotonic timestamp domain used by packets and ping requests.

Python 3.10 on Windows uses 15.625 ms GetTickCount64 for monotonic_ns.
QPC (perf_counter_ns) supplies the required resolution. On Linux, prefer
CLOCK_MONOTONIC_RAW so NTP / systemd-timesyncd frequency slewing (adjtimex)
cannot distort capture timestamps or bend clock fits; recent OS
CLOCK_MONOTONIC timestamps from V4L2 / libuvc / serial_reader are projected
into CLOCK_MONOTONIC_RAW via a bracketed offset sample.
"""
import sys
import threading
import time

_BRACKET_MAX_SPAN_NS = 50_000
_OFFSET_REFRESH_NS = 10_000_000
# Allow tracking extreme NTP slews (up to 3000 ppm) while rejecting transient
# preemption spikes and keeping each 10 ms step <= 30 us (far below 1 kHz / 30 Hz intervals).
_MAX_OFFSET_SLEW_RATIO = 0.003

_offset_lock = threading.Lock()
_cached_offset_ns: int | None = None
_cached_raw_ns: int = 0
_cached_fns: tuple | None = None


def _use_monotonic_raw() -> bool:
    return sys.platform != 'win32' and hasattr(time, 'CLOCK_MONOTONIC_RAW')


def reset_clock_offset_cache() -> None:
    global _cached_offset_ns, _cached_raw_ns, _cached_fns
    with _offset_lock:
        _cached_offset_ns = None
        _cached_raw_ns = 0
        _cached_fns = None


def host_time_ns() -> int:
    if sys.platform == 'win32':
        return time.perf_counter_ns()
    if hasattr(time, 'CLOCK_MONOTONIC_RAW'):
        return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
    return time.monotonic_ns()


def host_time() -> float:
    if sys.platform == 'win32':
        return time.perf_counter()
    if hasattr(time, 'CLOCK_MONOTONIC_RAW'):
        return time.clock_gettime(time.CLOCK_MONOTONIC_RAW)
    return time.monotonic()


def _sample_bracket() -> tuple[int, int, int]:
    raw_clk = time.CLOCK_MONOTONIC_RAW
    best_span = None
    best_raw = best_mono = 0
    for _ in range(3):
        raw_a = time.clock_gettime_ns(raw_clk)
        mono = time.monotonic_ns()
        raw_b = time.clock_gettime_ns(raw_clk)
        span = raw_b - raw_a
        if best_span is None or span < best_span:
            best_span = span
            best_raw = (raw_a + raw_b) // 2
            best_mono = mono
        if 0 <= span <= _BRACKET_MAX_SPAN_NS:
            break
    return best_raw, best_raw - best_mono, best_span if best_span is not None else 0


def host_now_and_mono_offset_ns() -> tuple[int, int]:
    """Return ``(host_now_ns, host_minus_os_monotonic_ns)`` using a smoothed offset.

    On Linux with ``CLOCK_MONOTONIC_RAW``, refreshes the ``raw - mono`` offset
    periodically from a tight ``raw -> mono -> raw`` bracket (rejecting
    preempted samples and rate-limiting steps) so recent ``CLOCK_MONOTONIC``
    driver timestamps (V4L2, libuvc, serial_reader) map into
    ``CLOCK_MONOTONIC_RAW`` without per-frame bracket jitter reversing
    consecutive timestamps.
    """
    global _cached_offset_ns, _cached_raw_ns, _cached_fns
    if not _use_monotonic_raw():
        return host_time_ns(), 0
    fns = (time.clock_gettime_ns, time.monotonic_ns)
    raw_now = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
    with _offset_lock:
        if (_cached_offset_ns is not None and _cached_fns == fns
                and 0 <= raw_now - _cached_raw_ns < _OFFSET_REFRESH_NS):
            return raw_now, _cached_offset_ns
    sampled_raw, sampled_offset, span = _sample_bracket()
    with _offset_lock:
        if _cached_offset_ns is None or _cached_fns != fns or sampled_raw < _cached_raw_ns:
            _cached_offset_ns = sampled_offset
            _cached_raw_ns = sampled_raw
            _cached_fns = fns
            return sampled_raw, sampled_offset
        if span <= _BRACKET_MAX_SPAN_NS:
            dt_ns = sampled_raw - _cached_raw_ns
            max_step = max(1_000, int(dt_ns * _MAX_OFFSET_SLEW_RATIO))
            delta = sampled_offset - _cached_offset_ns
            if delta > max_step:
                delta = max_step
            elif delta < -max_step:
                delta = -max_step
            _cached_offset_ns += delta
            _cached_raw_ns = sampled_raw
        return sampled_raw, _cached_offset_ns


def monotonic_to_host_ns(mono_ns: int, *, offset_ns: int | None = None) -> int:
    """Translate a recent OS ``CLOCK_MONOTONIC`` timestamp into ``host_time_ns()``."""
    if mono_ns <= 0 or not _use_monotonic_raw():
        return mono_ns
    if offset_ns is None:
        _, offset_ns = host_now_and_mono_offset_ns()
    return mono_ns + offset_ns
