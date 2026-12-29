"""Real-time sliding-window lower-convex-hull clock synchronizer.

Maps a monotonic device hardware tick counter (e.g., 32-bit microsecond
timestamps on Stouch gloves and fingertips) onto host ``CLOCK_MONOTONIC``
nanoseconds while filtering USB/serial arrival spikes along the minimum-latency
lower envelope (Andrew's monotone chain), matching ``vendor/libuvc``'s C hull
implementation with wrap-around and wider RC-oscillator drift tracking.
"""
from __future__ import annotations

from collections import deque
from typing import Any


class LowerHullClock:
    """Real-time lower-convex-hull device-to-host clock filter."""

    def __init__(
        self,
        *,
        nominal_ns_per_tick: float = 1000.0,
        bits: int = 32,
        window_len: int = 512,
        warmup_s: float = 3.0,
        min_hull_samples: int = 16,
        max_slope_dev: float = 0.03,
        max_slew_ns_per_frame: int = 200_000,
        snap_threshold_ns: int = 500_000_000,
        min_step_ns: int = 1_000,
        max_step_s: float = 10.0,
    ) -> None:
        if nominal_ns_per_tick <= 0:
            raise ValueError("nominal_ns_per_tick must be positive")
        if bits <= 1:
            raise ValueError("bits must be > 1")
        if window_len < 4:
            raise ValueError("window_len must be >= 4")
        self.nominal_ns_per_tick = float(nominal_ns_per_tick)
        self.bits = int(bits)
        self._modulus = 1 << self.bits
        self._mask = self._modulus - 1
        self._half_mod = self._modulus >> 1
        self.window_len = int(window_len)
        self.warmup_ticks = max(1, round((float(warmup_s) * 1e9) / self.nominal_ns_per_tick))
        self.min_edge_dx = max(1.0, (0.5 * 1e9) / self.nominal_ns_per_tick)
        self.min_hull_samples = int(min_hull_samples)
        self.max_slope_dev = float(max_slope_dev)
        self.max_slew_ns_per_frame = int(max_slew_ns_per_frame)
        self.snap_threshold_ns = int(snap_threshold_ns)
        self.min_step_ns = int(min_step_ns)
        self.max_step_ticks = max(1, round((float(max_step_s) * 1e9) / self.nominal_ns_per_tick))

        self.initialized = False
        self.has_slope = False
        self.last_raw_ts = 0
        self.unwrapped_ts = 0
        self.typical_d_ts = 0
        self.host_origin_ns = 0
        self.ns_per_tick = self.nominal_ns_per_tick
        self.last_out_ns = 0
        self.ring: deque[tuple[int, int]] = deque(maxlen=self.window_len)

        self.samples = 0
        self.glitch_count = 0
        self.resets = 0
        self.max_correction_ns = 0

    def _reanchor(self, raw_masked: int, raw_host_ns: int, out_ns: int) -> None:
        self.initialized = True
        self.has_slope = False
        self.last_raw_ts = raw_masked
        self.unwrapped_ts = 0
        self.typical_d_ts = 0
        self.host_origin_ns = raw_host_ns
        self.ns_per_tick = self.nominal_ns_per_tick
        self.ring.clear()
        self.ring.append((0, 0))
        self.last_out_ns = out_ns

    def _fit_lower_hull(self) -> tuple[float, float]:
        """Compute slope and lower-tangent intercept over the current window."""
        x0, y0 = self.ring[0]
        newest_x, _newest_y = self.ring[-1]
        x_span = newest_x - x0
        s_nom = self.nominal_ns_per_tick

        if x_span < self.warmup_ticks or len(self.ring) < self.min_hull_samples:
            slope = s_nom
            self.ns_per_tick = slope
            min_b_rel = min((py - y0) - slope * (px - x0) for px, py in self.ring)
            return slope, min_b_rel

        # Andrew's monotone chain lower hull in shifted coordinates (x - x0, y - y0).
        pts = [(px - x0, py - y0) for px, py in self.ring]
        hull: list[int] = []
        for idx, (x3, y3) in enumerate(pts):
            while len(hull) >= 2:
                x1, y1 = pts[hull[-2]]
                x2, y2 = pts[hull[-1]]
                if (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1) <= 0:
                    hull.pop()
                else:
                    break
            hull.append(idx)

        tol = self.max_slope_dev * s_nom
        sum_dx = 0.0
        sum_dy = 0.0
        best_dx = 0.0
        best_slope = s_nom
        for j in range(len(hull) - 1):
            x1, y1 = pts[hull[j]]
            x2, y2 = pts[hull[j + 1]]
            dx = float(x2 - x1)
            if dx <= 0.0:
                continue
            dy = float(y2 - y1)
            sj = dy / dx
            if abs(sj - s_nom) <= tol:
                if dx >= self.min_edge_dx:
                    sum_dx += dx
                    sum_dy += dy
                if dx > best_dx:
                    best_dx = dx
                    best_slope = sj

        target_slope = None
        if sum_dx > 0.0:
            target_slope = sum_dy / sum_dx
        elif best_dx > 0.0:
            target_slope = best_slope

        if target_slope is not None:
            if not self.has_slope:
                self.ns_per_tick = target_slope
                self.has_slope = True
            else:
                self.ns_per_tick = 0.2 * target_slope + 0.8 * self.ns_per_tick
        slope = self.ns_per_tick

        min_b_rel = min(pts[h][1] - slope * pts[h][0] for h in hull)
        return slope, min_b_rel

    def update(self, raw_device_ts: int, raw_host_ns: int) -> int:
        """Feed one observation ``(raw_device_ts, raw_host_ns)`` and return filtered host_ns."""
        raw_masked = int(raw_device_ts) & self._mask
        host_ns = int(raw_host_ns)
        self.samples += 1

        if not self.initialized:
            self._reanchor(raw_masked, host_ns, host_ns)
            return host_ns

        d_ts = (raw_masked - self.last_raw_ts) & self._mask
        if d_ts == 0:
            self.glitch_count += 1
            out_ns = self.last_out_ns + self.min_step_ns
            self.last_out_ns = out_ns
            self.max_correction_ns = max(self.max_correction_ns, abs(out_ns - host_ns))
            return out_ns

        if d_ts >= self._half_mod or d_ts > self.max_step_ticks:
            self.resets += 1
            out_ns = host_ns if host_ns > self.last_out_ns else self.last_out_ns + self.min_step_ns
            self._reanchor(raw_masked, host_ns, out_ns)
            self.max_correction_ns = max(self.max_correction_ns, abs(out_ns - host_ns))
            return out_ns

        if self.typical_d_ts == 0:
            self.typical_d_ts = d_ts
        elif d_ts <= (self.typical_d_ts * 3) // 2:
            self.typical_d_ts = (self.typical_d_ts * 7 + d_ts) // 8

        self.unwrapped_ts += d_ts
        self.last_raw_ts = raw_masked
        self.ring.append((self.unwrapped_ts, host_ns - self.host_origin_ns))

        x0, y0 = self.ring[0]
        newest_x, _newest_y = self.ring[-1]
        slope, min_b_rel = self._fit_lower_hull()

        cand_rel_ns = y0 + round(slope * (newest_x - x0) + min_b_rel)
        cand_abs_ns = self.host_origin_ns + cand_rel_ns
        pred_abs_ns = self.last_out_ns + round(slope * d_ts)
        err_ns = cand_abs_ns - pred_abs_ns

        if abs(err_ns) > self.snap_threshold_ns:
            out_ns = cand_abs_ns
        else:
            if err_ns > self.max_slew_ns_per_frame:
                err_ns = self.max_slew_ns_per_frame
            elif err_ns < -self.max_slew_ns_per_frame:
                err_ns = -self.max_slew_ns_per_frame
            out_ns = pred_abs_ns + err_ns

        if out_ns <= self.last_out_ns:
            out_ns = self.last_out_ns + self.min_step_ns

        self.last_out_ns = out_ns
        self.max_correction_ns = max(self.max_correction_ns, abs(out_ns - host_ns))
        return out_ns

    def stats(self) -> dict[str, Any]:
        return {
            "algorithm": "lower_convex_hull",
            "samples": self.samples,
            "slope_ns_per_us": round(self.ns_per_tick, 6),
            "drift_ppm": round((self.ns_per_tick / self.nominal_ns_per_tick - 1.0) * 1e6, 2),
            "slope_locked": self.has_slope,
            "max_correction_us": round(self.max_correction_ns / 1000.0, 2),
            "glitches": self.glitch_count,
            "resets": self.resets,
        }
