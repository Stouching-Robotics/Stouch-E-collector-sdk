"""Tests for real-time LowerHullClock (glove & fingertip) and unified H618 DECXIN libuvc path."""
from __future__ import annotations

import csv
import json
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest

import pyarrow.parquet as pq

from collector.core.lower_hull import LowerHullClock
from collector.core.packet import Packet
from collector.devices.fingertip import protocol as F
from collector.devices.glove import protocol as G
from collector.platforms import camera
from collector.platforms.board import detect_board
from collector.platforms.board.models.h618 import H618Adapter
from collector.platforms.board.models.h618.decxin import H618DecxinCapture, find_sunxi_decxin
from collector.platforms.board.models.rv1126b.decxin import DecxinHybridCapture
from collector.storage.config import ReferenceConfig, TimeCompensation
from collector.storage.hand_worker import HandProcess
from collector.storage.hands import HandWriter


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


class TestLowerHullClock(unittest.TestCase):
    def test_glove_32ms_serial_stall_jitter_removed_in_realtime(self) -> None:
        """Reproduce the 053 glove scenario: 16.678 ms hardware period + 32.56 ms stall / 4.31 ms catch-up."""
        with TemporaryDirectory() as td:
            root = Path(td)
            cfg = ReferenceConfig(enabled=True, video=False, row_group_rows=64)
            comp = TimeCompensation(100.0)
            writer = HandWriter(
                root / "hand_1",
                "glove",
                "left",
                {"firmware": "2.0.6", "serial": "GLV-053"},
                cfg,
                comp,
                lambda pkt: pkt.meta["host_wall_ns"],
                diagnostics_root=root / "audit",
            )

            period_us = 16_678
            base_mono_ns = 500_000_000_000
            base_wall_ns = 1_796_000_000_000_000_000
            dev_ts = 10_000_000

            # Inject stalls: +15.882 ms at row 260 (creates ~32.56 ms gap followed by ~4.31 ms catch-up),
            # plus multiple +9..10 ms stalls mimicking real Linux USB CDC-ACM read scheduling.
            stall_us_by_frame = {120: 9_000, 185: 9_500, 260: 15_882, 310: 9_800}

            for i in range(360):
                t_dev = dev_ts + i * period_us
                delay_ns = stall_us_by_frame.get(i, 0) * 1000
                mono_ns = base_mono_ns + i * period_us * 1000 + delay_ns
                wall_ns = base_wall_ns + i * period_us * 1000 + delay_ns

                p_raw = G.make_frame(G.TYPE_PRESSURE, i * 2, t_dev - 1, G.pack_pressure([100] * 256), version=(2, 0, 6))
                i_raw = G.make_frame(
                    G.TYPE_IMU,
                    i * 2 + 1,
                    t_dev,
                    b"\xff\xff" + struct.pack("<64h", *([16384, 0, 0, 0] * 16)),
                    version=(2, 0, 6),
                )
                writer.wire(p_raw + i_raw, wall_ns, mono_ns)
                writer.packet(Packet("left/pressure", i * 2, mono_ns, p_raw, "stouch_g_frame", device_ts=t_dev - 1))
                writer.packet(
                    Packet(
                        "left/imu",
                        i * 2 + 1,
                        mono_ns,
                        i_raw,
                        "stouch_g_frame",
                        device_ts=t_dev,
                        meta={"host_wall_ns": wall_ns},
                    )
                )

            meta = writer.close()
            raw_rows = _read_csv(root / "audit/raw_host_time.csv")
            fit_rows = _read_csv(root / "hand_1/host_time.csv")
            self.assertEqual(len(raw_rows), 360)
            self.assertEqual(len(fit_rows), 360)

            raw_deltas_ms = [
                (int(raw_rows[k]["host_us"]) - int(raw_rows[k - 1]["host_us"])) / 1000.0
                for k in range(1, len(raw_rows))
            ]
            fit_deltas_ms = [
                (int(fit_rows[k]["host_us"]) - int(fit_rows[k - 1]["host_us"])) / 1000.0
                for k in range(1, len(fit_rows))
            ]

            # Raw receipts genuinely contain the ~32.56 ms gap and ~0.8 ms catch-up
            self.assertGreater(max(raw_deltas_ms), 32.0)
            self.assertLess(min(raw_deltas_ms), 5.0)

            # Fitted host_time.csv stays strictly monotonic and eliminates the 32.56 ms hole completely!
            self.assertTrue(all(d > 0.0 for d in fit_deltas_ms))
            self.assertTrue(
                all(abs(d - 16.678) < 0.25 for d in fit_deltas_ms),
                f"unexpected fitted delta range: min={min(fit_deltas_ms):.3f}, max={max(fit_deltas_ms):.3f}",
            )
            source = meta["timing"]["host_clock"]["source"]
            self.assertEqual(source, "host_time.bin, CLOCK_REALTIME read receipts + 100000 us; no fitting")
            self.assertGreater(meta["timing"]["host_clock"]["lower_hull"]["max_correction_us"], 15_000.0)

    def test_glove_1p5pct_rc_oscillator_drift_tracked(self) -> None:
        """Gloves use an internal RC oscillator (1-2% drift); hull tracks slope within +/-500 ppm."""
        hull = LowerHullClock(nominal_ns_per_tick=1000.0, bits=32, window_len=512, warmup_s=3.0, max_slope_dev=0.03)
        # Device microsecond clock runs ~1.5% faster than true monotonic time -> 985 ns per device_us.
        true_slope = 985.0
        base_host = 10_000_000_000
        dev_ts = 1_000_000
        residuals_us: list[float] = []

        for i in range(1200):  # 20 seconds @ 60 Hz
            t_dev = dev_ts + i * 16_678
            true_ns = base_host + round(i * 16_678 * true_slope)
            # Positive-only asymmetric serial queueing jitter up to 14 ms
            jitter_ns = ((i * 7919) % 15) * 1_000_000 if (i % 11 != 0) else 0
            out_ns = hull.update(t_dev, true_ns + jitter_ns)
            if i >= 300:
                residuals_us.append(abs(out_ns - true_ns) / 1000.0)

        st = hull.stats()
        self.assertTrue(st["slope_locked"])
        self.assertAlmostEqual(st["slope_ns_per_us"], true_slope, delta=0.6)
        self.assertLess(max(residuals_us), 600.0, f"max drift residual too large: {max(residuals_us):.1f} us")

    def test_32bit_wraparound_monotonic(self) -> None:
        """32-bit device_timestamp_us wrap at 71.6 min produces zero discontinuity."""
        hull = LowerHullClock(nominal_ns_per_tick=1000.0, bits=32)
        start_ts = (1 << 32) - 80_000
        base_ns = 100_000_000_000
        outs = []
        for i in range(40):
            ts = (start_ts + i * 16_678) & 0xFFFFFFFF
            outs.append(hull.update(ts, base_ns + i * 16_678_000))
        diffs = [b - a for a, b in zip(outs, outs[1:])]
        self.assertTrue(all(d == 16_678_000 for d in diffs), f"wraparound broke step: {diffs}")

    def test_fingertip_isolated_hand_worker_applies_lower_hull(self) -> None:
        """120 Hz fingertip via HandProcess (isolate_writers=True) outputs de-jittered host_time.csv."""
        with TemporaryDirectory() as td:
            root = Path(td)
            cfg = ReferenceConfig(enabled=True, video=False, row_group_rows=32, isolate_writers=True)
            hp = HandProcess(
                root / "finger_1",
                "fingertip",
                "left",
                {"firmware": "0.2.171", "serial": "FT-LEFT"},
                cfg,
                TimeCompensation(0.0),
                lambda p: p.meta["host_wall_ns"],
                nominal_hz=30.0,
            )
            hp.prepare()
            try:
                payload_330 = F.pack_u16le([700] * 160 + [3900, 3500, 3100, 2700, 2300])
                base_mono = 200_000_000_000
                base_wall = 1_796_100_000_000_000_000
                base_ts = 5_000_000
                for i in range(60):  # 120 Hz fingertip packets (every 8333 us)
                    ts_i = base_ts + i * 8_333
                    stall_ns = 18_000_000 if i == 30 else 0
                    mono = base_mono + i * 8_333_000 + stall_ns
                    wall = base_wall + i * 8_333_000 + stall_ns
                    raw_p = F.make_frame(F.TYPE_PRESSURE, (i * 2) & 0xFFFF, ts_i, payload_330, version=(0, 2, 171))
                    raw_i = F.make_frame(
                        F.TYPE_IMU,
                        (i * 2 + 1) & 0xFFFF,
                        ts_i,
                        struct.pack("<Hhhhh", 1, 16384, 0, 0, 0),
                        version=(0, 2, 171),
                    )
                    hp.wire(raw_p + raw_i, wall, mono)
                    hp.packet(Packet("finger_left/pressure", i * 2, mono, raw_p, "fingertip_v17",
                                     meta={"host_wall_ns": wall}))
                    hp.packet(Packet("finger_left/imu", i * 2 + 1, mono, raw_i, "fingertip_v17",
                                     meta={"host_wall_ns": wall}))
                meta = hp.close(15.0)
            except Exception:
                hp.abort()
                raise

            self.assertEqual(meta["row_count"], 60)
            self.assertEqual(pq.ParquetFile(root / "finger_1/data.parquet").metadata.num_rows, 60)
            fit_rows = _read_csv(root / "finger_1/host_time.csv")
            deltas_ms = [
                (int(fit_rows[k]["host_us"]) - int(fit_rows[k - 1]["host_us"])) / 1000.0
                for k in range(1, len(fit_rows))
            ]
            # The 18 ms serial spike at sample 30 must be filtered out (~8.333 ms nominal)!
            self.assertLess(max(deltas_ms), 9.0, f"18 ms stall leaked through: max={max(deltas_ms):.3f}")
            self.assertGreater(min(deltas_ms), 7.8, f"catch-up dip leaked through: min={min(deltas_ms):.3f}")
            self.assertEqual(meta["timing"]["host_clock"]["source"],
                             "host_time.bin, CLOCK_REALTIME read receipts; no fitting")
            self.assertGreater(meta["timing"]["host_clock"]["lower_hull"]["max_correction_us"], 15_000.0)


class TestH618UnifiedDecxinLibuvc(unittest.TestCase):
    def test_h618_defaults_to_rv1126b_hybrid_with_sunxi_finder_and_nori_fallback(self) -> None:
        import os

        h618 = detect_board(system="linux", arch="aarch64", compatible=("allwinner,sun50i-h618",))
        self.assertIsInstance(h618, H618Adapter)

        old_board = os.environ.get("COLLECTOR_BOARD")
        old_backend = os.environ.get("COLLECTOR_DECXIN_BACKEND")
        old_plat = sys.platform
        try:
            sys.platform = "linux"
            os.environ["COLLECTOR_BOARD"] = "h618"
            os.environ.pop("COLLECTOR_DECXIN_BACKEND", None)

            self.assertEqual(camera.decxin_backend("auto"), "nori_control_libuvc")
            cap = camera.decxin_capture(
                name="hand_rgb1",
                device="/dev/video1",
                width=1280,
                height=960,
                mode_fps=30.0,
                sync_mode="software",
                exposure_us=5000,
            )
            self.assertIsInstance(cap, DecxinHybridCapture)
            self.assertIs(cap._device_finder, find_sunxi_decxin)

            # Test Sunxi bus_info matching via find_sunxi_decxin
            class _FakeSunxiSdk:
                device_count = 1
                def devices(self):
                    return [{"sdk_id": 7, "vid": 0x1BCF, "pid": 0x2D4F, "location": "usb-sunxi-ehci-1.1"}]
                def find(self, loc):
                    raise AssertionError("sdk.find should not be called directly when device_finder=find_sunxi_decxin")

            matched = cap._device_finder(_FakeSunxiSdk(), "usb-5310000.ehci2-controller-1.1")
            self.assertEqual(matched["sdk_id"], 7)

            # Emergency fallback to H618DecxinCapture via env or explicit backend='nori'
            cap_nori = camera.decxin_capture(
                name="hand_rgb1",
                device="/dev/video1",
                width=1280,
                height=960,
                mode_fps=30.0,
                sync_mode="software",
                exposure_us=5000,
                backend="nori",
            )
            self.assertIsInstance(cap_nori, H618DecxinCapture)

            os.environ["COLLECTOR_DECXIN_BACKEND"] = "nori"
            self.assertEqual(camera.decxin_backend("auto"), "nori")
            cap_env_nori = camera.decxin_capture(
                name="hand_rgb1",
                device="/dev/video1",
                width=1280,
                height=960,
                mode_fps=30.0,
                sync_mode="software",
                exposure_us=5000,
            )
            self.assertIsInstance(cap_env_nori, H618DecxinCapture)
        finally:
            sys.platform = old_plat
            if old_board is None:
                os.environ.pop("COLLECTOR_BOARD", None)
            else:
                os.environ["COLLECTOR_BOARD"] = old_board
            if old_backend is None:
                os.environ.pop("COLLECTOR_DECXIN_BACKEND", None)
            else:
                os.environ["COLLECTOR_DECXIN_BACKEND"] = old_backend


if __name__ == "__main__":
    unittest.main()
