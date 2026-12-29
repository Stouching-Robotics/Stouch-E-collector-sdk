#!/usr/bin/env python3
"""Diagnostic tool: capture 30fps H.264 via Linux V4L2 ioctl and parse YCTC SEI gpio_trigger.

Examples:
    python3 collector/tools/diag_v4l2_trigger.py /dev/video0
    python3 collector/tools/diag_v4l2_trigger.py /dev/video0 --frames 60
    python3 collector/tools/diag_v4l2_trigger.py /dev/video0 --seconds 5 --mode internal
"""
from __future__ import annotations

import argparse
from pathlib import Path
import signal
import sys
import time

# Allow running directly without setting PYTHONPATH.
_SDK_ROOT = Path(__file__).resolve().parents[1]
if str(_SDK_ROOT) not in sys.path:
    sys.path.insert(0, str(_SDK_ROOT))

from collector.devices.ego_yctc.sei import (
    SENSOR_FLAG_EXPOSURE_TIME_VALID,
    SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID,
    has_idr,
    parse_annex_b,
)
from collector.devices.ego_yctc.v4l2 import BUF_ERROR, V4l2H264Capture


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="用 Linux V4L2 ioctl 以 30fps 取流并实时解析每帧 SEI 中的 gpio_trigger。"
    )
    parser.add_argument("device", help="V4L2 视频设备节点，例如 /dev/video0")
    parser.add_argument("--width", type=int, default=3200, help="宽度（默认 3200）")
    parser.add_argument("--height", type=int, default=1200, help="高度（默认 1200）")
    parser.add_argument("--fps", type=int, default=30, help="帧率（默认 30）")
    parser.add_argument("--buffers", type=int, default=32, help="V4L2 MMAP 缓冲数（默认 32）")
    parser.add_argument("--frames", type=int, default=90, help="最多抓取帧数，0 表示不限（默认 90）")
    parser.add_argument("--seconds", type=float, default=0.0, help="最多抓取秒数，0 表示不限（默认 0）")
    parser.add_argument("--timeout", type=float, default=2.0, help="单帧等待超时秒数（默认 2.0）")
    parser.add_argument(
        "--mode",
        choices=("internal", "external", "keep"),
        default="internal",
        help="起流前触发模式：internal=自动切内触发并在结束后恢复 external（默认），external=切外触发，keep=不修改",
    )
    parser.add_argument(
        "--settle",
        type=float,
        default=1.3,
        help="切换内触发后等待稳定秒数（默认 1.3s，与采集流程一致）",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    stop_flag = False

    def _handle_sigint(_signum, _frame):
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, _handle_sigint)

    cap = V4l2H264Capture(
        args.device, args.width, args.height, args.fps, buffer_count=args.buffers
    )
    caps = cap.prepare()
    print(
        f"[V4L2] device={caps['device']} card={caps['card']!r} bus={caps['bus_info']!r} "
        f"fmt={caps['width']}x{caps['height']}@{caps['fps']}fps H264 buffers={caps['buffer_count']}"
    )

    from collector.devices.ego_yctc.control import YctcControl
    from collector.devices.ego_yctc.device import DEFAULT_XU_TOOL

    control = YctcControl(args.device, DEFAULT_XU_TOOL)
    camera_serial = "未知"
    camera_crc = None
    try:
        cal = control.read_calibration()
        camera_serial = cal.identity.get("serial") or "未知"
        camera_crc = cal.descriptor.get("payload_crc32")
        cal_bytes = cal.identity.get("calibration_bytes")
        print(f"[ID]   serial={camera_serial} crc32={camera_crc} calib_bytes={cal_bytes}")
    except Exception as exc:
        print(f"[ID]   读取相机标定序列号失败：{exc}")

    count = 0
    bad_buffers = 0
    invalid_sei = 0
    lr_mismatch = 0
    jumps: list[tuple[int, int, int]] = []
    idr_indices: list[int] = []
    first_trig = last_trig = None
    first_seq = last_seq = None
    prev_host_ns = prev_drv_ns = None
    first_host_ns = last_host_ns = None

    try:
        if args.mode != "keep":
            res = control.set_output_mode(args.mode)
            print(f"[XU]   set_output_mode({args.mode}) -> mode={res.get('mode_name', res.get('mode'))}")
            if args.mode == "internal" and args.settle > 0:
                time.sleep(args.settle)

        print(
            f"{'idx':>4} {'seq':>5} {'type':>4} {'bytes':>7} {'L_trig':>7} {'R_trig':>7} "
            f"{'dP':>4} {'flags':>7} {'exp_us(L/R)':>13} {'dt_host':>8} {'dt_drv':>8}  note"
        )

        cap.start()
        t_start = time.monotonic()
        while not stop_flag:
            if args.frames > 0 and count >= args.frames:
                break
            if args.seconds > 0 and (time.monotonic() - t_start) >= args.seconds:
                break
            raw = cap.read(args.timeout)
            if raw is None:
                print(f"[WARN] {args.timeout:g}s 内未收到新帧（若设备处于 external 模式需外部脉冲）")
                continue

            if first_seq is None:
                first_seq = raw.sequence
            last_seq = raw.sequence

            dt_host = (
                f"{(raw.received_monotonic_ns - prev_host_ns) / 1e6:6.2f}ms"
                if prev_host_ns is not None
                else "     -"
            )
            dt_drv = (
                f"{(raw.driver_timestamp_ns - prev_drv_ns) / 1e6:6.2f}ms"
                if prev_drv_ns is not None
                else "     -"
            )
            prev_host_ns = raw.received_monotonic_ns
            prev_drv_ns = raw.driver_timestamp_ns
            if first_host_ns is None:
                first_host_ns = raw.received_monotonic_ns
            last_host_ns = raw.received_monotonic_ns

            if not raw.payload:
                bad_buffers += 1
                print(
                    f"{count:4d} {raw.sequence:5d} {'BAD':>4} {0:7d} {'-':>7} {'-':>7} "
                    f"{'-':>4} 0x{raw.flags:05x} {'-':>13} {dt_host:>8} {dt_drv:>8}  "
                    f"V4L2_BUF_FLAG_ERROR={bool(raw.flags & BUF_ERROR)}"
                )
                count += 1
                continue

            is_key = has_idr(raw.payload)
            if is_key:
                idr_indices.append(count)
            ftype = "IDR" if is_key else "P"
            records = parse_annex_b(raw.payload)
            notes: list[str] = []
            l_str = r_str = dp_str = "-"
            exp_str = "-"

            if len(records) != 1:
                invalid_sei += 1
                notes.append(f"sei_count={len(records)}")
            else:
                sei = records[0]
                l_ok = bool(sei.left_valid_flags & SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID)
                r_ok = bool(sei.right_valid_flags & SENSOR_FLAG_GPIO_TRIGGER_INDEX_VALID)
                l_val = sei.left_gpio_trigger_index if l_ok else None
                r_val = sei.right_gpio_trigger_index if r_ok else None
                l_str = str(l_val) if l_val is not None else f"inv({sei.left_gpio_trigger_index})"
                r_str = str(r_val) if r_val is not None else f"inv({sei.right_gpio_trigger_index})"
                if not l_ok or not r_ok:
                    invalid_sei += 1
                    notes.append(f"valid_flags=0x{sei.left_valid_flags:02x}/0x{sei.right_valid_flags:02x}")
                if l_val is not None and r_val is not None and l_val != r_val:
                    lr_mismatch += 1
                    notes.append("L!=R")
                if l_val is not None:
                    if first_trig is None:
                        first_trig = l_val
                    if last_trig is not None:
                        dp = l_val - last_trig
                        dp_str = f"{dp:+d}"
                        if dp != 1:
                            jumps.append((count, last_trig, l_val))
                            notes.append(f"JUMP({last_trig}->{l_val})")
                    last_trig = l_val
                if (
                    sei.left_valid_flags & SENSOR_FLAG_EXPOSURE_TIME_VALID
                    and sei.right_valid_flags & SENSOR_FLAG_EXPOSURE_TIME_VALID
                ):
                    exp_str = f"{sei.left_exposure_time_us}/{sei.right_exposure_time_us}"

            print(
                f"{count:4d} {raw.sequence:5d} {ftype:>4} {len(raw.payload):7d} "
                f"{l_str:>7} {r_str:>7} {dp_str:>4} 0x{raw.flags:05x} {exp_str:>13} "
                f"{dt_host:>8} {dt_drv:>8}  {' '.join(notes)}"
            )
            count += 1
    finally:
        cap.close()
        if control is not None and args.mode == "internal":
            try:
                control.set_output_mode("external")
            except Exception as exc:
                print(f"[WARN] 恢复 external 模式失败：{exc}", file=sys.stderr)

    print("\n--- 诊断汇总 ---")
    print(f"相机序列号: {camera_serial}" + (f"（crc32={camera_crc}）" if camera_crc is not None else ""))
    span_s = ((last_host_ns - first_host_ns) / 1e9) if (first_host_ns and last_host_ns and count > 1) else 0.0
    fps_str = f"{(count - 1) / span_s:.2f} fps" if span_s > 0 else "N/A"
    print(f"总帧数: {count}（坏缓冲: {bad_buffers}，平均帧率: {fps_str}）")
    print(f"V4L2 sequence 范围: {first_seq} .. {last_seq}")
    print(f"gpio_trigger 范围:  P{first_trig} .. P{last_trig}" if first_trig is not None else "gpio_trigger: 无有效记录")
    print(f"关键帧 (IDR) 下标:  {idr_indices[:10]}" + (" ..." if len(idr_indices) > 10 else ""))
    print(f"SEI 异常: {invalid_sei}，左右触发号不一致: {lr_mismatch}，触发号跳变: {len(jumps)}")
    if jumps:
        print("跳变详情 (idx, prev_P, curr_P):", jumps[:10])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
