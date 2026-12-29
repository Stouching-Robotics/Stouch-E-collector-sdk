"""Isolated subprocess worker for UMI ESP32 serial state polling.

Runs in its own Python interpreter so main-process GIL contention (camera reads,
Qt preview decoding, disk serialization) cannot stall 60 Hz serial queries or
distort sample receipt timestamps.
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import time

from collector.platforms.clock import host_time_ns


def _write_json(payload: dict) -> None:
    sys.stdout.write(json.dumps(payload, separators=(',', ':')) + '\n')
    sys.stdout.flush()


def _control_loop(start_event: threading.Event, stop_event: threading.Event) -> None:
    try:
        for line in sys.stdin:
            cmd = line.strip().upper()
            if cmd == 'START':
                start_event.set()
            elif cmd == 'STOP':
                stop_event.set()
                start_event.set()
                return
    except Exception:
        pass
    finally:
        stop_event.set()
        start_event.set()


def run_worker(port: str, baudrate: int, poll_hz: float, serial_timeout_s: float, max_attempts: int) -> int:
    try:
        import serial
        ser = serial.Serial(
            port,
            baudrate,
            timeout=serial_timeout_s,
            write_timeout=0.5,
            exclusive=True,
        )
        try:
            ser.reset_input_buffer()
        except Exception:
            pass
    except Exception as exc:
        try:
            _write_json({'ready': False, 'error': str(exc)})
        except Exception:
            pass
        return 1

    start_event = threading.Event()
    stop_event = threading.Event()
    ctrl = threading.Thread(target=_control_loop, args=(start_event, stop_event), daemon=True)
    ctrl.start()

    try:
        _write_json({'ready': True, 'port': port, 'baudrate': baudrate})
        start_event.wait()
        if stop_event.is_set():
            return 0

        period = 1.0 / poll_hz
        next_query = 0.0
        last_sample_mono = 0.0
        seq = 0

        while not stop_event.is_set():
            now = time.monotonic()
            if next_query <= 0.0:
                next_query = now
            # Avoid back-to-back burst pairs (< 0.5 period) immediately after any transient OS stall.
            min_next = last_sample_mono + period * 0.5 if last_sample_mono > 0.0 else 0.0
            target = max(next_query, min_next)
            if now < target:
                if stop_event.wait(target - now):
                    break
                now = time.monotonic()
            # Fixed-phase schedule keeps average rate locked to exact poll_hz.
            if now - next_query > period:
                next_query = now + period
            else:
                next_query += period

            raw = b''
            for _ in range(max_attempts):
                if stop_event.is_set():
                    break
                if hasattr(ser, 'reset_input_buffer'):
                    ser.reset_input_buffer()
                ser.write(b'?\r\n')
                deadline = time.monotonic() + serial_timeout_s
                pending = b''
                while not stop_event.is_set():
                    chunk = ser.readline()
                    if chunk:
                        pending += chunk
                        if not pending.endswith(b'\n'):
                            if time.monotonic() >= deadline:
                                break
                            continue
                        line, pending = pending, b''
                        if line.startswith(b'STATE '):
                            raw = line
                            break
                    if not chunk or time.monotonic() >= deadline:
                        break
                if raw:
                    break

            if stop_event.is_set():
                break
            if not (raw.startswith(b'STATE ') and raw.endswith(b'\n')):
                continue

            stamp_ns = host_time_ns()
            last_sample_mono = time.monotonic()
            _write_json({'seq': seq, 'stamp_ns': stamp_ns, 'raw': raw.decode('latin1')})
            seq += 1
        return 0
    except BrokenPipeError:
        return 0
    except Exception as exc:
        if not stop_event.is_set():
            try:
                _write_json({'error': str(exc)})
            except Exception:
                pass
            return 2
        return 0
    finally:
        try:
            ser.close()
        except Exception:
            pass


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='Isolated ESP32 serial state polling worker')
    parser.add_argument('--port', required=True)
    parser.add_argument('--baudrate', type=int, default=115200)
    parser.add_argument('--poll-hz', type=float, default=60.0)
    parser.add_argument('--serial-timeout', type=float, default=0.010)
    parser.add_argument('--max-attempts', type=int, default=2)
    args = parser.parse_args(argv)
    return run_worker(
        port=args.port,
        baudrate=args.baudrate,
        poll_hz=args.poll_hz,
        serial_timeout_s=args.serial_timeout,
        max_attempts=args.max_attempts,
    )


if __name__ == '__main__':
    raise SystemExit(main())
