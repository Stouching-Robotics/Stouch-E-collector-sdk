#!/usr/bin/env python3
"""Flash one glove board over its USB bootloader, pinned to a serial number.

    python tools/glove_ota.py status  <serial>
    python tools/glove_ota.py flash   <serial> <image.bin> --sha256 <hex> --expect <text>

The bootloader only listens for about 3 seconds after power-on, and the
application has no command to reboot, so `flash` waits for you to unplug and
replug that board's USB cable, then sends the image.

The bootloader region and the parameter page (0x0801F800) are never written.
If a transfer fails the board stays in the bootloader and can be flashed again.

Protocol (same as the vendor's ota_upgrade.py):
    START  A5 5A 53 | length u32 | crc32 u32 | token   -> "READY"
           (if an application is present the first START erases it and the
            board re-enumerates; the second START answers READY)
    DATA   A5 5A 44 | n u16 | n bytes                  -> "OK"
    END    A5 5A 45                                    -> "OTA_OK"
"""
from __future__ import annotations

import argparse
import binascii
import hashlib
import json
import sys
import time
import termios
import zlib
from pathlib import Path

import serial

CHUNK = 240
TOKEN = b"Stouch888"
APP_LIMIT = 94 * 1024


def node(serial_number: str) -> Path | None:
    """The board's tty, found through sysfs so that it is seen the moment the
    kernel has enumerated it (the bootloader window is counted from power-on)."""
    for tty in Path("/sys/class/tty").glob("ttyACM*"):
        try:
            device = (tty / "device").resolve().parent
            if (device / "serial").read_text().strip() == serial_number:
                return Path("/dev") / tty.name
        except OSError:
            continue
    return None


def devnum(serial_number: str) -> str | None:
    """USB device number of the board; it changes on every re-enumeration."""
    for tty in Path("/sys/class/tty").glob("ttyACM*"):
        try:
            device = (tty / "device").resolve().parent
            if (device / "serial").read_text().strip() == serial_number:
                return (device / "devnum").read_text().strip()
        except OSError:
            continue
    return None


def status(serial_number: str) -> dict:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from collector.devices.glove.device import Glove
    from collector.devices.glove import protocol as P
    port = node(serial_number)
    if port is None:
        raise RuntimeError(f"{serial_number}: board is not connected")
    device = Glove("probe", port=str(port), settle_s=0)
    try:
        info = device.prepare()
        device.start()
        until = time.monotonic() + 0.3
        text = ["APP " + info["firmware"]]
        while time.monotonic() < until:
            try:
                packet = device.read(0.05)
            except TimeoutError:
                continue
            frame = P.parse_frame(packet.payload)
            if frame.kind == P.TYPE_STATUS:
                text.append(frame.payload.decode("utf-8", "replace"))
            if frame.kind == P.TYPE_DIAGNOSTIC and frame.payload.startswith(b"GLD1"):
                text.append("GLEDCAL1 " + str(info["side"]).upper())
        return {"serial": serial_number, "version": info["firmware"], "status": "\n".join(text)}
    finally:
        device.stop()


def _line(port: serial.Serial, timeout: float) -> str:
    port.timeout = timeout
    return port.read_until(b"\n").decode(errors="ignore").strip()


def _wait(condition, seconds: float):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        value = condition()
        if value:
            return value
        time.sleep(0.003)
    return None


def flash(serial_number: str, image: Path, sha256: str, expect: str, wait_s: float, firmware: str) -> None:
    data = image.read_bytes()
    if hashlib.sha256(data).hexdigest() != sha256.lower():
        raise RuntimeError("image does not match the given SHA-256")
    data += b"\xff" * (-len(data) % 8)
    if len(data) > APP_LIMIT:
        raise RuntimeError("image larger than the application region")
    vector = int.from_bytes(data[4:8], "little")
    if not 0x08008000 <= vector < 0x08008000 + APP_LIMIT:
        raise RuntimeError(f"reset vector {vector:#x} is outside the application region")
    before = status(serial_number)
    if before["version"] != firmware:
        raise RuntimeError(f"expected firmware {firmware}, found {before['version']}")
    print("before:", json.dumps(before), flush=True)
    start = bytes([0xA5, 0x5A, 0x53]) + len(data).to_bytes(4, "little") + \
        (zlib.crc32(data) & 0xFFFFFFFF).to_bytes(4, "little") + TOKEN
    first = devnum(serial_number)
    print(f">>> unplug and replug the USB cable of board {serial_number} now "
          f"(waiting up to {wait_s:.0f} s)", flush=True)
    if not _wait(lambda: devnum(serial_number) not in (None, first), wait_s):
        raise RuntimeError("the board was not replugged; nothing was sent")
    boot = devnum(serial_number)
    seen = time.monotonic()
    print("board is back, sending START", flush=True)

    def open_port() -> serial.Serial:
        port = _wait(lambda: _try_open(serial_number), 5)
        if port is None:
            raise RuntimeError("cannot open the port")
        return port

    port = open_port()
    print(f"port open {time.monotonic() - seen:.2f} s after the board appeared", flush=True)
    ready = erased = False
    until = time.monotonic() + 6.0
    # The first START can be lost while the bootloader's USB is still coming
    # up, so repeat it until the board either answers or drops off the bus.
    while time.monotonic() < until and not ready and not erased:
        try:
            port.write(start)
            if _line(port, 0.1) == "READY":
                ready = True                     # application region was already empty
        except (OSError, serial.SerialException):
            pass
        if not ready and devnum(serial_number) != boot:
            erased = True
    if not ready:
        try:
            port.close()
        except (OSError, serial.SerialException):
            pass
        if not erased:
            raise RuntimeError("START was not accepted: the bootloader only listens for 3 s after "
                               "power-on. Replug the board's own cable (not the hub's) and run again")
        # the bootloader erased the old application and re-enumerates
        if not _wait(lambda: devnum(serial_number) not in (None, boot), 20):
            raise RuntimeError("the board did not come back after the erase; replug it and run "
                               "the command again (the bootloader waits for an image)")
        port = open_port()
        time.sleep(0.5)
        for _ in range(3):
            port.write(start)
            if _line(port, 5.0) == "READY":
                ready = True
                break
        if not ready:
            raise RuntimeError("bootloader did not answer READY; the board is waiting in the "
                               "bootloader, run the command again")
    for offset in range(0, len(data), CHUNK):
        chunk = data[offset:offset + CHUNK]
        port.write(bytes([0xA5, 0x5A, 0x44]) + len(chunk).to_bytes(2, "little") + chunk)
        answer = _line(port, 3.0)
        if answer != "OK":
            raise RuntimeError(f"write failed at offset {offset}: {answer!r}; the board stays in "
                               "the bootloader, run the command again")
    port.write(bytes([0xA5, 0x5A, 0x45]))
    answer = _line(port, 5.0)
    port.close()
    if answer != "OTA_OK":
        raise RuntimeError(f"bootloader reported {answer!r}")
    print(f"sent {len(data)} bytes, bootloader says OTA_OK", flush=True)
    after = _wait(lambda: _try_status(serial_number), 20)
    if after is None:
        raise RuntimeError("the new application does not answer")
    print("after:", json.dumps(after), flush=True)
    if after["version"] != before["version"]:
        raise RuntimeError("version / hand changed: wrong image for this board")
    if expect not in after["status"]:
        raise RuntimeError(f"status does not contain {expect!r}")
    print("VERIFIED", serial_number, flush=True)


def _try_open(serial_number: str):
    try:
        return serial.Serial(str(node(serial_number)), 115200, timeout=5.0, exclusive=True)
    except (OSError, serial.SerialException):
        return None


def _try_status(serial_number: str):
    try:
        return status(serial_number)
    except (OSError, RuntimeError, serial.SerialException, termios.error):
        return None


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    one = sub.add_parser("status")
    one.add_argument("serial")
    two = sub.add_parser("flash")
    two.add_argument("serial")
    two.add_argument("image", type=Path)
    two.add_argument("--sha256", required=True)
    two.add_argument("--firmware", required=True, help="expected current firmware version")
    two.add_argument("--expect", required=True, help="text the status must contain afterwards, "
                                                    "e.g. 'LEDCAL2 LEFT' or 'LAYOUT: v14'")
    two.add_argument("--wait", type=float, default=180)
    args = parser.parse_args(argv)
    if args.command == "status":
        print(json.dumps(status(args.serial)))
        return 0
    flash(args.serial, args.image, args.sha256, args.expect, args.wait, args.firmware)
    return 0


if __name__ == "__main__":
    sys.exit(main())
