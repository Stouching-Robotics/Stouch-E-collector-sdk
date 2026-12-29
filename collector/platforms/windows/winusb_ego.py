"""Windows WinUSB + libusb user-space UVC Bulk H.264 capture and XU control for YCTC ego cameras.

Bypasses Windows usbvideo.sys / FrameServer (which silently drops Frame #0 / initial IDR on
Hi3516CV610 Bulk UVC cameras) while sharing one WinUSB device handle between control (Interface 0)
and streaming (Interface 1, EP 0x81 BULK IN).
"""
from __future__ import annotations

from dataclasses import dataclass
import importlib.util
import json
from pathlib import Path
import queue
import struct
import threading
import time
from types import SimpleNamespace
from typing import Any
import zlib

from ..clock import host_time_ns
from ...core.packet import CaptureError
from ...devices.ego_yctc.control import YctcError
from ...devices.ego_yctc.sei import normalize_imu_config

YCTC_VID = 0x1D6B
YCTC_PID = 0x0004
VC_INTF = 0
VS_INTF = 1
EP_BULK_IN = 0x81

UVC_SET_CUR = 0x01
UVC_GET_CUR = 0x81
UVC_GET_DEF = 0x87
VS_PROBE_CONTROL = 0x01
VS_COMMIT_CONTROL = 0x02

YCTC_XU_UNIT_ID = 0x0A
SELECTOR_CALIB_INFO = 0x02
SELECTOR_CALIB_TRANSFER = 0x03
SELECTOR_CALIB_COMMAND = 0x04
SELECTOR_OUTPUT_MODE = 0x06
SELECTOR_EXPOSURE_TIME = 0x07

OUTPUT_MODE_INTERNAL = 1
OUTPUT_MODE_EXTERNAL = 2
_EOF_SENTINEL = object()

_HANDLE_LOCK = threading.Lock()
_HANDLES: dict[tuple[int, int], _WinUsbYctcHandle] = {}
_XU_MODULE_CACHE: dict[str, Any] = {}


@dataclass(frozen=True)
class RawWinUsbFrame:
    payload: bytes
    sequence: int
    received_monotonic_ns: int
    driver_timestamp_ns: int
    driver_timestamp_clock: str = "winusb_qpc"
    driver_timestamp_source: str = "winusb_bulk_eof"
    flags: int = 0


def _load_xu_module(sdk_script: str | Path) -> Any:
    import sys
    resolved = Path(sdk_script).resolve()
    key = str(resolved)
    mod = _XU_MODULE_CACHE.get(key)
    if mod is not None:
        return mod
    parent = str(resolved.parent)
    if parent not in sys.path:
        sys.path.insert(0, parent)
    spec = importlib.util.spec_from_file_location("_yctc_xu_vendor", key)
    if spec is None or spec.loader is None:
        raise CaptureError(f"Cannot load YCTC XU script: {sdk_script}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    _XU_MODULE_CACHE[key] = mod
    return mod


def _libusb_backend():
    try:
        import libusb_package
        return libusb_package.get_libusb1_backend()
    except Exception:
        return None


def _parse_winusb_spec(device: str) -> dict[str, Any]:
    text = str(device or "").strip()
    low = text.lower()
    if low == "winusb":
        return {"explicit": True, "index": 0}
    if low.startswith("winusb:"):
        rest = text[7:].strip()
        if not rest:
            return {"explicit": True, "index": 0}
        if rest.lower().startswith("serial="):
            return {"explicit": True, "serial": rest[7:].strip()}
        if ":" in rest:
            parts = rest.split(":", 1)
            if parts[0].isdigit() and parts[1].isdigit():
                return {"explicit": True, "bus": int(parts[0]), "address": int(parts[1])}
        if rest.isdigit():
            return {"explicit": True, "index": int(rest)}
        return {"explicit": True, "serial": rest}
    return {"explicit": False, "raw": text}


def _find_yctc_usb_devices() -> list[Any]:
    import usb.core
    backend = _libusb_backend()
    found = list(usb.core.find(find_all=True, idVendor=YCTC_VID, idProduct=YCTC_PID, backend=backend) or [])
    found.sort(key=lambda d: (int(getattr(d, "bus", 0) or 0), int(getattr(d, "address", 0) or 0)))
    return found


def _safe_serial(dev: Any) -> str:
    try:
        import usb.util
        if getattr(dev, "iSerialNumber", 0):
            return str(usb.util.get_string(dev, dev.iSerialNumber) or "").strip()
    except Exception:
        pass
    return ""


def _resolve_usb_device(device: str) -> Any:
    spec = _parse_winusb_spec(device)
    devs = _find_yctc_usb_devices()
    if not devs:
        raise CaptureError(f"No YCTC WinUSB camera ({YCTC_VID:04x}:{YCTC_PID:04x}) found for {device!r}")
    if "bus" in spec and "address" in spec:
        for d in devs:
            if d.bus == spec["bus"] and d.address == spec["address"]:
                return d
        raise CaptureError(f"YCTC WinUSB camera at bus={spec['bus']} addr={spec['address']} not found")
    if "serial" in spec:
        wanted = spec["serial"].lower()
        for d in devs:
            if _safe_serial(d).lower() == wanted:
                return d
        raise CaptureError(f"YCTC WinUSB camera with serial={spec['serial']!r} not found")
    if "index" in spec:
        idx = spec["index"]
        if 0 <= idx < len(devs):
            return devs[idx]
        raise CaptureError(f"YCTC WinUSB camera index {idx} out of range (found {len(devs)})")
    # Implicit match (e.g. "UVC Camera 1" or serial string)
    raw = spec.get("raw", "")
    for d in devs:
        ser = _safe_serial(d)
        if ser and ser.lower() == raw.lower():
            return d
    if len(devs) == 1:
        return devs[0]
    raise CaptureError(
        f"Multiple YCTC WinUSB cameras found ({len(devs)}); specify 'winusb:<bus>:<addr>' or 'winusb:serial=<sn>'"
    )


def _find_h264_format_and_frame(dev: Any, width: int, height: int) -> tuple[int, int, int]:
    """Return (bFormatIndex, bFrameIndex, default_interval_100ns) for H.264 matching width x height."""
    for cfg in dev:
        for intf in cfg:
            if intf.bInterfaceClass != 0x0E or intf.bInterfaceSubClass != 0x02:
                continue
            extra = bytes(getattr(intf, "extra_descriptors", b"") or b"")
            i = 0
            cur_fmt_idx: int | None = None
            cur_is_h264 = False
            while i < len(extra):
                blen = extra[i]
                if blen < 3 or i + blen > len(extra):
                    break
                btype, bsub = extra[i + 1], extra[i + 2]
                if btype == 0x24:
                    if bsub == 0x10 and blen >= 21:  # VS_FORMAT_FRAME_BASED
                        cur_fmt_idx = extra[i + 3]
                        cur_is_h264 = (extra[i + 5:i + 9] == b"H264")
                    elif bsub in (0x04, 0x06):  # other formats
                        cur_fmt_idx = extra[i + 3]
                        cur_is_h264 = False
                    elif bsub == 0x11 and cur_is_h264 and cur_fmt_idx is not None and blen >= 25:
                        frm_idx = extra[i + 3]
                        w, h = struct.unpack_from("<HH", extra, i + 5)
                        def_int = struct.unpack_from("<I", extra, i + 17)[0]
                        if (w, h) == (width, height):
                            return cur_fmt_idx, frm_idx, def_int
                i += blen
    raise CaptureError(f"YCTC WinUSB camera does not advertise native H.264 {width}x{height}")


def is_winusb_yctc(device: str) -> bool:
    """Return True when ``device`` should use the Windows WinUSB UVC backend."""
    text = str(device or "").strip()
    low = text.lower()
    if low.startswith("dshow:"):
        return False
    if low == "winusb" or low.startswith("winusb:"):
        return True
    # Only auto-select WinUSB for real YCTC cameras bound to WinUSB when the caller
    # passed a generic Windows camera name (e.g. "UVC Camera 1") or USB serial.
    try:
        devs = _find_yctc_usb_devices()
    except Exception:
        return False
    if not devs:
        return False
    from .usb import has_present_usb_service
    if has_present_usb_service("VID_1D6B&PID_0004&MI_00", "winusb"):
        # Match if caller passed "UVC Camera..." or a matching serial
        if low.startswith("uvc camera") or any(_safe_serial(d).lower() == low for d in devs):
            return True
    return False


class _WinUsbYctcHandle:
    """Shared claimed WinUSB handle for one YCTC camera (VC Interface 0 + VS Interface 1)."""

    def __init__(self, key: tuple[int, int], dev: Any):
        import usb.util
        self.key = key
        self.dev = dev
        self.refcount = 1
        self.ctrl_lock = threading.RLock()
        self.serial = _safe_serial(dev)
        try:
            usb.util.claim_interface(dev, VC_INTF)
            usb.util.claim_interface(dev, VS_INTF)
        except Exception as exc:
            try:
                usb.util.dispose_resources(dev)
            except Exception:
                pass
            raise CaptureError(
                f"Failed to claim YCTC WinUSB interfaces 0/1 (bus={key[0]}, addr={key[1]}): {exc}"
            ) from exc

    def ctrl_get(self, bm_req_type: int, b_req: int, w_val: int, w_idx: int, length: int, timeout_ms: int = 2000) -> bytes:
        with self.ctrl_lock:
            return bytes(self.dev.ctrl_transfer(bm_req_type, b_req, w_val, w_idx, length, timeout=timeout_ms))

    def ctrl_set(self, bm_req_type: int, b_req: int, w_val: int, w_idx: int, payload: bytes, timeout_ms: int = 2000) -> int:
        with self.ctrl_lock:
            return int(self.dev.ctrl_transfer(bm_req_type, b_req, w_val, w_idx, payload, timeout=timeout_ms))

    def clear_halt_in(self) -> None:
        with self.ctrl_lock:
            self.dev.clear_halt(EP_BULK_IN)

    def bulk_read(self, size: int, timeout_ms: int = 500) -> bytes:
        return bytes(self.dev.read(EP_BULK_IN, size, timeout=timeout_ms))

    def dispose(self) -> None:
        import usb.util
        with self.ctrl_lock:
            for intf in (VS_INTF, VC_INTF):
                try:
                    usb.util.release_interface(self.dev, intf)
                except Exception:
                    pass
            try:
                usb.util.dispose_resources(self.dev)
            except Exception:
                pass


def _acquire_handle(device: str) -> _WinUsbYctcHandle:
    dev = _resolve_usb_device(device)
    key = (int(dev.bus), int(dev.address))
    with _HANDLE_LOCK:
        existing = _HANDLES.get(key)
        if existing is not None:
            existing.refcount += 1
            return existing
        handle = _WinUsbYctcHandle(key, dev)
        _HANDLES[key] = handle
        return handle


def _release_handle(handle: _WinUsbYctcHandle | None) -> None:
    if handle is None:
        return
    with _HANDLE_LOCK:
        handle.refcount -= 1
        if handle.refcount <= 0:
            _HANDLES.pop(handle.key, None)
            handle.dispose()


class _XuBackendAdapter:
    """Adapter exposing the exact `.query()` method expected by zxcz_uvc_xu_protocol.py."""

    def __init__(self, handle: _WinUsbYctcHandle):
        self.handle = handle

    def query(self, unit_id: int, selector: int, query: int, size: int, payload: bytes | None = None) -> bytes:
        w_value = (int(selector) & 0xFF) << 8
        w_index = ((int(unit_id) & 0xFF) << 8) | VC_INTF
        if int(query) == UVC_SET_CUR:
            data = bytes(payload or b"")
            self.handle.ctrl_set(0x21, UVC_SET_CUR, w_value, w_index, data)
            return data
        return self.handle.ctrl_get(0xA1, int(query), w_value, w_index, int(size))

    def set_cur(self, unit_id: int, selector: int, payload: bytes) -> None:
        self.query(unit_id, selector, UVC_SET_CUR, len(payload), payload=payload)


class WinUsbYctcControl:
    """Direct WinUSB UVC Extension Unit (XU) control for YCTC cameras on Windows."""

    def __init__(self, device: str, sdk_script: str | Path, *, timeout_s: float = 8.0):
        self.device = device
        self.sdk_script = Path(sdk_script)
        self.timeout_s = timeout_s
        self._handle: _WinUsbYctcHandle | None = None

    def _with_handle(self, fn):
        handle = _acquire_handle(self.device)
        try:
            return fn(handle)
        except Exception as exc:
            if isinstance(exc, (YctcError, CaptureError, ValueError)):
                raise
            raise YctcError(f"YCTC WinUSB XU failed: {exc}") from exc
        finally:
            _release_handle(handle)

    def get_output_mode(self) -> dict[str, Any]:
        def _op(h: _WinUsbYctcHandle):
            adapter = _XuBackendAdapter(h)
            raw = adapter.query(YCTC_XU_UNIT_ID, SELECTOR_OUTPUT_MODE, UVC_GET_CUR, 1)
            mode = int(raw[0])
            if mode not in (OUTPUT_MODE_INTERNAL, OUTPUT_MODE_EXTERNAL):
                raise YctcError(f"Unknown YCTC output mode: {mode}")
            return {
                "ok": True,
                "mode": mode,
                "mode_name": "INTERNAL" if mode == OUTPUT_MODE_INTERNAL else "EXTERNAL",
                "backend": "windows-winusb",
            }
        return self._with_handle(_op)

    def set_output_mode(self, mode: str) -> dict[str, Any]:
        expected = {"internal": OUTPUT_MODE_INTERNAL, "external": OUTPUT_MODE_EXTERNAL}.get(mode.lower())
        if expected is None:
            raise ValueError("YCTC mode must be internal or external")

        def _op(h: _WinUsbYctcHandle):
            adapter = _XuBackendAdapter(h)
            adapter.set_cur(YCTC_XU_UNIT_ID, SELECTOR_OUTPUT_MODE, bytes([expected]))
            rb1 = int(adapter.query(YCTC_XU_UNIT_ID, SELECTOR_OUTPUT_MODE, UVC_GET_CUR, 1)[0])
            if rb1 != expected:
                raise YctcError(f"YCTC output mode readback mismatch: {rb1} != {expected}")
            rb2 = int(adapter.query(YCTC_XU_UNIT_ID, SELECTOR_OUTPUT_MODE, UVC_GET_CUR, 1)[0])
            if rb2 != expected:
                raise YctcError(f"YCTC output mode changed after setting: {rb2} != {expected}")
            return {
                "ok": True,
                "mode": rb2,
                "mode_name": "INTERNAL" if rb2 == OUTPUT_MODE_INTERNAL else "EXTERNAL",
                "backend": "windows-winusb",
            }
        return self._with_handle(_op)

    def calib_info(self) -> dict[str, Any]:
        def _op(h: _WinUsbYctcHandle):
            adapter = _XuBackendAdapter(h)
            payload = adapter.query(YCTC_XU_UNIT_ID, SELECTOR_CALIB_INFO, UVC_GET_CUR, 16)
            schema_ver, calib_ver, crc32, length = struct.unpack("<HHII", payload[:12])
            return {
                "payload_crc32": crc32,
                "payload_length": length,
                "calibration_version": calib_ver,
                "schema_version": schema_ver,
            }
        return self._with_handle(_op)

    def read_calibration(self):
        from ...devices.ego_yctc.calibration import checked_snapshot

        def _op(h: _WinUsbYctcHandle):
            xu = _load_xu_module(self.sdk_script)
            adapter = _XuBackendAdapter(h)
            args = SimpleNamespace(
                unit_id=YCTC_XU_UNIT_ID,
                max_blob_size=65536,
                session_id=1,
                chunk_size=getattr(xu, "ZXCZ_XU_TRANSFER_DATA_MAX",
                                   getattr(xu, "YCTC_XU_TRANSFER_DATA_MAX", 48)),
            )
            blob, info = xu.read_calibration_blob(adapter, args)
            parsed = xu.parse_calibration_blob(blob)
            json_data = json.dumps(parsed, indent=2, sort_keys=False).encode("utf-8")
            response = {
                "ok": True,
                "blob_length": len(blob),
                "blob_crc32": zlib.crc32(blob) & 0xFFFFFFFF,
                "calibration_version": int(info["calibration_version"]),
                "schema_version": int(info["schema_version"]),
                "backend": "windows-winusb",
            }
            return checked_snapshot(blob, json_data, response)
        return self._with_handle(_op)

    def set_fixed_exposure_us(self, exposure_us: int) -> dict[str, Any]:
        if exposure_us <= 0:
            raise ValueError("Exposure must be positive microseconds")

        def _op(h: _WinUsbYctcHandle):
            adapter = _XuBackendAdapter(h)
            # YCTC XU EXPOSURE_TIME layout: <II (max_us, min_us)
            adapter.set_cur(YCTC_XU_UNIT_ID, SELECTOR_EXPOSURE_TIME,
                            struct.pack("<II", int(exposure_us), int(exposure_us)))
            rb = adapter.query(YCTC_XU_UNIT_ID, SELECTOR_EXPOSURE_TIME, UVC_GET_CUR, 8)
            rb_max, rb_min = struct.unpack("<II", rb[:8])
            if rb_min != exposure_us or rb_max != exposure_us:
                raise YctcError(f"YCTC exposure readback mismatch: min={rb_min}, max={rb_max}, want={exposure_us}")
            return {
                "ok": True,
                "min_us": rb_min,
                "max_us": rb_max,
                "requested_min_us": int(exposure_us),
                "requested_max_us": int(exposure_us),
                "backend": "windows-winusb",
            }
        return self._with_handle(_op)

    def get_imu_config(self) -> dict[str, Any] | None:
        """Read active IMU FSR via V8 unified XU (0x0F) or V7 compat XU (0x0B)."""
        def _op(h: _WinUsbYctcHandle):
            xu = _load_xu_module(self.sdk_script)
            adapter = _XuBackendAdapter(h)
            try:
                import zxcz_uvc_unified_protocol as ux
                client = ux.UnifiedXuClient(adapter, YCTC_XU_UNIT_ID)
                client.probe()
                fields = client.get(ux.IMU)
                resp = xu.unified_fields_output(ux.IMU, fields)
                normalized = normalize_imu_config(resp, source="xu_unified")
                if normalized is not None:
                    return normalized
            except Exception:
                pass
            if hasattr(xu, "read_imu_config"):
                try:
                    args = SimpleNamespace(unit_id=YCTC_XU_UNIT_ID, imu_transaction_id=1)
                    resp = xu.read_imu_config(adapter, args)
                    normalized = normalize_imu_config(resp, source="xu_v7")
                    if normalized is not None:
                        return normalized
                except Exception:
                    pass
            return None
        try:
            return self._with_handle(_op)
        except Exception:
            return None


class WinUsbH264Capture:
    """User-space UVC Bulk H.264 capture over WinUSB + libusb (preserves Frame #0 / IDR)."""

    backend = "windows-winusb"
    pulse_gate = "winusb_uvc_commit_clear_halt"

    def __init__(self, device: str, width: int, height: int, fps: int = 30, *, buffer_count: int = 32):
        self.device = device
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self.buffer_count = max(8, int(buffer_count))
        self.sequence = 0
        self._handle: _WinUsbYctcHandle | None = None
        self._negotiated_commit: bytes | None = None
        self._read_size = 32768
        self._queue: queue.Queue[Any] | None = None
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._error: BaseException | None = None
        self._streaming = False
        # YCTC Hi3516CV610 UVC PTS ticks at 1 MHz (1 us/tick), despite VC_HEADER reporting 48 MHz.
        self._clock_hz = 1_000_000
        self._last_pts: int | None = None
        self._pts_unwrapped = 0
        self._pts_origin_ns: int | None = None

    def prepare(self) -> dict[str, Any]:
        self.close()
        self.sequence = 0
        self._error = None
        handle = _acquire_handle(self.device)
        try:
            fmt_idx, frm_idx, def_interval = _find_h264_format_and_frame(handle.dev, self.width, self.height)
            self._fmt_idx = fmt_idx
            self._frm_idx = frm_idx
            self._wanted_interval = round(10_000_000 / self.fps) if self.fps > 0 else def_interval
            self._handle = handle
            return {
                "backend": self.backend,
                "device": self.device,
                "usb_bus": handle.key[0],
                "usb_address": handle.key[1],
                "usb_serial": handle.serial,
                "width": self.width,
                "height": self.height,
                "fps": self.fps,
                "encoding": "h264",
                "format_validation": "on_prepare",
                "sequence_origin": "sdk_packet_counter",
                "camera_sequence": "SEI gpio_trigger_index",
                "driver_clock": "winusb_qpc",
            }
        except Exception:
            _release_handle(handle)
            raise

    def start(self) -> None:
        if self._handle is None:
            raise CaptureError("WinUsbH264Capture.prepare() must be called before start()")
        probe = None
        for candidate_len in (34, 26, 48):
            try:
                got = self._handle.ctrl_get(0xA1, UVC_GET_DEF, VS_PROBE_CONTROL << 8, VS_INTF, candidate_len)
                if len(got) in (26, 34, 48):
                    probe = bytearray(got)
                    break
            except Exception:
                continue
        if probe is None:
            probe = bytearray(34)
        struct.pack_into("<HBBI", probe, 0, 1, self._fmt_idx, self._frm_idx, self._wanted_interval)
        self._handle.ctrl_set(0x21, UVC_SET_CUR, VS_PROBE_CONTROL << 8, VS_INTF, bytes(probe))
        neg = self._handle.ctrl_get(0xA1, UVC_GET_CUR, VS_PROBE_CONTROL << 8, VS_INTF, len(probe))
        _, neg_fmt, neg_frm, _ = struct.unpack_from("<HBBI", neg, 0)
        _, max_payload_sz = struct.unpack_from("<II", neg, 18)
        if (neg_fmt, neg_frm) != (self._fmt_idx, self._frm_idx):
            raise CaptureError(
                f"YCTC WinUSB probe rejected H.264 {self.width}x{self.height}: got fmt={neg_fmt} frm={neg_frm}"
            )
        read_size = max_payload_sz if (512 <= max_payload_sz <= 4 * 1024 * 1024) else 32768
        if read_size % 512 != 0:
            read_size = ((read_size + 511) // 512) * 512
        self._read_size = read_size
        self._negotiated_commit = neg
        try:
            self._handle.clear_halt_in()
        except Exception:
            pass
        self._stop_event.clear()
        self._error = None
        self._last_pts = None
        self._pts_unwrapped = 0
        self._pts_origin_ns = None
        self._queue = queue.Queue(maxsize=max(self.buffer_count, 32))
        self._handle.ctrl_set(0x21, UVC_SET_CUR, VS_COMMIT_CONTROL << 8, VS_INTF, self._negotiated_commit)
        self._streaming = True
        self._thread = threading.Thread(target=self._reader_loop, name="yctc-winusb-reader", daemon=True)
        self._thread.start()

    def _emit(self, payload: bytes, err: bool, uvc_pts: int | None = None,
              first_pkt_ns: int | None = None) -> None:
        now = first_pkt_ns if first_pkt_ns is not None else host_time_ns()
        if uvc_pts is not None and self._clock_hz > 0:
            if self._last_pts is None:
                self._last_pts = uvc_pts
                self._pts_unwrapped = 0
                self._pts_origin_ns = now
            else:
                self._pts_unwrapped += (uvc_pts - self._last_pts) & 0xFFFFFFFF
                self._last_pts = uvc_pts
                pred_ns = int(self._pts_origin_ns) + (self._pts_unwrapped * 1_000_000_000) // self._clock_hz
                # Slow PLL to host QPC eliminates inter-camera crystal drift (~30-50 ppm)
                # over multi-hour recordings while keeping per-frame jitter < 0.05 ms.
                pll_err = now - pred_ns
                if -50_000_000 <= pll_err <= 50_000_000:
                    self._pts_origin_ns = int(self._pts_origin_ns) + int(pll_err * 0.002)
            driver_ts_ns = int(self._pts_origin_ns) + (self._pts_unwrapped * 1_000_000_000) // self._clock_hz
            ts_clock = "uvc_device_pts"
            ts_source = "start_of_exposure"
        else:
            driver_ts_ns = now
            ts_clock = "winusb_qpc"
            ts_source = "winusb_bulk_sof"
        frame = RawWinUsbFrame(
            payload=b"" if err else payload,
            sequence=self.sequence,
            received_monotonic_ns=now,
            driver_timestamp_ns=driver_ts_ns,
            driver_timestamp_clock=ts_clock,
            driver_timestamp_source=ts_source,
            flags=1 if err else 0,
        )
        self.sequence += 1
        assert self._queue is not None
        try:
            self._queue.put(frame, timeout=0.5)
        except queue.Full:
            self._error = CaptureError(f"WinUSB capture queue overflow at frame {frame.sequence}")
            self._stop_event.set()

    def _reader_loop(self) -> None:
        import usb.core
        handle = self._handle
        if handle is None:
            return
        cur = bytearray()
        cur_fid: int | None = None
        cur_pts: int | None = None
        cur_first_ns: int | None = None
        cur_err = False
        got_first = False
        try:
            while not self._stop_event.is_set():
                try:
                    # Wait long enough for the camera's initial ~1.0-1.4s startup burst so
                    # WinUSB does not call WinUsb_AbortPipe before Frame #0 arrives.
                    timeout_ms = 500 if got_first else 2500
                    data = handle.bulk_read(self._read_size, timeout_ms=timeout_ms)
                except usb.core.USBTimeoutError:
                    continue
                if not data:
                    continue
                pkt_ns = host_time_ns()
                got_first = True
                hdr_len = data[0]
                if hdr_len < 2 or hdr_len > len(data):
                    if cur_first_ns is None:
                        cur_first_ns = pkt_ns
                    cur.extend(data)
                    continue
                bfh = data[1]
                fid = bfh & 0x01
                eof = bool(bfh & 0x02)
                pkt_pts = struct.unpack_from("<I", data, 2)[0] if ((bfh & 0x04) and hdr_len >= 6) else None
                err = bool(bfh & 0x40)
                payload = data[hdr_len:]

                if cur_fid is not None and fid != cur_fid and len(cur) > 0:
                    self._emit(bytes(cur), cur_err, cur_pts, cur_first_ns)
                    cur.clear()
                    cur_pts = None
                    cur_first_ns = None
                    cur_err = False

                cur_fid = fid
                if cur_first_ns is None:
                    cur_first_ns = pkt_ns
                if cur_pts is None and pkt_pts is not None:
                    cur_pts = pkt_pts
                if err:
                    cur_err = True
                cur.extend(payload)

                if eof and len(cur) > 0:
                    self._emit(bytes(cur), cur_err, cur_pts, cur_first_ns)
                    cur.clear()
                    cur_fid = None
                    cur_pts = None
                    cur_first_ns = None
                    cur_err = False
        except BaseException as exc:
            if not self._stop_event.is_set():
                self._error = CaptureError(f"WinUSB bulk read failed: {exc}")
        finally:
            if self._queue is not None:
                try:
                    self._queue.put_nowait(_EOF_SENTINEL)
                except queue.Full:
                    pass

    def read(self, timeout_s: float = 0.5) -> RawWinUsbFrame | None:
        if self._queue is None:
            raise CaptureError("WinUsbH264Capture is not started")
        if self._error is not None:
            raise self._error
        try:
            item = self._queue.get(timeout=max(0.0, float(timeout_s)))
        except queue.Empty:
            if self._error is not None:
                raise self._error
            return None
        if item is _EOF_SENTINEL:
            if self._error is not None:
                raise self._error
            return None
        return item

    def close(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None
        if self._streaming and self._handle is not None:
            try:
                self._handle.clear_halt_in()
            except Exception:
                pass
            self._streaming = False
        self._queue = None
        self._negotiated_commit = None
        handle, self._handle = self._handle, None
        _release_handle(handle)
