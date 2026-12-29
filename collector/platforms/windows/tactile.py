"""Windows libusbK Isochronous MJPEG capture for Sightac tactile cameras (0C45:636F).

Caps Isochronous bandwidth to alt=3 (800 B/uframe) instead of alt=6 (3072 B/uframe),
matching Linux's sightac_alt3_probe so two Sightac cameras + DECXIN (1280 B/uframe)
+ YCTC stereo all run simultaneously on one USB 2.0 hub (total Isoch = 2880 B/uframe).
"""
from __future__ import annotations

import ctypes as C
import queue
import struct
import threading
import time
from typing import Any

from ..clock import host_time_ns
from ...core.packet import CaptureError
from ...transports.libuvc import RawUvcFrame
from .libusb_decxin import (
    _ISO_DESC_OFFSET,
    _IsoPacketDesc,
    _LibusbDeviceDescriptor,
    _LibusbTransferHeader,
    _TRANSFER_CB_TYPE,
    _Timeval,
    _load_libusb,
)

SIGHTAC_VID = 0x0C45
SIGHTAC_PID = 0x636F
DEFAULT_SIGHTAC_MAX_PAYLOAD = 800  # alt=3 -> 800 B/uframe
NUM_ISO_TRANSFERS = 12
ISO_PACKETS_PER_TRANSFER = 32  # 32 uframes = 4 ms callback cadence (low GIL load, 48 ms ring buffer)

VC_INTF = 0
VS_INTF = 1
EP_ISO_IN = 0x81
UVC_SET_CUR = 0x01
UVC_GET_CUR = 0x81
UVC_GET_DEF = 0x87
VS_PROBE_CONTROL = 0x01
VS_COMMIT_CONTROL = 0x02
LIBUSB_TRANSFER_TYPE_ISOCHRONOUS = 1
LIBUSB_TRANSFER_COMPLETED = 0
LIBUSB_SUCCESS = 0


# Standard ISO/IEC 10918-1 Annex K Huffman table (DHT) for UVC MJPEG cameras
# (such as Sonix SN9C292B / Sightac) that omit FF C4. FFmpeg injects this
# automatically, but Qt QImage (libjpeg) requires it to display live preview.
_STD_MJPEG_DHT = bytes.fromhex(
    "ffc401a20000010501010101010100000000000000000102030405060708090a0b"
    "100002010303020403050504040000017d01020300041105122131410613516107"
    "227114328191a1082342b1c11552d1f02433627282090a161718191a2526272829"
    "2a3435363738393a434445464748494a535455565758595a636465666768696a73"
    "7475767778797a838485868788898a92939495969798999aa2a3a4a5a6a7a8a9aa"
    "b2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3d4d5d6d7d8d9dae1e2e3e4e5e6"
    "e7e8e9eaf1f2f3f4f5f6f7f8f9fa01000301010101010101010100000000000001"
    "02030405060708090a0b1100020102040403040705040400010277000102031104"
    "052131061241510761711322328108144291a1b1c109233352f0156272d10a1624"
    "34e125f11718191a262728292a35363738393a434445464748494a535455565758"
    "595a636465666768696a737475767778797a82838485868788898a929394959697"
    "98999aa2a3a4a5a6a7a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3d4"
    "d5d6d7d8d9dae2e3e4e5e6e7e8e9eaf2f3f4f5f6f7f8f9fa"
)


def _ensure_mjpeg_dht(payload: bytes) -> bytes:
    sos = payload.find(b"\xff\xda")
    if sos < 2:
        return payload
    if b"\xff\xc4" in payload[:sos]:
        return payload
    return payload[:sos] + _STD_MJPEG_DHT + payload[sos:]


def _pick_sightac_alt_and_format(bus: int, address: int, width: int, height: int, max_payload_bytes: int) -> tuple[int, int, int, int]:
    import libusb_package
    import usb.core

    backend = libusb_package.get_libusb1_backend()
    dev = next(
        (d for d in (usb.core.find(find_all=True, idVendor=SIGHTAC_VID, idProduct=SIGHTAC_PID, backend=backend) or [])
         if int(d.bus) == bus and int(d.address) == address),
        None,
    )
    if dev is None:
        raise CaptureError(f"Sightac USB device bus={bus} addr={address} not found")

    best_alt, best_pkt = 0, 0
    fmt_idx, frm_idx = 1, 1
    for intf in dev[0]:
        if intf.bInterfaceNumber != VS_INTF:
            continue
        if intf.bAlternateSetting == 0:
            extra = bytes(getattr(intf, "extra_descriptors", b"") or b"")
            i, cur_fmt, is_mjpg = 0, None, False
            while i < len(extra):
                blen = extra[i]
                if blen < 3 or i + blen > len(extra):
                    break
                btype, bsub = extra[i + 1], extra[i + 2]
                if btype == 0x24:
                    if bsub == 0x06:
                        cur_fmt, is_mjpg = extra[i + 3], True
                    elif bsub in (0x04, 0x10):
                        cur_fmt, is_mjpg = extra[i + 3], False
                    elif bsub == 0x07 and is_mjpg and cur_fmt is not None and blen >= 9:
                        w, h = struct.unpack_from("<HH", extra, i + 5)
                        if (w, h) == (width, height):
                            fmt_idx, frm_idx = cur_fmt, extra[i + 3]
                i += blen
            continue
        for ep in intf:
            if ep.bEndpointAddress == EP_ISO_IN and (ep.bmAttributes & 3) == 1:
                mps = int(ep.wMaxPacketSize)
                per_uframe = (mps & 0x7FF) * (((mps >> 11) & 3) + 1)
                if per_uframe <= max_payload_bytes and per_uframe > best_pkt:
                    best_alt, best_pkt = int(intf.bAlternateSetting), per_uframe
    if best_alt == 0:
        raise CaptureError(f"No Sightac Isochronous alt-setting <= {max_payload_bytes} B/uframe found")
    return best_alt, best_pkt, fmt_idx, frm_idx


class WindowsLibusbTactileCapture:
    """User-space libusbK Isochronous MJPEG capture for one Sightac camera."""

    def __init__(self, device: str, width: int = 640, height: int = 480, fps: int = 30,
                 *, max_payload_bytes: int = DEFAULT_SIGHTAC_MAX_PAYLOAD):
        self.device = device
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self.max_payload_bytes = int(max_payload_bytes)
        self.lib: C.CDLL | None = None
        self.ctx = C.c_void_p()
        self.dev_ptr = C.c_void_p()
        self.handle = C.c_void_p()
        self.usb_path = ""
        self.alt_setting = 3
        self.packet_size = 800
        self.fmt_idx = 1
        self.frm_idx = 1
        self.sequence = 0
        self.streaming = False
        self.queue: queue.Queue[RawUvcFrame] = queue.Queue(maxsize=64)
        self.cur_buf = bytearray()
        self.cur_fid: int | None = None
        self.cur_err = False
        self.frame_done = False
        self.transfers: list[C.c_void_p] = []
        self.buffers: list[Any] = []
        self.transfer_views: dict[int, tuple[memoryview, memoryview]] = {}
        self.cb_ref: Any = None
        self.active_transfers = 0
        self._event_stop = threading.Event()
        self._event_thread: threading.Thread | None = None

    def _err(self, rc: int, action: str) -> None:
        if rc < 0:
            msg = self.lib.libusb_strerror(rc) if self.lib else b""
            text = msg.decode("utf-8", "replace") if msg else str(rc)
            raise CaptureError(f"Sightac libusb {action} failed: {text} ({rc})")

    def _ctrl_get(self, bm_req: int, b_req: int, w_val: int, w_idx: int, length: int) -> bytes:
        buf = (C.c_uint8 * length)()
        rc = self.lib.libusb_control_transfer(self.handle, bm_req, b_req, w_val, w_idx, buf, length, 2000)
        self._err(rc, f"ctrl_get(0x{b_req:02x})")
        return bytes(buf[:rc])

    def _ctrl_set(self, bm_req: int, b_req: int, w_val: int, w_idx: int, payload: bytes) -> None:
        buf = (C.c_uint8 * len(payload)).from_buffer_copy(payload)
        rc = self.lib.libusb_control_transfer(self.handle, bm_req, b_req, w_val, w_idx, buf, len(payload), 2000)
        self._err(rc, f"ctrl_set(0x{b_req:02x})")

    def prepare(self) -> dict[str, Any]:
        self.close()
        self.lib = _load_libusb()
        self.lib.libusb_get_device_descriptor.argtypes = [C.c_void_p, C.POINTER(_LibusbDeviceDescriptor)]
        self.lib.libusb_get_device_descriptor.restype = C.c_int
        self._err(self.lib.libusb_init(C.byref(self.ctx)), "init")

        target = str(self.device or "").strip()
        for prefix in ("libusb-tactile:", "libusb:", "sightac:"):
            if target.lower().startswith(prefix):
                target = target[len(prefix):].strip()
                break

        dev_list = C.POINTER(C.c_void_p)()
        cnt = self.lib.libusb_get_device_list(self.ctx, C.byref(dev_list))
        if cnt < 0:
            self._err(int(cnt), "get_device_list")
        matched = None
        try:
            for i in range(cnt):
                dev = dev_list[i]
                desc = _LibusbDeviceDescriptor()
                if self.lib.libusb_get_device_descriptor(dev, C.byref(desc)) != 0:
                    continue
                if (int(desc.idVendor), int(desc.idProduct)) != (SIGHTAC_VID, SIGHTAC_PID):
                    continue
                bus = int(self.lib.libusb_get_bus_number(dev))
                addr = int(self.lib.libusb_get_device_address(dev))
                port_arr = (C.c_uint8 * 8)()
                nports = self.lib.libusb_get_port_numbers(dev, port_arr, 8)
                ports = tuple(int(port_arr[k]) for k in range(max(0, nports)))
                path = f"{bus}-{'.'.join(str(p) for p in ports)}" if ports else f"{bus}-addr{addr}"
                if path.lower() == target.lower():
                    self.lib.libusb_ref_device(dev)
                    matched = (dev, bus, addr, path)
                    break
        finally:
            self.lib.libusb_free_device_list(dev_list, 1)

        if matched is None:
            self.close()
            raise CaptureError(f"Sightac libusbK camera at {self.device!r} not found")

        dev, bus, addr, path = matched
        self.dev_ptr = dev
        self.usb_path = path
        self.alt_setting, self.packet_size, self.fmt_idx, self.frm_idx = _pick_sightac_alt_and_format(
            bus, addr, self.width, self.height, self.max_payload_bytes
        )
        self._err(self.lib.libusb_open(self.dev_ptr, C.byref(self.handle)), f"open({path})")
        self._err(self.lib.libusb_claim_interface(self.handle, VC_INTF), "claim VC")
        self._err(self.lib.libusb_claim_interface(self.handle, VS_INTF), "claim VS")
        self._err(self.lib.libusb_set_interface_alt_setting(self.handle, VS_INTF, 0), "set_alt(0)")
        return {
            "backend": "windows-libusbk-tactile",
            "device": self.device,
            "usb_path": self.usb_path,
            "width": self.width,
            "height": self.height,
            "fps": self.fps,
            "encoding": "mjpeg",
            "alt_setting": self.alt_setting,
            "max_payload_bytes": self.packet_size,
        }

    def _emit_frame(self, raw: bytes, err: bool, stamp_ns: int | None = None) -> None:
        if err or len(raw) < 4 or raw[:2] != b"\xff\xd8":
            return
        eoi = raw.rfind(b"\xff\xd9")
        if eoi < 2:
            return
        payload = _ensure_mjpeg_dht(raw[:eoi + 2])
        now = stamp_ns if stamp_ns is not None else host_time_ns()
        self.sequence += 1
        frame = RawUvcFrame(
            payload=payload,
            sequence=self.sequence,
            received_monotonic_ns=now,
            driver_timestamp_ns=now,
            driver_timestamp_clock="winusb_qpc",
            driver_timestamp_source="libusbk_iso_eof",
            flags=0,
        )
        try:
            self.queue.put_nowait(frame)
        except queue.Full:
            pass

    def _make_callback(self):
        iter_desc = struct.Struct("<IIi").iter_unpack
        pkt_stride = self.packet_size
        views = self.transfer_views
        n_pkts = ISO_PACKETS_PER_TRANSFER

        def _cb(transfer_ptr: int) -> None:
            cb_now = host_time_ns()
            tr = C.cast(transfer_ptr, C.POINTER(_LibusbTransferHeader)).contents
            if self.streaming and tr.status == LIBUSB_TRANSFER_COMPLETED:
                pair = views.get(int(transfer_ptr))
                if pair is not None:
                    buf_mv, desc_mv = pair
                    cur_buf = self.cur_buf
                    cur_fid = self.cur_fid
                    cur_err = self.cur_err
                    frame_done = self.frame_done

                    off = 0
                    for pkt_idx, (_length, alen, status) in enumerate(iter_desc(desc_mv)):
                        if status == 0 and alen >= 2:
                            hdr_len = buf_mv[off]
                            if 2 <= hdr_len <= alen:
                                bfh = buf_mv[off + 1]
                                fid = bfh & 0x01
                                if cur_fid is not None and fid != cur_fid:
                                    if not frame_done and cur_buf:
                                        ts = cb_now - (n_pkts - 1 - pkt_idx) * 125_000
                                        self._emit_frame(bytes(cur_buf), cur_err, ts)
                                    cur_buf.clear()
                                    cur_err = False
                                    frame_done = False

                                cur_fid = fid
                                if not frame_done:
                                    if bfh & 0x40:
                                        cur_err = True
                                    if alen > hdr_len:
                                        cur_buf.extend(buf_mv[off + hdr_len : off + alen])
                                    if (bfh & 0x02) and cur_buf:
                                        ts = cb_now - (n_pkts - 1 - pkt_idx) * 125_000
                                        self._emit_frame(bytes(cur_buf), cur_err, ts)
                                        cur_buf.clear()
                                        cur_err = False
                                        frame_done = True
                        off += pkt_stride

                    self.cur_fid = cur_fid
                    self.cur_err = cur_err
                    self.frame_done = frame_done

            if self.streaming:
                rc = self.lib.libusb_submit_transfer(transfer_ptr)
                if rc != LIBUSB_SUCCESS:
                    self.active_transfers -= 1
            else:
                self.active_transfers -= 1

        return _TRANSFER_CB_TYPE(_cb)

    def _event_loop(self) -> None:
        try:
            k32 = C.windll.kernel32
            k32.SetThreadPriority(k32.GetCurrentThread(), 2)  # THREAD_PRIORITY_HIGHEST
        except Exception:
            pass
        tv = _Timeval(0, 50_000)
        completed = C.c_int(0)
        while not self._event_stop.is_set():
            self.lib.libusb_handle_events_timeout_completed(self.ctx, C.byref(tv), C.byref(completed))

    def start(self) -> None:
        if not self.handle:
            raise CaptureError("Sightac capture not prepared")
        self.sequence = 0
        self.cur_buf.clear()
        self.cur_fid = None
        self.cur_err = False
        self.frame_done = False
        while not self.queue.empty():
            try:
                self.queue.get_nowait()
            except queue.Empty:
                break

        interval = round(10_000_000 / self.fps) if self.fps > 0 else 333333
        probe = None
        for plen in (26, 34):
            try:
                got = self._ctrl_get(0xA1, UVC_GET_DEF, VS_PROBE_CONTROL << 8, VS_INTF, plen)
                if len(got) in (26, 34):
                    probe = bytearray(got)
                    break
            except Exception:
                continue
        if probe is None:
            probe = bytearray(26)
        struct.pack_into("<HBBI", probe, 0, 1, self.fmt_idx, self.frm_idx, interval)
        self._ctrl_set(0x21, UVC_SET_CUR, VS_PROBE_CONTROL << 8, VS_INTF, bytes(probe))
        neg = self._ctrl_get(0xA1, UVC_GET_CUR, VS_PROBE_CONTROL << 8, VS_INTF, len(probe))
        self._ctrl_set(0x21, UVC_SET_CUR, VS_COMMIT_CONTROL << 8, VS_INTF, neg)
        self._err(
            self.lib.libusb_set_interface_alt_setting(self.handle, VS_INTF, self.alt_setting),
            f"set_alt({self.alt_setting}, {self.packet_size} B/uframe)",
        )

        self._event_stop.clear()
        self._event_thread = threading.Thread(target=self._event_loop, name=f"sightac-{self.usb_path}", daemon=True)
        self._event_thread.start()

        self.cb_ref = self._make_callback()
        self.streaming = True
        self.transfers.clear()
        self.buffers.clear()
        self.transfer_views.clear()
        self.active_transfers = 0

        total_len = ISO_PACKETS_PER_TRANSFER * self.packet_size
        desc_bytes = ISO_PACKETS_PER_TRANSFER * C.sizeof(_IsoPacketDesc)
        for _ in range(NUM_ISO_TRANSFERS):
            t_ptr = self.lib.libusb_alloc_transfer(ISO_PACKETS_PER_TRANSFER)
            if not t_ptr:
                raise CaptureError("Sightac libusb_alloc_transfer failed")
            buf = (C.c_uint8 * total_len)()
            tr = C.cast(t_ptr, C.POINTER(_LibusbTransferHeader)).contents
            tr.dev_handle = self.handle
            tr.flags = 0
            tr.endpoint = EP_ISO_IN
            tr.type = LIBUSB_TRANSFER_TYPE_ISOCHRONOUS
            tr.timeout = 2000
            tr.length = total_len
            tr.callback = C.cast(self.cb_ref, C.c_void_p)
            tr.user_data = None
            tr.buffer = C.cast(buf, C.c_void_p)
            tr.num_iso_packets = ISO_PACKETS_PER_TRANSFER
            descs = C.cast(t_ptr + _ISO_DESC_OFFSET, C.POINTER(_IsoPacketDesc))
            for k in range(ISO_PACKETS_PER_TRANSFER):
                descs[k].length = self.packet_size
            desc_raw = (C.c_uint8 * desc_bytes).from_address(int(t_ptr) + _ISO_DESC_OFFSET)
            self.transfer_views[int(t_ptr)] = (memoryview(buf).cast("B"), memoryview(desc_raw).cast("B"))
            self.transfers.append(t_ptr)
            self.buffers.append((buf, desc_raw))
            self.active_transfers += 1
            rc = self.lib.libusb_submit_transfer(t_ptr)
            if rc != LIBUSB_SUCCESS:
                self.active_transfers -= 1
                self.close()
                self._err(rc, f"submit_iso_transfer(alt={self.alt_setting})")

    def read(self, timeout_s: float = 0.5) -> RawUvcFrame | None:
        try:
            return self.queue.get(timeout=max(0.0, float(timeout_s)))
        except queue.Empty:
            return None

    def close(self) -> None:
        self.streaming = False
        if self.lib is not None:
            for t_ptr in self.transfers:
                try:
                    self.lib.libusb_cancel_transfer(t_ptr)
                except Exception:
                    pass
            deadline = time.monotonic() + 1.0
            while self.active_transfers > 0 and time.monotonic() < deadline:
                time.sleep(0.01)
            for t_ptr in self.transfers:
                try:
                    self.lib.libusb_free_transfer(t_ptr)
                except Exception:
                    pass
        self.transfers.clear()
        self.buffers.clear()
        self.transfer_views.clear()
        self.cb_ref = None
        self._event_stop.set()
        if self._event_thread is not None:
            self._event_thread.join(timeout=1.0)
            self._event_thread = None
        if self.lib is not None:
            if self.handle:
                try:
                    self.lib.libusb_set_interface_alt_setting(self.handle, VS_INTF, 0)
                except Exception:
                    pass
                for intf in (VS_INTF, VC_INTF):
                    try:
                        self.lib.libusb_release_interface(self.handle, intf)
                    except Exception:
                        pass
                self.lib.libusb_close(self.handle)
                self.handle = C.c_void_p()
            if self.dev_ptr:
                self.lib.libusb_unref_device(self.dev_ptr)
                self.dev_ptr = C.c_void_p()
            if self.ctx:
                self.lib.libusb_exit(self.ctx)
                self.ctx = C.c_void_p()
