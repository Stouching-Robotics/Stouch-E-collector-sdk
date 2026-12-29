"""Optional DECXIN diagnostics and independent frame audit. USB callbacks never allocate or write files."""
from __future__ import annotations

import collections
import ctypes as C
import json
import itertools
import mmap
import os
from pathlib import Path
import shutil
import struct
import threading
import time

ROOT = Path('/var/lib/collector_board_service/wrist_diagnostics')
PRE_NS = POST_NS = 3_000_000_000
EGO_LIMIT = 48 << 20
SLOTS = 65536  # >8 s at 8,000 microframes/s plus ordinary frame events
RING_HEADER = 64
HEADER = struct.Struct('<QQ12I')
STRIDE = HEADER.size + 1280
MAGIC = b'RVUVC01\0'
KINDS = ('?', 'packet', 'published', 'err_eof', 'err_fid', 'bad_soi_fid',
         'err_end', 'bad_soi_end', 'fifo_overwrite', 'iso_error', 'transfer_error',
         'submit_error', 'pts_fallback')


def _flush(handle):
    handle.flush()
    os.fsync(handle.fileno())


def _json(path, obj):
    tmp = path.with_suffix('.tmp')
    with tmp.open('w') as f:
        json.dump(obj, f, ensure_ascii=False, indent=2, default=str)
        _flush(f)
    os.replace(tmp, path)


def decode(header, raw):
    """Decode the saved packet, not the previous assembly state."""
    t, i, kind, seq, size, pts, scr, fid, state, detail, transfer, pkt, actual, stored = HEADER.unpack(header)
    row = dict(ns=t, ordinal=i, event=KINDS[kind], seq=seq, bytes_before=size,
               assembly_pts=pts if state & 8 else None, assembly_scr=scr if state & 16 else None,
               fid_before=fid if state & 1 else None, error_before=bool(state & 2),
               done_before=bool(state & 4), transfer=transfer, iso=pkt, actual=actual, stored=stored)
    if kind != 1:
        key = {2:'queue_depth_before', 8:'evicted_seq', 9:'iso_status',
               10:'transfer_status', 11:'submit_rc', 12:'glitch_count'}.get(kind,'flags')
        row[key] = detail - (1 << 32) if kind == 11 and detail >= (1 << 31) else detail
    elif len(raw) >= 2 and 2 <= raw[0] <= len(raw):
        n, flags = raw[:2]
        pos = 2
        if flags & 4:
            if n >= 6:
                row['pts'] = int.from_bytes(raw[2:6], 'little')
            pos += 4
        if flags & 8 and n >= pos+6:
            row['scr'] = int.from_bytes(raw[pos:pos+4], 'little')
            row['sof'] = int.from_bytes(raw[pos+4:pos+6], 'little') & 2047
        row.update(flags=flags, fid=flags & 1, err=bool(flags & 64), eof=bool(flags & 2),
                   soi=raw[n:n+2] == b'\xff\xd8', eoi=raw.rfind(b'\xff\xd9', max(n,len(raw)-64)) >= 0)
    elif raw:
        row['invalid_header'] = True
    return row


def records(path):
    """Read all packet bodies and events, including packets omitted from the summary."""
    with Path(path).open('rb') as f:
        if f.read(len(MAGIC)) != MAGIC:
            raise ValueError('unknown diagnostic file')
        while h := f.read(HEADER.size):
            size = HEADER.unpack(h)[-1]
            if size > 1280:
                raise ValueError('invalid payload size')
            raw = f.read(size)
            if len(raw) != size:
                raise ValueError('short diagnostic file')
            yield decode(h,raw), raw


class UsbRing:
    def __init__(self, uvc, *, capture=True):
        self.lib = lib = uvc.lib
        lib.rv_wrist_attach.argtypes = [C.c_void_p, C.c_void_p, C.c_size_t]
        lib.rv_wrist_attach.restype = C.c_int
        lib.rv_wrist_cutoff.argtypes = [C.c_void_p, C.c_uint64]
        lib.rv_wrist_cutoff.restype = None
        lib.rv_wrist_sealed.argtypes = [C.c_void_p]
        lib.rv_wrist_sealed.restype = C.c_int
        lib.rv_wrist_early.argtypes = [
            C.c_void_p, C.POINTER(C.c_uint64), C.POINTER(C.c_uint32),
            C.POINTER(C.c_uint32), C.POINTER(C.c_uint32),
        ]
        lib.rv_wrist_early.restype = C.c_int
        self.buf = mmap.mmap(-1, RING_HEADER + (STRIDE*SLOTS if capture else 0))
        self.ptr = C.addressof(C.c_char.from_buffer(self.buf))
        # The stream owner also pins the mapping through close, including start failures.
        uvc._trace_owner = self
        if lib.rv_wrist_attach(uvc.stream, self.ptr, len(self.buf)):
            raise RuntimeError('cannot attach USB trace before stream start')

        self.shadow = None
        self.audit = None

    def enable_guard(self, uvc):
        lib = self.lib
        lib.rv_guard_size.restype = C.c_size_t
        lib.rv_guard_attach.argtypes = [C.c_void_p, C.c_void_p, C.c_size_t]
        lib.rv_guard_attach.restype = C.c_int
        # Keep the original audit usable when a custom transport loads an older
        # SDK library. Its four-word header has no fill counters.
        size = lib.rv_guard_size()
        words = 4 if size == (4 + 32 * 7) * 4 else 8
        self.audit = (C.c_uint32 * (words + 32 * 7))()
        if (size != C.sizeof(self.audit) or
                lib.rv_guard_attach(uvc.stream, self.audit, C.sizeof(self.audit))):
            self.audit = None
            raise RuntimeError("cannot initialize DECXIN frame guard")

    def guard_report(self):
        if self.audit is None:
            return None
        if not self.lib.rv_wrist_sealed(self.ptr):
            raise RuntimeError("frame guard not sealed")
        extra, pairs, uncertain, total = self.audit[:4]
        header = len(self.audit) - 32 * 7
        filled, fills, rejected, limit = self.audit[4:8] if header == 8 else (0, 0, 0, 0)
        names = ('unknown', 'extra', 'error_pair', 'ambiguous', 'tail', 'fill', 'fill_limit')
        events = []
        for n in range(max(0, total-32), total):
            pos = header + (n % 32) * 7
            kind, seq, prev, a, b, after, offset = self.audit[pos:pos+7]
            row = dict(kind=names[kind], previous_pts=prev, next_pts=after,
                       offset=C.c_int32(offset).value)
            if kind in (5, 6):
                # A fill has no USB sequence. This is a zero-based output
                # position, including the effect of any prior corrections.
                row.update(missing_seq_start=seq, missing_frames=a, error_packets=b)
                if kind == 5:
                    row['filled_seq_start'] = seq
            else:
                row.update(raw_seq=seq, first_pts=a, second_pts=b)
            events.append(row)
        return dict(extra_frames=extra, error_pairs=pairs, uncertain=uncertain,
                    filled_frames=filled, filled_events=fills, fill_rejected=rejected,
                    max_fill_consec=limit, event_count=total, recent=events)

    def cutoff(self, end):
        self.lib.rv_wrist_cutoff(self.ptr, end)

    def early(self):
        ns = C.c_uint64(0)
        kind = C.c_uint32(0)
        seq = C.c_uint32(0)
        detail = C.c_uint32(0)
        if not self.lib.rv_wrist_early(self.ptr, C.byref(ns), C.byref(kind),
                                       C.byref(seq), C.byref(detail)):
            return None
        k = int(kind.value)
        name = KINDS[k] if 0 <= k < len(KINDS) else f'kind_{k}'
        return int(ns.value), name, int(seq.value), int(detail.value)

    def _remaining(self,count,capacity):
        for idx in range(max(0,count-capacity),count):
            off = RING_HEADER + (idx % capacity)*STRIDE
            t, ordinal, kind, *rest = HEADER.unpack_from(self.buf,off)
            if ordinal != idx:
                raise ValueError('USB ordinal mismatch')
            yield t, ordinal, kind, rest, self.buf, off

    def save(self, folder, name, begin, end):
        if not self.lib.rv_wrist_sealed(self.ptr):
            raise RuntimeError('USB close incomplete; ring cannot be read safely')
        count, _, capacity = struct.unpack_from('<QQI',self.buf)
        stats = collections.Counter()
        first = last = None
        raw_path = folder/(name+'.rvuvc')
        with raw_path.open('xb',buffering=1<<20) as out:
            out.write(MAGIC)
            shadow = getattr(self,'shadow',None)
            kept = shadow.records(HEADER) if shadow else ()
            restored = 0
            previous = None
            for t, ordinal, kind, rest, buf, off in itertools.chain(kept,self._remaining(count,capacity)):
                if not begin <= t <= end:
                    continue
                actual,stored = rest[-2:]
                if (previous is not None and ordinal != previous+1) or stored > 1280:
                    raise ValueError('USB ring integrity error')
                previous = ordinal
                restored += int(buf is not self.buf)
                first = first or t
                last = t
                stats[KINDS[kind]] += 1
                if kind == 1 and actual != stored:
                    stats['truncated'] += 1
                out.write(buf[off:off+HEADER.size+stored])
            _flush(out)
        return dict(file=raw_path.name, counts=dict(stats), first_ns=first,last_ns=last,
                    ring_entries=count, capacity=capacity, restored=restored,
                    prehistory_overwritten=bool(not restored and count>capacity and first and
                         struct.unpack_from('<Q',self.buf,RING_HEADER+(count%capacity)*STRIDE)[0]>begin))


def summarize(path):
    # Keep original packets on disk. Only expand nontrivial boundary/USB events.
    with path.with_suffix('.events.jsonl').open('x') as out:
        for row,raw in records(path):
            if row['event']=='packet' and not any(row.get(key) for key in
                    ('err','eof','soi','eoi','invalid_header')):
                continue
            out.write(json.dumps(row,separators=(',',':'))+'\n')
        _flush(out)


class Trace:
    def __init__(self, output, log, root=None, *, capture=True):
        self.capture = capture
        self.output, self.log = str(output), log
        self.root = Path(root or os.environ.get('COLLECTOR_WRIST_DIAGNOSTICS_DIR') or ROOT)
        self.lock = threading.Lock()
        self.usb = {}
        self.rows = collections.deque()
        self.bytes = self.trimmed = 0
        self.event_ns = self.end = None
        self.reason = None
        self.early_trigger = None
        self.fatal_reason = None
        self.warnings = []
        self.watch = None
        self.monitor_rows_started = False
        self.disabled = False
        self.started_ns = time.monotonic_ns()

    def warn(self, exc):
        msg = str(exc)[:350]
        if len(self.warnings) < 8:
            self.warnings.append(msg)
            self.log('[wrist-diag] warning '+msg)

    def attach(self, device):
        if device.spec.type != 'decxin':
            return
        uvc = getattr(getattr(device, "_hybrid", None), "_uvc", None)
        if uvc is None:
            return
        guard = (getattr(device, 'sync_mode', None) == 'hardware' and
                 device.spec.streams[0].nominal_hz == 30 and
                 (device.width, device.height) == (1280, 960))
        if not (self.capture or guard):
            return
        try:
            try:
                ring = UsbRing(uvc, capture=self.capture)
            except (MemoryError, OSError):
                if not self.capture:
                    raise
                self.warn("trace buffer unavailable, keeping frame checks only")
                ring = UsbRing(uvc, capture=False)
            self.usb[device.name] = ring
            if guard:
                ring.enable_guard(uvc)
                self.log(f'[wrist-diag] {device.name} frame guard armed (30 Hz)')
            if self.capture:
                self.log(f'[wrist-diag] armed {device.name}, USB slots={(len(ring.buf)-RING_HEADER)//STRIDE}')
        except Exception as exc:
            self.warn(exc)

    def report_guards(self, reports, fail):
        # The callbacks have joined. Do not write files or log from libusb.
        for name, ring in self.usb.items():
            try:
                info = ring.guard_report()
                if info is None:
                    continue
                reports[name]['frame_guard'] = info
                if info['event_count']:
                    self.log(f"[wrist-diag] {name} extra={info['extra_frames']} "
                             f"filled={info['filled_frames']}({info['filled_events']}ev) "
                             f"fill_rejected={info['fill_rejected']} "
                             f"error_pairs={info['error_pairs']} uncertain={info['uncertain']}")
                if info['uncertain']:
                    fail(f"{name}: unresolved short frame interval")
            except Exception as exc:
                fail(f"{name}: frame guard verification failed: {exc}")

    def start_watch(self, source):
        if not self.usb or any(len(r.buf) == RING_HEADER for r in self.usb.values()):
            return
        try:
            from .stall_watch import Watch, Shadow
            for r in self.usb.values():
                r.shadow = Shadow(r)
            names = [source.name if source else None, *self.usb]
            self.watch = Watch(self.usb,(names+[None,None])[:3])
            self.watch.start(self.warn)
            self.log(f'[wrist-diag] watchdog armed 80 ms, FIFO={self.watch.capacity}')
        except Exception as exc:
            self.warn(exc)

    def stop_watch(self):
        if self.watch is None:
            return
        try:
            self.watch.stop()
            with self.lock:
                self._copy_history()
        except Exception as exc:
            self.warn(exc)

    def _copy_history(self):
        if self.watch and self.watch.first and not self.monitor_rows_started:
            for row in self.rows:
                self.watch.keep(row,EGO_LIMIT)
            self.monitor_rows_started = True

    def has_event(self):
        return self.event_ns is not None or bool(self.watch and self.watch.first)

    def poll_early(self):
        if self.event_ns is not None or self.disabled or not self.usb:
            return
        best = None
        for name, ring in list(self.usb.items()):
            try:
                hit = ring.early()
            except Exception as exc:
                self.warn(exc)
                continue
            if hit is not None and (best is None or hit[0] < best[0]):
                best = (hit[0], name, hit[1], hit[2], hit[3])
        if best is None:
            return
        early_ns, name, kind_name, seq, detail = best
        with self.lock:
            if self.event_ns is not None:
                return
            self.event_ns = early_ns
            self.end = early_ns + POST_NS
            self.reason = f'early:{name}:{kind_name} (seq={seq}, detail={detail})'
            self.early_trigger = dict(device=name, event=kind_name, seq=seq,
                                      detail=detail, mono_ns=early_ns)
            for ring in self.usb.values():
                ring.cutoff(self.end)
        self.log(f'[wrist-diag] early trigger device={name} event={kind_name} '
                 f'seq={seq} mono_ns={early_ns}, post_ns={POST_NS}')

    def observe(self, packet):
        if self.disabled or packet.encoding not in ('h264','mjpeg'):
            return
        sample = None
        if self.watch is not None and self.watch.active:
            try:
                sample = self.watch.beat(packet)
            except Exception as exc:
                if not self.warnings:
                    self.warn(exc)
        try:
            self.poll_early()
            with self.lock:
                now = time.monotonic_ns()
                if self.end is not None and now > self.end:
                    return
                body = packet.payload if packet.encoding=='h264' else b''
                meta = dict(ns=now, stream=packet.stream, seq=packet.seq,
                            host_ns=packet.host_ns, device_ts=packet.device_ts,
                            trigger_id=packet.trigger_id, encoding=packet.encoding,
                            size=len(packet.payload), meta=packet.meta)
                if sample:
                    meta.update(python_read_ns=sample['read_ns'],dequeue_ns=sample['dequeue_ns'])
                self._copy_history()
                row = (now,meta,body)
                if self.monitor_rows_started:
                    self.watch.keep(row,EGO_LIMIT)
                self.rows.append(row)
                self.bytes += len(body)
                begin = (self.event_ns or now)-PRE_NS
                while self.rows and (self.rows[0][0]<begin or self.bytes>EGO_LIMIT or len(self.rows)>4096):
                    t,_,old=self.rows.popleft()
                    self.bytes -= len(old)
                    self.trimmed += int(t>=begin)
        except Exception as exc:
            self.disabled = True
            self.warn(exc)

    def trigger(self, reason):
        self.poll_early()
        already = False
        with self.lock:
            if self.event_ns is not None:
                already = True
                if self.fatal_reason is None:
                    self.fatal_reason = str(reason)[:1000]
            else:
                self.event_ns = time.monotonic_ns()
                self.end = self.event_ns + POST_NS
                self.reason = str(reason)[:1000]
                for ring in self.usb.values():
                    ring.cutoff(self.end)
        if already:
            phase = 'early trigger' if self.early_trigger else 'first error'
            self.log(f'[wrist-diag] error after {phase}: {str(reason)[:240]}')
        else:
            self.log(f'[wrist-diag] triggered mono_ns={self.event_ns}, post_ns={POST_NS}')

    def wait_tail(self, cancel):
        if self.end is not None:
            cancel.wait(max(0,(self.end-time.monotonic_ns())/1e9))

    def _frames(self, path, samples=None):
        from ..devices.ego_yctc.sei import parse_annex_b
        with self.lock:
            rows = list(self.rows if samples is None else samples)
        stats = {}
        with (path/'frames.jsonl').open('x') as index, (path/'ego.h264').open('xb') as data:
            for t,meta,body in rows:
                st=stats.setdefault(meta['stream'],dict(count=0,first_ns=t))
                st.update(count=st['count']+1,last_ns=t)
                if body:
                    meta['offset']=data.tell()
                    data.write(body)
                    try:
                        sei=parse_annex_b(body,parse_samples=False)
                        meta['pulses']=[dict(left=s.left_gpio_trigger_index,
                            right=s.right_gpio_trigger_index, pwm_rise_us=s.left_pwm_rise_pts_us,
                            left_exposure_us=s.left_exposure_start_pts_us,
                            right_exposure_us=s.right_exposure_start_pts_us,
                            left_flags=s.left_valid_flags,right_flags=s.right_valid_flags)
                            for s in sei]
                    except Exception as exc:
                        meta['sei_error']=str(exc)[:160]
                index.write(json.dumps(meta,default=str,separators=(',',':'))+'\n')
            _flush(data)
            _flush(index)
        return stats

    def _window(self, path, info, samples):
        _json(path/'incident.json',info)
        info['frames']=self._frames(path,samples)
        for name,ring in self.usb.items():
            try:
                info['usb'][name]=ring.save(path,name,info['begin_ns'],info['end_ns'])
            except Exception as exc:
                self.warn(exc)
        for raw in sorted(path.glob('*.rvuvc')):
            try:
                summarize(raw)
            except Exception as exc:
                self.warn(exc)
        info['status']='partial' if self.warnings or info['trimmed_rows'] else 'saved'
        _json(path/'incident.json',info)

    def save(self, errors, reports, cancelled):
        self.poll_early()
        if not self.has_event():
            return None
        try:
            self.root.mkdir(parents=True, exist_ok=True,mode=0o700)
            if shutil.disk_usage(self.root).free < (2<<30):
                raise OSError('less than 2 GiB free on diagnostics volume')
            boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            soft=self.watch.first if self.watch else None
            center=self.event_ns or soft
            path=self.root/f'{Path(self.output).stem}-{boot[:8]}-{center}'
            path.mkdir(mode=0o700)
            info=dict(format='rv1126-wrist-v1',output=self.output,boot_id=boot,
                      started_ns=self.started_ns,event_ns=center,
                      begin_ns=center-PRE_NS,end_ns=center+POST_NS,reason=self.reason or 'read_gap_80ms',
                      early_trigger=self.early_trigger,fatal_reason=self.fatal_reason,
                      errors=list(errors),cancelled=cancelled,devices=reports,
                      warnings=self.warnings,usb={},trimmed_rows=self.trimmed,status='writing')
            samples=None
            if soft:
                try:
                    info['stalls']=self.watch.write(path)
                except Exception as exc:
                    self.warn(exc)
                if self.event_ns is None:
                    samples=self.watch.rows
                    info['trimmed_rows']=self.watch.trimmed
                elif abs(soft-center)>PRE_NS:
                    # A later hard failure keeps the original independent raw window.
                    info['stall_window']='first-stall'
            self._window(path,info,samples)
            if 'stall_window' in info:
                try:
                    other=path/info['stall_window']
                    other.mkdir(mode=0o700)
                    sub=dict(info,event_ns=soft,begin_ns=soft-PRE_NS,end_ns=soft+POST_NS,
                             reason='read_gap_80ms',usb={},trimmed_rows=self.watch.trimmed,status='writing')
                    sub.pop('stall_window',None)
                    sub.pop('stalls',None)
                    self._window(other,sub,self.watch.rows)
                except Exception as exc:
                    self.warn(exc)
                    info['status']='partial'
                    _json(path/'incident.json',info)
            self.log(f'[wrist-diag] {info["status"]} {path}')
            return dict(path=str(path),status=info['status'],event_ns=center)
        except Exception as exc:
            self.warn(exc)
            return dict(status='error',error=str(exc)[:350])
