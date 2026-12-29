"""Recording-local watchdog. No Python thread is needed to detect a GIL stall."""
import ctypes as C
import faulthandler
import mmap
import os
import signal
import threading
import time
from collections import deque

THRESHOLD_NS = 80_000_000
WARM = 10
MAX_EVENTS = 256
WINDOW_NS = 3_000_000_000
_registration = threading.Lock()


def signature(lib, name, result, *args):
    fn = getattr(lib, name)
    fn.argtypes, fn.restype = args, result
    return fn


class Shadow:
    """Hold packed copies only as the first stall is overwritten in the USB ring."""
    def __init__(self, ring):
        lib = ring.lib
        self.offset = signature(lib, 'rv_aux_size', C.c_size_t)()
        # Virtual reservation only. No duplicate copy until a stall ages out.
        self.buf = mmap.mmap(-1, self.offset + len(ring.buf))
        self.ptr = C.addressof(C.c_char.from_buffer(self.buf))
        self.used = signature(lib, 'rv_kept', C.c_size_t, C.c_void_p)
        self.last_pop = signature(lib, 'rv_pop_ns', C.c_uint64, C.c_void_p)
        bind = signature(lib, 'rv_bind_aux', C.c_int, C.c_void_p, C.c_void_p, C.c_size_t)
        if bind(ring.ptr, self.ptr, len(self.buf)):
            raise RuntimeError('cannot bind native timing buffer')

    def records(self, header):
        off = self.offset
        end = off + self.used(self.ptr)
        if end > len(self.buf):
            raise ValueError('invalid stall buffer length')
        while off < end:
            ts, ordinal, kind, *rest = header.unpack_from(self.buf, off)
            next_off = off + header.size + rest[-1]
            if rest[-1] > 1280 or next_off > end:
                raise ValueError('invalid stall record')
            yield ts, ordinal, kind, rest, self.buf, off
            off = next_off


class Watch:
    def __init__(self, usb, names):
        self.usb = usb
        self.names = names   # lane 0 is Ego, 1/2 are the two wrist devices
        self.first = None
        self.rows = deque()
        self.bytes = self.trimmed = 0
        self.events = deque(maxlen=MAX_EVENTS)
        self.event_count = 0
        self.seen = {}
        self.last = {}
        self.worst = {}
        self.threads = {}
        self.stack_bytes = b''
        self.active = False
        self.sig = 0
        self.fd = None
        self.reserved = False
        self.lib = lib = next(iter(usb.values())).lib
        ptr, i, u64 = C.c_void_p, C.c_int, C.c_uint64
        self.buf = C.create_string_buffer(signature(lib,'rv_watch_size',C.c_size_t)())
        self._start = signature(lib,'rv_watch_start',i,ptr,i,i,ptr,ptr)
        self._stop = signature(lib,'rv_watch_stop',i,ptr)
        self._beat = signature(lib,'rv_watch_beat',u64,ptr,i,C.c_uint32,u64)
        self._first = signature(lib,'rv_watch_first',u64,ptr)
        self._free = signature(lib,'rv_signal_free',i,i)
        self.capacity = signature(lib,'rv_queue_capacity',i)()
        if signature(lib,'rv_stall_ms',i)()*1_000_000 != THRESHOLD_NS:
            raise RuntimeError('native and Python thresholds differ')

    def _map_threads(self):
        for t in threading.enumerate():
            if t.ident is not None:
                self.threads[f'0x{t.ident:016x}'] = dict(name=t.name, native_tid=t.native_id)

    def start(self, warn):
        if hasattr(os,'memfd_create'):
            self.fd = os.memfd_create('rv-frame-stalls', os.MFD_CLOEXEC)
        else:
            create = signature(C.CDLL(None,use_errno=True),'memfd_create',C.c_int,C.c_char_p,C.c_uint)
            self.fd = create(b'rv-frame-stalls',1)  # MFD_CLOEXEC
            if self.fd < 0:
                raise OSError(C.get_errno(),'memfd_create')
        try:
            self.reserved = _registration.acquire(False)
            sig = signal.SIGRTMIN + 7
            if self.reserved and sig <= signal.SIGRTMAX and self._free(sig):
                try:
                    faulthandler.register(sig, file=self.fd, all_threads=True, chain=False)
                    self.sig = sig
                except (RuntimeError, ValueError, OSError) as exc:
                    warn(exc)
            if not self.sig:
                warn('Python stack handler unavailable, collecting native timing only')
            rings = [self.usb[n].ptr if n in self.usb else None for n in self.names[1:]]
            if self._start(self.buf,self.fd,self.sig,*rings):
                raise RuntimeError('cannot start native stall watchdog')
            self.active = True
        except BaseException:
            self._release()
            raise

    def _release(self):
        try:
            if self.sig:
                faulthandler.unregister(self.sig)
        finally:
            if self.reserved:
                _registration.release()
                self.reserved = False
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None

    def beat(self, packet):
        if not self.active:
            return
        name = packet.stream.split('/',1)[0]
        if name not in self.names:
            return
        lane = self.names.index(name)
        now = time.monotonic_ns()
        first = self._beat(self.buf,lane,packet.seq,now)
        if first:
            self.first = first
        self.seen[name] = count = self.seen.get(name,0)+1
        if count == WARM:
            self._map_threads()
        ring = self.usb.get(name)
        pop = ring.shadow.last_pop(ring.ptr) if ring is not None and ring.shadow else None
        sample = dict(seq=packet.seq, read_ns=now, dequeue_ns=pop, host_ns=packet.host_ns,
                      driver_ns=packet.meta.get('driver_ts_ns'))
        prev = self.last.get(name)
        self.last[name] = sample
        if count > WARM and prev and now-prev['read_ns'] >= THRESHOLD_NS:
            self.record_gap(name,prev,sample,now)
        return sample

    def record_gap(self,name,prev,current,now):
        row = dict(stream=name, previous=prev, current=current,
                   threshold_ns=prev['read_ns']+THRESHOLD_NS,
                   gap_ns=now-prev['read_ns'], recovered=current is not None)
        self.event_count += 1
        self.events.append(row)
        if name not in self.worst or self.worst[name]['gap_ns'] < row['gap_ns']:
            self.worst[name] = row

    def keep(self, row, limit):
        if self.first is None or not self.first-WINDOW_NS <= row[0] <= self.first+WINDOW_NS:
            return
        self.rows.append(row)
        self.bytes += len(row[2])
        while self.rows and (self.bytes > limit or len(self.rows)>4096):
            self.bytes -= len(self.rows.popleft()[2])
            self.trimmed += 1

    def stop(self):
        if not self.active:
            return
        self.active = False
        end = time.monotonic_ns()
        if self._stop(self.buf):
            raise RuntimeError('native watchdog did not join')
        try:
            self.first = self._first(self.buf) or self.first
            if self.first:
                for name,last in list(self.last.items()):
                    if self.seen[name]>=WARM and end-last['read_ns']>=THRESHOLD_NS:
                        self.record_gap(name,last,None,end)
                self._map_threads()
                self.stack_bytes = os.pread(self.fd, 8<<20, 0)
        finally:
            self._release()

    def write(self,folder):
        if self.first is None:
            return None
        (folder/'stacks.log').write_bytes(self.stack_bytes)
        return dict(first_ns=self.first,threshold_ms=THRESHOLD_NS//1_000_000,
                    warmup_frames=WARM,queue_capacity=self.capacity,
                    lanes=self.names,threads=self.threads,worst_by_stream=self.worst,
                    total_gaps=self.event_count, recent_gaps=list(self.events),
                    stack_samples=self.stack_bytes.count(b'--- mono_ns='),
                    stack_log='stacks.log',stack_signal=self.sig)
