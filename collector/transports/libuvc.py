"""Raw MJPEG UVC transport using the project's validated USB payload quirks."""
from contextlib import contextmanager
import ctypes as C
from pathlib import Path
import os,threading,time
from dataclasses import dataclass

from ..platforms.clock import host_now_and_mono_offset_ns

_SONIX_VID = '0c45'
_SONIX_PID = '636f'
_SONIX_ALT_ENV = 'LIBUVC_SONIX_ALT'
_SONIX_ENV_LOCK = threading.Lock()
_UVC_ERROR_INVALID_MODE = -51


def frame_timeout_us(seconds: float) -> int:
    """libuvc reserves zero for an infinite wait and -1 for polling."""
    if seconds < 1e-6:
        return -1
    return min(int(seconds * 1_000_000), 2**31 - 1)


def _read_sysfs_text(path: Path) -> str:
    try:
        return path.read_text().strip().lower()
    except OSError:
        return ''


def _is_ehci_bus(usb_devices: Path, bus: str) -> bool:
    root_hub = usb_devices / f'usb{bus}'
    driver_link = root_hub / 'driver'
    try:
        if driver_link.exists():
            return 'ehci' in driver_link.resolve().name.lower()
    except OSError:
        pass
    try:
        product = _read_sysfs_text(root_hub / 'product')
        return 'ehci' in product
    except OSError:
        return False


def recommend_sonix_alt(usb: Path, *, sysfs_root: str | Path = '/sys') -> int | None:
    """Return recommended Sonix altsetting (4 or 3) from USB 2.0 topology, or None for non-Sonix.

    Single gripper (<=2 Sonix cameras on the same USB 2.0 root port / EHCI bus)
    uses alt=4 (1600 B/uframe, with C-level automatic fallback to alt=3 on ENOSPC).
    >=3 Sonix cameras sharing one USB 2.0 root port / EHCI bus exceed the 6000 B
    periodic budget at alt=4, so select alt=3 (800 B/uframe) proactively.
    """
    if _read_sysfs_text(usb / 'idVendor') != _SONIX_VID or _read_sysfs_text(usb / 'idProduct') != _SONIX_PID:
        return None
    name = usb.name
    if '-' not in name or ':' in name:
        return 4
    bus = name.split('-', 1)[0]
    root_port = name.split('.', 1)[0]
    usb_devices = Path(sysfs_root) / 'bus' / 'usb' / 'devices'
    if not usb_devices.is_dir():
        return 4
    ehci_shared = _is_ehci_bus(usb_devices, bus)
    bus_prefix = f'{bus}-'
    root_prefix = f'{root_port}.'
    sonix_count = 0
    try:
        entries = list(usb_devices.iterdir())
    except OSError:
        return 4
    for entry in entries:
        ename = entry.name
        if ':' in ename:
            continue
        if ehci_shared:
            if not ename.startswith(bus_prefix):
                continue
        else:
            if ename != root_port and not ename.startswith(root_prefix):
                continue
        if _read_sysfs_text(entry / 'idVendor') == _SONIX_VID and _read_sysfs_text(entry / 'idProduct') == _SONIX_PID:
            sonix_count += 1
    return 3 if sonix_count >= 3 else 4


@contextmanager
def _scoped_sonix_alt_env(recommended_alt: int | None):
    """Temporarily set LIBUVC_SONIX_ALT=3 when topology dictates alt=3 without clobbering user overrides."""
    if recommended_alt != 3:
        yield
        return
    with _SONIX_ENV_LOCK:
        previous = os.environ.get(_SONIX_ALT_ENV)
        if previous is not None and previous.strip() != '':
            yield
            return
        os.environ[_SONIX_ALT_ENV] = '3'
        try:
            yield
        finally:
            if previous is None:
                os.environ.pop(_SONIX_ALT_ENV, None)
            else:
                os.environ[_SONIX_ALT_ENV] = previous

@dataclass(frozen=True)
class RawUvcFrame:
    payload: bytes
    sequence: int
    received_monotonic_ns: int
    driver_timestamp_ns: int
    driver_timestamp_clock: str
    driver_timestamp_source: str
    flags: int

class Timeval(C.Structure):_fields_=[('sec',C.c_long),('usec',C.c_long)]
class Timespec(C.Structure):_fields_=[('sec',C.c_long),('nsec',C.c_long)]
class Frame(C.Structure):
    _fields_=[('data',C.c_void_p),('data_bytes',C.c_size_t),('width',C.c_uint32),('height',C.c_uint32),
      ('format',C.c_int),('step',C.c_size_t),('sequence',C.c_uint32),('capture_time',Timeval),
      ('finished',Timespec),('source',C.c_void_p),('owns',C.c_uint8),('metadata',C.c_void_p),('metadata_bytes',C.c_size_t)]
class Control(C.Structure):
    _fields_=[('hint',C.c_uint16),('format',C.c_uint8),('frame',C.c_uint8),('interval',C.c_uint32),
      ('key_rate',C.c_uint16),('p_rate',C.c_uint16),('quality',C.c_uint16),('window',C.c_uint16),
      ('delay',C.c_uint16),('max_frame',C.c_uint32),('max_payload',C.c_uint32),('clock',C.c_uint32),
      ('framing',C.c_uint8),('preferred',C.c_uint8),('minimum',C.c_uint8),('maximum',C.c_uint8),('interface',C.c_uint8)]

class LibuvcCapture:
    _MODE_RETRY_ATTEMPTS = 4
    _MODE_RETRY_DELAY_S = 0.10

    def __init__(self,device,width=640,height=480,fps=30):
        self.device,self.width,self.height,self.fps=device,width,height,fps
        self.ctx=C.c_void_p();self.dev=C.c_void_p();self.handle=C.c_void_p();self.stream=C.c_void_p()
        self.ctrl=Control();self.lock=threading.Lock();self.started=False
        self.lib=None;self.kernel_lease=None;self._recommended_sonix_alt=None

    def _resolve_library(self):
        from ..platforms.board import normalize_arch
        vendor = Path(__file__).resolve().parents[2] / 'vendor' / 'libuvc'
        arch = normalize_arch()
        arch_lib = vendor / 'lib' / arch / 'libuvc.so'
        if arch_lib.is_file():
            return arch_lib
        legacy = vendor / 'libuvc.so'
        if legacy.is_file():
            return legacy
        raise RuntimeError(f'libuvc library not found for {arch}: {arch_lib}')

    def _load_library(self):
        self.lib=C.CDLL(str(self._resolve_library()))
        vp=C.c_void_p;pp=C.POINTER(vp);lib=self.lib
        signatures={'uvc_init':([pp,vp],C.c_int),'uvc_get_device_list':([vp,C.POINTER(pp)],C.c_int),
          'uvc_free_device_list':([pp,C.c_uint8],None),'uvc_get_bus_number':([vp],C.c_uint8),
          'uvc_get_device_address':([vp],C.c_uint8),'uvc_ref_device':([vp],None),
          'uvc_open':([vp,pp],C.c_int),'uvc_get_stream_ctrl_format_size':([vp,C.POINTER(Control),C.c_int,C.c_int,C.c_int,C.c_int],C.c_int),
          'uvc_stream_open_ctrl':([vp,pp,C.POINTER(Control)],C.c_int),'uvc_stream_start':([vp,vp,vp,C.c_uint8],C.c_int),
          'uvc_stream_get_frame':([vp,C.POINTER(C.POINTER(Frame)),C.c_int32],C.c_int),
          'uvc_stream_stop':([vp],C.c_int),'uvc_stream_close':([vp],None),'uvc_close':([vp],None),
          'uvc_unref_device':([vp],None),'uvc_exit':([vp],None)}
        for name,(args,ret) in signatures.items():fn=getattr(lib,name);fn.argtypes=args;fn.restype=ret
    def check(self,value,operation):
        if value==-3:
            raise RuntimeError(
                f'libuvc {operation}: -3 (USB 设备权限不足，请在「查找设备」中点击「配置 USB 权限」或运行 sudo ./setup_usb_permissions.sh 后重试)'
            )
        if value<0:raise RuntimeError(f'libuvc {operation}: {value}')
    def _negotiate_mjpeg_mode(self):
        last_rc = 0
        for attempt in range(self._MODE_RETRY_ATTEMPTS):
            last_rc = self.lib.uvc_get_stream_ctrl_format_size(
                self.handle, C.byref(self.ctrl), 7, self.width, self.height, self.fps
            )
            if last_rc >= 0:
                return
            if last_rc != _UVC_ERROR_INVALID_MODE or attempt + 1 >= self._MODE_RETRY_ATTEMPTS:
                break
            time.sleep(self._MODE_RETRY_DELAY_S)
        self.check(last_rc, 'MJPEG mode')
    def prepare(self):
        self._load_library()
        from ..platforms.board.usb import resolve_usb_device
        usb=resolve_usb_device(self.device)
        self._recommended_sonix_alt=recommend_sonix_alt(usb)
        from ..platforms.usb import kernel_driver_lease
        self.kernel_lease=kernel_driver_lease(usb)
        bus,address=int((usb/'busnum').read_text()),int((usb/'devnum').read_text())
        try:
            self.check(self.lib.uvc_init(C.byref(self.ctx),None),'init')
            devices=C.POINTER(C.c_void_p)();self.check(self.lib.uvc_get_device_list(self.ctx,C.byref(devices)),'enumerate')
            try:
                i=0
                while devices[i]:
                    dev=devices[i]
                    if self.lib.uvc_get_bus_number(dev)==bus and self.lib.uvc_get_device_address(dev)==address:
                        self.dev=C.c_void_p(dev);self.lib.uvc_ref_device(self.dev);break
                    i+=1
            finally:
                self.lib.uvc_free_device_list(devices,1)
            if not self.dev:raise RuntimeError(f'UVC device not found at {bus}:{address}')
            self.check(self.lib.uvc_open(self.dev,C.byref(self.handle)),'open')
            self._negotiate_mjpeg_mode()
            with _scoped_sonix_alt_env(self._recommended_sonix_alt):
                self.check(self.lib.uvc_stream_open_ctrl(self.handle,C.byref(self.stream),C.byref(self.ctrl)),'stream open')
            return {'device':self.device,'usb_port':usb.name,'width':self.width,'height':self.height,'fps':self.fps,
                    'encoding':'mjpeg','backend':'libuvc','payload_bytes':self.ctrl.max_payload}
        except BaseException:
            try:
                self.close()
            except Exception:
                pass
            raise
    def start(self):
        with _scoped_sonix_alt_env(self._recommended_sonix_alt):
            self.check(self.lib.uvc_stream_start(self.stream,None,None,0),'start')
        self.started=True
    def read(self,timeout):
        with self.lock:
            if not self.started or not self.stream:
                return None
            frame=C.POINTER(Frame)()
            result=self.lib.uvc_stream_get_frame(self.stream,C.byref(frame),frame_timeout_us(timeout))
            if result==-7:return None
            self.check(result,'read')
            if not frame:return None
            f=frame.contents
            if not f.data or not f.data_bytes:
                return None
            data=C.string_at(f.data,f.data_bytes)
            now,mono_offset=host_now_and_mono_offset_ns()
            finished=f.finished.sec*10**9+f.finished.nsec
            if finished>0:
                finished+=mono_offset
                last_fin=getattr(self,'_last_finished_ns',0)
                if finished<=last_fin:
                    finished=last_fin+1000
                self._last_finished_ns=finished
            return RawUvcFrame(data,int(f.sequence),now,finished,'monotonic','end_of_frame',0)
    def close(self):
        with self.lock:
            errors=[]
            if self.stream:
                if self.started:
                    try:self.lib.uvc_stream_stop(self.stream)
                    except Exception as exc:errors.append(exc)
                try:self.lib.uvc_stream_close(self.stream)
                except Exception as exc:errors.append(exc)
                self.stream=C.c_void_p()
            if self.handle:
                try:self.lib.uvc_close(self.handle)
                except Exception as exc:errors.append(exc)
                self.handle=C.c_void_p()
            if self.dev:
                try:self.lib.uvc_unref_device(self.dev)
                except Exception as exc:errors.append(exc)
                self.dev=C.c_void_p()
            if self.ctx:
                try:self.lib.uvc_exit(self.ctx)
                except Exception as exc:errors.append(exc)
                self.ctx=C.c_void_p()
            self.started=False
            self._last_finished_ns=0
            lease,self.kernel_lease=self.kernel_lease,None
            if lease is not None:
                try:lease.restore()
                except Exception as exc:errors.append(exc)
            if errors:
                raise errors[0]
