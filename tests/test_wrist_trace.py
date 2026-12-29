"""Offline only. No camera/USB device is opened."""
from pathlib import Path
from dataclasses import replace
from types import SimpleNamespace
import ctypes as C
import json
import threading
import time
import struct
import pytest
from collector.core import wrist_trace as diag
from collector.core.profile import Settings
from collector.core.session import run_session
from collector.devices.sim import SimModule, SimSource
from test_ego import sei_frame

import platform
import shutil
import subprocess
import sys
import tarfile

ROOT = Path(__file__).resolve().parents[1]
VENDOR = ROOT / 'vendor/libuvc'
LIB = VENDOR / 'lib' / platform.machine() / 'libuvc.so'
pytestmark = pytest.mark.skipif(sys.platform != 'linux' or not LIB.exists(),
                                reason="Linux libuvc transport")


@pytest.fixture(scope='module')
def native(tmp_path_factory):
    if not shutil.which('cc') or not Path('/usr/include/libusb-1.0/libusb.h').exists():
        pytest.skip('requires cc and libusb headers')
    folder = tmp_path_factory.mktemp('wrist')
    headers = folder / 'libuvc'
    headers.mkdir()
    with tarfile.open(VENDOR / 'source.tar.gz') as archive:
        (folder / 'utlist.h').write_bytes(archive.extractfile('libuvc/include/utlist.h').read())
        for name in ('libuvc.h', 'libuvc_internal.h', 'libuvc_config.h.in'):
            (headers / name).write_bytes(archive.extractfile('libuvc/include/libuvc/'+name).read())
    (headers / 'libuvc_config.h').write_text('#define LIBUVC_VERSION_INT 7\n')
    for name, flags in [('wrist_camera', ['-shared','-fPIC']), ('wrist_ring', ['-rdynamic']),
                        ('wrist_fill', ['-rdynamic'])]:
        subprocess.run(['cc','-O2',*flags,'-I'+str(folder),'-I/usr/include/libusb-1.0',
                        str(ROOT / 'tests' / (name+'.c')), '-o',str(folder/name),
                        '-ldl','-pthread'],check=True)
    subprocess.run([str(folder/'wrist_ring'),str(LIB),str(folder/'usb.ring')],check=True)
    return folder


def test_fill_payloads_timing_and_quotas(native):
    subprocess.run([str(native / 'wrist_fill'), str(LIB)], check=True)


def test_packet_roundtrip(tmp_path, native):
    buf=bytearray((native/'usb.ring').read_bytes())
    ring=diag.UsbRing.__new__(diag.UsbRing)
    ring.buf=buf
    ring.ptr=None
    ring.lib=SimpleNamespace(rv_wrist_sealed=lambda _:True)
    info=ring.save(tmp_path,'wrist1',0,10**16)
    p=tmp_path/info['file']
    diag.summarize(p)
    records=list(diag.records(p))
    assert [r['ordinal'] for r,_ in records]==list(range(236,300))
    assert [r['seq'] for r,_ in records if r['event']=='err_eof']==[53920,53921]
    assert [r['evicted_seq'] for r,_ in records if r['event']=='fifo_overwrite']==[53923,53924]
    assert [r['flags'] for r,_ in records if r.get('err')]==[0xce,0xcf]
    assert [r['pts'] for r,_ in records if r.get('err')]==[321000000,321244000]
    assert all(len(raw)==r['stored'] for r,raw in records)
    assert all(raw[12:]==b'\xff\xd8\x01\x02\xff\xd9' for r,raw in records if r['event']=='packet')
    assert len(list((tmp_path/'wrist1.events.jsonl').open()))==64
    p.write_bytes(p.read_bytes()[:-10])
    with pytest.raises((ValueError,struct.error)):
        list(diag.records(p))


def test_host_attach(tmp_path,monkeypatch):
    lib=C.CDLL(str(LIB))
    stream=C.create_string_buffer(65536)
    cap=SimpleNamespace(lib=lib,stream=C.addressof(stream))
    monkeypatch.setattr(diag,'SLOTS',8)
    r=diag.UsbRing(cap)
    assert r.early() is None
    r.cutoff(123)
    r.cutoff(999)  # must not extend cutoff
    assert struct.unpack_from('<QQI',r.buf)==(0,123,8)
    with pytest.raises(RuntimeError):
        r.save(tmp_path,'test',0,1000)


def test_early_trigger_propagates_and_preserves_event(tmp_path):
    logs=[]
    tr=diag.Trace('005.pending',logs.append,tmp_path/'diag')
    cutoffs={'wrist1':[],'wrist2':[]}
    t0=time.monotonic_ns()-500_000_000
    class FakeRing:
        def __init__(self,name,hit):
            self.name,self.hit=name,hit
        def early(self):
            return self.hit
        def cutoff(self,end):
            cutoffs[self.name].append(end)
        def save(self,folder,name,begin,end):
            return dict(file=f'{name}.rvuvc',begin=begin,end=end)
    tr.usb['wrist1']=FakeRing('wrist1',(t0,'pts_fallback',217089,1))
    tr.usb['wrist2']=FakeRing('wrist2',(t0+800_000_000,'bad_soi_end',217111,0x8e))
    tr.poll_early()
    assert tr.event_ns==t0
    assert tr.end==t0+diag.POST_NS
    assert cutoffs['wrist1']==[t0+diag.POST_NS]
    assert cutoffs['wrist2']==[t0+diag.POST_NS]
    assert tr.early_trigger==dict(device='wrist1',event='pts_fallback',seq=217089,detail=1,mono_ns=t0)
    # Later fatal SDK timeout must NOT overwrite the earlier event_ns/end!
    tr.trigger('wrist1/image: no data for 5s')
    assert tr.event_ns==t0
    assert tr.end==t0+diag.POST_NS
    assert tr.fatal_reason=='wrist1/image: no data for 5s'
    res=tr.save(['wrist1/image: no data for 5s'],{},False)
    doc=json.loads((Path(res['path'])/'incident.json').read_text())
    assert doc['event_ns']==t0
    assert doc['early_trigger']['event']=='pts_fallback'
    assert doc['fatal_reason']=='wrist1/image: no data for 5s'
    assert any('early trigger' in m for m in logs)


def test_no_snapshot_on_success(tmp_path,monkeypatch):
    monkeypatch.setattr(diag,'ROOT',tmp_path/'diag')
    m=run_session([SimSource(),SimModule('wrist1',type_name='decxin')],tmp_path/'001.pending',
        duration_s=.2,settings=Settings(quiet_s=.04,drain_s=.04),storage={'format':'raw'})
    assert m['status']=='complete'
    assert 'wrist_diagnostics' not in m and not diag.ROOT.exists()


class Source(SimSource):
    def read(self,timeout):
        p=super().read(timeout)
        return replace(p,encoding='h264',payload=sei_frame(p.trigger_id))


class Wrist(SimModule):
    def read(self,timeout):
        p=super().read(timeout)
        return replace(p,encoding='mjpeg',meta={'driver_ts_ns':p.host_ns})


def test_real_time_pre_and_post(tmp_path,monkeypatch):
    monkeypatch.setenv('COLLECTOR_WRIST_DIAGNOSTICS','1')
    monkeypatch.setattr(diag,'ROOT',tmp_path/'diag')
    monkeypatch.setattr(diag.Trace,'attach',lambda *_:None)
    src=Source(hz=30)
    src.spec=replace(src.spec,streams=(replace(src.spec.streams[0],encoding='h264'),))
    arms=[Wrist(f'wrist{n}',type_name='decxin',hz=30,drop_seq=100) for n in (1,2)]
    for dev in arms:
        dev.spec=replace(dev.spec,streams=(replace(dev.spec.streams[0],encoding='mjpeg'),))
    m=run_session([src,*arms],tmp_path/'002.pending',duration_s=12,
        settings=Settings(quiet_s=.04,drain_s=.05,fail_fast_on_gap=True),storage={'format':'raw'})
    assert m['status']=='failed' and 'sequence discontinuity' in m['errors'][0]
    folder=Path(m['wrist_diagnostics']['path'])
    doc=json.loads((folder/'incident.json').read_text())
    assert doc['status']=='saved'
    frames=[json.loads(row) for row in (folder/'frames.jsonl').read_text().splitlines()]
    data=(folder/'ego.h264').read_bytes()
    for stream,stat in doc['frames'].items():
        before=(doc['event_ns']-stat['first_ns'])/1e9
        after=(stat['last_ns']-doc['event_ns'])/1e9
        print('observed seconds',stream, before,after, 'saved rows',stat['count'])
        assert 2.8<before<=3 and 2.8<after<=3
        assert m['counts'][stream]<110
    assert len(doc['frames'])==3
    assert all(doc['begin_ns']<=r['ns']<=doc['end_ns'] for r in frames)
    for r in frames:
        if r['stream']=='ego/stereo':
            assert r['pulses'][0]['left']==r['trigger_id']
            assert r['pulses'][0]['pwm_rise_us']==123430
            assert data[r['offset']:r['offset']+r['size']]==sei_frame(r['trigger_id'])


def test_cancel_and_storage_failure(tmp_path,monkeypatch):
    tr=diag.Trace('003.pending',print,tmp_path/'diag')
    cancel=threading.Event()
    start=time.monotonic()
    tr.trigger('first')
    tr.trigger('second')
    cancel.set()
    tr.wait_tail(cancel)
    assert time.monotonic()-start<.3 and tr.reason=='first'
    monkeypatch.setattr(diag.shutil,'disk_usage',lambda _:SimpleNamespace(free=10))
    assert tr.save([],{},True)['status']=='error'
    assert not list(tr.root.iterdir())


def test_watchdog_stall_recovery_and_later_failure(tmp_path, monkeypatch):
    """Injected GIL hold. No signal is sent to a camera or to another process."""
    from collector.core import stall_watch as sw
    import signal
    lib=C.CDLL(str(LIB))
    stream=C.create_string_buffer(65536)
    monkeypatch.setattr(diag,'SLOTS',128)
    cap=SimpleNamespace(lib=lib,stream=C.addressof(stream))
    tr=diag.Trace('099.pending',print,tmp_path/'diag')
    tr.usb['wrist1']=diag.UsbRing(cap)
    tr.start_watch(SimpleNamespace(name='ego'))
    assert tr.watch.active and tr.watch.capacity==24
    def feed(n):
        for k in ('wrist1/image','ego/stereo'):
            tr.observe(SimpleNamespace(seq=n,stream=k,encoding='mjpeg' if k.startswith('w') else 'h264',
                host_ns=time.monotonic_ns(),trigger_id=n,device_ts=None,payload=b'',meta={}))
    for n in range(1,14):
        feed(n)
    assert not tr.has_event()
    C.PyDLL(None).usleep(165000)
    feed(14)
    tr.stop_watch()
    assert tr.has_event() and tr.event_ns is None
    assert lib.rv_signal_free(signal.SIGRTMIN+7)
    assert b'test_watchdog_stall_recovery_and_later_failure' in tr.watch.stack_bytes
    assert b'wchan ' in tr.watch.stack_bytes
    assert tr.watch.event_count==2
    assert all(x['gap_ns']>=80_000_000 for x in tr.watch.events)
    # Model a later fatal error without waiting for the entire raw window to elapse.
    monkeypatch.setattr(diag,'PRE_NS',1)
    tr.trigger('later failure')
    struct.pack_into('<I',tr.usb['wrist1'].buf,28,1)
    f=Path(tr.save(['later failure'],{},False)['path'])
    info=json.loads((f/'incident.json').read_text())
    assert info['reason']=='later failure'
    assert info['stalls']['total_gaps']==2 and info['stalls']['threshold_ms']==80
    assert (f/'stacks.log').stat().st_size
    assert (f/'first-stall'/'incident.json').exists()


def test_threshold_not_triggered_during_warmup(tmp_path, monkeypatch):
    lib=C.CDLL(str(LIB))
    stream=C.create_string_buffer(65536)
    monkeypatch.setattr(diag,'SLOTS',32)
    tr=diag.Trace('099.pending',print,tmp_path/'diag')
    tr.usb['wrist1']=diag.UsbRing(SimpleNamespace(lib=lib,stream=C.addressof(stream)))
    tr.start_watch(SimpleNamespace(name='ego'))
    assert tr.watch.active
    packet=SimpleNamespace(seq=1,stream='wrist1/image',encoding='mjpeg',host_ns=1,
                   trigger_id=1,device_ts=None,payload=b'0',meta={})
    tr.observe(packet)
    time.sleep(.13)
    tr.observe(packet)
    tr.stop_watch()
    assert not tr.has_event() and not tr.watch.stack_bytes

@pytest.mark.parametrize("mode,hz,sync,kind", [
    (0,30,"hardware","extra"), (1,30,"hardware","ambiguous"),
    (2,30,"hardware","tail"), (3,30,"hardware","error_pair"),
    (0,60,"hardware",None), (0,30,"software",None),
])
def test_audit_without_diagnostic_capture(native, tmp_path, monkeypatch, mode, hz, sync, kind):
    # An ordinary SDK take, with no service-specific suffix or board override.
    monkeypatch.delenv("COLLECTOR_WRIST_DIAGNOSTICS", raising=False)
    monkeypatch.setattr(diag, "ROOT", tmp_path / "diagnostics")
    shim = C.CDLL(str(native / "wrist_camera"))
    shim.fake_camera.argtypes = [C.c_char_p]
    shim.fake_camera.restype = C.c_void_p
    shim.fake_emit.argtypes = [C.c_void_p, C.c_int]
    shim.fake_emit.restype = None
    lib = C.CDLL(str(LIB))
    lib.uvc_stream_close.argtypes = [C.c_void_p]
    lib.uvc_stream_close.restype = None

    class Device(SimModule):
        sync_mode = sync
        width, height = 1280, 960
        def prepare(self):
            self.cap = SimpleNamespace(lib=lib,stream=shim.fake_camera(bytes(LIB)))
            self._hybrid = SimpleNamespace(_uvc=self.cap)
            return super().prepare()
        def start(self):
            if kind:
                assert len(self.cap._trace_owner.buf) == diag.RING_HEADER
            shim.fake_emit(self.cap.stream, mode)
            return super().start()
        def stop(self):
            lib.uvc_stream_close(self.cap.stream)
            return super().stop()

    device = Device("wrist1", type_name="decxin", hz=hz)
    result = run_session([SimSource(hz=hz), device], tmp_path / "001", duration_s=.22,
                         settings=Settings(quiet_s=.04,drain_s=.04,fail_fast_on_gap=True),
                         storage={"format":"raw"})
    assert "wrist_diagnostics" not in result and not diag.ROOT.exists()
    audit = result["device_reports"]["wrist1"].get("frame_guard")
    if kind:
        assert audit["event_count"] == (2 if kind == "error_pair" else 1)
        assert audit["max_fill_consec"] == 3
        assert audit["filled_frames"] == audit["filled_events"] == int(kind == "error_pair")
        assert audit["fill_rejected"] == 0
        if kind == "error_pair":
            event = audit["recent"][1]
            assert event["kind"] == "fill" and event["filled_seq_start"] == 12
            assert event["missing_frames"] == 1 and event["error_packets"] == 2
        assert audit["recent"][0]["kind"] == kind
        assert audit["extra_frames"] == int(kind == "extra")
        assert audit["error_pairs"] == int(kind == "error_pair")
    else:
        assert audit is None
    if kind in ("ambiguous", "tail"):
        assert result["status"] == "failed"
        assert any("unresolved short frame" in e for e in result["errors"])
    else:
        assert result["status"] == "complete", result["errors"]
