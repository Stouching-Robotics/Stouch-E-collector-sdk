"""UMI mode selection and multiplexing; tests use injected devices, no hardware."""
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import pytest
from collector.core.device import DeviceSpec,StreamSpec,SYNC_NONE,SYNC_HW
from collector.core.packet import Packet
from collector.core.sync import SyncService,TriggerCounter
from collector.devices.decxin.device import Decxin
from collector.devices.decxin.sim import FakeNori,LOCATION
from collector.devices.decxin import nori
from collector.devices.umi.device import Umi,TactileCamera


def test_software_mode_configures_free_running_rgb_and_restores_original_mode():
    sdk=FakeNori()
    sdk.video_modes=lambda _: [(nori.MEDIA_MJPG,1280,960,30)]
    camera=Decxin('rgb',device='sim:0',location=LOCATION.format(0),sdk=sdk,
                  sync_mode='software',mode_fps=30)
    report=camera.prepare()
    assert report['trigger_mode']=='none' and report['sync_mode']=='software'
    assert camera.spec.sync==SYNC_NONE
    assert not camera.spec.streams[0].silent_without_pulses
    assert camera.spec.streams[0].pairing=='none'
    camera.start();camera.stop()
    assert 'trigger=0:0' in sdk.calls and not sdk.streaming


class Channel:
    def __init__(self,stream):
        self.name=stream;self.stream=stream;self.seq=0;self.stopped=False
        self.spec=DeviceSpec(type='test',standalone=True,sync=SYNC_NONE,
                             streams=(StreamSpec(stream,'raw',nominal_hz=30),))
    def prepare(self):return {}
    def start(self):return {}
    def read(self,timeout):
        time.sleep(0.002)
        if self.stopped:raise EOFError()
        n=self.seq;self.seq+=1
        return Packet(self.stream,n,time.monotonic_ns(),b'raw','raw',meta={'driver_ts_ns':time.monotonic_ns()})
    def stop(self):self.stopped=True;return {}
    def startup_report(self):return {'first_buffer':{'seq':0}}
    def calibration_assets(self):return ()


def module(mode='software',name='umi1'):
    channels=[Channel(name+'/'+s) for s in ('rgb','tactile_left','tactile_right','state')]
    return Umi(name,sync_mode=mode,rgb_device='',tactile_left='',tactile_right='',
               children=channels,latency_ms=115.719,rgb_offset_ms=37)


def test_composite_keeps_channels_separate_and_stops_all_children():
    umi=module()
    assert umi.prepare()['side'] is None
    assert umi.start()['side'] is None
    seen={umi.read(1).stream for _ in range(20)}
    umi.stop()
    assert seen=={'umi1/'+s for s in ('rgb','tactile_left','tactile_right','state')}
    assert all(c.stopped for c in umi.children)
    assert all(not t.is_alive() for t in umi.threads)
    assert umi.startup_report()['side'] is None


def test_each_host_clock_applies_its_own_offset_without_changing_raw_fields():
    umi=module();service=SyncService([umi],{})
    for stream,delay in [('rgb',-37),('tactile_left',115.719),('tactile_right',115.719),('state',0)]:
        original=Packet('umi1/'+stream,7,10**12,b'exact bytes','raw',meta={'driver_ts_ns':10**12-2_000_000,'driver_ts_source':'start_of_exposure'})
        actual=service.observe(original)
        anchor=original.meta['driver_ts_ns'] if stream=='rgb' else original.host_ns
        assert actual.sync_ns==round(anchor-delay*1e6+(2_500_000 if stream=='rgb' else 0))
        assert actual.host_ns==original.host_ns and actual.payload==original.payload
        assert actual.device_ts==original.device_ts


def test_hardware_mode_is_explicit_and_rgb_uses_trigger_clock_only():
    umi=module('hardware','umi2');service=SyncService([umi],{})
    assert umi.spec.sync==SYNC_HW
    assert umi.spec.notes['side'] is None
    assert service.roles['umi2_rgb']['kind']=='trigger'
    assert service.roles['umi2/tactile_left']['kind']=='host'
    service.source_times[15]=123456
    service.source_exposures[15]=1000
    packet=Packet('umi2/rgb',99,10**12,b'raw','raw',meta={'source_trigger_id':15})
    assert service.observe(packet).sync_ns==2123456
    assert Decxin('rgb',device='x',sync_mode='hardware').spec.streams[0].silent_without_pulses


def test_rgb_midpoint_does_not_treat_end_of_frame_as_exposure_start():
    service=SyncService([module()],{})
    packet=Packet('umi1/rgb',0,10**12,b'raw','raw',
                  meta={'driver_ts_ns':10**12,'driver_ts_source':'end_of_frame'})
    with pytest.raises(ValueError,match='start-of-exposure'):
        service.observe(packet)


def test_linux_libuvc_software_umi_skips_start_of_exposure_midpoint_shift(monkeypatch):
    monkeypatch.setattr('collector.devices.umi.device.sys.platform', 'linux')
    monkeypatch.delenv('COLLECTOR_DECXIN_BACKEND', raising=False)
    umi=Umi('umi1',sync_mode='software',rgb_device='/dev/video5',
            tactile_left='/dev/video1',tactile_right='/dev/video3',
            rgb_offset_ms=10,rgb_exposure_us=5000)
    assert umi.spec.notes['software_clocks']['umi1_rgb']['exposure_midpoint_us'] == 0
    service=SyncService([umi],{})
    packet=Packet('umi1/rgb',0,10**12,b'raw','raw',
                  meta={'driver_ts_ns':10**12,'driver_ts_source':'end_of_frame'})
    observed=service.observe(packet)
    assert observed.sync_ns == 10**12 + 10_000_000


@pytest.mark.parametrize('source_first',[1,4])
@pytest.mark.parametrize('umi_name',['umi1','umi_left'])
def test_hardware_pairing_keeps_trigger_identity_and_untimed_startup(tmp_path,source_first,umi_name):
    import json
    from collector.core.device import SYNC_SOURCE
    from collector.core.recorder import EpisodeWriter,atomic_json
    from collector.sdk import Episode
    from collector.devices.umi.pairing import inspect_hardware
    source=SimpleNamespace(name='ego',spec=DeviceSpec(
        type='ego_yctc',standalone=True,sync=SYNC_SOURCE,
        streams=(StreamSpec('ego/stereo','h264',nominal_hz=30,pairing='source'),),
        notes={'software_clock':{'kind':'exposure','exposure_meta':'left_exposure_us'}}))
    rgb_stream=umi_name+'/rgb'
    umi=Umi(umi_name,side='left' if umi_name=='umi_left' else None,
            sync_mode='hardware',rgb_device='',tactile_left='',tactile_right='',
            children=[Channel(rgb_stream)],rgb_exposure_us=5000)
    config={'calibration':{'camera_payload_crc32':123,'capture':{'width':64,'height':32,'fps':30},
            'measurements':{'1000':{'camera_receive_delay_ms':100}}},'pair_tolerance_ms':100}
    reports={'ego':{'prepare':{'camera_identity':{'payload_crc32':123},
             'capture':{'width':64,'height':32,'fps':30},'requested_exposure_us':1000}}}
    streams={x.name:{'encoding':x.encoding} for d in (source,umi) for x in d.spec.streams}
    root=tmp_path/'episode'
    writer=EpisodeWriter(root,manifest={'streams':streams,'device_reports':reports},
                         streams=[x for d in (source,umi) for x in d.spec.streams])
    base=10**12
    for trigger in range(source_first,13):
        exposure=9000 if trigger<=2 else 1000
        host=base+trigger*33_333_000+100_000_000+exposure*500
        writer.append(Packet('ego/stereo',trigger-source_first,host,b'source','h264',
             device_ts=trigger*33333,trigger_id=trigger,
             meta={'left_exposure_us':exposure,'driver_ts_ns':host}),phase='run')
    for trigger in range(2,13):
        if trigger in (7,9):continue
        host=base+trigger*33_333_000+5_000_000
        native_seq=trigger if trigger<9 else trigger-1
        writer.append(Packet(rgb_stream,native_seq,host,b'rgb','raw',
             meta={'source_trigger_id':native_seq,'driver_ts_ns':host}),phase='run')
    writer.finish(errors=[],extra={})
    service=SyncService([source,umi],config);service.configure(reports)
    anchor={'seq':2,'driver_ts_ns':base+2*33_333_000+5_000_000}
    result=service.finalize(root,trigger_anchors={umi_name+'_rgb':anchor})
    manifest=json.loads((root/'manifest.json').read_text());manifest['software_sync']=result
    atomic_json(root/'manifest.json',manifest)
    frames=list(Episode(root).frames())
    assert len(frames)==13-source_first
    assert result['pairing_methods'][rgb_stream]=='trigger_id'
    for frame in frames:
        trigger=frame.camera.trigger_id;rgb=frame.samples[rgb_stream]
        if trigger in (1,7,9):
            assert rgb is None  # Wide software tolerance must not borrow adjacent hardware frames.
        else:
            assert rgb.meta['source_trigger_id']==trigger and rgb.trigger_id==trigger
            if trigger==2:
                assert frame.camera.sync_ns is None and rgb.sync_ns is None
            else:
                assert rgb.sync_ns-frame.camera.sync_ns==2_000_000
    check=inspect_hardware(root,'ego/stereo',rgb_stream,first_buffer=anchor,
                           first_trigger=2,source_exposure_us=1000)
    assert not check['passed'] and check['missing_after_startup']==[7,9]
    assert check['hidden_trigger_gaps']==[9]
    assert check['first_source_trigger']==source_first


@pytest.mark.parametrize('profile_name,aliases',[
    ('umi1_software',['umi1']),('umi2_software',['umi2']),
    ('umi1_hardware',['umi1']),('umi2_hardware',['umi2']),
    ('ego_two_umis_hardware',['umi1','umi2']),
    ('ego_two_umis_hardware_legacy9',['umi_left','umi_right']),
    ('umi_left_software',['umi_left']),('umi_right_software',['umi_right']),
    ('umi_left_hardware',['umi_left']),('umi_right_hardware',['umi_right']),
])
def test_current_and_legacy_profiles_build_without_whole_unit_sides(profile_name,aliases):
    from collector.core import registry
    from collector.core.profile import Profile,validate_combination
    profile=Profile.load(Path(__file__).resolve().parents[1]/'profiles'/f'{profile_name}.json')
    devices=[registry.create(entry.type,entry.name,entry.options) for entry in profile.devices]
    validate_combination(device.spec for device in devices)
    umis=[device for device in devices if device.spec.type=='umi']
    assert [device.name for device in umis]==aliases
    for device in umis:
        assert device.side is None and device.spec.notes['side'] is None
        channels=['rgb','tactile_left','tactile_right','state']
        if profile_name=='ego_two_umis_hardware':
            channels.append('stereo')
        assert {stream.name for stream in device.spec.streams}=={device.name+'/'+channel for channel in channels}
        tactile=[child for child in device.children if isinstance(child,TactileCamera)]
        assert [child.expected_side for child in tactile]==['left','right']


def test_tactile_calibrations_keep_component_sides_and_unit_identity():
    for name,serial in [('umi1','ESP-A'),('umi2','ESP-B')]:
        identity={'controller_serial':serial,'bound_stereo_serial':'camera-'+serial}
        umi=Umi(name,sync_mode='software',rgb_device='rgb',tactile_left='left',
                tactile_right='right',identity=identity)
        raw_by_side={}
        for child in umi.children:
            if isinstance(child,TactileCamera):
                raw=(serial+':'+child.expected_side).encode()
                raw_by_side[child.expected_side]=raw
                child.calibration=SimpleNamespace(raw=raw,metadata={
                    'side':child.expected_side,'device_type':'bevel'})
        assets=umi.calibration_assets()
        assert {asset.name for asset in assets}=={
            side+'/'+filename for side in ('tactile_left','tactile_right')
            for filename in ('flash.bin','flash.json')}
        for asset in assets:
            side=asset.identity['side']
            assert asset.name.startswith('tactile_'+side+'/')
            assert asset.identity['umi']==identity
            if asset.name.endswith('.bin'):
                assert asset.data==raw_by_side[side]


@pytest.mark.parametrize('side',['left','right'])
def test_tactile_flash_side_mismatch_still_rejects_startup(monkeypatch,side):
    from collector.core.packet import CaptureError
    from collector.devices.umi import calibration
    monkeypatch.setattr(calibration,'read_calibration',lambda _:SimpleNamespace(
        metadata={'side':'right' if side=='left' else 'left'}))
    camera=TactileCamera('tactile','device','umi1/tactile_'+side,
        capture=SimpleNamespace(prepare=lambda:pytest.fail('wrong sensor must not open')),
        expected_side=side)
    with pytest.raises(CaptureError,match='Flash side'):
        camera.prepare()


def test_two_side_free_units_record_and_read_back_exact_raw_packets(tmp_path,fast,quiet_log):
    from conftest import raw_session as run_session
    from collector.devices.sim import SimSource
    from collector.sdk import Episode
    sent={}
    class TaggedChannel(Channel):
        def read(self,timeout):
            packet=super().read(timeout)
            packet=replace(packet,payload=f'{packet.stream}:{packet.seq}'.encode(),
                           device_ts=packet.seq*33333,device_clock='test_us')
            sent[packet.stream,packet.seq]=packet
            return packet
    devices=[SimSource(hz=100)]
    for name in ('umi1','umi2'):
        children=[TaggedChannel(name+'/'+channel) for channel in ('rgb','tactile_left','tactile_right','state')]
        devices.append(Umi(name,sync_mode='software',rgb_device='',tactile_left='',
                           tactile_right='',children=children))
    root=tmp_path/'side_free'
    manifest=run_session(devices,root,duration_s=.05,settings=fast,log=quiet_log)
    assert manifest['status']=='complete',manifest['errors']
    assert manifest['schema']=='collector-episode/1'
    assert len(manifest['streams'])==9
    episode=Episode(root)
    for device in devices[1:]:
        assert manifest['device_reports'][device.name]['prepare']['side'] is None
        for spec in device.spec.streams:
            packets=list(episode.packets(spec.name))
            assert packets
            for packet in packets:
                assert packet==sent[packet.stream,packet.seq]


def test_trigger_counter_distinguishes_driver_gap_from_camera_missing_pulse():
    counter=TriggerCounter({'seq':2,'driver_ts_ns':1_000_000_000},2,30)
    assert counter.update(2,1_000_000_000)['trigger_id']==2
    assert counter.update(3,1_033_333_333)['trigger_id']==3
    known=counter.update(5,1_100_000_000)
    assert known['trigger_id']==5 and known['hidden_missing']==[]
    hidden=counter.update(6,1_166_666_667)
    assert hidden['trigger_id']==7 and hidden['hidden_missing']==[6]
    assert counter.update(7,1_200_000_000)['trigger_id']==8


def test_tactile_camera_uses_monotonic_driver_timestamp_for_host_ns():
    from collector.transports.libuvc import RawUvcFrame
    frames=[
        RawUvcFrame(b'\xff\xd8f0\xff\xd9',0,1_150_000_000,1_000_000_000,'monotonic','end_of_frame',0),
        RawUvcFrame(b'\xff\xd8f1\xff\xd9',1,1_150_100_000,1_033_333_000,'monotonic','end_of_frame',0),
    ]
    it=iter(frames)
    cam=TactileCamera('umi1_tactile_right','dev','umi1/tactile_right',
                      capture=SimpleNamespace(read=lambda _t: next(it),close=lambda:None))
    p0=cam.read(0.1)
    p1=cam.read(0.1)
    assert p0.host_ns==1_000_000_000
    assert p1.host_ns==1_033_333_000
    assert p0.meta['python_recv_ns']==1_150_000_000
    assert p1.host_ns-p0.host_ns==33_333_000


def test_controller_subprocess_survives_parent_stall_without_time_gap():
    import os,pty,select,threading
    pytest.importorskip('serial')
    from collector.devices.umi.device import Controller

    master_fd,slave_fd=pty.openpty()
    slave_path=os.ttyname(slave_fd)
    stop_emu=threading.Event()

    def emu():
        buf=b''
        idx=0
        while not stop_emu.is_set():
            r,_,_=select.select([master_fd],[],[],0.02)
            if not r:
                continue
            try:
                chunk=os.read(master_fd,256)
            except OSError:
                break
            if not chunk:
                break
            buf+=chunk
            while b'?' in buf:
                _,buf=buf.split(b'?',1)
                idx+=1
                reply=f'STATE ST=0 RAW={9800+idx} PCT=12 Z=9876 L=12003 MI=0\r\n'.encode()
                os.write(master_fd,reply)

    emu_thread=threading.Thread(target=emu,daemon=True)
    emu_thread.start()
    ctrl=Controller('umi1_state',slave_path,'umi1/state',use_subprocess=True)
    try:
        prep=ctrl.prepare()
        assert prep['isolated_process'] is True
        started=ctrl.start()
        assert started['isolated_process'] is True

        packets=[ctrl.read(1.0) for _ in range(3)]
        # Simulate a 150 ms main-process GIL/UI stall while the isolated worker keeps polling.
        time.sleep(0.15)
        while len(packets)<10:
            packets.append(ctrl.read(1.0))

        report=ctrl.stop()
        assert report['isolated_process'] is True
        assert report['queries']>=10
        assert [p.seq for p in packets]==list(range(len(packets)))
        assert all(p.meta['PCT']==12 and p.meta['ST']==0 for p in packets)
        period_ms=1000.0/ctrl.POLL_HZ
        gaps_ms=[(packets[i].host_ns-packets[i-1].host_ns)/1e6 for i in range(1,len(packets))]
        assert max(gaps_ms)<max(40.0,period_ms*1.8),f'unexpected gap during parent stall: {gaps_ms}'
        assert min(gaps_ms)>period_ms*0.45,f'unexpected burst pair: {gaps_ms}'
    finally:
        stop_emu.set()
        if not ctrl.stopped:
            ctrl.stop()
        emu_thread.join(timeout=1.0)
        for fd in (master_fd,slave_fd):
            try:os.close(fd)
            except OSError:pass


def test_controller_subprocess_reports_open_failure_cleanly():
    pytest.importorskip('serial')
    from collector.core.packet import CaptureError
    from collector.devices.umi.device import Controller

    ctrl=Controller('umi1_state','/dev/nonexistent_esp32_port_xyz','umi1/state',use_subprocess=True)
    with pytest.raises(CaptureError):
        ctrl.prepare()
    assert ctrl._proc is None


def test_umi_stop_stops_all_children_in_parallel():
    from collector.core.device import DeviceSpec, StreamSpec
    from collector.devices.umi.device import Umi

    class SlowChild:
        def __init__(self, name, stream, encoding):
            self.name = name
            self.spec = DeviceSpec(
                type="test",
                standalone=True,
                sync="none",
                streams=(StreamSpec(stream, encoding, 30),),
            )
            self.stopped_at = None

        def stop(self):
            time.sleep(0.25)
            self.stopped_at = time.monotonic()
            return {"closed": True}

        def startup_report(self):
            return {}

    rgb = SlowChild("umi1_rgb", "umi1/rgb", "mjpeg")
    tl = SlowChild("umi1_tactile_left", "umi1/tactile_left", "mjpeg")
    tr = SlowChild("umi1_tactile_right", "umi1/tactile_right", "mjpeg")
    st = SlowChild("umi1_state", "umi1/state", "esp32_state")
    umi = Umi(
        "umi1",
        sync_mode="software",
        rgb_device="/dev/video0",
        tactile_left="/dev/video1",
        tactile_right="/dev/video2",
        children=(rgb, tl, tr, st),
    )

    t0 = time.monotonic()
    report = umi.stop()
    elapsed = time.monotonic() - t0
    assert elapsed < 0.65
    for child in (rgb, tl, tr, st):
        assert child.stopped_at is not None
        assert report["children"][child.name]["stop"] == {"closed": True}
