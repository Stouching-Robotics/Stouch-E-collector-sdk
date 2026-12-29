"""Shared-source eleven-stream recordings and fault injection, no hardware."""
import queue
import threading
import time

import pytest

from collector.core.device import DeviceSpec,StreamSpec,SYNC_HW
from collector.core.packet import Packet
from conftest import raw_session as run_session
from collector.devices.ego_yctc.device import EgoYctc
from collector.devices.ego_yctc.v4l2 import RawV4l2Frame
from collector.devices.umi.device import Umi
from collector.sdk import Episode,record
from test_calibration_api import snapshot
from test_ego import FakeControl,FakeCapture,sei_frame
from test_umi import Channel


def test_external_stereo_never_switches_to_internal_or_becomes_a_source():
    events=[]
    device=EgoYctc('umi1_stereo',stream='umi1/stereo',trigger_mode='external',settle_s=0,
                  control=FakeControl(events),capture=FakeCapture(events,first_trigger=4))
    assert device.spec.sync==SYNC_HW and not device.spec.standalone
    assert device.spec.streams[0].pairing=='trigger_id'
    assert device.spec.streams[0].silent_without_pulses
    device.prepare();device.start()
    packet=device.read(.1)
    device.stop()
    assert 'mode:internal' not in events
    assert packet.trigger_id==4 and packet.meta['source_trigger_id']==4
    assert packet.payload==sei_frame(4)


def test_untriggered_follower_data_prevents_starting_the_source(tmp_path,fast,quiet_log):
    source_events=[];follower_events=[]
    source=EgoYctc(control=FakeControl(source_events),capture=FakeCapture(source_events),settle_s=0,warmup=False)
    follower=EgoYctc('follower',device='fake_follower',stream='follower/stereo',trigger_mode='external',settle_s=0,
        control=FakeControl(follower_events),capture=FakeCapture(follower_events))
    manifest=run_session([source,follower],tmp_path/'isolation',duration_s=.03,settings=fast,log=quiet_log)
    assert manifest['status']=='failed'
    assert 'STREAMON' not in source_events
    assert any('before the sync source' in error for error in manifest['errors'])


def test_duplicate_camera_paths_are_rejected_before_opening_any_device(tmp_path,monkeypatch):
    from collector.core import registry
    target=tmp_path/'video';target.touch()
    alias=tmp_path/'by-path';alias.symlink_to(target)
    monkeypatch.setattr(registry,'create',lambda *a:pytest.fail('must reject before creating devices'))
    from collector.core.profile import Profile
    profile=Profile.from_dict({'devices':[
        {'type':'ego_yctc','name':'ego','options':{'device':str(target)}},
        {'type':'umi','name':'umi1','options':{'stereo_device':str(alias)}}]})
    with pytest.raises(ValueError,match='same stereo camera'):
        record(profile,tmp_path/'not_created',duration_s=1)
    assert not (tmp_path/'not_created').exists()


class Rig:
    def __init__(self,missing=None):
        self.missing=missing
        self.events=[];self.cameras={};self.rgbs={};self.original={}
        self.halt=threading.Event();self.thread=None
        self.base=10**12

    def emit(self):
        trigger=1
        while not self.halt.wait(.004):
            start=self.base+trigger*33_334_000
            for name,capture in self.cameras.items():
                first={'ego':4,'umi1':2,'umi2':3}[name]
                if trigger<first or (name=='umi1' and trigger==self.missing):continue
                exposure=1000 if name=='ego' else (1500+500*(trigger%2) if name=='umi1' else 3000)
                payload=sei_frame(trigger,exposure_us=exposure)
                raw=RawV4l2Frame(payload,capture.seq,start+100_000_000,start+100_000_000,
                                'monotonic','end_of_frame',0)
                self.original[name,trigger]=raw
                capture.seq+=1;capture.frames.put(raw)
            if trigger>=2:
                for rgb in self.rgbs.values():
                    stamp=start+5_000_000
                    rgb.frames.put(Packet(rgb.stream,trigger,stamp,b'RGB'+bytes([trigger%256]),'raw',
                        meta={'driver_ts_ns':stamp,'driver_ts_source':'start_of_exposure'}))
            trigger+=1


class TriggeredCapture:
    def __init__(self,rig,name):
        self.rig,self.name=rig,name
        self.frames=queue.Queue();self.seq=0;self.started=False
        rig.cameras[name]=self

    def prepare(self):return {'width':64,'height':32,'fps':30,'encoding':'h264'}
    def start(self):
        self.started=True;self.rig.events.append(self.name+':start')
        if self.name=='ego':
            assert all(camera.started for camera in self.rig.cameras.values())
            self.rig.thread=threading.Thread(target=self.rig.emit,daemon=True);self.rig.thread.start()
    def read(self,timeout):
        try:return self.frames.get(timeout=timeout)
        except queue.Empty:return None
    def close(self):
        self.rig.events.append(self.name+':stop')
        if self.name=='ego':
            self.rig.halt.set()
            if self.rig.thread:self.rig.thread.join(1)


class TriggeredRgb(Channel):
    def __init__(self,rig,name):
        super().__init__(name+'/rgb')
        self.rig=rig;self.frames=queue.Queue();self.first=None
        self.spec=DeviceSpec(type='test',standalone=False,sync=SYNC_HW,
            streams=(StreamSpec(self.stream,'raw',nominal_hz=30,silent_without_pulses=True),))
        rig.rgbs[name]=self
    def read(self,timeout):
        if self.stopped:raise EOFError()
        try:packet=self.frames.get(timeout=timeout)
        except queue.Empty:raise TimeoutError() from None
        if self.first is None:self.first={'seq':packet.seq,'driver_ts_ns':packet.meta['driver_ts_ns']}
        return packet
    def startup_report(self):return {'first_buffer':self.first}


@pytest.mark.parametrize('missing',[None,7])
def test_full_eleven_stream_session_and_final_trigger_association(tmp_path,fast,quiet_log,missing):
    rig=Rig(missing)
    class Control(FakeControl):
        def __init__(self,name):super().__init__([]);self.name=name
        def set_output_mode(self,mode):
            rig.events.append(self.name+':'+mode)
            return super().set_output_mode(mode)
        def read_calibration(self):return snapshot('CAM-'+self.name)
    source=EgoYctc(device='fake_ego',control=Control('ego'),capture=TriggeredCapture(rig,'ego'),settle_s=0,
                   width=64,height=32,require_calibration=True,warmup=False)
    devices=[source]
    for name in ('umi1','umi2'):
        stereo=EgoYctc(name+'_stereo',device='fake_'+name,stream=name+'/stereo',trigger_mode='external',settle_s=0,
            control=Control(name),capture=TriggeredCapture(rig,name),require_calibration=True)
        children=[stereo,TriggeredRgb(rig,name)]+[
            Channel(name+'/'+s) for s in ('tactile_left','tactile_right','state')]
        devices.append(Umi(name,sync_mode='hardware',rgb_device='',tactile_left='',tactile_right='',
                           children=children))
    calibration=snapshot('CAM-ego')
    config={'calibration':{'camera_payload_crc32':calibration.descriptor['payload_crc32'],
        'capture':{'width':64,'height':32,'fps':30},
        'measurements':{'1000':{'camera_receive_delay_ms':100.5}}},'pair_tolerance_ms':100}
    root=tmp_path/'eleven'
    manifest=run_session(devices,root,duration_s=.065,settings=fast,log=quiet_log,software_sync=config)
    assert manifest['status']==('complete' if missing is None else 'failed'),manifest['errors']
    assert len(manifest['streams'])==11
    assert manifest['startup']['pre_source_quiet']['streams_with_data']==[]
    assert manifest['startup']['post_source_quiet']['quiet']
    assert rig.events.index('umi1:start')<rig.events.index('ego:start')
    assert rig.events.index('umi2:start')<rig.events.index('ego:start')
    assert rig.events.index('ego:stop')<rig.events.index('umi1:stop')
    assert rig.events.index('ego:stop')<rig.events.index('umi2:stop')
    assert 'umi1:internal' not in rig.events and 'umi2:internal' not in rig.events
    assert manifest['software_sync']['status']=='ready'
    episode=Episode(root)
    frames=list(episode.frames())
    assert len(frames)>=8
    for frame in frames:
        trigger=frame.camera.trigger_id
        for name in ('umi1','umi2'):
            paired=frame.samples[name+'/stereo']
            if name=='umi1' and trigger==missing:
                assert paired is None
                continue
            assert paired is not None and paired.trigger_id==trigger
            original=rig.original[name,trigger]
            assert paired.payload==original.payload and paired.host_ns==original.received_monotonic_ns
            assert paired.device_ts==500000+trigger*33334
            exposure=1500+500*(trigger%2) if name=='umi1' else 3000
            assert paired.sync_ns-frame.camera.sync_ns==(exposure-1000)*500
    if missing:
        assert manifest['device_checks']['umi1']['stereo']['missing_after_startup']==[missing]
        assert any('trigger discontinuity' in error for error in manifest['errors'])
    for name in ('ego','umi1','umi2'):
        assets=list(episode.calibrations(name))
        assert len(assets)==3
        serial='CAM-'+name
        assert all(asset.identity['serial']==serial for asset in assets)
        blob=next(asset for asset in assets if asset.name.endswith('calibration.bin'))
        assert blob.data==snapshot(serial).raw


def test_single_umi_does_not_open_its_source_again_as_a_follower():
    from collector.sdk import profile_from_devices
    selected={'id':'umi:ESP','type':'umi','components':{'stereo':{'path':'same'}},
              'options':{'rgb_device':'rgb','tactile_left':'left','tactile_right':'right'}}
    profile=profile_from_devices([selected],sync_mode='hardware')
    assert len(profile.devices)==2
    assert profile.devices[0].options['device']=='same'
    assert 'stereo_device' not in profile.devices[1].options
