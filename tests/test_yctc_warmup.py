"""Separate initialization bursts from recording, including failures/followers."""
import time

import pytest

from collector.core.packet import CaptureError
from collector.devices.ego_yctc.device import EgoYctc
from collector.devices.sim import SimModule
from conftest import raw_session
from test_ego import FakeCapture,FakeControl,sei_frame


class ColdCapture(FakeCapture):
    def __init__(self,events,formal_trigger=1):
        super().__init__(events)
        self.opens=0;self.formal_trigger=formal_trigger;self.reads=[]
    def prepare(self):
        self.opens+=1;self.seq=0
        self.trigger=5 if self.opens==1 else self.formal_trigger
        return super().prepare()
    def read(self,timeout):
        value=super().read(timeout)
        self.reads.append((self.opens,value))
        return value


def test_initialization_reads_one_frame_then_formal_native_sei_starts_at_one():
    events=[];capture=ColdCapture(events)
    camera=EgoYctc(control=FakeControl(events),capture=capture,settle_s=0)
    prepared=camera.prepare()
    assert prepared['warmup']['status']=='complete'
    assert prepared['warmup']['first_frame']['left_trigger']==5
    assert len(capture.reads)==1 and capture.opens==2
    assert camera.startup_report()['first_good_frame'] is None
    assert camera.startup_report()['good_frames']==0
    camera.start();frame=camera.read(.1);camera.stop()
    assert frame.seq==0 and frame.trigger_id==1 and frame.payload==sei_frame(1)
    assert camera.startup_report()['good_frames']==1
    assert events==['mode:external','exposure:1000','capture.prepare','mode:internal',
                    'STREAMON','STREAMOFF','mode:external','capture.prepare','mode:internal',
                    'STREAMON','STREAMOFF','mode:external']


def test_initialization_does_not_renumber_a_formal_frame_that_still_starts_late():
    events=[];capture=ColdCapture(events,formal_trigger=3)
    camera=EgoYctc(control=FakeControl(events),capture=capture,settle_s=0)
    camera.prepare();camera.start();packet=camera.read(.1);camera.stop()
    assert packet.trigger_id==3 and packet.payload==sei_frame(3)


def test_external_follower_never_emits_an_initialization_burst():
    events=[];capture=ColdCapture(events)
    camera=EgoYctc('follower',trigger_mode='external',control=FakeControl(events),
                   capture=capture,settle_s=0)
    report=camera.prepare()
    assert report['warmup']['status']=='skipped_external_follower'
    assert capture.opens==1 and not capture.reads and 'STREAMON' not in events
    camera.stop()
    assert 'mode:internal' not in events


def test_initialization_timeout_stops_stream_and_restores_external():
    class SilentCapture(ColdCapture):
        def read(self,timeout):time.sleep(min(.002,timeout));return None
    events=[];camera=EgoYctc(control=FakeControl(events),capture=SilentCapture(events),
                            settle_s=0,warmup_timeout_s=.02)
    with pytest.raises(CaptureError,match='initialization frame'):camera.prepare()
    assert events[-2:]==['STREAMOFF','mode:external']
    assert camera.startup_report()['warmup']['status']=='failed'
    assert camera.startup_report()['first_good_frame'] is None
    camera.stop()


def test_warmup_finishes_before_any_follower_is_prepared_or_started(tmp_path,fast):
    events=[];capture=ColdCapture(events)
    source=EgoYctc(control=FakeControl(events),capture=capture,settle_s=0)
    class Follower(SimModule):
        def prepare(self):events.append('follower.prepare');return super().prepare()
        def start(self):events.append('follower.start');return super().start()
    follower=Follower('module',triggered=False)
    manifest=raw_session([source,follower],tmp_path/'capture',duration_s=.04,settings=fast,
                         log=lambda _:None)
    assert manifest['status']=='complete',manifest['errors']
    assert events.index('STREAMOFF')<events.index('follower.prepare')<events.index('follower.start')
    assert manifest['startup']['first_packets']['ego/stereo']['trigger_id']==1
    assert manifest['device_reports']['ego']['startup']['warmup']['first_frame']['left_trigger']==5
    assert manifest['counts']['ego/stereo']==len([entry for entry in capture.reads if entry[0]==2])
