"""Public defaults, separated streaming sinks and opt-in diagnostics."""
from dataclasses import replace
import json
from pathlib import Path

import pytest

from collector.core import registry
from collector.core.inspect import inspect_episode
from collector.core.profile import Profile
from collector.core.recorder import EpisodeWriter,load_manifest
from collector.core.session import run_session
from collector.devices.sim import SimSource
from collector.sdk import Episode,record
from collector.storage.config import ReferenceConfig
from test_calibration_api import snapshot
from test_ego import sei_frame
from test_media import images


class Camera(SimSource):
    def __init__(self,name='ego',**kwargs):
        super().__init__(name,hz=30,software_clock=True,**kwargs)
        self.spec=replace(self.spec,type='ego_yctc',streams=tuple(
            replace(stream,encoding='h264') for stream in self.spec.streams))
        self.calibration=snapshot('OUTPUT-TEST-CAMERA')
        self.image=images('h264',1)[0]
    def prepare(self):
        report=super().prepare()
        report.update(capture={'width':64,'height':48,'fps':30},
                      camera_identity=self.calibration.descriptor)
        return report
    def read(self,timeout):
        packet=super().read(timeout)
        prefix=sei_frame(packet.trigger_id).rsplit(b'\x00\x00\x01\x65',1)[0]
        return replace(packet,encoding='h264',payload=prefix+self.image,
            meta={**packet.meta,'right_exposure_us':1000,'left_trigger':packet.trigger_id,
                  'right_trigger':packet.trigger_id})
    def calibration_assets(self):return self.calibration.assets()


@pytest.fixture
def camera_factory(monkeypatch):
    monkeypatch.setitem(registry._FACTORIES,'output_test_camera',Camera)


def profile(storage=None):
    value={'devices':[{'type':'output_test_camera','name':'ego'}],
           'settings':{'quiet_s':.01,'drain_s':.01}}
    if storage is not None:value['storage']=storage
    return Profile.from_dict(value)


@pytest.mark.parametrize('entry',['sdk','cli','controller'])
def test_default_is_reference_only_for_every_entry(tmp_path,camera_factory,entry,monkeypatch):
    output=tmp_path/'take';captured=[]
    append=EpisodeWriter.append
    def observe(writer,*args,**kwargs):
        captured.append((writer.root,writer.write_payloads,bool(writer._data)))
        return append(writer,*args,**kwargs)
    monkeypatch.setattr(EpisodeWriter,'append',observe)
    if entry=='sdk':result=record(profile(),output,duration_s=.14,log=lambda _:None)
    elif entry=='cli':
        from collector.apps.cli import main
        config=tmp_path/'profile.json'
        config.write_text(json.dumps({'devices':[{'type':'output_test_camera','name':'ego'}]}))
        assert main(['record','--profile',str(config),'--output',str(output),'--seconds','.14'])==0
        result=load_manifest(output)
    else:
        from collector.apps.controller import RecordingController
        controller=RecordingController();controller.start(profile(),output=output,seconds=.14)
        assert controller.wait(10)
        state=controller.snapshot();assert state['error'] is None
        assert state['report']['passed']
        result=state['manifest']
    assert result['status']=='complete',result['errors']
    assert result['output']['format']=='reference'
    assert set(path.name for path in output.iterdir())=={'ego'}
    assert {path.name for path in (output/'ego/yctc').iterdir()}=={
        'stereo.mp4','frames.csv','imu.csv','imu_raw.csv','meta.json','calibration.json'}
    assert json.loads((output/'ego/yctc/meta.json').read_text())['video']['raw_retained'] is False
    assert captured and all(not payloads and not opened for _,payloads,opened in captured)
    assert all(not path.exists() for path,_,_ in captured)
    assert inspect_episode(output)['passed']
    assets=list(Episode(output).calibrations('ego'))
    assert [asset.data for asset in assets]==[asset.data for asset in snapshot('OUTPUT-TEST-CAMERA').assets()]


@pytest.mark.parametrize('format',['reference','raw','both'])
def test_explicit_modes_have_no_duplicate_or_mixed_layouts(tmp_path,camera_factory,format):
    output=tmp_path/'take'
    result=record(profile(),output,duration_s=.14,output_format=format,log=lambda _:None)
    assert result['status']=='complete',result['errors']
    if format=='both':
        assert {path.name for path in output.iterdir()}=={'raw','reference'}
        assert (output/'raw/manifest.json').is_file()
        assert (output/'reference/ego/yctc/stereo.mp4').is_file()
        assert not (output/'reference/streams').exists()
    elif format=='raw':
        assert (output/'manifest.json').is_file() and not (output/'ego').exists()
    else:assert not (output/'streams').exists()
    if format!='reference':
        assert len(list(Episode(output).packets('ego/stereo')))==result['counts']['ego/stereo']
    assert inspect_episode(output)['passed']


def test_separate_destinations_and_opt_in_diagnostics(tmp_path,camera_factory):
    raw=tmp_path/'native';reference=tmp_path/'data';diagnostics=tmp_path/'logs'
    result=record(profile({'retain_h264':True}),tmp_path/'unused',duration_s=.14,output_format='both',
        raw_output=raw,reference_output=reference,diagnostics_output=diagnostics,log=lambda _:None)
    assert result['status']=='complete',result['errors']
    assert not (tmp_path/'unused').exists()
    assert (raw/'streams/ego/stereo/data.h264').read_bytes()==(reference/'ego/yctc/video.h264').read_bytes()
    assert (diagnostics/'ego/yctc/stereo.mp4.log').is_file()
    assert (diagnostics/'ego/yctc/sei.jsonl').is_file()
    assert not list(reference.rglob('*.log'))


@pytest.mark.parametrize('format',['reference','both'])
def test_reference_sync_results_survive_without_native_indexes(tmp_path,camera_factory,format):
    selected=profile({'format':format})
    selected.software_sync={'calibration':{
        'camera_payload_crc32':snapshot('OUTPUT-TEST-CAMERA').descriptor['payload_crc32'],
        'capture':{'width':64,'height':48,'fps':30},
        'measurements':{'1000':{'camera_receive_delay_ms':117,'host_anchor':'driver_ts_ns'}}}}
    output=tmp_path/'take'
    result=record(selected,output,duration_s=.25,log=lambda _:None)
    assert result['status']=='complete',result['errors']
    root=output/'reference' if format=='both' else output
    sync=json.loads((root/'ego/yctc/sync_rows.json').read_text())
    assert sync['index_space']=='reference'
    assert sync['synchronization']['status']=='ready'
    assert len(sync['frames'])==result['counts']['ego/stereo']
    assert all(row['sync_ns'] is not None for row in sync['frames'])


def test_reference_sync_rows_remap_indices_after_window_trimming(tmp_path):
    from collector.storage.reference import ReferenceSink
    from collector.storage.config import ReferenceConfig
    from collector.core.recorder import atomic_json

    root = tmp_path / 'ref'
    native = tmp_path / 'native'
    (native / 'sync').mkdir(parents=True)
    (root / 'ego/yctc').mkdir(parents=True)
    atomic_json(root / 'ego/yctc/meta.json', {'stream': 'ego/stereo'})
    # Native sync/frames.jsonl has 5 source frames (P1..P5), with RGB pre-window excluded_before=10.
    raw_rows = [
        {'camera_stream': 'ego/stereo', 'camera_index': i, 'trigger_id': i + 1,
         'sync_ns': 1_000_000_000 + i * 33_000_000,
         'samples': {'umi1/rgb': {'index': 8 + i, 'delta_ns': 0},
                     'umi1/state': {'index': 20 + i, 'delta_ns': 0}}}
        for i in range(5)
    ]
    (native / 'sync/frames.jsonl').write_text(
        '\n'.join(json.dumps(r) for r in raw_rows) + '\n', encoding='utf-8'
    )

    class _DummyWindow:
        source_stream = 'ego/stereo'
        matched_streams = {'umi1/state': {}}

    class _DummyVideo:
        def __init__(self, path):
            self.root = path

    sink = object.__new__(ReferenceSink)
    sink.root = root
    sink.native = native
    sink.paths = {'ego': 'ego/yctc'}
    sink.asset_containers = {}
    sink.asset_paths = {}
    sink.video = {'ego/stereo': _DummyVideo(root / 'ego/yctc')}
    sink.hands = {}
    sink.window = _DummyWindow()
    sink.config = ReferenceConfig.parse()

    manifest = {
        'schema': 'collector-native/1',
        'status': 'complete',
        'errors': [],
        'software_sync': {'status': 'ready'},
        'reference': {
            'window': {
                'enabled': True,
                'source_stream': 'ego/stereo',
                'start_trigger': 3,
                'end_trigger': 5,
                'streams': {
                    'ego/stereo': {'excluded_before': 2, 'saved': 3},
                    'umi1/rgb': {'excluded_before': 10, 'saved': 3},
                    'umi1/state': {'excluded_before': 5, 'saved': 3},
                },
            }
        },
    }
    sink.publish(manifest)
    sync = json.loads((root / 'ego/yctc/sync_rows.json').read_text())
    assert sync['index_space'] == 'reference'
    assert [r['trigger_id'] for r in sync['frames']] == [3, 4, 5]
    assert [r['camera_index'] for r in sync['frames']] == [0, 1, 2]
    assert [r['samples']['umi1/rgb']['index'] for r in sync['frames']] == [0, 1, 2]
    assert [r['samples']['umi1/state']['index'] for r in sync['frames']] == [0, 1, 2]


@pytest.mark.parametrize('paths',[
    {'raw_path':'same','reference_path':'same'},
    {'raw_path':'one','reference_path':'one/nested'},
    {'reference_path':'data','diagnostics_path':'data/logs'}])
def test_overlapping_destinations_rejected_before_prepare(tmp_path,paths):
    source=SimSource()
    with pytest.raises(ValueError,match='overlap'):
        run_session([source],tmp_path/'take',duration_s=.1,storage={'format':'both',**paths})
    assert not source.calls and not (tmp_path/'take').exists()


def test_unknown_formats_and_explicit_disable_are_not_ignored(tmp_path):
    assert ReferenceConfig.parse().format=='reference'
    assert ReferenceConfig.parse({'enabled':False}).format=='raw'
    with pytest.raises(ValueError):ReferenceConfig.parse({'format':'wrong'})
    source=SimSource()
    with pytest.raises(ValueError,match='no reference writer'):
        run_session([source],tmp_path/'take',duration_s=.1)
    assert not source.calls and not (tmp_path/'take').exists()


@pytest.mark.parametrize('kind',['fingertip','glove'])
def test_reference_hand_outputs_are_clean_and_raw_receive_times_recoverable(tmp_path,fast,kind):
    import struct
    import pyarrow.parquet as pq
    if kind=='fingertip':
        from collector.devices.fingertip.device import Fingertip
        from collector.devices.fingertip.simfw import SimFingertipTransport
        hand=Fingertip('left',side='left',transport=SimFingertipTransport(side='left'),probe_s=.5)
        directory='finger_1'
    else:
        from collector.devices.glove.device import Glove
        from collector.devices.glove.simfw import SimGloveTransport
        hand=Glove('left',side='left',transport=SimGloveTransport(side='left'),settle_s=.01,probe_s=.5)
        directory='hand_1'
    output=tmp_path/'take'
    result=run_session([Camera(),hand],output,duration_s=.18,settings=fast,
                       storage={'hardware':'software','row_group_rows':4},log=lambda _:None)
    assert result['status']=='complete',result['errors']
    root=output/directory
    expected={'session.json','meta.json','data.parquet','host_time.csv','host_time.bin','raw_stream.bin',
              'adc_baseline.json'}
    assert set(path.name for path in root.iterdir())==expected
    assert json.loads((root/'adc_baseline.json').read_text())['available'] is False
    assert 'force_model' not in json.loads((root/'meta.json').read_text())
    assert not (output/'streams').exists()
    table=pq.read_table(root/'data.parquet')
    assert table.num_rows>0
    session=json.loads((root/'session.json').read_text())
    assert session['time_corrections'][0]['milliseconds']==0
    anchors=(root/'host_time.bin').read_bytes()
    assert anchors[:16]==b'RVGLVTIM'+struct.pack('<II',1,16)
    assert struct.unpack_from('<qQ',anchors,16)[1]==0
    assert inspect_episode(output)['passed']


def test_reference_failure_is_visible_without_a_native_manifest(tmp_path,fast):
    output=tmp_path/'failed'
    result=run_session([Camera(fail_at=3)],output,duration_s=.3,settings=fast,log=lambda _:None)
    assert result['status']=='failed'
    assert not (output/'manifest.json').exists()
    meta=json.loads((output/'ego/yctc/meta.json').read_text())
    assert meta['capture_status']=='failed' and meta['capture_errors']
    assert load_manifest(output)['status']=='failed'
    assert not inspect_episode(output)['passed']


def test_diagnostics_do_not_enable_raw_payload_copies(tmp_path,fast):
    output=tmp_path/'take';audit=tmp_path/'diagnostics'
    result=run_session([Camera()],output,duration_s=.14,settings=fast,log=lambda _:None,
        storage={'diagnostics_path':str(audit)})
    assert result['status']=='complete',result['errors']
    assert (audit/'manifest.json').is_file() and (audit/'streams/ego/stereo/index.jsonl').is_file()
    assert not list(audit.rglob('data.h264'))
    assert not list(output.rglob('*.log'))


def test_media_is_written_during_capture_not_converted_after_stop(tmp_path,fast):
    import threading,time
    output=tmp_path/'streaming';results=[]
    thread=threading.Thread(target=lambda:results.append(run_session([Camera()],output,
        duration_s=.9,settings=fast,log=lambda _:None,storage={'hardware':'software'})))
    thread.start()
    media=output/'ego/yctc/stereo.mp4'
    deadline=time.monotonic()+3
    while time.monotonic()<deadline and (not media.exists() or not media.stat().st_size):
        time.sleep(.01)
    assert thread.is_alive() and media.stat().st_size>0
    assert not (output/'ego/yctc/meta.json').exists()  # Final metadata is not done yet.
    thread.join(5)
    assert results[0]['status']=='complete'
