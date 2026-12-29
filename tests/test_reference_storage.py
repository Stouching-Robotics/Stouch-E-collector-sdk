"""Reference-layout contracts, streamed tables, raw taps and failure evidence."""
import csv
import json
import struct
from pathlib import Path

import pytest

pa=pytest.importorskip('pyarrow')
import pyarrow.parquet as pq

from collector.core.packet import Packet
from collector.core.profile import Settings,Profile
from collector.core.session import run_session
from collector.devices.glove import protocol as G
from collector.devices.glove.device import Glove
from collector.devices.glove.simfw import SimGloveTransport
from collector.devices.fingertip.device import Fingertip
from collector.devices.fingertip.simfw import SimFingertipTransport
from collector.devices.sim import SimSource
from collector.storage.config import ReferenceConfig,TimeCompensation
from collector.storage.hands import HandWriter,hand_schema
from collector.sdk import Episode


def read_csv(path):
    with Path(path).open() as handle:return list(csv.DictReader(handle))


def glove_packet(kind,seq,timestamp,payload):
    raw=G.make_frame(kind,seq,timestamp,payload,version=(2,0,6))
    return Packet('left/imu' if kind==G.TYPE_IMU else 'left/pressure',seq,1_000_000+timestamp*1000,
                  raw,'stouch_g_frame',device_ts=timestamp,device_clock='stm32_us',
                  meta={'host_wall_ns':10**18+timestamp*1000})


def test_streamed_hand_schema_and_live_compensation_preserve_raw_timestamps(tmp_path):
    config=ReferenceConfig(enabled=True,video=False,row_group_rows=2)
    compensation=TimeCompensation()
    writer=HandWriter(tmp_path/'hand_1','glove','left',{'firmware':'2.0.6'},config,compensation,
                      lambda packet:packet.meta['host_wall_ns'],diagnostics_root=tmp_path/'audit')
    original=[]
    for i in range(7):
        pressure=glove_packet(G.TYPE_PRESSURE,i*2,1000000+i*16678,G.pack_pressure(list(range(256))))
        imu=glove_packet(G.TYPE_IMU,i*2+1,1000001+i*16678,b'\xff\xff'+struct.pack('<64h',*([16384,0,0,0]*16)))
        if i==3:compensation.set_ms(25)
        for packet in (pressure,imu):
            writer.wire(packet.payload,packet.meta['host_wall_ns'],packet.host_ns)
            writer.packet(packet);original.append(packet.payload)
        assert len(writer.rows)<2
    metadata=writer.close()
    parquet=pq.ParquetFile(tmp_path/'hand_1/data.parquet')
    assert parquet.metadata.num_rows==7 and parquet.num_row_groups==4
    assert parquet.schema_arrow.names==hand_schema('glove').names
    assert len(parquet.schema_arrow)==34
    rows=parquet.read().to_pylist()
    assert rows[0]['observation.tactile.left_glove_raw']==list(range(256))
    assert rows[0]['observation.imu.left.raw_physical_quaternion']==[0.,0.,0.,1.]*16
    assert rows[0]['observation.imu.left.device_timestamp_us']==1000001
    assert metadata['solved_columns_populated'] is False
    assert (tmp_path/'hand_1/raw_stream.bin').read_bytes()==b''.join(original)
    adjusted=read_csv(tmp_path/'hand_1/host_time.csv');raw=read_csv(tmp_path/'audit/raw_host_time.csv')
    assert [int(a['host_us'])-int(b['host_us']) for a,b in zip(adjusted,raw)]==[0]*3+[25000]*4
    assert [int(row['device_timestamp_us']) for row in raw]==[1000001+i*16678 for i in range(7)]
    head=(tmp_path/'hand_1/host_time.bin').read_bytes()
    assert head[:16]==b'RVGLVTIM'+struct.pack('<II',1,16)
    assert struct.unpack_from('<qQ',head,16)[1]==0


@pytest.mark.parametrize('kind',['glove','fingertip'])
def test_normal_capture_streams_reference_tables_without_wrist_rgb(tmp_path,fast,quiet_log,kind):
    class GloveTransport(SimGloveTransport):
        def reset_input(self):super().reset_input();self.recorded=[]
        def read(self,*args):
            data=super().read(*args)
            if hasattr(self,'recorded') and data:self.recorded.append(data)
            return data
    class FingerTransport(SimFingertipTransport):
        def reset_input(self):super().reset_input();self.recorded=[]
        def read(self,*args):
            data=super().read(*args)
            if hasattr(self,'recorded') and data:self.recorded.append(data)
            return data
    if kind=='glove':
        transport=GloveTransport(side='left')
        module=Glove('left',side='left',transport=transport,settle_s=.01,probe_s=.5)
    else:
        transport=FingerTransport(side='left')
        module=Fingertip('left',side='left',transport=transport,probe_s=.5)
    output=tmp_path/'take'
    manifest=run_session([SimSource(hz=60),module],output,duration_s=.13,settings=fast,log=quiet_log,
                         storage={'format':'both','video':False,'row_group_rows':4,
                                  'diagnostics_path':str(tmp_path/'audit')})
    assert manifest['status']=='complete',manifest['errors']
    directory=output/'reference'/('hand_1' if kind=='glove' else 'finger_1')
    assert not (output/'hand_rgb1').exists() and not (output/'hand_rgb2').exists()
    assert (directory/'raw_stream.bin').read_bytes()==b''.join(transport.recorded)
    rows=pq.read_table(directory/'data.parquet').to_pylist()
    assert rows
    assert pq.read_schema(directory/'data.parquet').names==hand_schema(kind).names
    adjusted=read_csv(directory/'host_time.csv')
    raw=read_csv(tmp_path/'audit'/directory.name/'raw_host_time.csv')
    assert len(adjusted)==len(raw)>0
    diffs=[int(b['host_us'])-int(a['host_us']) for a,b in zip(adjusted,raw)]
    assert diffs[0]==0
    assert all(b>a for a,b in zip((int(r['host_us']) for r in adjusted),(int(r['host_us']) for r in adjusted[1:])))
    assert all(-25_000<=d<=25_000 for d in diffs),diffs
    hand_meta=json.loads((directory/'meta.json').read_text())
    assert hand_meta['timing']['host_clock']['source'] == (
        'host_time.bin, CLOCK_REALTIME read receipts; no fitting')
    assert manifest['reference']['buffer']['peak_bytes']<=manifest['reference']['buffer']['byte_capacity']
    assert module.transport is transport
    episode=Episode(output)
    for stream in module.spec.streams:assert list(episode.packets(stream.name))


@pytest.mark.parametrize('isolate_writers', [False, True])
def test_glove_exports_six_device_force_calibrations(tmp_path, fast, quiet_log, isolate_writers):
    from zlib import crc32

    from collector.devices.glove.simfw import SimGloveTransport
    from test_output_selection import Camera

    class CalibratedGlove(SimGloveTransport):
        def __init__(self, side, serial, entries):
            super().__init__(side=side)
            self.serial = serial
            self.fit = b'STPF' + bytes((4, 0, 6, 1)) + b''.join(
                struct.pack('<Bhh', index, *entries[index]) for index in reversed(range(6)))
            self.requests = 0

        def open(self):
            return {**super().open(), 'serial': self.serial, 'usb_serial': self.serial}

        def write(self, data):
            super().write(data)
            if data == b'\xA5\x5A\x51\x02' + bytes(6):
                self.requests += 1
                ack = struct.pack('<BBHI', 2, 0, len(self.fit), crc32(self.fit))
                reply = [(G.TYPE_COMMAND_ACK, ack), (G.TYPE_PARAMETER, self.fit)]
                if self.serial.endswith('right'):
                    reply.reverse()
                for kind, payload in reply:
                    self._emit(kind, 0, payload)

    hands, transports, expected = [], {}, {}
    for index, side in enumerate(('left', 'right'), 1):
        entries = [(1000 * index + region * 10, region - index) for region in range(6)]
        transport = CalibratedGlove(side, f'GLOVE-{side}', entries)
        hands.append(Glove(side, side=side, transport=transport, settle_s=.02, probe_s=.5))
        transports[side] = transport
        expected[side] = {region: {'k': k * 2047 / 4096, 'b': b * 2047 / 4096}
                          for region, (k, b) in zip(
                              ('finger_0', 'finger_1', 'finger_2', 'finger_3', 'finger_4', 'palm'), entries)}

    result = run_session([Camera(), *hands], tmp_path / 'take', duration_s=.18,
                         settings=fast, log=quiet_log,
                         storage={'video': False, 'isolate_writers': isolate_writers})
    assert result['status'] == 'complete', result['errors']
    for index, side in enumerate(('left', 'right'), 1):
        assert transports[side].requests == 1
        root = tmp_path / 'take' / f'hand_{index}'
        meta = json.loads((root / 'meta.json').read_text())
        assert meta['logical_side'] == side and meta['device']['serial'] == f'GLOVE-{side}'
        assert meta['force_model'] == {'fits': expected[side]}
        assert meta['pressure_force_source'] == 'not_computed'
        assert pq.read_schema(root / 'data.parquet') == hand_schema('glove')


@pytest.mark.parametrize('isolate_writers', [False, True])
def test_fingertip_exports_device_calibration_and_unloaded_baseline(tmp_path, fast, quiet_log, isolate_writers):
    import math

    from collector.devices.fingertip import protocol as finger
    from collector.devices.fingertip.device import Fingertip
    from collector.devices.fingertip.simfw import SimFingertipTransport
    from test_output_selection import Camera

    class CalibratedFinger(SimFingertipTransport):
        def __init__(self, side, serial, version, coefficients):
            super().__init__(side=side)
            self.serial = serial
            header = b'STPF' + bytes((version, 0, 5, 1))
            if version == 3:
                header += b'PARAMETER-SERIAL'
            self.fit = header + b''.join(struct.pack('<Bhh', index, coefficients[index], 123)
                                        for index in reversed(range(5)))

        def open(self):
            return {**super().open(), 'usb_serial': self.serial}

        def write(self, data):
            super().write(data)
            if data == finger.READ_FIT_COMMAND:
                self._emit(finger.TYPE_PARAMETER, 0, self.fit)

    hands = []
    baselines = {}
    fits = {}
    for index, side in enumerate(('left', 'right'), 1):
        serial = f'FINGER-{side}'
        coefficients = [100 * index + 10 * finger_index for finger_index in range(5)]
        transport = CalibratedFinger(side, serial, index + 2, coefficients)
        hands.append(Fingertip(side, side=side, transport=transport, probe_s=.5))
        baselines[side] = {'available': True, 'serial': serial, 'side': side,
                           'baseline': [500 + index + adc for adc in range(160)]}
        fits[side] = [value * 2047 / 4096 for value in coefficients]

    result = run_session([Camera(), *hands], tmp_path / 'take', duration_s=.13,
                         settings=fast, log=quiet_log, baselines=baselines,
                         storage={'video': False, 'isolate_writers': isolate_writers})
    assert result['status'] == 'complete', result['errors']
    for index, side in enumerate(('left', 'right'), 1):
        root = tmp_path / 'take' / f'finger_{index}'
        meta = json.loads((root / 'meta.json').read_text())
        assert meta['logical_side'] == side
        assert meta['device']['serial'] == baselines[side]['serial']
        assert meta['force_model'] == {'formula': 'max(0,(adc-b)/k)', 'k': fits[side]}
        assert meta['pressure_force_source'] == 'not_computed'
        baseline = json.loads((root / 'adc_baseline.json').read_text())
        assert baseline['baseline'] == baselines[side]['baseline']
        raw = {}
        for wire_frame in finger.FrameParser().feed((root / 'raw_stream.bin').read_bytes()):
            if wire_frame.kind == finger.TYPE_PRESSURE:
                raw[wire_frame.timestamp_us] = finger.unpack_pressure(wire_frame.payload, version=wire_frame.version)
        rows = pq.read_table(root / 'data.parquet').to_pylist()
        assert rows and all(row['pressure_valid'] for row in rows)
        for row in rows:
            assert row['pressure_raw'] == raw[row['device_timestamp_us']]
            assert len(row['pressure_force']) == 160 and all(math.isnan(v) for v in row['pressure_force'])


@pytest.mark.parametrize('umi_owner',[None,'umi2'])
def test_reference_video_and_calibration_roundtrip_through_the_sdk(tmp_path,fast,quiet_log,umi_owner):
    from dataclasses import replace
    from collector.platforms.clock import host_time_ns
    av=pytest.importorskip('av')
    from test_media import images
    from test_ego import FakeControl,FakeCapture,sei_frame
    from test_calibration_api import snapshot
    from collector.devices.ego_yctc.device import EgoYctc
    from collector.devices.sim import SimModule
    packets=[]
    for trigger,payload in enumerate(images('h264',12),1):
        prefix=sei_frame(trigger).rsplit(b'\x00\x00\x01\x65',1)[0]
        packets.append(prefix+payload)
    class Capture(FakeCapture):
        def prepare(self):return {'width':64,'height':48,'fps':30,'encoding':'h264'}
        def start(self):
            self.clock=host_time_ns()
            super().start()
    class Control(FakeControl):
        def read_calibration(self):return snapshot('REAL-TEST-CAMERA')
    class Gripper(SimModule):
        def __init__(self,name):
            super().__init__(name,stream=f'{name}/rgb',type_name='umi',triggered=False,hz=60)
            stream=self.spec.streams[0]
            self.spec=replace(self.spec,streams=(replace(stream,encoding='mjpeg',nominal_hz=30),
                replace(stream,name=f'{name}/state',encoding='esp32_state',nominal_hz=30)))
            self.image=images('mjpeg',1)[0]
        def prepare(self):
            return {**super().prepare(),'capture':{'width':64,'height':48,'fps':30}}
        def read(self,timeout):
            packet=super().read(timeout)
            stream=self.spec.streams[packet.seq%2]
            return replace(packet,stream=stream.name,seq=packet.seq//2,encoding=stream.encoding,
                           payload=self.image if stream.encoding=='mjpeg' else b'PCT=0')
    events=[]
    source=EgoYctc(control=Control(events),capture=Capture(events,packets),settle_s=0,
                   require_calibration=True,warmup=False,umi_owner=umi_owner)
    devices=[Gripper(umi_owner),source] if umi_owner else [source]
    output=tmp_path/'video'
    manifest=run_session(devices,output,duration_s=.05,settings=fast,log=quiet_log,
                         storage={'format':'both','hardware':'software','take_index':12,'retain_h264':True,
                                  'alignment_delays_ms':{'ego/stereo':87.0}})
    assert manifest['status']=='complete',manifest['errors']
    owner='gripper1' if umi_owner else 'ego'
    stream=f'{owner}/stereo'
    camera=output/'reference'/owner/'yctc'
    metadata=json.loads((camera/'meta.json').read_text())
    assert metadata['video']['source_stream']==stream
    assert metadata['capture']['streams'][stream]['pairing']=='source'
    assert manifest['reference']['window']['source_stream']==stream
    assert manifest['reference']['window']['source_delay_ms']==87.0
    if umi_owner:
        assert metadata['recording_window']['source_stream']==stream
        grip=[json.loads(line) for line in (camera.parent/'grip.jsonl').read_text().splitlines()]
        assert [row['reference_trigger_id'] for row in grip]==[
            int(row['left_trigger_index']) for row in read_csv(camera/'frames.csv')]
        assert len(grip)>manifest['counts'][f'{umi_owner}/state']
        assert set(grip[0])=={
            'host_monotonic_ns','host_realtime_ns','sync_ns','percent','gripped',
            'gripped_valid','gripped_source','controller_fields','raw_state',
            'reference_trigger_id','presentation_ns','window_time_ns',
        }
        assert not (output/'reference/ego').exists()
        assert manifest['reference']['device_directories']=={'ego':owner,umi_owner:owner}
        source_device=next(device for device in manifest['devices'] if stream in device['streams'])
        assert source_device['umi_owner']==umi_owner
        rgb=json.loads((camera.parent/'rgb/meta.json').read_text())
        assert rgb['video']['source_stream']==f'{umi_owner}/rgb'
        assert rgb['recording_window']['source_stream']==stream
    filename='gripper1_stereo.mp4' if umi_owner else 'stereo.mp4'
    assert (camera/'video.h264').read_bytes()==(output/'raw/streams'/stream/'data.h264').read_bytes()
    with av.open(str(camera/filename)) as video:frames=list(video.decode(video=0))
    assert len(frames)==len(read_csv(camera/'frames.csv'))==manifest['counts'][stream]
    assert (camera/'imu.csv').is_file() and (camera/'imu_raw.csv').is_file()
    calibration=json.loads((camera/'calibration.json').read_text())
    assert calibration['blob']['serial_number']=='REAL-TEST-CAMERA'
    assert 'T_cam_imu:' in calibration['camera_calibration_yaml']
    assert manifest['reference']['status']=='complete'


def test_preflight_rejects_invalid_storage_before_creating_output(tmp_path):
    path=tmp_path/'must_not_exist'
    with pytest.raises(ValueError):
        run_session([SimSource()],path,duration_s=.1,storage={'enabled':True,'queue_bytes':1})
    assert not path.exists()


def test_grip_uses_distinct_nearby_replies_and_holds_previous_on_missing_reply():
    from types import SimpleNamespace
    from collector.core.device import DeviceSpec,StreamSpec
    from collector.core.lanes import LaneQueue
    from collector.storage.window import RecordingWindow

    stereo=SimpleNamespace(name='ego',spec=DeviceSpec(
        type='ego_yctc',standalone=True,sync='source',
        streams=(StreamSpec('ego/stereo','h264',30,pairing='source'),)))
    gripper=SimpleNamespace(name='umi1',spec=DeviceSpec(
        type='umi',standalone=False,sync='none',
        streams=(StreamSpec('umi1/state','esp32_state',30),)))
    saved=[]
    budget=LaneQueue(32,4096,len)
    window=RecordingWindow([stereo,gripper],ReferenceConfig(alignment_delay_ms=0),budget,
                           lambda packet,meta:saved.append((packet,meta)),lambda _packet:None)
    frame_times=[0,33,66,99,132,165,198,231]
    # The 47 and 49 ms replies both independently prefer frame 33 ms.
    sample_times=[4,47,49,100,166,205,228]
    events=[Packet('ego/stereo',index,stamp*1_000_000,b'v','h264',trigger_id=index+10)
            for index,stamp in enumerate(frame_times)]
    events.extend(Packet('umi1/state',index,stamp*1_000_000,b'STATE PCT=40','esp32_state')
                  for index,stamp in enumerate(sample_times))
    for packet in sorted(events,key=lambda packet:packet.host_ns):
        window.submit(packet)
    report=window.finish()
    rows=[(packet,meta) for packet,meta in saved if packet.stream=='umi1/state']
    assert report['errors']==[]
    assert [meta['reference_trigger_id'] for _,meta in rows]==list(range(10,18))
    assert [packet.seq for packet,_ in rows]==[0,1,2,3,3,4,5,6]
    assert [packet.host_ns//1_000_000 for packet,_ in rows]==[4,47,49,100,100,166,205,228]
    # Matched slots report the sample's own timestamp; the held/unmatched slot (frame 4 at 132 ms)
    # falls back to frame_time so window_time_ns remains strictly monotonic.
    expected_wtime=[4,47,49,100,132,166,205,228]
    assert [meta['window_time_ns']//1_000_000 for _,meta in rows]==expected_wtime
    assert [meta['presentation_ns']//1_000_000 for _,meta in rows]==expected_wtime
    assert budget.snapshot()['items']==0


def test_grip_60hz_oversampling_avoids_duplicate_host_timestamps_under_drift_and_drops():
    from types import SimpleNamespace
    from collector.core.device import DeviceSpec,StreamSpec
    from collector.core.lanes import LaneQueue
    from collector.storage.window import RecordingWindow

    stereo=SimpleNamespace(name='ego',spec=DeviceSpec(
        type='ego_yctc',standalone=True,sync='source',
        streams=(StreamSpec('gripper1/stereo','h264',30,pairing='source'),)))
    gripper=SimpleNamespace(name='umi1',spec=DeviceSpec(
        type='umi',standalone=False,sync='none',
        streams=(StreamSpec('umi1/state','esp32_state',60),)))
    saved=[]
    budget=LaneQueue(1024,1024*1024,len)
    window=RecordingWindow([stereo,gripper],ReferenceConfig(alignment_delay_ms=0),budget,
                           lambda packet,meta:saved.append((packet,meta)),lambda _packet:None)
    # 300 camera frames (~10 s) running +200 ppm faster than host monotonic clock,
    # while 60 Hz ESP32 polling suffers several isolated single-reply drops.
    base_ns=10_000_000_000
    cam_period_ns=(1e9/30.0)/(1.0+200e-6)
    poll_period_ns=1e9/60.0
    dropped={40,125,250,410,555}
    events=[Packet('gripper1/stereo',i,base_ns+int(round(i*cam_period_ns)),b'v','h264',trigger_id=i+1)
            for i in range(300)]
    seq=0
    for i in range(660):
        if i in dropped:
            continue
        ts=base_ns-500_000_000+int(round(i*poll_period_ns))
        events.append(Packet('umi1/state',seq,ts,b'STATE PCT=50','esp32_state',sync_ns=ts))
        seq+=1
    for packet in sorted(events,key=lambda packet:packet.host_ns):
        window.submit(packet)
    report=window.finish()
    rows=[(packet,meta) for packet,meta in saved if packet.stream=='umi1/state']
    host_ts=[packet.host_ns for packet,_ in rows]
    assert report['errors']==[]
    assert len(rows)==300
    assert [meta['reference_trigger_id'] for _,meta in rows]==list(range(1,301))
    assert all(b>a for a,b in zip(host_ts,host_ts[1:]))
    assert all(meta['window_time_ns']==packet.sync_ns for packet,meta in rows)
    assert budget.snapshot()['items']==0


def test_tactile_keeps_unique_in_window_frames_without_repeating_samples(tmp_path):
    from types import SimpleNamespace
    import av

    from collector.core.device import DeviceSpec, StreamSpec
    from collector.storage.reference import ReferenceSink
    from test_media import images

    stereo = SimpleNamespace(name='ego', spec=DeviceSpec(
        type='ego_yctc', standalone=True, sync='source',
        streams=(StreamSpec('ego/stereo', 'h264', 30, pairing='source'),)))
    side_times = {
        'left': [-4, 47, 49, 100, 166, 205, 234],
        'right': [42, 68, 101, 169],
    }
    gripper = SimpleNamespace(name='umi1', spec=DeviceSpec(
        type='umi', standalone=False, sync='none',
        streams=tuple(StreamSpec(f'umi1/tactile_{side}', 'mjpeg', 30) for side in side_times)))
    base = 10**12
    reference = ReferenceSink(tmp_path, [stereo, gripper],
                              {'started_wall_ns': 10**18, 'started_monotonic_ns': base},
                              ReferenceConfig(backend='ffmpeg', hardware='software'),
                              raw_payloads=False)
    reference.configure({device.name: {'prepare': {'width': 64, 'height': 48}}
                         for device in (stereo, gripper)})
    frame_times = [0, 33, 66, 99, 132, 165, 198, 231]
    events = [Packet('ego/stereo', seq, base + ms * 10**6, payload, 'h264',
                     trigger_id=seq + 10, sync_ns=base + ms * 10**6)
              for seq, (ms, payload) in enumerate(zip(frame_times, images('h264', 8)))]
    for side, times in side_times.items():
        events.extend(Packet(f'umi1/tactile_{side}', seq, base + ms * 10**6, jpeg, 'mjpeg')
                      for seq, (ms, jpeg) in enumerate(zip(times, images('mjpeg', len(times)))))
    for packet in sorted(events, key=lambda packet: packet.host_ns):
        reference.submit(packet)
    result = reference.finish()
    assert result['status'] == 'complete', result['errors']
    assert result['buffer']['items'] == 0

    # Tactile cameras stay strictly inside the common window without duplicating samples.
    expected = {
        'left': ([1, 2, 3, 4, 5], [11, 11, 13, 15, 16], 1, 1),
        'right': ([0, 1, 2, 3], [11, 12, 13, 15], 0, 0),
    }
    for side, (sequences, triggers, excl_before, excl_after) in expected.items():
        folder = tmp_path / 'gripper1' / f'tactile_{side}'
        rows = [json.loads(line) for line in (folder / 'frames.jsonl').read_text().splitlines()]
        assert [row['reference_trigger_id'] for row in rows] == triggers
        assert [row['sequence'] for row in rows] == sequences
        stamps = [base + side_times[side][index] * 10**6 for index in sequences]
        assert [row['sensor_timestamp_ns'] for row in rows] == stamps
        assert [row['received_monotonic_ns'] for row in rows] == stamps
        assert [row['window_time_ns'] for row in rows] == stamps
        assert [row['presentation_ns'] for row in rows] == [
            side_times[side][index] * 10**6 for index in sequences]
        assert len(set(stamps)) == len(stamps)
        assert all('reused_sample' not in row for row in rows)
        meta = json.loads((folder / 'meta.json').read_text())
        rw = meta['recording_window']
        assert rw['saved'] == len(sequences)
        assert rw['excluded_before'] == excl_before
        assert rw['excluded_after'] == excl_after
        assert rw['excluded_before'] + rw['saved'] + rw['excluded_after'] == rw['received']
        with av.open(str(folder / f'gripper1_sightac_{side}.mp4')) as video:
            frames = list(video.decode(video=0))
        assert len(frames) == len(sequences)
        assert [frame.pts for frame in frames] == sorted({frame.pts for frame in frames})
        levels = [frame.to_ndarray(format='rgb24').mean() for frame in frames]
        for previous, current in zip(levels, levels[1:]):
            assert current > previous + 1


def test_existing_settings_positional_contract_is_unchanged():
    settings=Settings(32,.2,.3,2,1,.05)
    assert settings.quiet_s==.2 and settings.drain_s==.3 and settings.flush_interval_s==.05
    assert Profile.from_dict({'devices':[],'storage':{'enabled':True}}).storage['glove_compensation_ms']==0.0


def test_transport_tap_keeps_bad_bytes_and_half_packets_unchanged():
    from collector.storage.reference import TransportTap
    chunks=iter([b'not-a-valid-frame',b'\xa5',b'\x5a\x00partial'])
    class Transport:
        def read(self,*args):return next(chunks)
    observed=[]
    tap=TransportTap(Transport(),lambda data,wall,mono:observed.append(data));tap.enabled=True
    returned=[tap.read(4096,.1) for _ in range(3)]
    assert returned==observed==[b'not-a-valid-frame',b'\xa5',b'\x5a\x00partial']


def test_codec_failure_leaves_raw_data_and_failed_reference_metadata(tmp_path,fast,quiet_log):
    import time
    from collector.core.device import Device,DeviceSpec,StreamSpec
    class Camera(Device):
        name='wrist'
        spec=DeviceSpec(type='decxin',standalone=True,sync='none',max_count=2,
            streams=(StreamSpec('wrist/image','mjpeg',30),))
        def __init__(self):self.count=0;self.stopped=False
        def prepare(self):return {'width':64,'height':48,'fps':30}
        def start(self):return {}
        def read(self,timeout):
            if self.stopped:raise EOFError()
            time.sleep(.01)
            packet=Packet('wrist/image',self.count,time.monotonic_ns(),b'broken JPEG','mjpeg')
            self.count+=1;return packet
        def stop(self):self.stopped=True;return {}
    root=tmp_path/'codec_failed'
    manifest=run_session([Camera()],root,duration_s=.1,settings=fast,log=quiet_log,
                         storage={'format':'both','hardware':'software'})
    assert manifest['status']=='failed' and manifest['reference']['status']=='failed'
    assert (root/'raw/streams/wrist/image/data.mjpeg').stat().st_size>0
    metadata=json.loads((root/'reference/hand_rgb1/rgb/meta.json').read_text())
    assert metadata['complete'] is False and metadata['errors']


def test_eleven_stream_reference_view_has_independent_videos_and_full_directories(tmp_path):
    from types import SimpleNamespace
    from collector.core.device import DeviceSpec,StreamSpec,CalibrationAsset
    from collector.core.recorder import EpisodeWriter
    from collector.storage.reference import ReferenceSink
    from test_media import images
    from test_ego import sei_frame
    from test_calibration_api import snapshot
    import av
    root=tmp_path/'eleven'
    source=SimpleNamespace(name='ego',spec=DeviceSpec(type='ego_yctc',standalone=True,sync='source',
        streams=(StreamSpec('ego/stereo','h264',30,pairing='source'),)))
    devices=[source];reports={'ego':{'prepare':{'capture':{'width':64,'height':48,'fps':30}}}}
    for name in ('umi1','umi2'):
        children=[];child_reports={}
        for channel,encoding in [('stereo','h264'),('rgb','mjpeg'),('tactile_left','mjpeg'),
                                  ('tactile_right','mjpeg'),('state','esp32_state')]:
            child=SimpleNamespace(name=name+'_'+channel,spec=DeviceSpec(type='test',standalone=False,sync='hw',
                streams=(StreamSpec(name+'/'+channel,encoding,30),)))
            children.append(child)
            child_reports[child.name]={'prepare':{'capture':{'width':64,'height':48,'fps':30}}}
        specs=tuple(stream for child in children for stream in child.spec.streams)
        devices.append(SimpleNamespace(name=name,children=children,
            spec=DeviceSpec(type='umi',standalone=False,sync='hw',streams=specs)))
        reports[name]={'prepare':{'children':child_reports}}
    streams=[stream for device in devices for stream in device.spec.streams]
    manifest={'devices':[], 'streams':{stream.name:{'encoding':stream.encoding} for stream in streams}}
    raw=EpisodeWriter(root,manifest=manifest,streams=streams)
    for name in ('ego','umi1','umi2'):
        assets=[]
        for asset in snapshot('CAM-'+name).assets():
            from dataclasses import replace
            assets.append(replace(asset,name=asset.name if name=='ego' else 'stereo/'+asset.name))
        if name!='ego':
            for side in ('left','right'):
                data=json.dumps({'side':side,'device_type':'bevel','fz_params':[1.0]}).encode()
                assets.append(CalibrationAsset('tactile_'+side+'/flash.json',data,'application/json','device_flash',{'side':side}))
        raw.archive_calibrations(name,assets)
    reference=ReferenceSink(root,devices,raw.manifest,
        # All simulated cameras share the same clock and have no transport delay.
        ReferenceConfig(enabled=True,hardware='software',queue_capacity=512,baseline_frames=2,retain_h264=True,alignment_delay_ms=0))
    reference.configure(reports)
    h264=images('h264',6);jpeg=images('mjpeg',6)
    for index in range(6):
        for stream in streams:
            owner=stream.name.split('/')[0]
            if stream.encoding=='h264':
                exposure=1000 if owner=='ego' else 2000 if owner=='umi1' else 3000
                payload=sei_frame(index+1,exposure_us=exposure).rsplit(b'\x00\x00\x01\x65',1)[0]+h264[index]
                device_ts=500000+(index+1)*33334
            elif stream.encoding=='mjpeg':payload=jpeg[index];device_ts=None
            else:payload=b'STATE ST=1 PCT=50\r\n';device_ts=None
            packet=Packet(stream.name,index,10**12+index*33333333,payload,stream.encoding,device_ts=device_ts,
                trigger_id=index+1 if stream.name.endswith(('/stereo','/rgb')) else None,
                meta={'driver_ts_ns':10**12+index*33333333,'driver_ts_clock':'monotonic','PCT':50,'ST':1})
            raw.append(packet,phase='run');reference.submit(packet)
    result=reference.finish()
    finished=raw.finish(errors=result['errors'],extra={'reference':result})
    assert finished['status']=='complete',finished['errors']
    videos=list(root.glob('ego/yctc/*.mp4'))+list(root.glob('gripper*/*/*.mp4'))
    assert len(videos)==9
    for video in videos:
        with av.open(str(video)) as source_video:assert len(list(source_video.decode(video=0)))==6
    for name in ('gripper1','gripper2'):
        for channel in ('rgb','tactile_left','tactile_right'):
            assert len((root/name/channel/'frames.jsonl').read_text().splitlines())==6
        for side in ('left','right'):
            assert (root/name/('tactile_'+side)/'flash.json').is_file()
            assert len(list((root/name/('tactile_'+side)/'baseline').glob('frame-*.png')))==2
        assert len((root/name/'grip.jsonl').read_text().splitlines())==6
        grip=json.loads((root/name/'grip.jsonl').read_text().splitlines()[0])
        assert grip['gripped']==0 and grip['gripped_valid'] is False
        assert grip['controller_fields']['ST']==1
        assert len(read_csv(root/name/'yctc/frames.csv'))==6
    blobs=[(root/folder/'yctc/video.h264').read_bytes() for folder in ('ego','gripper1','gripper2')]
    assert len(set(blobs))==3


def test_recording_window_uses_exposure_start_pts_and_inner_bounds_for_glove():
    from types import SimpleNamespace
    from collector.core.device import DeviceSpec, StreamSpec
    from collector.storage.window import RecordingWindow

    class _DummyQueue:
        def hold_nowait(self, _size): pass
        def release_hold(self, _size): pass

    ego = SimpleNamespace(name='ego', spec=DeviceSpec(
        type='ego_yctc', standalone=True, sync='source',
        streams=(StreamSpec('ego/stereo', 'h264', 30, pairing='source'),)))
    glove = SimpleNamespace(name='left', spec=DeviceSpec(
        type='glove', standalone=True, sync='none',
        streams=(StreamSpec('left/imu', 'stouch_g_frame', 60),)))

    emitted = []
    win = RecordingWindow([ego, glove], ReferenceConfig(enabled=True, alignment_delay_ms=112.0),
                          _DummyQueue(), lambda pkt, meta: emitted.append((pkt.stream, pkt.seq, meta)),
                          lambda _pkt: None)

    base_host = 200_000_000_000
    base_pts_us = 186_621_351
    # Frame 0 has 9440 us YCTC startup exposure; frames 1..5 have 1049 us fixed exposure.
    for i in range(6):
        pts_us = base_pts_us + i * 33_333
        exp_us = 9440 if i == 0 else 1049
        pkt = Packet('ego/stereo', i, base_host + i * 33_333_000, b'x', 'h264',
                     device_ts=pts_us, trigger_id=i + 2, meta={'left_exposure_us': exp_us})
        win.submit(pkt)

    expected_start = base_host - 112_000_000
    expected_end = expected_start + 5 * 33_333_000
    # Glove keeps 1 ms inner guard for monotonic<->realtime CSV conversion.
    for seq, ts in [(10, expected_start + 500_000), (11, expected_start + 1_000_000),
                    (12, expected_end - 1_000_000), (13, expected_end - 500_000)]:
        win.submit(Packet('left/imu', seq, ts, b'g', 'stouch_g_frame'))

    report = win.finish()
    assert report['window_start_ns'] == expected_start
    assert report['window_end_ns'] == expected_end
    glove_seqs = [seq for stream, seq, _ in emitted if stream == 'left/imu']
    assert glove_seqs == [11, 12]
