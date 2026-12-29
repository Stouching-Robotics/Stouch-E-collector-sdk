from dataclasses import replace
import hashlib
import json
from pathlib import Path
import random
from types import SimpleNamespace

import pytest

from collector.core.device import DeviceSpec, StreamSpec, SYNC_NONE, SYNC_SOURCE
from collector.core.packet import Packet
from collector.core.recorder import EpisodeWriter, atomic_json
from collector.core.sync import Clock, Counter, SyncService, _segments, fit_clock, fit_clock_lower_hull, project
from collector.sdk import Episode


def test_counter_wrap_and_delayed_sample():
    c=Counter()
    assert [c.update(x) for x in [0xfffffff0,20,10,30]] == [0xfffffff0,2**32+20,2**32+10,2**32+30]


@pytest.mark.parametrize('value,accepted',[(847,True),(1381,True),(3000,True),
    (3001,False),(0,False),(None,False),(float('nan'),False)])
def test_source_exposure_acceptance_is_an_absolute_three_ms_limit(tmp_path,value,accepted):
    service,_,_,_=fixture_episode(tmp_path/'exposure')
    role=service.roles['ego']
    assert service._exposure_valid(role,{'meta':{'left_exposure_us':value}})==accepted


def test_usb_anchor_outlier_does_not_move_sample_clock():
    points=[(i*1e6,10**12+i*1.004e9) for i in range(30)]
    points[12]=(points[12][0],points[12][1]+20e6)
    m=fit_clock(points,5e6)
    assert m['ready'] and m['rejected_anchors']==1
    assert m['ns_per_device_us']==pytest.approx(1004)
    assert m['residual_max_ns']<100


@pytest.mark.parametrize("early_spike", [False, True])
def test_exposure_hull_retains_clock_with_frequent_one_sided_usb_delay(early_spike):
    rng = random.Random(2049)
    # Keep the device / host origins large to test the shifted arithmetic.
    device_origin, host_origin = 7_500_000_000, 10**18
    slope = 1000.125
    nominal = [(device_origin + i * 33_333, host_origin + round(i * 33_333 * slope))
               for i in range(1800)]
    delays = [rng.randint(6_000_000, 35_000_000) if i % 11 < 5 else rng.randint(-50_000, 50_000)
              for i in range(len(nominal))]
    assert sum(delay >= 6_000_000 for delay in delays) > 0.4 * len(nominal)
    points = [(x, y + delay) for (x, y), delay in zip(nominal, delays)]
    if early_spike:
        i = 900
        points[i] = points[i][0], nominal[i][1] - 75_000_000
    assert not fit_clock(points, 5_000_000)["ready"]
    model = fit_clock_lower_hull(points, 5_000_000)
    assert model["ready"], model
    assert model["algorithm"] == "lower_convex_hull"
    assert model["used_anchors"] + model["rejected_anchors"] == len(points)
    assert model["ns_per_device_us"] == pytest.approx(slope, abs=0.01)
    projected = [project(model, x) for x, _ in nominal]
    assert max(abs(stamp - expected) for stamp, (_, expected) in zip(projected, nominal)) < 100_000
    assert max(abs(b - a - round(33_333 * slope)) for a, b in zip(projected, projected[1:])) < 400


@pytest.mark.parametrize("fault", [
        "insufficient", "reset", "forward_jump", "smaller_jump", "out_of_range", "negative_rate",
        "two_sided", "unrelated",
])
def test_exposure_hull_rejects_bad_clocks(fault):
    rng = random.Random(3273)
    points = []
    for i in range(1800):
        x = i * 33_333
        y = 10**12 + x * 1000
        if fault == "reset" and i >= 540:
            x -= 15_000_000
        elif fault == "forward_jump" and i >= 330:
            x += 120_000
        elif fault == "smaller_jump" and i >= 330:
            x += 20_000
        elif fault == "out_of_range":
            y = 10**12 + x * 1007
        elif fault == "negative_rate":
            y = 10**12 - x * 1000
        elif fault == "two_sided":
            y += rng.randint(-17_000_000, 17_000_000)
        elif fault == "unrelated":
            y = 10**12 + rng.randrange(60_000_000_000)
        points.append((x, y))
    if fault == "insufficient":
        points = points[:2]
    model = fit_clock_lower_hull(points, 5_000_000)
    assert not model["ready"], model


def test_exposure_hull_rejects_device_step_across_segment_boundary():
    period_us = 50_000
    bucket_size = 20
    points = [(i * period_us + (80_000 if i >= bucket_size else 0), 10**12 + i * period_us * 1000)
              for i in range(bucket_size * 2)]
    ready = list(_segments(points, 1_000_000_000, 5_000_000, exposure=True))
    assert ready[0]["ready"]
    assert not ready[1]["ready"] and "boundary" in ready[1]["reason"]


def test_early_receipt_near_exposure_segment_boundary_does_not_split_the_clock():
    points = [(i * 33_333, 10**12 + i * 33_333_000) for i in range(230)]
    # A single receipt goes backwards across the nominal host bucket boundary.
    x, y = points[61]
    points[61] = (x, y - 75_000_000)
    fits = list(_segments(points, 2_000_000_000, 5_000_000, exposure=True))
    assert len(fits) == 4 and all(m["ready"] for m in fits)
    assert all(m["ns_per_device_us"] == pytest.approx(1000) for m in fits)


def fixture_episode(root):
    source=SimpleNamespace(name='ego',spec=DeviceSpec(
        type='camera',standalone=True,sync=SYNC_SOURCE,
        streams=(StreamSpec('ego/stereo','h264',nominal_hz=30),),
        notes={'software_clock':{'kind':'exposure','exposure_meta':'left_exposure_us'}}))
    glove=SimpleNamespace(name='left',spec=DeviceSpec(
        type='glove',standalone=True,sync=SYNC_NONE,
        streams=(StreamSpec('left/pressure','wire',nominal_hz=60),
                 StreamSpec('left/imu','wire',nominal_hz=60),StreamSpec('left/aux','wire')),
        notes={'software_clock':{'kind':'ping'}}))
    calibration={'camera_payload_crc32':123,'capture':{'width':64,'height':32,'fps':30},
                 'measurements':{'1000':{'camera_receive_delay_ms':117}}}
    config={'calibration':calibration,'window_s':2,'pair_tolerance_ms':12}
    reports={'ego':{'prepare':{'camera_identity':{'payload_crc32':123},
        'capture':calibration['capture'],'requested_exposure_us':1000}}}
    streams={s.name:{'encoding':s.encoding} for d in [source,glove] for s in d.spec.streams}
    writer=EpisodeWriter(root,manifest={'devices':[],'streams':streams,'device_reports':reports},
                         streams=[s for d in [source,glove] for s in d.spec.streams])
    packets=[];base=2**32-1_000_000;host=10**12
    for i in range(120):
        t=i*33333
        packets.append(Packet('ego/stereo',i,host+(t+500)*1000+117_000_000,b'original H264',
                              'h264',device_ts=9_000_000+t,trigger_id=i+1,
                              meta={'left_exposure_us':1000}))
    wire=[]
    for i in range(240):
        t=i*16667
        d=round(base+t*1.002)&0xffffffff
        for name in ['pressure','imu']:
            wire.append((t,Packet('left/'+name,0,host+t*1000+2_000_000,
                                 ('raw '+name).encode(),'wire',device_ts=d,meta={'kind':name})))
    for i in range(40):
        t=i*100000;d=round(base+t*1.002)&0xffffffff
        wire.append((t,Packet('left/aux',0,host+t*1000+110_000,b'raw ping','wire',
                     device_ts=(d+10)&0xffffffff,
                     meta={'kind':'ping_ack','t1_us':host//1000+t-100,'t2_us':d,'t3_us':(d+10)&0xffffffff})))
    for seq,(_,packet) in enumerate(sorted(wire,key=lambda x:x[0])):
        packets.append(replace(packet,seq=seq))
    for packet in sorted(packets,key=lambda p:p.host_ns):writer.append(packet,phase='run')
    writer.finish(errors=[],extra={})
    service=SyncService([source,glove],config);service.configure(reports)
    return service,packets,host,reports


def test_finalized_timeline_pairs_device_time_and_preserves_raw_bytes(tmp_path):
    service,packets,host,_=fixture_episode(tmp_path/'episode')
    root=tmp_path/'episode'
    files=[p for p in (root/'streams').rglob('*') if p.is_file()]
    before={p:hashlib.sha256(p.read_bytes()).digest() for p in files}
    result=service.finalize(root)
    assert result['status']=='ready',result['errors']
    assert result['matched_frames']=={'left/pressure':120,'left/imu':120}
    assert 'not measured exposure error' in result['pairing_delta_basis']
    for stream in ('left/pressure','left/imu'):
        summary=result['pairing_delta_ms'][stream]
        assert summary['paired_frames']==120
        assert summary['mean_abs_ms'] <= summary['max_abs_ms'] < 1
    manifest=json.loads((root/'manifest.json').read_text());manifest['software_sync']=result
    atomic_json(root/'manifest.json',manifest)
    for i,frame in enumerate(Episode(root).frames()):
        assert frame.camera.sync_ns==pytest.approx(host+(i*33333+500)*1000,abs=1000)
        assert frame.camera.payload==b'original H264'
        for stream,packet in frame.samples.items():
            assert packet is not None
            assert abs(frame.delta_ns[stream])<1_000_000
            assert packet.payload==('raw '+stream.split('/')[-1]).encode()
    streamed=list(Episode(root).packets('left/pressure'))
    assert len(streamed)==240 and all(p.sync_ns is not None for p in streamed)
    assert all(p.payload==b'raw pressure' for p in streamed)
    assert before=={p:hashlib.sha256(p.read_bytes()).digest() for p in files}


def test_live_preview_uses_historical_glove_sample_for_delayed_camera(tmp_path):
    service,packets,_,_=fixture_episode(tmp_path/'episode')
    shown=[]
    target=SimpleNamespace(put=shown.append)
    for packet in sorted(packets,key=lambda p:p.host_ns):
        service.preview(service.observe(packet),target)
    camera=None;matched=0
    for packet in shown:
        if packet.stream=='ego/stereo':camera=packet
        if packet.stream=='left/pressure':
            assert camera is not None and camera.sync_ns is not None
            assert abs(packet.sync_ns-camera.sync_ns)<=12_000_000
            # The pressure arrived roughly 115 ms earlier than the camera.
            assert camera.host_ns-packet.host_ns>100_000_000
            matched+=1
    assert matched>100


def test_calibration_scope_and_missing_anchors_are_not_silently_accepted(tmp_path):
    service,_,_,reports=fixture_episode(tmp_path/'episode')
    reports['ego']['prepare']['camera_identity']['payload_crc32']=999
    with pytest.raises(ValueError,match='fingerprint'):service.configure(reports)
    aux=tmp_path/'episode/streams/left/aux/index.jsonl'
    aux.write_text('')
    result=service.finalize(tmp_path/'episode')
    assert result['status']=='incomplete'
    assert any('left:' in e for e in result['errors'])
    assert result['matched_frames']['left/pressure']==0


@pytest.mark.parametrize('anchor', [None, {}, {'seq': 0}])
@pytest.mark.parametrize('rgb_present', [False, True])
def test_missing_rgb_first_buffer_keeps_partial_sync_without_inventing_trigger_ids(
        tmp_path, anchor, rgb_present):
    root=tmp_path/'partial'
    source=SimpleNamespace(name='ego',spec=DeviceSpec(
        type='camera',standalone=True,sync=SYNC_SOURCE,
        streams=(StreamSpec('ego/stereo','h264',nominal_hz=30),),
        notes={'software_clock':{'kind':'exposure','exposure_meta':'left_exposure_us'}}))
    rgb=SimpleNamespace(name='rgb',spec=DeviceSpec(
        type='rgb',standalone=False,sync='hardware',
        streams=(StreamSpec('rgb/image','mjpeg',nominal_hz=30),),
        notes={'software_clock':{'kind':'trigger','first_trigger':2,'nominal_hz':30,
                                 'exposure_us':5000}}))
    calibration={'camera_payload_crc32':123,'capture':{'width':64,'height':32,'fps':30},
                 'measurements':{'1000':{'camera_receive_delay_ms':100}}}
    reports={'ego':{'prepare':{'camera_identity':{'payload_crc32':123},
        'capture':calibration['capture'],'requested_exposure_us':1000}}}
    specs=[stream for device in (source,rgb) for stream in device.spec.streams]
    writer=EpisodeWriter(root,manifest={'streams':{s.name:{'encoding':s.encoding} for s in specs}},
                         streams=specs)
    for i in range(4):
        writer.append(Packet('ego/stereo',i,10**12+i*33_333_000,b'source','h264',
            device_ts=i*33333,trigger_id=i+1,meta={'left_exposure_us':1000}),phase='run')
        if rgb_present:
            writer.append(Packet('rgb/image',i,10**12+i*33_333_000,b'rgb','mjpeg',
                trigger_id=i+1,meta={'driver_ts_ns':10**12+i*33_333_000}),phase='run')
    writer.finish(errors=[],extra={})
    originals={p:p.read_bytes() for p in (root/'streams').rglob('*') if p.is_file()}
    service=SyncService([source,rgb],{'calibration':calibration})
    service.configure(reports)
    report=service.finalize(root,trigger_anchors={'rgb':anchor})
    assert report['status']=='incomplete' and not report['models']['rgb'][0]['ready']
    assert 'first-buffer trigger anchor' in report['errors'][0]
    assert report['matched_frames']['rgb/image']==0
    rows=[json.loads(line) for line in (root/'sync/rgb/image.jsonl').read_text().splitlines()]
    assert len(rows)==(4 if rgb_present else 0)
    assert all(row['trigger_id'] is None and row['sync_ns'] is None for row in rows)
    assert originals=={p:p.read_bytes() for p in originals}
    assert (root/'sync/models.json').is_file()


@pytest.mark.parametrize('entry',['sdk','cli','gui'])
def test_all_capture_entries_automatically_write_synchronized_output(tmp_path,entry):
    from collector.core.profile import Profile
    from collector.sdk import record
    calibration={'camera_payload_crc32':0,'capture':{'width':64,'height':32,'fps':100},
        'measurements':{'1000':{'camera_receive_delay_ms':117,'host_anchor':'driver_ts_ns'}}}
    value={'devices':[{'type':'sim_source','name':'ego','options':{'software_clock':True}},
                      {'type':'sim_glove','name':'left','options':{'ping_interval_s':0.05,'settle_s':0.02}}],
           'settings':{'quiet_s':0.01,'drain_s':0.01,'flush_interval_s':0.05},
           'software_sync':{'calibration':calibration,'window_s':60},'storage':{'format':'raw'}}
    profile=Profile.from_dict(value);out=tmp_path/'recording'
    if entry=='sdk':
        manifest=record(profile,out,duration_s=0.7,log=lambda _:None)
    elif entry=='cli':
        from collector.apps.cli import main
        config=tmp_path/'profile.json';config.write_text(json.dumps(value))
        assert main(['record','--profile',str(config),'--output',str(out),'--seconds','0.7'])==0
        manifest=json.loads((out/'manifest.json').read_text())
    else:
        from collector.apps.controller import RecordingController
        controller=RecordingController(root=tmp_path)
        controller.start(profile,seconds=0.7,output=out)
        assert controller.wait(5)
        snapshot=controller.snapshot()
        assert snapshot['software_sync']['status']=='ready'
        manifest=snapshot['manifest']
    assert manifest['status']=='complete',manifest['errors']
    assert manifest['software_sync']['status']=='ready'
    assert (out/'sync/models.json').is_file()
    assert (out/'sync/frames.jsonl').is_file()
    assert any(frame.samples['left/pressure'] is not None for frame in Episode(out).frames())


def test_online_clock_startup_idr_delay_does_not_tilt_first_second_timeline():
    """A +8.6 ms startup IDR delivery delay must not tilt the 3-point online slope
    and cause a ~96 ms jump at t=1 s."""
    clock = Clock(window_ns=60_000_000_000, tolerance_ns=5_000_000)
    t0 = 10**12
    # Frame 0 delayed by +8.6 ms (IDR keyframe + initial auto-exposure); frames 1..44 steady 30 Hz.
    projected = []
    for i in range(45):
        dev_us = 1_000_000 + i * 33333
        delay_ns = 8_600_000 if i == 0 else 0
        host_ns = t0 + i * 33_333_000 + delay_ns
        clock.anchor(dev_us, host_ns)
        if clock.model['ready']:
            projected.append((i, project(clock.model, dev_us)))
    assert len(projected) == 43  # ready from i=2 onward
    # Every online projected timestamp stays within 1 ms of true t0 + i*33.333ms (no 96 ms drift or jump!)
    for i, ts in projected:
        assert abs(ts - (t0 + i * 33_333_000)) < 1_000_000
    # Frame-to-frame step stays smoothly near 33.333 ms (never jumps by +96 ms at t=1 s)
    steps_ms = [(projected[k][1] - projected[k - 1][1]) / 1e6 for k in range(1, len(projected))]
    assert min(steps_ms) > 32.0 and max(steps_ms) < 34.5


def test_online_clock_throttles_unready_refits_and_caps_window_samples():
    """After warmup, an unready noisy 120 Hz clock must NOT refit 6000+ points per packet."""
    import time

    clock = Clock(window_ns=60_000_000_000, tolerance_ns=1_000_000)
    t0 = 10**12
    t_start = time.monotonic()
    # Feed 7,200 points (60s @ 120 Hz) with +/-3 ms noise (> 1 ms tolerance) so ready stays False.
    for i in range(7200):
        dev_us = i * 8333
        noise_ns = 3_000_000 if (i % 2 == 0) else -3_000_000
        clock.anchor(dev_us, t0 + i * 8_333_000 + noise_ns)
    elapsed_ms = (time.monotonic() - t_start) * 1000
    assert elapsed_ms < 500.0, f"unready 120 Hz online clock refit took too long: {elapsed_ms:.1f} ms"
    assert clock.model["samples"] <= Clock.ONLINE_MAX_FIT_POINTS


def test_fit_clock_handles_short_recording_idr_and_usb_burst_outliers():
    """Short 3.3 s multi-camera recordings can have ~15% USB/IDR latency spikes (>5 ms)."""
    t0 = 10**12
    points = []
    spikes = {18: 11.2, 20: 18.2, 28: 14.8, 29: 31.2, 30: 44.9, 31: 14.5,
              59: 15.7, 65: 9.1, 89: 16.0, 14: 5.8, 16: 7.6, 22: 6.0, 24: 5.8, 26: 8.3, 63: 6.0}
    for i in range(107):
        dev_us = 1_000_000 + i * 33333
        delay_ns = round(spikes.get(i, 0.0) * 1e6)
        points.append((dev_us, t0 + i * 33_333_000 + delay_ns))
    m = fit_clock(points, 5_000_000)
    assert m['ready'] is True
    assert m['rejected_anchors'] == len(spikes)
    assert m['ns_per_device_us'] == pytest.approx(1000.0, abs=0.05)
    assert m['residual_max_ns'] <= 5_000_000


def test_fit_clock_still_rejects_genuinely_uncorrelated_or_excessive_jitter():
    t0 = 10**12
    # 40% of points off by 25 ms -> must NOT report ready
    points = [(i * 33333, t0 + i * 33_333_000 + (25_000_000 if i % 5 < 2 else 0)) for i in range(60)]
    m = fit_clock(points, 5_000_000)
    assert m['ready'] is False


def test_uncalibrated_software_sync_defaults_to_112ms_source_delay():
    from collector.core.device import PAIR_SOURCE
    from collector.core.sync import DEFAULT_SOURCE_RECEIVE_DELAY_MS
    source = SimpleNamespace(name='ego', spec=DeviceSpec(
        type='ego_yctc', standalone=True, sync=SYNC_SOURCE,
        streams=(StreamSpec('ego/stereo', 'h264', nominal_hz=30, pairing=PAIR_SOURCE, device_clock='yctc_pts_us'),),
        notes={'software_clock': {'kind': 'exposure', 'exposure_meta': 'left_exposure_us'}}))
    reports = {'ego': {'prepare': {'capture': {'width': 3200, 'height': 1200, 'fps': 30, 'backend': 'v4l2'},
                                   'requested_exposure_us': 1000}}}

    default_svc = SyncService([source], {'window_s': 60})
    default_svc.configure(reports)
    assert default_svc.latency_ns == round(DEFAULT_SOURCE_RECEIVE_DELAY_MS * 1e6)
    assert default_svc.calibration['camera_receive_delay_ms'] == DEFAULT_SOURCE_RECEIVE_DELAY_MS

    explicit_zero = SyncService([source], {'window_s': 60, 'source_receive_delay_ms': 0.0})
    explicit_zero.configure(reports)
    assert explicit_zero.latency_ns == 0
    assert explicit_zero.calibration['camera_receive_delay_ms'] == 0.0


def test_exposure_hull_handles_short_tail_and_transient_usb_burst():
    # 1. 60.6 s recording (1800 + 18 frames) with 3.5 ms jitter in the 0.6 s tail
    #    must merge the short tail into the 60 s segment instead of failing.
    pts_tail = [(i * 33_333, 10**12 + i * 33_333_000 + (3_500_000 if i == 1817 else 0))
                for i in range(1818)]
    segs = list(_segments(pts_tail, 60_000_000_000, 5_000_000, exposure=True))
    assert len(segs) == 1 and segs[0]['ready']

    # 2. 20-frame span with 1.2 ms jitter at frame 10 must not blow up seed slope.
    pts_short = [(i * 33_333, 10**12 + i * 33_333_000 + (1_200_000 if i >= 10 else 0))
                 for i in range(20)]
    m_short = fit_clock_lower_hull(pts_short, 5_000_000)
    assert m_short['ready'], m_short

    # 3. Transient 2-frame +92 ms / +64 ms USB/GIL burst returning to baseline
    #    must NOT trigger false 'exposure clock phase jumped' when device dx is intact.
    pts_burst = [(i * 33_333, 10**12 + i * 33_333_000 +
                  (92_000_000 if i == 124 else 64_000_000 if i == 125 else 0))
                 for i in range(300)]
    m_burst = fit_clock_lower_hull(pts_burst, 5_000_000)
    assert m_burst['ready'], m_burst


def test_mjpeg_preview_bypasses_20ms_sync_history_gate():
    from collector.core.device import PAIR_SOURCE, SYNC_NONE
    from collector.core.packet import Packet
    source = SimpleNamespace(name='ego', spec=DeviceSpec(
        type='ego_yctc', standalone=True, sync=SYNC_SOURCE,
        streams=(StreamSpec('ego/stereo', 'h264', nominal_hz=30, pairing=PAIR_SOURCE, device_clock='yctc_pts_us'),),
        notes={'software_clock': {'kind': 'exposure', 'exposure_meta': 'left_exposure_us'}}))
    rgb = SimpleNamespace(name='umi1', spec=DeviceSpec(
        type='umi', standalone=False, sync=SYNC_NONE,
        streams=(StreamSpec('umi1/rgb', 'mjpeg', nominal_hz=30),),
        notes={'software_clocks': {'umi1_rgb': {'kind': 'host', 'streams': ['umi1/rgb'], 'host_meta': 'host_ns'}}}))
    svc = SyncService([source, rgb], {'window_s': 60, 'pair_tolerance_ms': 20})
    shown = []
    target = SimpleNamespace(put=shown.append)
    pkt = Packet('umi1/rgb', 0, 10**12, b'\xff\xd8\xff\xd9', 'mjpeg')
    svc.preview(svc.observe(pkt), target)
    assert len(shown) == 1 and shown[0].stream == 'umi1/rgb'
    assert len(svc.history['umi1/rgb']) == 0
