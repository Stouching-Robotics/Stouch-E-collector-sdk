"""Read complete vendor calibration; never replace it with a descriptor/defaults."""
from functools import lru_cache
import importlib.util
import json
from pathlib import Path
import struct
from types import SimpleNamespace
import zlib

import pytest

from collector.core.packet import CaptureError
from collector.devices.ego_yctc.calibration import checked_snapshot
from collector.devices.ego_yctc.control import YctcControl
from collector.devices.ego_yctc.device import DEFAULT_XU_TOOL,EgoYctc
from collector.sdk import read_calibrations
from test_ego import FakeControl,FakeCapture


@lru_cache
def vendor():
    spec=importlib.util.spec_from_file_location('test_yctc_calibration_vendor',DEFAULT_XU_TOOL)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def snapshot(serial='CAM-1',schema=2):
    if schema==1:
        payload=struct.pack('<112d',*range(112))
    else:
        payload=("cam0:\n  intrinsics: [100, 100, 32, 16]\n"
                 "  distortion_coeffs: [0, 0, 0, 0]\n"
                 "  T_cam_imu: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]\n"
                 "  timeshift_cam_imu: 0.001\ncam1:\n"
                 "  T_cn_cnm1: [[1, 0, 0, -0.06], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]\n").encode()
    header=bytearray(64)
    struct.pack_into('<4sH',header,0,b'ZXCZ',schema)
    struct.pack_into('<I',header,8,len(payload))
    header[12:12+len(serial)]=serial.encode()
    raw=bytes(header)+payload
    raw+=struct.pack('<I',zlib.crc32(raw)&0xffffffff)
    parsed=vendor().parse_calibration_blob(raw)
    response={'ok':True,'blob_crc32':zlib.crc32(raw)&0xffffffff,'blob_length':len(raw),
              'calibration_version':7,'schema_version':schema}
    return checked_snapshot(raw,(json.dumps(parsed)+'\n').encode(),response)


@pytest.mark.parametrize('schema',[1,2])
def test_vendor_control_reads_full_calibration_and_preserves_device_format(schema):
    expected=snapshot(schema=schema)
    def runner(arguments,**kwargs):
        assert arguments[arguments.index('--device')+1]=='/dev/selected'
        assert not any(value.startswith('--set-') for value in arguments)
        Path(arguments[arguments.index('--out')+1]).write_bytes(expected.raw)
        Path(arguments[arguments.index('--json-out')+1]).write_bytes(expected.json_data)
        response={'ok':True,'blob_length':len(expected.raw),'blob_crc32':zlib.crc32(expected.raw)&0xffffffff,
                  'schema_version':schema,'calibration_version':7}
        return SimpleNamespace(returncode=0,stdout=json.dumps(response))
    actual=YctcControl('/dev/selected',DEFAULT_XU_TOOL,runner=runner).read_calibration()
    assert actual==expected
    assets={asset.name:asset for asset in actual.assets()}
    assert assets['calibration.bin'].data==expected.raw
    assert assets['calibration.json'].data==expected.json_data
    if schema==2:
        assert assets['calibration.yaml'].data==expected.parsed['kalibr_yaml'].encode()
    else:
        assert set(assets)=={'calibration.bin','calibration.json'}
        assert actual.parsed['calibration']['K1']==[[0,1,2],[3,4,5],[6,7,8]]
        assert 'T_cam_imu' not in actual.parsed['calibration']


def test_calibration_readback_crc_cannot_be_replaced_by_a_success_flag():
    cal=snapshot()
    response={'blob_length':len(cal.raw),'blob_crc32':cal.descriptor['payload_crc32'],
              'calibration_version':7,'schema_version':2}
    with pytest.raises(CaptureError,match='length/CRC'):
        checked_snapshot(b'corrupted'+cal.raw[9:],cal.json_data,response)


def test_sdk_live_stereo_calibration_is_read_only_and_checks_selection(monkeypatch):
    from collector.devices.ego_yctc import calibration
    from collector.platforms import camera
    monkeypatch.setattr(camera,'ego_capture',lambda *a:pytest.fail('no video should be opened'))
    monkeypatch.setattr(calibration,'read_calibration',lambda path:snapshot('SELECTED'))
    selected={'type':'ego_yctc','options':{'device':'selected'},'identity':{'serial':'SELECTED'}}
    assert len(read_calibrations(selected))==3
    selected['identity']['serial']='DIFFERENT'
    with pytest.raises(CaptureError,match='identity changed'):
        read_calibrations(selected)


def test_sdk_live_umi_calibration_keeps_stereo_and_tactile_identities(monkeypatch):
    from collector.devices.ego_yctc import calibration as stereo
    from collector.devices.umi import calibration as tactile,identity
    selected={'type':'umi','identity':{'controller_serial':'ESP','bound_stereo_serial':'INTERNAL'},
              'components':{key:{'path':key} for key in ('stereo','controller','tactile_left','tactile_right')}}
    monkeypatch.setattr(identity,'read_stereo_binding',lambda path:'INTERNAL')
    monkeypatch.setattr(stereo,'read_calibration',lambda path:snapshot('INTERNAL'))
    monkeypatch.setattr(tactile,'read_calibration',lambda path:tactile.TactileCalibration(path.encode(),
        {'side':path.removeprefix('tactile_'),'device_type':'bevel'}))
    assets=read_calibrations(selected)
    assert len(assets)==7
    assert {asset.name for asset in assets}=={
        'stereo/calibration.bin','stereo/calibration.json','stereo/calibration.yaml',
        'tactile_left/flash.bin','tactile_left/flash.json','tactile_right/flash.bin','tactile_right/flash.json'}
    assert all(asset.identity['umi']==selected['identity'] for asset in assets)
    monkeypatch.setattr(identity,'read_stereo_binding',lambda path:'WRONG')
    with pytest.raises(CaptureError,match='binding changed'):
        read_calibrations(selected)
    monkeypatch.setattr(identity,'read_stereo_binding',lambda path:'INTERNAL')
    monkeypatch.setattr(stereo,'read_calibration',lambda path:snapshot('OTHER-UNIT'))
    with pytest.raises(CaptureError,match='different stereo'):
        read_calibrations(selected)


def test_required_calibration_failure_prevents_video_start():
    events=[]
    class Broken(FakeControl):
        def read_calibration(self):raise CaptureError('Flash unavailable')
    device=EgoYctc(control=Broken(events),capture=FakeCapture(events),require_calibration=True)
    with pytest.raises(CaptureError,match='calibration read failed'):
        device.prepare()
    device.stop()
    assert 'STREAMON' not in events and 'capture.prepare' not in events


def test_selected_stereo_identity_cannot_be_replaced_during_prepare():
    events=[]
    class Control(FakeControl):
        def read_calibration(self):return snapshot('DIFFERENT')
    device=EgoYctc(control=Control(events),capture=FakeCapture(events),expected_serial='SELECTED')
    with pytest.raises(CaptureError,match='identity changed'):
        device.prepare()
    device.stop()
    assert 'STREAMON' not in events
