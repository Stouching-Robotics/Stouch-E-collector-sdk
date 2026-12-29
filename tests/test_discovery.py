"""Prevent cross-unit discovery and preserve the exact calibration used by a take."""
from copy import deepcopy
import hashlib
import json
from types import SimpleNamespace

import pytest

from collector.core import discovery
from collector.core.device import CalibrationAsset
from collector.core.packet import CaptureError
from conftest import raw_session as run_session
from collector.devices.sim import SimSource
from collector.devices.umi import discovery as umi_discovery
from collector.sdk import profile_from_devices


@pytest.fixture
def hardware(monkeypatch):
    def node(path,parent,vid=0,pid=0,usb_class=0,serial=None,video=False,port=False):
        return {'usb_path':path,'parent':parent,'vid':vid,'pid':pid,'usb_class':usb_class,
                'serial':serial,'video':[{'path':'/dev/'+path,'device':'/dev/'+path}] if video else [],
                'serial_ports':[{'path':'/dev/esp'}] if port else []}
    nodes=[node('1-2',None,usb_class=9),node('1-2.2','1-2',usb_class=9),
           node('1-2.1','1-2',*umi_discovery.YCTC,video=True),
           node('1-2.3','1-2',*umi_discovery.TACTILE,video=True),
           node('1-2.4','1-2',*umi_discovery.TACTILE,video=True),
           node('1-2.2.1','1-2.2',*umi_discovery.ESP32,serial='ESP-A',port=True),
           node('1-2.2.2','1-2.2',*umi_discovery.DECXIN,video=True),
           node('1-5','host',*umi_discovery.YCTC,video=True)]
    monkeypatch.setattr(discovery,'inventory',lambda:nodes)
    monkeypatch.setattr(discovery,'set_ego_internal_mode',lambda path:{'mode':1})
    monkeypatch.setattr(discovery,'camera_identity',lambda path:{'serial':'external'})
    monkeypatch.setattr(umi_discovery,'read_identity',lambda path:{'serial':'internal'})
    monkeypatch.setattr(umi_discovery,'read_stereo_binding',lambda port:'internal')
    monkeypatch.setattr(umi_discovery,'read_calibration',lambda path:SimpleNamespace(
        raw=path.encode(),metadata={'side':'left' if path.endswith('.3') else 'right','device_type':'bevel'}))
    return nodes


def test_complete_umi_is_one_device_and_external_stereo_is_not_claimed(hardware):
    report=discovery.discover_devices()
    assert report['issues']==[]
    assert [item['type'] for item in report['devices']]==['umi','ego_yctc']
    umi=report['devices'][0]
    assert set(umi['components'])=={'stereo','rgb','controller','tactile_left','tactile_right'}
    assert umi['id']=='umi:ESP-A'


def test_stm32_identity_retries_ping_without_guessing_side(monkeypatch):
    from collector.devices.fingertip import identity,protocol
    class Transport:
        def __init__(self,*args):self.writes=[];self.closed=False
        def open(self):pass
        def write(self,data):self.writes.append(data)
        def read(self,*args):
            if len(self.writes)<2:return b''
            return protocol.make_frame(protocol.TYPE_PING_ACK,1,100,
                self.writes[-1][-10:]+bytes(8),version=(1,2,202))
        def close(self):self.closed=True
    transport=Transport()
    monkeypatch.setattr(identity,'SerialTransport',lambda *args:transport)
    result=identity.read_identity('/dev/test',timeout_s=1)
    assert result=={'type':'glove','firmware':'1.2.202','side':'right'}
    assert len(transport.writes)==2 and transport.closed


@pytest.mark.parametrize('failure',['binding','duplicate_side','wrong_hub'])
def test_invalid_umi_reports_the_problem_and_never_borrows_another_unit(hardware,monkeypatch,failure):
    if failure=='binding':
        monkeypatch.setattr(umi_discovery,'read_stereo_binding',lambda port:'external')
    elif failure=='duplicate_side':
        monkeypatch.setattr(umi_discovery,'read_calibration',lambda path:SimpleNamespace(
            raw=b'flash',metadata={'side':'left','device_type':'bevel'}))
    else:
        next(n for n in hardware if (n['vid'],n['pid'])==umi_discovery.DECXIN)['parent']='elsewhere'
    report=discovery.discover_devices()
    assert report['issues'] and report['issues'][0]['type']=='umi'
    assert [d['type'] for d in report['devices']]==['ego_yctc']


def test_profile_expansion_preserves_one_source_without_umi_sides(hardware):
    report=discovery.discover_devices();umi,source=report['devices']
    with pytest.raises(ValueError,match='sync_mode'):
        profile_from_devices([umi])
    profile=profile_from_devices([umi],sync_mode='software')
    assert profile.devices[0].options['device']==umi['components']['stereo']['path']
    assert profile.devices[0].options['umi_owner']=='umi1'
    renamed=profile_from_devices([umi],names={umi['id']:'umi2'},sync_mode='software')
    assert renamed.devices[0].options['umi_owner']==renamed.devices[1].name=='umi2'
    assert profile.devices[1].name=='umi1'
    assert 'side' not in profile.devices[1].options
    assert profile.devices[1].options['identity']==umi['identity']
    other=deepcopy(umi);other['id']='umi:ESP-B'
    with pytest.raises(ValueError,match='shared source'):
        profile_from_devices([umi,other],sync_mode='hardware')
    profile=profile_from_devices([umi,other],source=source,sync_mode='hardware')
    assert [d.name for d in profile.devices]==['ego','umi1','umi2']
    assert 'umi_owner' not in profile.devices[0].options
    assert profile.devices[0].options=={**source['options'],'require_calibration':True,'expected_serial':'external'}
    assert all(entry.options['stereo_device']==umi['components']['stereo']['path'] for entry in profile.devices[1:])


def test_umi_aliases_follow_hardware_ids_not_selection_order(hardware):
    umi,source=discovery.discover_devices()['devices']
    other=deepcopy(umi);other['id']='umi:ESP-B'
    other['identity']['controller_serial']='ESP-B'
    mappings=[]
    for selected in ([umi,other],[other,umi]):
        profile=profile_from_devices(selected,source=source,sync_mode='hardware')
        mappings.append({entry.options['identity']['controller_serial']:entry.name
                         for entry in profile.devices if entry.type=='umi'})
    assert mappings==[{'ESP-A':'umi1','ESP-B':'umi2'}]*2


def test_explicit_alias_pins_a_unit_across_selections_without_changing_identity(hardware):
    umi,source=discovery.discover_devices()['devices']
    other=deepcopy(umi);other['id']='umi:ESP-B'
    other['identity']['controller_serial']='ESP-B'
    before=deepcopy([umi,other])
    names={umi['id']:'umi2',other['id']:'umi1'}
    for selected in ([umi],[umi,other],[other,umi]):
        aliases={item['id']:names[item['id']] for item in selected}
        profile=profile_from_devices(selected,source=source,names=aliases,sync_mode='software')
        for item,entry in zip(selected,profile.devices[1:]):
            assert entry.name==names[item['id']]
            assert entry.options['identity']==item['identity']
            assert entry.options['tactile_left']==item['options']['tactile_left']
            assert entry.options['tactile_right']==item['options']['tactile_right']
    assert [umi,other]==before


def test_legacy_umi_sides_do_not_assign_whole_unit_roles(hardware):
    umi,source=discovery.discover_devices()['devices']
    umi['options']['side']='right'
    other=deepcopy(umi);other['id']='umi:ESP-B'
    profile=profile_from_devices([umi,other],source=source,sync_mode='hardware',
                                 sides={umi['id']:'left',other['id']:'left'})
    assert [entry.name for entry in profile.devices[1:]]==['umi1','umi2']
    assert all('side' not in entry.options for entry in profile.devices[1:])
    assert umi['options']['side']=='right'  # The caller's discovery result is untouched.


def test_duplicate_logical_device_cannot_be_selected_twice(hardware):
    umi,source=discovery.discover_devices()['devices']
    with pytest.raises(ValueError,match='logical device IDs must be unique'):
        profile_from_devices([umi,deepcopy(umi)],source=source,sync_mode='hardware')


@pytest.mark.parametrize('name',['','..','.','../umi1','umi1/rgb','umi1\\rgb','UMI1','umi-1','umi 1',None,1])
def test_invalid_recording_alias_is_rejected(hardware,name):
    umi,_=discovery.discover_devices()['devices']
    with pytest.raises(ValueError,match='single path components'):
        profile_from_devices([umi],names={umi['id']:name},sync_mode='software')


def test_alias_collision_and_unknown_hardware_id_are_rejected(hardware):
    umi,_=discovery.discover_devices()['devices']
    with pytest.raises(ValueError,match='names must be unique'):
        profile_from_devices([umi],names={umi['id']:'ego'},sync_mode='software')
    with pytest.raises(ValueError,match='unselected logical device ID'):
        profile_from_devices([umi],names={'umi:UNKNOWN':'umi1'},sync_mode='software')


@pytest.mark.parametrize('kind',['glove','fingertip'])
def test_hand_modules_keep_their_own_left_right_contract(kind):
    hand={'type':kind,'id':kind+':STM32','options':{'side':'right','port':'port'}}
    profile=profile_from_devices([hand])
    assert profile.devices[0].name==kind+'_right'
    assert profile.devices[0].options==hand['options']


def test_session_snapshots_exact_calibration_before_start(tmp_path,fast,quiet_log):
    raw=b'\x00\xff\x10actual-calibration'
    class Source(SimSource):
        def calibration_assets(self):
            return (CalibrationAsset('tactile_left/flash.bin',raw,'raw','device_flash',{'side':'left'}),)
        def start(self):
            assert (tmp_path/'take/calib/ego/tactile_left/flash.bin').read_bytes()==raw
            return super().start()
    manifest=run_session([Source(hz=100)],tmp_path/'take',duration_s=.05,settings=fast,log=quiet_log)
    assert manifest['status']=='complete'
    entry=manifest['calibrations']['ego'][0]
    assert entry['sha256']==hashlib.sha256(raw).hexdigest() and entry['bytes']==len(raw)
    assert entry['identity']=={'side':'left'}
    from collector.sdk import Episode
    episode=Episode(tmp_path/'take')
    archived=list(episode.calibrations('ego'))
    assert len(archived)==1 and archived[0].data==raw
    (tmp_path/'take'/entry['path']).write_bytes(b'altered')
    with pytest.raises(ValueError,match='calibration integrity'):
        list(episode.calibrations('ego'))


def test_flash_unprogrammed_slots_are_preserved_without_numeric_defaults(monkeypatch):
    import struct
    from collector.devices.umi import calibration
    banks={name:bytes(size) for name,(_,size) in calibration.REGIONS.items()}
    banks['device']=b'bevel\0\0\0left\0\0\0\0'+bytes(24)
    banks['fw']=struct.pack('<5d',1,211,461,187,437)+b'\xff'*32
    monkeypatch.setattr(calibration,'sightac_flash',lambda device,regions:banks)
    result=calibration.read_calibration('/dev/test')
    assert result.metadata['fw_params'][5:]==[None]*4
    fw=next(r for r in result.metadata['regions'] if r['name']=='fw')
    assert result.raw[fw['offset']:fw['offset']+fw['length']]==banks['fw']


def test_unsupported_os_discovery_does_not_import_a_linux_backend(monkeypatch):
    from collector.platforms import discovery as platform_discovery
    monkeypatch.setattr(platform_discovery.sys,'platform','darwin')
    with pytest.raises(NotImplementedError,match='darwin'):
        platform_discovery.inventory()


def test_linux_kernel_restore_connects_only_the_original_interfaces(tmp_path,monkeypatch):
    import sys
    if not sys.platform.startswith('linux'):
        pytest.skip('Linux USB ioctl boundary')
    from collector.platforms.linux import usb
    device=tmp_path/'usb';device.mkdir()
    (device/'busnum').write_text('3');(device/'devnum').write_text('6')
    driver=tmp_path/'drivers/uvcvideo';driver.mkdir(parents=True)
    interface=device/'usb:1.0';interface.mkdir()
    (interface/'bInterfaceNumber').write_text('00')
    (interface/'driver').symlink_to(driver,target_is_directory=True)
    lease=usb.KernelDriverLease(device)
    (interface/'driver').unlink()
    calls=[]
    monkeypatch.setattr(usb.os,'open',lambda path,flags:7)
    monkeypatch.setattr(usb.os,'close',lambda fd:calls.append(('close',fd)))
    def connect(fd,request,payload,mutate):
        calls.append(('connect',usb._IOCTL.unpack(payload)))
        (interface/'driver').symlink_to(driver,target_is_directory=True)
    monkeypatch.setattr(usb.fcntl,'ioctl',connect)
    lease.restore()
    assert calls==[('connect',(0,usb.USBDEVFS_CONNECT,0)),('close',7)]


def test_two_umi_cannot_claim_the_same_bound_stereo_serial(hardware):
    copies=deepcopy([n for n in hardware if n['usb_path'].startswith('1-2')])
    for node in copies:
        node['usb_path']=node['usb_path'].replace('1-2','1-3',1)
        if node['parent']:node['parent']=node['parent'].replace('1-2','1-3',1)
        for video in node['video']:
            video['path']=video['path'].replace('1-2','1-3',1)
        if node['serial']=='ESP-A':node['serial']='ESP-B'
    hardware.extend(copies)
    report=discovery.discover_devices()
    assert any('multiple UMI' in issue['error'] for issue in report['issues'])
    assert not any(d['type']=='umi' for d in report['devices'])


@pytest.mark.parametrize('version,kind,side', [((0,0,151),'fingertip','left'),((1,2,212),'glove','right')])
def test_hand_discovery_uses_the_ping_firmware_not_the_shared_usb_id(monkeypatch,version,kind,side):
    import struct
    from collector.devices.fingertip import identity,protocol
    challenge=struct.pack('<HQ',0,123)
    class Transport:
        def open(self):pass
        def write(self,data):assert data==protocol.ping_request(challenge)
        def read(self,size,timeout):
            return protocol.make_frame(protocol.TYPE_PING_ACK,0,100,challenge+struct.pack('<II',100,101),version=version)
        def close(self):self.closed=True
    transport=Transport()
    monkeypatch.setattr(identity,'host_time_ns',lambda:123000)
    monkeypatch.setattr(identity,'SerialTransport',lambda port:transport)
    found=identity.read_identity('port')
    assert found['type']==kind and found['side']==side and transport.closed


def test_discover_sets_standalone_ego_to_internal_mode_only(hardware, monkeypatch):
    calls = []
    monkeypatch.setattr(discovery, 'set_ego_internal_mode', lambda path: calls.append(path))
    report = discovery.discover_devices()
    assert report['issues'] == []
    assert calls == ['/dev/1-5']
