"""Sightac Flash layout: preserve programmed bytes and explicit unprogrammed slots."""
from dataclasses import dataclass,replace
import hashlib
import json
import math
import struct

from ...core.packet import CaptureError
from ...core.device import CalibrationAsset
from ...platforms.discovery import sightac_flash

REGIONS = {'device':(0x45000,40),'fx':(0x41000,40),'fy':(0x42000,40),
           'fz':(0x43000,168),'fw':(0x44000,72),'ft':(0x47000,160)}


@dataclass(frozen=True)
class TactileCalibration:
    raw: bytes
    metadata: dict


def read_calibration(device):
    banks = sightac_flash(device,REGIONS)
    try:
        fields = [None if banks['device'][i:i+8] == b'\xff'*8 else
                  banks['device'][i:i+8].split(b'\0',1)[0].decode('ascii') for i in range(0,40,8)]
    except UnicodeDecodeError as exc:
        raise CaptureError(f'{device}: malformed ASCII identity in Sightac Flash') from exc
    if fields[0] not in ('planar','curved','bevel') or fields[1] not in ('left','right'):
        raise CaptureError(f'{device}: invalid Flash type/side {fields[:2]!r}')
    parameters = {}
    layout = []
    raw = bytearray()
    for name,(address,size) in REGIONS.items():
        data = banks[name]
        layout.append({'name':name,'flash_address':address,'offset':len(raw),'length':size})
        raw.extend(data)
        if name == 'device':
            continue
        values = [None if data[i:i+8] == b'\xff'*8 else struct.unpack('<d',data[i:i+8])[0]
                  for i in range(0,size,8)]
        if any(value is not None and not math.isfinite(value) for value in values):
            raise CaptureError(f'{device}: non-finite {name} calibration value in Flash')
        parameters[name+'_params'] = values
    if any(all(value is None for value in parameters[key]) for key in ('fx_params','fy_params','fz_params')):
        raise CaptureError(f'{device}: required force calibration bank is unprogrammed')
    return TactileCalibration(bytes(raw),{
        'schema':'sightac-flash/1','source':'device_flash','side':fields[1],
        'device_type':fields[0],'device_params':fields,'regions':layout,**parameters,
        'unprogrammed_value':None,'format_version':None,
    })


def calibration_assets(calibration, device):
    """Identical Flash snapshot format for live SDK reads and recording."""
    identity={'device':device,'side':calibration.metadata['side'],
              'device_type':calibration.metadata['device_type']}
    metadata={**calibration.metadata,'identity':identity,'raw_file':'flash.bin',
              'raw_sha256':hashlib.sha256(calibration.raw).hexdigest()}
    return (CalibrationAsset('flash.bin',calibration.raw,'sightac-flash-regions/1','device_flash',identity),
            CalibrationAsset('flash.json',(json.dumps(metadata,ensure_ascii=False,indent=2)+'\n').encode(),
                             'application/json','device_flash',identity))


def read_device_calibrations(selected):
    """Read only identity/Flash protocols, never prepare or start a video stream."""
    from ..ego_yctc.calibration import read_calibration as read_stereo
    from .identity import read_stereo_binding
    identity=selected['identity']
    components=selected['components']
    binding=read_stereo_binding(components['controller']['path'])
    if binding!=identity['bound_stereo_serial']:
        raise CaptureError('UMI stereo binding changed since discovery')
    stereo=read_stereo(components['stereo']['path'])
    if stereo.identity['serial']!=binding:
        raise CaptureError('UMI calibration belongs to a different stereo camera')
    assets=[replace(asset,name='stereo/'+asset.name,identity={**asset.identity,'umi':identity})
            for asset in stereo.assets()]
    for side in ('left','right'):
        path=components['tactile_'+side]['path']
        tactile=read_calibration(path)
        if tactile.metadata['side']!=side:
            raise CaptureError(f'UMI tactile_{side}: Flash side changed since discovery')
        assets.extend(replace(asset,name=f'tactile_{side}/'+asset.name,
                              identity={**asset.identity,'umi':identity})
                      for asset in calibration_assets(tactile,path))
    return tuple(assets)
