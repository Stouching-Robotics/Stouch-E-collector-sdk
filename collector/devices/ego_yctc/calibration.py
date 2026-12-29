"""Complete vendor calibration snapshots, usable online and without a camera."""
from dataclasses import dataclass
import hashlib
import json
import zlib

from ...core.device import CalibrationAsset
from ...core.packet import CaptureError


@dataclass(frozen=True)
class StereoCalibration:
    raw: bytes
    json_data: bytes
    descriptor: dict

    @property
    def parsed(self):
        return json.loads(self.json_data)

    @property
    def identity(self):
        header = self.parsed['header']
        return {'serial': header['serial_number'],
                'schema_version': header['schema_version'],
                'calibration_sha256': hashlib.sha256(self.raw).hexdigest(),
                'calibration_bytes': len(self.raw)}

    def assets(self):
        identity = self.identity
        version = self.descriptor.get('calibration_version')
        assets = [CalibrationAsset('calibration.bin', self.raw, 'yctc-calibration-blob',
                                   'device_flash', identity, version),
                  CalibrationAsset('calibration.json', self.json_data, 'application/json',
                                   'device_flash', identity, version)]
        if self.parsed['format'] == 'kalibr_camchain_imucam':
            assets.append(CalibrationAsset('calibration.yaml', self.parsed['kalibr_yaml'].encode('utf-8'),
                                          'application/yaml', 'device_flash', identity, version))
        return tuple(assets)


def checked_snapshot(raw, json_data, response):
    """The vendor tool checks chunk CRC16 and the blob's own header/tail CRC."""
    if not raw or len(raw) != response['blob_length'] or zlib.crc32(raw) & 0xffffffff != response['blob_crc32']:
        raise CaptureError('YCTC calibration readback length/CRC does not match CALIB_INFO')
    snapshot = StereoCalibration(raw, json_data, {
        'payload_crc32': response['blob_crc32'], 'payload_length': response['blob_length'],
        'calibration_version': response['calibration_version'], 'schema_version': response['schema_version']})
    if snapshot.parsed['header']['schema_version'] != response['schema_version']:
        raise CaptureError('YCTC calibration parsed schema does not match CALIB_INFO')
    return snapshot


def read_calibration(device, *, control=None):
    if control is None:
        from ...platforms.camera import ego_control
        from .device import DEFAULT_XU_TOOL
        control = ego_control(device, DEFAULT_XU_TOOL)
    return control.read_calibration()


def read_device_calibrations(selected):
    snapshot = read_calibration(selected['options']['device'])
    expected = selected.get('identity', {}).get('serial')
    if expected and snapshot.identity['serial'] != expected:
        raise CaptureError('YCTC identity changed since discovery')
    return snapshot.assets()
