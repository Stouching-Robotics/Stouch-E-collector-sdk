"""Read the serial inside the active calibration, rather than the shared USB SN."""
from ...core.compatibility import evaluate_ego_compatibility
from ...core.packet import CaptureError
from .calibration import read_calibration


def read_firmware_info(device):
    """Query Ego firmware version/protocol generation (best-effort, non-fatal)."""
    from ...platforms.camera import ego_control
    from .device import DEFAULT_XU_TOOL
    try:
        ctrl = ego_control(device, DEFAULT_XU_TOOL)
        if hasattr(ctrl, 'get_firmware_info'):
            info = ctrl.get_firmware_info()
            if isinstance(info, dict):
                return info
    except Exception:
        pass
    return {'protocol_generation': '', 'firmware': ''}


def read_identity(device):
    identity = dict(read_calibration(device).identity)
    if not identity.get('serial'):
        raise CaptureError(f'{device}: in-camera calibration has no serial_number')
    fw_info = read_firmware_info(device)
    if fw_info.get('protocol_generation'):
        identity['protocol_generation'] = fw_info['protocol_generation']
    if fw_info.get('firmware'):
        identity['firmware'] = fw_info['firmware']
    if fw_info.get('version_name') or fw_info.get('version_code'):
        identity['firmware_info'] = {
            k: fw_info[k] for k in ('version_name', 'version_code', 'build_type', 'iq_version')
            if fw_info.get(k)
        }
    identity['compatibility'] = evaluate_ego_compatibility(identity)
    return identity


def set_internal_mode(device):
    """Switch a standalone Ego YCTC camera to internal trigger mode during discovery."""
    from ...platforms.camera import ego_control
    from .device import DEFAULT_XU_TOOL
    return ego_control(device, DEFAULT_XU_TOOL).set_output_mode('internal')
