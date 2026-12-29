"""Identify one complete UMI from its exact two-hub structure and live identities."""
import hashlib

from ...core.packet import CaptureError
from ..ego_yctc.identity import read_identity
from .calibration import read_calibration
from .identity import read_stereo_binding

YCTC = (0x1d6b,0x0004)
TACTILE = (0x0c45,0x636f)
DECXIN = (0x1bcf,0x2d4f)
ESP32 = (0x303a,0x1001)


def _one(nodes, description):
    if len(nodes) != 1:
        raise CaptureError(f'UMI requires exactly one {description}; found {len(nodes)}')
    return nodes[0]


def _video(node):
    endpoint = _one(node['video'], f"capture endpoint at {node['usb_path']}")
    return {key:node[key] for key in ('usb_path','serial','vid','pid')} | endpoint


def discover_umi(esp, nodes):
    inner = nodes[esp['parent']]
    outer = nodes[inner['parent']]
    if inner['usb_class'] != 9 or outer['usb_class'] != 9:
        raise CaptureError('UMI ESP32 must be below a child Hub of the main Hub')
    children = [n for n in nodes.values() if n['parent'] == outer['usb_path']]
    inner_children = [n for n in nodes.values() if n['parent'] == inner['usb_path']]
    stereo_node = _one([n for n in children if (n['vid'],n['pid']) == YCTC], 'YCTC directly below the main Hub')
    rgb_node = _one([n for n in inner_children if (n['vid'],n['pid']) == DECXIN], 'DECXIN sharing the ESP32 child Hub')
    _one([n for n in inner_children if (n['vid'],n['pid']) == ESP32], 'ESP32 in the child Hub')
    tactile_nodes = [n for n in children if (n['vid'],n['pid']) == TACTILE]
    if len(tactile_nodes) != 2:
        raise CaptureError(f'UMI requires two tactile cameras directly below the main Hub; found {len(tactile_nodes)}')
    if not esp['serial']:
        raise CaptureError('UMI ESP32 USB hardware serial is empty')
    port = _one(esp['serial_ports'],'ESP32 serial endpoint')['path']
    binding = read_stereo_binding(port)
    stereo = _video(stereo_node)
    stereo['identity'] = read_identity(stereo['path'])
    if binding != stereo['identity']['serial']:
        raise CaptureError(f"ESP32 bound stereo {binding!r} differs from in-Hub YCTC {stereo['identity']['serial']!r}")
    components = {'stereo':stereo,'rgb':_video(rgb_node),
                  'controller':{'path':port,'usb_path':esp['usb_path'],'serial':esp['serial']}}
    for node in tactile_nodes:
        camera = _video(node)
        calibration = read_calibration(camera['path'])
        side = calibration.metadata['side']
        key = 'tactile_'+side
        if key in components:
            raise CaptureError(f'UMI has duplicate Flash side {side!r}')
        camera['identity'] = {'side':side,'device_type':calibration.metadata['device_type'],
                              'flash_sha256':hashlib.sha256(calibration.raw).hexdigest()}
        components[key] = camera
    if not {'tactile_left','tactile_right'} <= components.keys():
        raise CaptureError('UMI Flash identities must contain one left and one right tactile')
    identity = {'controller_serial':esp['serial'],'bound_stereo_serial':binding}
    return {'type':'umi','id':'umi:'+esp['serial'],'identity':identity,
            'usb_path':outer['usb_path'],'components':components,
            'options':{'rgb_device':components['rgb']['path'],
                       'tactile_left':components['tactile_left']['path'],
                       'tactile_right':components['tactile_right']['path'],
                       'controller_port':port,'identity':identity}}
