"""Hardware-derived logical devices. Profiles are never used as scan input."""
import sys

from ..platforms.discovery import inventory
from .compatibility import evaluate_device_compatibility
from ..devices.ego_yctc.identity import (
    read_identity as camera_identity,
    set_internal_mode as set_ego_internal_mode,
)
from ..devices.fingertip.identity import read_identity as hand_identity
from ..devices.umi.discovery import discover_umi, YCTC, DECXIN, ESP32


def discover_devices():
    endpoints = inventory()
    nodes = {node['usb_path']:node for node in endpoints}
    devices, issues, owned = [], [], set()
    def attempt(kind, node, function):
        try:
            found = function()
        except (OSError,RuntimeError) as exc:
            issues.append({'type':kind,'usb_path':node['usb_path'],'error':str(exc)})
        else:
            devices.append(found)
    for node in endpoints:
        if (node['vid'],node['pid']) != ESP32:
            continue
        parent = nodes.get(node['parent'])
        outer = nodes.get(parent['parent']) if parent else None
        if outer is None:
            issues.append({'type':'umi','usb_path':node['usb_path'],'error':'ESP32 has no two-Hub parent chain'})
            continue
        # Reserve the complete physical subtree, including incomplete UMI candidates.
        owned.update(p for p in nodes if p == outer['usb_path'] or p.startswith(outer['usb_path']+'.'))
        attempt('umi',node,lambda node=node:discover_umi(node,nodes))
    for node in endpoints:
        if node['usb_path'] in owned:
            continue
        usb_id = node['vid'],node['pid']
        if usb_id == YCTC and node['video']:
            def stereo(node=node):
                if len(node['video']) != 1:
                    raise RuntimeError('YCTC has multiple capture endpoints')
                path = node['video'][0]['path']
                set_ego_internal_mode(path)
                identity = camera_identity(path)
                return {'type':'ego_yctc','id':'yctc:'+identity['serial'],'identity':identity,
                        'usb_path':node['usb_path'],'options':{'device':path}}
            attempt('ego_yctc',node,stereo)
        elif usb_id == DECXIN and node['video']:
            if len(node['video']) != 1:
                issues.append({'type':'decxin','usb_path':node['usb_path'],'error':'multiple capture endpoints'})
            else:
                devices.append({'type':'decxin','id':'decxin-port:'+node['usb_path'],
                                'identity_scope':'current_usb_attachment','usb_path':node['usb_path'],
                                'options':{'device':node['video'][0]['path']}})
        elif usb_id == (0x0483,0x5740):
            for port in node['serial_ports']:
                def hand(node=node,port=port):
                    identity = hand_identity(port['path'])
                    if not node['serial']:
                        raise RuntimeError('STM32 USB serial is empty')
                    options = {'port':port['path']}
                    if identity['side'] is not None:
                        options['side'] = identity['side']
                    return {'type':identity['type'],'id':identity['type']+':'+node['serial'],
                            'identity':{'usb_serial':node['serial'],**identity,
                                        'compatibility':evaluate_device_compatibility(identity['type'], identity)},
                            'usb_path':node['usb_path'],'options':options}
                attempt('stm32_hand',node,hand)
    by_stereo = {}
    for item in devices:
        if item['type']=='umi':
            by_stereo.setdefault(item['identity']['bound_stereo_serial'],[]).append(item['id'])
    invalid = set()
    for serial,owners in by_stereo.items():
        if len(owners)>1:
            invalid.update(owners)
            issues.append({'type':'umi','error':f'bound stereo serial {serial!r} is claimed by multiple UMI','devices':owners})
    devices = [item for item in devices if item['id'] not in invalid]
    ids = [item['id'] for item in devices]
    duplicate = {key for key in ids if ids.count(key)>1}
    if duplicate:
        issues.extend({'id':key,'error':'duplicate logical hardware identity'} for key in sorted(duplicate))
        devices = [item for item in devices if item['id'] not in duplicate]
    return {'platform':sys.platform,'devices':devices,'issues':issues,'endpoints':endpoints}
