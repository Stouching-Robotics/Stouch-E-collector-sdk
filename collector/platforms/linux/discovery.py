"""Read USB parents and endpoint addresses from sysfs without opening streams."""
from pathlib import Path

from ...transports.serial import list_ports


def _text(path):
    return path.read_text().strip() if path.exists() else None


def _usb_parent(path):
    return next((p for p in (path, *path.parents) if (p/'idVendor').exists()),None)


def inventory():
    nodes = {}
    for path in sorted(Path('/sys/bus/usb/devices').iterdir()):
        if ':' in path.name or not (path/'idVendor').exists():
            continue
        parent = path.resolve().parent
        nodes[path.name] = {
            'usb_path': path.name, 'parent': parent.name if (parent/'idVendor').exists() else None,
            'vid': int((path/'idVendor').read_text(),16),
            'pid': int((path/'idProduct').read_text(),16),
            'usb_class': int((path/'bDeviceClass').read_text(),16),
            'product': _text(path/'product'), 'manufacturer': _text(path/'manufacturer'),
            'serial': _text(path/'serial'), 'video': [], 'serial_ports': [],
        }
    aliases = {}
    for path in sorted(Path('/dev/v4l/by-path').glob('*')):
        aliases.setdefault(str(path.resolve()), []).append(str(path))
    for path in sorted(Path('/sys/class/video4linux').glob('video*')):
        parent = _usb_parent((path/'device').resolve())
        if parent is None or parent.name not in nodes:  # USB discovery does not enumerate virtual/MIPI capture devices.
            continue
        if int((path/'index').read_text()) != 0:
            continue
        device = '/dev/'+path.name
        nodes[parent.name]['video'].append({
            'device': device, 'path': aliases[device][0] if device in aliases else device,
            'path_source': 'by-path' if device in aliases else 'video_node',
            'name': (path/'name').read_text().strip(),
        })
    serial_aliases = {}
    for path in sorted(Path('/dev/serial/by-id').glob('*')):
        serial_aliases.setdefault(str(path.resolve()), []).append(str(path))
    for port in list_ports():
        if port['vid'] is None:
            continue
        device = port['device']
        tty_device = Path('/sys/class/tty')/Path(device).name/'device'
        if not tty_device.exists():
            continue
        parent = _usb_parent(tty_device.resolve())
        if parent is None or parent.name not in nodes:
            continue
        nodes[parent.name]['serial_ports'].append({
            **port, 'path': serial_aliases[device][0] if device in serial_aliases else device,
            'path_source': 'by-id' if device in serial_aliases else 'tty_node',
        })
    return list(nodes.values())
