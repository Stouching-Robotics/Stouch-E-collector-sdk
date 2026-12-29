"""Windows USB topology discovery for collector.core.discovery.

Uses libusb (via libusb_package) for physical USB bus/port topology, Windows Nori
SDK for DECXIN endpoints, WinUSB/DirectShow detection for YCTC stereo cameras, and
pyserial list_ports for STM32/ESP32 serial devices.
"""
from __future__ import annotations

from typing import Any

from ...transports.serial import list_ports
from .usb import has_present_usb_service

YCTC = (0x1D6B, 0x0004)
DECXIN = (0x1BCF, 0x2D4F)
TACTILE = (0x0C45, 0x636F)


def _usb_path(dev: Any) -> tuple[str, str | None]:
    bus = int(getattr(dev, "bus", 0) or 0)
    ports = tuple(getattr(dev, "port_numbers", ()) or ())
    if ports:
        path = f"{bus}-{'.'.join(str(p) for p in ports)}"
        parent = f"{bus}-{'.'.join(str(p) for p in ports[:-1])}" if len(ports) > 1 else None
        return path, parent
    addr = int(getattr(dev, "address", 0) or 0)
    return f"{bus}-addr{addr}", None


def _safe_usb_string(dev: Any, idx: int) -> str | None:
    if not idx:
        return None
    try:
        import usb.util
        val = usb.util.get_string(dev, idx)
        return str(val).strip() if val else None
    except Exception:
        return None


def _yctc_winusb_active() -> bool:
    return has_present_usb_service("VID_1D6B&PID_0004&MI_00", "winusb")


def _nori_decxin_endpoints() -> list[dict[str, Any]]:
    try:
        from .nori import WindowsNoriSdk
        sdk = WindowsNoriSdk()
        try:
            return [r for r in sdk.devices() if (r["vid"], r["pid"]) == DECXIN]
        finally:
            sdk.close()
    except Exception:
        return []


def inventory() -> list[dict[str, Any]]:
    import libusb_package
    import usb.core

    backend = libusb_package.get_libusb1_backend()
    usb_devs = list(usb.core.find(find_all=True, backend=backend) or [])
    present_vid_pids = {(int(d.idVendor), int(d.idProduct)) for d in usb_devs}
    winusb_yctc = (YCTC in present_vid_pids) and _yctc_winusb_active()
    from .libusb_decxin import is_libusbk_decxin_present
    from .sonix import enum_dll_sightac_paths, is_libusbk_sightac_present
    libusbk_decxin = (DECXIN in present_vid_pids) and is_libusbk_decxin_present()
    libusbk_sightac = (TACTILE in present_vid_pids) and is_libusbk_sightac_present()
    nori_rows = _nori_decxin_endpoints() if (DECXIN in present_vid_pids and not libusbk_decxin) else []
    sightac_dll_paths = enum_dll_sightac_paths() if (TACTILE in present_vid_pids and not libusbk_sightac) else []
    nori_cursor = 0
    sightac_cursor = 0

    nodes: dict[str, dict[str, Any]] = {}
    for dev in usb_devs:
        path, parent = _usb_path(dev)
        vid, pid = int(dev.idVendor), int(dev.idProduct)
        node: dict[str, Any] = {
            "usb_path": path,
            "parent": parent,
            "vid": vid,
            "pid": pid,
            "usb_class": int(getattr(dev, "bDeviceClass", 0) or 0),
            "product": _safe_usb_string(dev, int(getattr(dev, "iProduct", 0) or 0)),
            "manufacturer": _safe_usb_string(dev, int(getattr(dev, "iManufacturer", 0) or 0)),
            "serial": _safe_usb_string(dev, int(getattr(dev, "iSerialNumber", 0) or 0)),
            "video": [],
            "serial_ports": [],
        }
        if (vid, pid) == YCTC:
            if winusb_yctc:
                ep = f"winusb:{int(dev.bus)}:{int(dev.address)}"
                node["video"].append({
                    "device": ep,
                    "path": ep,
                    "path_source": "winusb",
                    "name": node["product"] or "UVC Camera 1",
                })
            else:
                node["video"].append({
                    "device": "UVC Camera 1",
                    "path": "UVC Camera 1",
                    "path_source": "dshow",
                    "name": node["product"] or "UVC Camera 1",
                })
        elif (vid, pid) == DECXIN:
            if libusbk_decxin:
                ep = f"libusb:{path}"
                node["video"].append({
                    "device": ep,
                    "path": ep,
                    "path_source": "libusbk",
                    "name": node["product"] or "DECXIN CAMERA",
                })
            elif nori_cursor < len(nori_rows):
                row = nori_rows[nori_cursor]
                nori_cursor += 1
                loc = row["location"] or f"decxin:{row['sdk_id']}"
                node["video"].append({
                    "device": loc,
                    "path": loc,
                    "path_source": "nori",
                    "name": row.get("product") or "DECXIN CAMERA",
                })
            else:
                ep = f"decxin:{nori_cursor}"
                nori_cursor += 1
                node["video"].append({
                    "device": ep,
                    "path": ep,
                    "path_source": "nori",
                    "name": node["product"] or "DECXIN CAMERA",
                })
        elif (vid, pid) == TACTILE:
            if libusbk_sightac:
                ep = f"libusb-tactile:{path}"
                node["video"].append({
                    "device": ep,
                    "path": ep,
                    "path_source": "libusbk",
                    "name": node["product"] or "Sightac Tactile",
                })
            elif sightac_cursor < len(sightac_dll_paths):
                ep = sightac_dll_paths[sightac_cursor]
                sightac_cursor += 1
                node["video"].append({
                    "device": ep,
                    "path": ep,
                    "path_source": "sonix-dll",
                    "name": node["product"] or "Sightac Tactile",
                })
        nodes[path] = node

    # Fix parent references to only point to known nodes
    for node in nodes.values():
        if node["parent"] not in nodes:
            node["parent"] = None

    # Attach serial ports (STM32 gloves/fingertips, ESP32 UMI) to matching USB nodes
    for port in list_ports():
        pvid, ppid = port.get("vid"), port.get("pid")
        if pvid is None or ppid is None:
            continue
        pser = str(port.get("serial_number") or "").strip().lower()
        matches = [n for n in nodes.values() if (n["vid"], n["pid"]) == (pvid, ppid)]
        target = None
        if pser:
            by_ser = [n for n in matches if (n["serial"] or "").strip().lower() == pser]
            if len(by_ser) == 1:
                target = by_ser[0]
        if target is None and len(matches) == 1:
            target = matches[0]
        if target is None and matches:
            # Multiple identical USB serial devices (e.g. left/right STM32 fingertips or gloves)
            # where libusb cannot read iSerialNumber from usbser-bound nodes: assign each COM port
            # deterministically to the next free matching USB node and populate its serial.
            free = [n for n in sorted(matches, key=lambda x: x["usb_path"]) if not n["serial_ports"]]
            if free:
                target = free[0]
        if target is not None:
            if not target["serial"] and port.get("serial_number"):
                target["serial"] = str(port["serial_number"]).strip()
            target["serial_ports"].append({
                **port,
                "path": port["device"],
                "path_source": "com_port",
            })

    return sorted(nodes.values(), key=lambda n: n["usb_path"])
