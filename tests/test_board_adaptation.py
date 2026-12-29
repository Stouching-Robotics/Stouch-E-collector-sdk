"""Two-tier embedded board adaptation layer tests (generic board + RV1126B model)."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import struct
import threading

import pytest

from collector.apps import cli
from collector.core.packet import CaptureError, Packet
from collector.devices.decxin import nori
from collector.devices.decxin.device import Decxin
from collector.devices.decxin.sim import FakeNori
from collector.devices.umi import calibration as umi_cal
from collector.platforms import camera, discovery as plat_discovery
from collector.platforms.board import (
    BoardAdapter,
    GenericLinuxBoardAdapter,
    detect_board,
    register_board,
    registered_boards,
)
from collector.platforms.board.models.h618 import H618Adapter
from collector.platforms.board.models.rv1126b import Rv1126bAdapter
from collector.platforms.board.models.rv1126b.decxin import DecxinHybridCapture
from collector.platforms.board import sonix_xu
from collector.platforms.board.usb import ensure_uvcvideo_bound, resolve_usb_device, video_node_for_usb
from collector.storage.config import ReferenceConfig
from collector.storage.video import VideoWriter, _has_h264_idr
from collector.transports.libuvc import RawUvcFrame


# ---- 1. Two-tier board detection & registry ---------------------------------

def test_board_detection_two_tier_matrix(monkeypatch):
    monkeypatch.delenv('COLLECTOR_BOARD', raising=False)
    assert detect_board(system='linux', arch='x86_64', compatible=()) is None
    assert detect_board(system='win32', arch='AMD64', compatible=()) is None

    rv = detect_board(
        system='linux',
        arch='aarch64',
        compatible=('rockchip,rv1126b-evb1-v11', 'rockchip,rv1126b'),
    )
    assert isinstance(rv, Rv1126bAdapter)
    assert rv.info.model == 'rv1126b'
    assert rv.storage_defaults().codec_backend == 'mpp'
    assert rv.storage_defaults().hardware_mode == 'required'
    assert rv.decxin_backend() == 'nori_control_libuvc'
    assert rv.sightac_flash_backend() == 'uvc_xu'

    h618 = detect_board(
        system='linux',
        arch='aarch64',
        compatible=('xunlong,orangepi-zero2w', 'allwinner,sun50i-h618'),
    )
    assert isinstance(h618, H618Adapter)
    assert h618.info.model == 'h618'
    assert h618.storage_defaults().codec_backend == 'ffmpeg'
    assert h618.storage_defaults().hardware_mode == 'auto'
    assert h618.storage_defaults().queue_capacity == 2048
    assert h618.storage_defaults().periodic_fsync_s == 10.0
    assert h618.decxin_backend() == 'nori_control_libuvc'

    assert isinstance(detect_board(system='linux', arch='x86_64', override='h618'), H618Adapter)

    generic = detect_board(
        system='linux',
        arch='aarch64',
        compatible=('acme,future-board',),
    )
    assert isinstance(generic, GenericLinuxBoardAdapter)
    assert generic.info.model == 'generic'
    assert generic.storage_defaults().codec_backend == 'ffmpeg'

    # Explicit overrides
    assert isinstance(detect_board(system='linux', arch='x86_64', override='rv1126b'), Rv1126bAdapter)
    assert isinstance(detect_board(system='linux', arch='x86_64', override='generic'), GenericLinuxBoardAdapter)
    assert detect_board(system='linux', arch='aarch64', compatible=('rockchip,rv1126b',), override='none') is None
    with pytest.raises(ValueError, match='unknown COLLECTOR_BOARD'):
        detect_board(system='linux', arch='aarch64', override='nonexistent-soc')


def test_rk3588_board_detection(monkeypatch):
    from collector.platforms.board.models.rk3588 import Rk3588Adapter

    monkeypatch.delenv('COLLECTOR_BOARD', raising=False)
    detected = detect_board(system='linux', arch='aarch64', compatible=('rockchip,rk3588-evb',))
    assert isinstance(detected, Rk3588Adapter)
    assert detected.info.model == 'rk3588'
    assert detected.storage_defaults().codec_backend == 'ffmpeg'


def test_custom_board_model_registration(monkeypatch):
    class CustomTestAdapter(BoardAdapter):
        model = 'custom-test'
        display_name = 'Custom Test Board'

        @classmethod
        def matches(cls, arch, compatible):
            return arch == 'aarch64' and any('example,custom-board' in item for item in compatible)

    from collector.platforms import board as board_pkg
    monkeypatch.setitem(board_pkg._REGISTRY, 'custom-test', CustomTestAdapter)
    assert 'custom-test' in registered_boards()
    detected = detect_board(system='linux', arch='aarch64', compatible=('example,custom-board-evb',))
    assert isinstance(detected, CustomTestAdapter)


# ---- 2. Embedded USB topology & safe drivers_probe handoff ------------------

def _make_fake_sysfs(root: Path, *, controller='21480000.usb', bus=1, port='1.4',
                     vid='1bcf', pid='2d4f', driver='uvcvideo', video_name='video30'):
    usb_dir = root / 'devices' / 'platform' / controller / f'usb{bus}' / f'{bus}-1' / f'{bus}-{port}'
    iface_dir = usb_dir / f'{bus}-{port}:1.0'
    iface_dir.mkdir(parents=True)
    (usb_dir / 'busnum').write_text(f'{bus}\n')
    (usb_dir / 'devnum').write_text('4\n')
    (usb_dir / 'devpath').write_text(f'{port}\n')
    (usb_dir / 'idVendor').write_text(f'{vid}\n')
    (usb_dir / 'idProduct').write_text(f'{pid}\n')

    bus_devs = root / 'bus' / 'usb' / 'devices'
    bus_devs.mkdir(parents=True, exist_ok=True)
    os.symlink(usb_dir, bus_devs / f'{bus}-{port}')

    if driver is not None:
        drv_dir = root / 'bus' / 'usb' / 'drivers' / driver
        drv_dir.mkdir(parents=True, exist_ok=True)
        os.symlink(drv_dir, iface_dir / 'driver')

    if video_name is not None:
        v4l = root / 'class' / 'video4linux' / video_name
        v4l.mkdir(parents=True, exist_ok=True)
        (v4l / 'index').write_text('0\n')
        os.symlink(iface_dir, v4l / 'device')
    return usb_dir, iface_dir


def test_resolve_usb_device_supports_platform_usbv2_and_bare_port(tmp_path):
    usb_dir, _ = _make_fake_sysfs(tmp_path, controller='21480000.usb', bus=1, port='1.4')

    by_path = '/dev/v4l/by-path/platform-21480000.usb-usb-0:1.4:1.0-video-index0'
    by_path_v2 = '/dev/v4l/by-path/platform-21480000.usb-usbv2-0:1.4:1.0-video-index0'

    assert resolve_usb_device(by_path, sysfs_root=tmp_path) == usb_dir.resolve()
    assert resolve_usb_device(by_path_v2, sysfs_root=tmp_path) == usb_dir.resolve()
    assert resolve_usb_device('1-1.4', sysfs_root=tmp_path) == usb_dir.resolve()
    assert resolve_usb_device('usb:1-1.4', sysfs_root=tmp_path) == usb_dir.resolve()
    assert resolve_usb_device('/dev/video30', sysfs_root=tmp_path) == usb_dir.resolve()
    assert video_node_for_usb(usb_dir, sysfs_root=tmp_path) == '/dev/video30'


def test_ensure_uvcvideo_bound_safety_and_probe(tmp_path):
    usb_dir, iface_dir = _make_fake_sysfs(tmp_path, driver='uvcvideo')
    assert ensure_uvcvideo_bound(usb_dir, expected_vid=0x1BCF, expected_pid=0x2D4F, sysfs_root=tmp_path) is False

    # Wrong VID/PID must be rejected without touching drivers_probe.
    with pytest.raises(CaptureError, match='refusing driver handoff'):
        ensure_uvcvideo_bound(usb_dir, expected_vid=0x0C45, expected_pid=0x636F, sysfs_root=tmp_path)

    # Foreign driver must never be hijacked.
    (iface_dir / 'driver').unlink()
    other_drv = tmp_path / 'bus' / 'usb' / 'drivers' / 'usbfs'
    other_drv.mkdir(parents=True, exist_ok=True)
    os.symlink(other_drv, iface_dir / 'driver')
    with pytest.raises(CaptureError, match='refusing hijack'):
        ensure_uvcvideo_bound(usb_dir, expected_vid=0x1BCF, expected_pid=0x2D4F, sysfs_root=tmp_path)

    # Unbound interface triggers drivers_probe and succeeds once kernel binds uvcvideo.
    (iface_dir / 'driver').unlink()
    probe_file = tmp_path / 'bus' / 'usb' / 'drivers_probe'
    probe_file.write_bytes(b'')
    uvc_drv = tmp_path / 'bus' / 'usb' / 'drivers' / 'uvcvideo'
    uvc_drv.mkdir(parents=True, exist_ok=True)

    def simulate_kernel():
        for _ in range(50):
            if probe_file.read_bytes() == b'1-1.4:1.0':
                os.symlink(uvc_drv, iface_dir / 'driver')
                return
            threading.Event().wait(0.01)

    worker = threading.Thread(target=simulate_kernel, daemon=True)
    worker.start()
    try:
        assert ensure_uvcvideo_bound(
            usb_dir, expected_vid=0x1BCF, expected_pid=0x2D4F, sysfs_root=tmp_path, timeout_s=1.0
        ) is True
    finally:
        worker.join(2)


# ---- 3. Pure Linux UVC XU Sightac Flash reader ------------------------------

def test_sonix_uvc_xu_flash_reader_roundtrips_sightac_calibration(monkeypatch):
    # Populate simulated Flash memory for all Sightac regions.
    flash = bytearray(b'\xff' * 0x50000)

    def put(addr: int, data: bytes):
        flash[addr:addr + len(data)] = data

    put(0x45000, b'bevel\x00\x00\x00left\x00\x00\x00\x00SN12345\x00' + b'\xff' * 16)
    put(0x41000, struct.pack('<5d', 1.0, 2.0, 3.0, 4.0, 5.0))
    put(0x42000, struct.pack('<5d', -1.0, -2.0, -3.0, -4.0, -5.0))
    put(0x43000, struct.pack('<21d', *[float(i) for i in range(21)]))
    put(0x44000, struct.pack('<9d', *[0.5 * i for i in range(9)]))
    put(0x47000, struct.pack('<20d', *[0.25 * i for i in range(20)]))

    regs = {0x101F: 0xAA, 0x80F0: 0x98, 0x80F1: 0x00, 0x80F3: 0x00}
    last_reg_addr = [None]
    pending_flash = [b'']

    def fake_query(unit: int, selector: int, req: int, buf: bytearray) -> bool:
        if unit != 4:
            return False
        if selector == 1 and req == sonix_xu.UVC_SET_CUR:
            addr = buf[0] | (buf[1] << 8)
            last_reg_addr[0] = addr
            if buf[3] == 0:
                regs[addr] = buf[2]
            return True
        if selector == 1 and req == sonix_xu.UVC_GET_CUR:
            buf[2] = regs.get(last_reg_addr[0], 0)
            return True
        if selector == 6 and req == sonix_xu.UVC_SET_CUR:
            addr = int.from_bytes(buf[0:4], 'little')
            length = buf[5]
            pending_flash[0] = bytes(flash[addr:addr + length])
            return True
        if selector == 6 and req == sonix_xu.UVC_GET_CUR:
            buf[:len(pending_flash[0])] = pending_flash[0]
            return True
        return False

    monkeypatch.setattr(
        umi_cal,
        'sightac_flash',
        lambda dev, regions: sonix_xu.read_flash(dev, regions, query=fake_query),
    )
    cal = umi_cal.read_calibration('/dev/video99')
    assert cal.metadata['side'] == 'left'
    assert cal.metadata['device_type'] == 'bevel'
    assert cal.metadata['fx_params'] == [1.0, 2.0, 3.0, 4.0, 5.0]
    assert regs[0x8045] == 10 and regs[0x8E10] == 1

    # Unknown chip ID must fail cleanly.
    regs[0x80F0] = 0xEE
    with pytest.raises(CaptureError, match='chip probe'):
        sonix_xu.read_flash('/dev/video99', umi_cal.REGIONS, query=fake_query)


# ---- 4. RV1126B DECXIN hybrid backend (Nori control + libuvc streaming) -----

def test_decxin_hybrid_backend_lifecycle_and_trigger_association(tmp_path, monkeypatch):
    usb_dir, _ = _make_fake_sysfs(tmp_path, controller='21480000.usb', bus=1, port='1.4')
    events: list[str] = []

    class FakeControlSdk:
        def __init__(self):
            self.trigger = nori.TRIGGER_NONE
            self.released = False

        def find(self, location):
            assert location == 'usb-21480000.usb-1.4'
            return {'sdk_id': 0, 'location': location, 'isp_version': '134'}

        def video_modes(self, sdk_id):
            return [(nori.MEDIA_MJPG, 1280, 960, 120.0)]

        def get_trigger_mode(self, sdk_id):
            return self.trigger

        def video_init(self, sdk_id, w, h, fps):
            events.append(f'nori:video_init:{w}x{h}@{int(fps)}')

        def video_uninit(self, sdk_id):
            events.append('nori:video_uninit')

        def set_trigger_mode(self, sdk_id, mode):
            self.trigger = mode
            events.append(f'nori:trigger={mode}')
            return mode

        def set_exposure_auto(self, sdk_id, auto):
            events.append(f'nori:auto={auto}')
            return auto

        def set_shutter_us(self, sdk_id, us):
            events.append(f'nori:shutter={us}')
            return us

    control_sdk = FakeControlSdk()
    frames = iter([
        RawUvcFrame(b'', 2, 10_000_000, 10_000_000, 'monotonic', 'end_of_frame', 0),
        RawUvcFrame(b'\xff\xd8good1\xff\xd9', 3, 43_333_333, 43_333_333, 'monotonic', 'end_of_frame', 0),
        RawUvcFrame(b'\xff\xd8good2\xff\xd9', 4, 76_666_666, 76_666_666, 'monotonic', 'end_of_frame', 0),
    ])

    class FakeUvc:
        def __init__(self, device, width, height, fps):
            self.args = (device, width, height, fps)

        def prepare(self):
            assert control_sdk.released, 'Nori must be released before libuvc opens USB'
            events.append(f'uvc:prepare:{self.args[1]}x{self.args[2]}@{self.args[3]}')
            return {'backend': 'libuvc', 'payload_bytes': 1280}

        def start(self):
            events.append('uvc:start')

        def read(self, timeout):
            return next(frames, None)

        def close(self):
            events.append('uvc:close')

    def open_nori(_lib):
        control_sdk.released = False
        events.append('nori:open')
        return control_sdk

    def release_nori(sdk):
        sdk.released = True
        events.append('nori:release')

    hybrid = DecxinHybridCapture(
        name='wrist1',
        device='/dev/v4l/by-path/platform-21480000.usb-usb-0:1.4:1.0-video-index0',
        width=1280,
        height=960,
        mode_fps=120.0,
        sync_mode='hardware',
        exposure_us=5000,
        sysfs_root=str(tmp_path),
        nori_session_factory=open_nori,
        nori_release_fn=release_nori,
        uvc_factory=FakeUvc,
        handoff_fn=lambda *a, **kw: (events.append('handoff'), False)[1],
    )

    monkeypatch.setattr(
        'collector.devices.decxin.device.decxin_capture',
        lambda **kwargs: hybrid,
    )
    cam = Decxin('wrist1', device=hybrid.device, associate_triggers=True, backend='nori_control_libuvc')
    prep = cam.prepare()
    assert prep['capture_backend'] == 'nori_control_libuvc'
    assert prep['trigger_mode'] == 'hardware'
    assert prep['exposure_readback_us'] == 5000

    cam.start()
    with pytest.raises(TimeoutError, match='bad start-up buffer skipped'):
        cam.read(0.1)
    pkt1 = cam.read(0.1)
    pkt2 = cam.read(0.1)
    assert pkt1.payload == b'\xff\xd8good1\xff\xd9'
    assert pkt1.seq == 3 and pkt1.meta['source_trigger_id'] == 3
    assert pkt2.seq == 4 and pkt2.meta['source_trigger_id'] == 4

    stop_report = cam.stop()
    assert stop_report['trigger_mode'] == 'none'
    assert control_sdk.trigger == nori.TRIGGER_NONE
    # Verify exact ordering: Nori released BEFORE libuvc prepare, libuvc closed BEFORE trigger restore.
    assert events.index('nori:release') < events.index('uvc:prepare:1280x960@120')
    assert events.index('uvc:close') < events.index('nori:trigger=0')


def test_decxin_backend_auto_dispatch(monkeypatch):
    monkeypatch.setattr('sys.platform', 'linux')
    monkeypatch.setenv('COLLECTOR_BOARD', 'none')
    assert camera.decxin_backend('auto') == 'nori'
    monkeypatch.setenv('COLLECTOR_BOARD', 'rv1126b')
    assert camera.decxin_backend('auto') == 'nori_control_libuvc'
    assert camera.decxin_backend('nori') == 'nori'
    monkeypatch.setenv('COLLECTOR_BOARD', 'h618')
    assert camera.decxin_backend('auto') == 'nori_control_libuvc'
    assert camera.decxin_backend('nori') == 'nori'
    monkeypatch.setenv('COLLECTOR_DECXIN_BACKEND', 'nori')
    assert camera.decxin_backend('auto') == 'nori'


# ---- 5. Board storage defaults, MPPWindowBridge wiring, CLI & BSP integrity -

def test_reference_config_applies_rv1126b_defaults_without_breaking_pc(monkeypatch):
    monkeypatch.setenv('COLLECTOR_BOARD', 'none')
    pc_cfg = ReferenceConfig.parse({})
    assert pc_cfg.backend == 'ffmpeg'
    assert pc_cfg.queue_capacity == 8192
    assert pc_cfg.periodic_fsync_s is None

    monkeypatch.setenv('COLLECTOR_BOARD', 'rv1126b')
    board_cfg = ReferenceConfig.parse({})
    assert board_cfg.backend == 'mpp'
    assert board_cfg.hardware == 'required'
    assert board_cfg.queue_capacity == 2048
    assert board_cfg.queue_bytes == 96 * 1024 * 1024
    assert board_cfg.periodic_fsync_s == 10.0

    monkeypatch.setenv('COLLECTOR_BOARD', 'h618')
    h618_cfg = ReferenceConfig.parse({})
    assert h618_cfg.backend == 'ffmpeg'
    assert h618_cfg.hardware == 'auto'
    assert h618_cfg.queue_capacity == 2048
    assert h618_cfg.queue_bytes == 96 * 1024 * 1024
    assert h618_cfg.periodic_fsync_s == 10.0

    # Explicit caller values override board defaults.
    custom = ReferenceConfig.parse({'backend': 'ffmpeg', 'hardware': 'software', 'queue_capacity': 512, 'periodic_fsync_s': None})
    assert custom.backend == 'ffmpeg'
    assert custom.hardware == 'software'
    assert custom.queue_capacity == 512
    assert custom.periodic_fsync_s is None


def test_video_writer_mpp_window_bridge_only_for_non_keyframe_start(tmp_path, monkeypatch):
    idr_nal = b'\x00\x00\x00\x01\x67sps\x00\x00\x00\x01\x65idr'
    p_nal = b'\x00\x00\x00\x01\x41pframe'
    assert _has_h264_idr(idr_nal) is True
    assert _has_h264_idr(p_nal) is False

    bridge_calls = []

    class FakeBridge:
        def __init__(self, path, width, height, fps=30, **kwargs):
            bridge_calls.append(('init', Path(path).name, width, height, fps))
            self.primed = 0
            self.written = 0

        def prime(self, payload, pts_ns=0, duration_ns=0):
            self.primed += 1
            bridge_calls.append(('prime', payload))

        def write(self, payload, pts_ns, duration_ns):
            self.written += 1
            bridge_calls.append(('write', payload, pts_ns))

        def end_input(self):
            bridge_calls.append(('end_input',))

        def close(self):
            bridge_calls.append(('close',))
            return {'backend': 'mpp', 'closed': True, 'frames_in': self.written,
                    'packets_out': self.written, 'window_bridge': 'mpp', 'primed_frames': self.primed}

    monkeypatch.setitem(__import__('sys').modules, 'av', None)
    monkeypatch.setattr('collector.media.window_mpp.MPPWindowBridge', FakeBridge)

    cfg = ReferenceConfig(enabled=True, backend='mpp', hardware='required', video=True)
    writer = VideoWriter(tmp_path / 'ego', 'ego/stereo', 'h264', 64, 48, 30, 'stereo.mp4', cfg, lambda p: p.host_ns)

    # Prime with IDR + P-frame before window start; first in-window frame is non-IDR P-frame.
    writer.prime(Packet('ego/stereo', 0, 1000, idr_nal, 'h264', device_ts=100))
    writer.prime(Packet('ego/stereo', 1, 2000, p_nal, 'h264', device_ts=200))
    writer.packet(Packet('ego/stereo', 2, 3000, p_nal, 'h264', device_ts=300))
    writer.packet(Packet('ego/stereo', 3, 4000, idr_nal, 'h264', device_ts=400))
    writer.end_input()
    meta = writer.close(5)

    assert meta['complete'] is True
    assert meta['video']['window_bridge'] == 'mpp'
    assert meta['video']['primed_frames'] == 2
    assert [c[0] for c in bridge_calls] == ['init', 'prime', 'prime', 'write', 'write', 'end_input', 'close']


def test_cli_board_json_output(monkeypatch, capsys):
    monkeypatch.setenv('COLLECTOR_BOARD', 'rv1126b')
    assert cli.main(['board', '--json']) == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload['board_detected'] is True
    assert payload['model'] == 'rv1126b'
    assert payload['decxin_backend'] == 'nori_control_libuvc'
    assert payload['storage_defaults']['codec_backend'] == 'mpp'

    monkeypatch.setenv('COLLECTOR_BOARD', 'h618')
    assert cli.main(['board', '--json']) == 0
    h618_payload = json.loads(capsys.readouterr().out)
    assert h618_payload['board_detected'] is True
    assert h618_payload['model'] == 'h618'
    assert h618_payload['storage_defaults']['codec_backend'] == 'ffmpeg'
    assert h618_payload['storage_defaults']['hardware_mode'] == 'auto'


def test_rv1126b_bsp_and_libuvc_artifacts_integrity():
    pkg_root = Path(__file__).resolve().parents[1]
    assert (pkg_root / 'vendor' / 'libuvc' / 'lib' / 'aarch64' / 'libuvc.so').is_file()
    assert (pkg_root / 'vendor' / 'libuvc' / 'lib' / 'x86_64' / 'libuvc.so').is_file()

    bsp_root = pkg_root / 'vendor' / 'rockchip' / 'bsp' / 'rv1126b-aarch64'
    bsp = json.loads((bsp_root / 'bsp.json').read_text(encoding='utf-8'))
    for rel, expected_sha in bsp['sha256'].items():
        path = bsp_root / rel
        assert path.is_file(), f'missing BSP file: {rel}'
        assert hashlib.sha256(path.read_bytes()).hexdigest() == expected_sha
    assert 'gstreamer/libgstisomp4.so' in bsp['sha256']
    assert 'gstreamer/libgstvideoparsersbad.so' in bsp['sha256']
    assert 'gstreamer/libgstjpegformat.so' in bsp['sha256']
