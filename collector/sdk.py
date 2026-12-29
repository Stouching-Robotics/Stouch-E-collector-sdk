"""Public capture and synchronized episode API. Uses the same Session as the GUI."""
from __future__ import annotations

from dataclasses import dataclass
import json
import hashlib
from pathlib import Path

from .core import registry
from .core.baseline import acquire_baselines
from .core.compatibility import evaluate_device_compatibility
from .core.packet import Packet,STREAM_NAME
from .core.device import CalibrationAsset
from .core.profile import Profile
from .core.recorder import (atomic_json, data_path, load_index, load_manifest, read_payload,native_root)
from .core.session import run_session
from .core.sync import SyncService
from .platforms.board import current_board, detect_board
from .storage.config import ReferenceConfig,TimeCompensation


def discover_devices():
    """Return connected logical modules, raw USB endpoints and explicit scan issues."""
    from .core.discovery import discover_devices as scan
    return scan()


def list_encode_paths(*, force_refresh: bool = False):
    """Return verified recording encode paths available on this host."""
    from .media.capabilities import list_encode_paths as scan
    return scan(force_refresh=force_refresh)


def list_preview_decode_paths(*, force_refresh: bool = False):
    """Return verified H.264 live preview decode paths available on this host."""
    from .media.capabilities import list_preview_decode_paths as scan
    return scan(force_refresh=force_refresh)


def read_calibrations(device):
    """Read a discovered YCTC/UMI's actual calibration without opening streams.

    Returns CalibrationAsset objects (binary, parsed JSON and device YAML when
    present). Use Episode.calibrations(name) to read archived snapshots offline.
    """
    if device['type']=='umi':
        from .devices.umi.calibration import read_device_calibrations
    elif device['type']=='ego_yctc':
        from .devices.ego_yctc.calibration import read_device_calibrations
    else:
        raise NotImplementedError(f"calibration reads are not implemented for {device['type']}")
    return read_device_calibrations(device)


def profile_from_devices(devices, *, source=None, sides=None, names=None, sync_mode=None, software_sync=None):
    """Expand selected logical modules into the existing recording profile.

    Without an independent Ego, the first UMI supplies the reference stereo and
    further UMIs free-run in software mode only. With an independent Ego, each
    UMI's built-in stereo is also captured (external trigger in hardware mode,
    or free-running internal trigger with software synchronization in software
    mode). Multiple wired UMIs need an explicit shared source. UMI units have
    no left/right role.
    Default UMI aliases (umi1, umi2) follow sorted logical hardware IDs, not scan
    order. ``names`` can pin aliases by logical ID; hardware identity is unchanged.
    ``sides`` still applies to hand modules; legacy UMI side values are ignored.
    """
    devices = list(devices)
    ids = [item['id'] for item in devices]
    if len(set(ids)) != len(ids):
        raise ValueError('selected logical device IDs must be unique')
    names = dict(names or {})
    if set(names) - set(ids):
        raise ValueError('names contains an unselected logical device ID')
    for name in names.values():
        if not isinstance(name,str) or not STREAM_NAME.fullmatch(name) or '/' in name:
            raise ValueError('device names must be nonempty single path components')
    umis = [item for item in devices if item['type']=='umi']
    umi_names = {key:f'umi{index}' for index,key in enumerate(sorted(item['id'] for item in umis),1)}
    wrist_names={key:f'wrist{index}' for index,key in enumerate(
        sorted(item['id'] for item in devices if item['type']=='decxin'),1)}
    if umis and sync_mode not in ('software','hardware'):
        raise ValueError('UMI selection requires explicit software or hardware sync_mode')
    if source is None and umis:
        if len(umis)>1 and sync_mode=='hardware':
            raise ValueError('multiple UMI modules require one explicit shared source')
        # Match ReferenceSink's alias order, even with explicit name overrides.
        umi = min(umis, key=lambda unit: names.get(unit['id'], umi_names[unit['id']]))
        stereo = umi['components']['stereo']
        owner = names.get(umi['id'], umi_names[umi['id']])
        source = {'type':'ego_yctc','options':{'device':stereo['path'],'umi_owner':owner},
                  'identity':stereo.get('identity',{})}
    entries = []
    if source is not None:
        if source['type'] != 'ego_yctc':
            raise ValueError('the shared source must be an ego_yctc device')
        source_options=dict(source['options'])
        if umis:
            source_options.setdefault('require_calibration',True)
        if source.get('identity',{}).get('serial'):
            source_options.setdefault('expected_serial',source['identity']['serial'])
        entries.append({'type':'ego_yctc','name':'ego','options':source_options})
    has_free_running_stereo = False
    for item in devices:
        options = dict(item['options'])
        if item['type']=='umi':
            options.pop('side',None)  # Accepted from legacy selections, never an UMI role.
            options['sync_mode'] = sync_mode
            internal=item['components']['stereo']['path']
            if Path(internal).resolve()!=Path(source['options']['device']).resolve():
                options['stereo_device']=internal
                if sync_mode=='software':
                    has_free_running_stereo = True
            name = umi_names[item['id']]
        elif item['type']=='decxin':
            name=wrist_names[item['id']]
            if sync_mode in ('software','hardware'):
                options['sync_mode']=sync_mode
                if sync_mode=='software':
                    options.setdefault('mode_fps',30.0)
                    options.setdefault('nominal_hz',30.0)
            effective_sync=options.get('sync_mode','hardware')
            if effective_sync=='hardware' and any(module['type']=='glove' for module in devices):
                options.setdefault('associate_triggers',True)
        else:
            side = (sides or {}).get(item['id'], options.get('side'))
            name = item['type']+('_'+side if side else '')
        if source is not None and item['type']=='ego_yctc':
            raise ValueError('select the stereo as source, not again as a module')
        name = names.get(item['id'],name)
        entries.append({'type':item['type'],'name':name,'options':options})
    if has_free_running_stereo:
        # Unrelated local GPIO counters across free-running stereos require a
        # software time map even when no calibration dialog was opened.
        # Keep the default 20 ms pair tolerance so 180-deg anti-phase 30 fps
        # streams (16.67 ms apart) have real-world jitter margin.
        software_sync = dict(software_sync or {})
    return Profile.from_dict({'devices':entries,'software_sync':software_sync})


def _profile(value):
    return value if isinstance(value,Profile) else Profile.load(value)


def record(profile, output, *, duration_s, cancel=None, preview=None, notify=None, log=print,
           storage=None,compensation=None,output_format=None,raw_output=None,
           reference_output=None,diagnostics_output=None,acquire_baseline=None,baselines=None):
    profile = _profile(profile)
    selected=ReferenceConfig.parse(storage if storage is not None else profile.storage).as_dict()
    if output_format is not None:
        selected.update(format=output_format,enabled=output_format!='raw')
        if output_format=='raw':selected['reference_path']=None
        if output_format=='reference':selected['raw_path']=None
    for key,value in [('raw_path',raw_output),('reference_path',reference_output),
                      ('diagnostics_path',diagnostics_output)]:
        if value is not None:selected[key]=str(value)
    selected=ReferenceConfig.parse(selected).as_dict()
    cameras=[]
    for entry in profile.devices:
        if entry.type=='ego_yctc':
            cameras.append(entry.options.get('device','/dev/video0'))
        elif entry.type=='umi' and entry.options.get('stereo_device'):
            cameras.append(entry.options['stereo_device'])
    if len({Path(path).resolve() for path in cameras})!=len(cameras):
        raise ValueError('the same stereo camera cannot be opened twice in one recording')
    want_baseline = selected['acquire_baseline'] if acquire_baseline is None else bool(acquire_baseline)
    resolved_baselines = dict(baselines) if baselines else None
    if resolved_baselines is None and want_baseline:
        if notify is not None:
            try:notify('stage',{'stage':'baseline'})
            except Exception:pass
        resolved_baselines = acquire_baselines(
            profile, samples=selected['baseline_samples'], cancel=cancel, log=log)
        if notify is not None and resolved_baselines:
            try:notify('baselines',{'baselines':resolved_baselines})
            except Exception:pass
    devices = [registry.create(e.type,e.name,e.options) for e in profile.devices]
    return run_session(devices,Path(output),duration_s=duration_s,settings=profile.settings,
                       software_sync=profile.software_sync,cancel=cancel,preview=preview,
                       notify=notify,log=log,storage=selected,
                       compensation=compensation,baselines=resolved_baselines)


def synchronize_episode(episode, profile):
    """Apply the same SDK synchronization to an existing episode; no device is opened.

    Raw data/index bytes and the recording status are preserved. Only sync/
    sidecars and derived manifest synchronization/device diagnostics are replaced.
    """
    episode = native_root(Path(episode))
    profile = _profile(profile)
    if profile.software_sync is None:
        raise ValueError('profile does not enable software synchronization')
    devices = [registry.create(e.type,e.name,e.options) for e in profile.devices]
    service = SyncService(devices,profile.software_sync)
    manifest = load_manifest(episode)
    service.configure(manifest['device_reports'])
    checks = {d.name:check for d in devices
              if (check := d.finalize_episode(episode,manifest['device_reports']))}
    report = service.finalize(episode,trigger_anchors={clock:anchor
        for check in checks.values() for clock,anchor in check.get('trigger_anchors',{}).items()})
    manifest['software_sync'] = report
    if checks:
        manifest['device_checks'] = {**manifest.get('device_checks',{}),**checks}
    atomic_json(episode/'manifest.json',manifest)
    return report


@dataclass(frozen=True)
class SynchronizedFrame:
    camera: Packet
    samples: dict[str,Packet | None]
    delta_ns: dict[str,int | None]


class Episode:
    def __init__(self,path):
        self.path = native_root(Path(path))
        self.manifest = load_manifest(self.path)
        self._indexes = {}
        self._timelines = {}

    def calibrations(self,device):
        """Read archived component calibration without reconnecting hardware; verify hashes."""
        prefix = Path('calib')/device
        for entry in self.manifest.get('calibrations',{}).get(device,[]):
            name = Path(entry['path']).relative_to(prefix).as_posix()
            if self.manifest['schema']=='collector-reference/1':
                import base64
                root=self.path/'reference' if (self.path/'reference').is_dir() else self.path
                if entry.get('reference_container'):
                    document=json.loads((root/entry['reference_container']).read_text())
                    data=base64.b64decode(document['sdk_assets'][entry['path']],validate=True)
                else:
                    data=(root/entry['reference_path']).read_bytes()
            else:data = (self.path/entry['path']).read_bytes()
            if len(data)!=entry['bytes'] or hashlib.sha256(data).hexdigest()!=entry['sha256']:
                raise ValueError(f"calibration integrity check failed: {entry['path']}")
            yield CalibrationAsset(name,data,entry['format'],entry['source'],entry['identity'],entry['version'])

    def packet(self,stream,index):
        if self.manifest['schema']=='collector-reference/1':
            raise ValueError('raw packet reads require output_format="raw" or "both"; reference output uses MP4/Parquet and original raw_stream.bin')
        if stream not in self._indexes:
            self._indexes[stream] = load_index(self.path,stream)
        row = self._indexes[stream][index]
        sync = self.manifest.get('software_sync',{})
        if stream not in self._timelines:
            relative = sync.get('timelines',{}).get(stream)
            if relative is not None:
                with (self.path/relative).open(encoding='utf-8') as handle:
                    self._timelines[stream] = {r['index']:r for r in map(json.loads,handle)}
            else:
                self._timelines[stream] = {}
        with data_path(self.path,stream).open('rb') as handle:
            payload = read_payload(handle,row)
        return self._resolved_packet(stream,row,payload,self._timelines[stream].get(index))

    def _resolved_packet(self,stream,row,payload,timeline):
        stamp = timeline['sync_ns'] if timeline is not None else row.get('sync_ns')
        trigger = timeline['trigger_id'] if timeline is not None else row['trigger_id']
        meta = row['meta']
        method = self.manifest.get('software_sync',{}).get('pairing_methods',{}).get(stream)
        if method=='trigger_id':
            meta = {**meta,'source_trigger_id':trigger}
            if row['meta'].get('source_trigger_id') != trigger:
                meta['capture_source_trigger_id']=row['meta'].get('source_trigger_id')
        return Packet(stream,row['seq'],row['host_ns'],payload,
                      self.manifest['streams'][stream]['encoding'],row['device_ts'],
                      row['device_clock'],trigger,meta,sync_ns=stamp)

    def packets(self,stream):
        """Stream one raw channel with finalized synchronization timestamps."""
        if self.manifest['schema']=='collector-reference/1':
            raise ValueError('raw packet reads require output_format="raw" or "both"; reference output uses MP4/Parquet and original raw_stream.bin')
        relative = self.manifest.get('software_sync',{}).get('timelines',{}).get(stream)
        with (self.path/'streams'/stream/'index.jsonl').open(encoding='utf-8') as index:
            with data_path(self.path,stream).open('rb') as data:
                timeline = (self.path/relative).open(encoding='utf-8') if relative else None
                try:
                    for line in index:
                        row=json.loads(line)
                        synced=json.loads(next(timeline)) if timeline else None
                        yield self._resolved_packet(stream,row,read_payload(data,row),synced)
                finally:
                    if timeline is not None:timeline.close()

    def frames(self):
        """Camera and nearest module samples on the calibrated exposure axis.

        Wired samples match the exact source trigger; free-running samples use time.
        Startup frames with unknown time retain their hardware association.
        Missing/out-of-tolerance samples are None; they are never silently reused.
        """
        if self.manifest['schema']=='collector-reference/1':
            raise ValueError('raw Packet-based frame reads require output_format="raw" or "both"; reference associations are in sync_rows.json')
        sync = self.manifest['software_sync']
        if sync['status'] != 'ready':
            raise ValueError('episode software synchronization is not ready')
        with (self.path/sync['frames_path']).open(encoding='utf-8') as handle:
            for line in handle:
                row = json.loads(line)
                yield SynchronizedFrame(
                    self.packet(row['camera_stream'],row['camera_index']),
                    {s:self.packet(s,p['index']) if p else None for s,p in row['samples'].items()},
                    {s:p['delta_ns'] if p else None for s,p in row['samples'].items()})
