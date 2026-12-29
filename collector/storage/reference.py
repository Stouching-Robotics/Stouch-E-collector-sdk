"""A bounded, asynchronous reference-layout branch of the common recorder."""
from concurrent.futures import ThreadPoolExecutor,as_completed
from dataclasses import replace
import base64
import json
from pathlib import Path
import queue
import threading
import time

from ..core.lanes import LaneQueue
from ..core.recorder import atomic_json,atomic_json_records,data_path
from ..platforms.clock import host_time_ns
from .config import ReferenceConfig,TimeCompensation
from .hand_worker import HandProcess
from .hands import HandWriter
from .video import VideoWriter,write_stereo_calibration
from .window import RecordingWindow


class TransportTap:
    """Observe returned bytes before parsing; commands and returned data unchanged."""
    def __init__(self,transport,submit):
        self.transport,self.submit=transport,submit
        self.enabled=False;self.last_read_wall_ns=None;self.last_read_mono_ns=None
    def __getattr__(self,name):return getattr(self.transport,name)
    def read(self,*args,**kwargs):
        data=self.transport.read(*args,**kwargs)
        self.last_read_wall_ns=getattr(self.transport,'last_read_wall_ns',None) or time.time_ns()
        self.last_read_mono_ns=getattr(self.transport,'last_read_mono_ns',None) or host_time_ns()
        if data and self.enabled:self.submit(data,self.last_read_wall_ns,self.last_read_mono_ns)
        return data


class ReferenceSink:
    def __init__(self,root,devices,manifest,config,compensation=None,*,native_root=None,
                 raw_payloads=True,diagnostics_root=None,baselines=None,software_sync=None):
        # Fail before opening hardware if optional dependencies are absent.
        import pyarrow
        import yaml
        self.root=Path(root);self.devices=devices;self.manifest=manifest
        self.native=Path(native_root) if native_root is not None else self.root
        self.raw_payloads=raw_payloads
        self.diagnostics=Path(diagnostics_root) if diagnostics_root is not None else None
        self.baselines=dict(baselines or {})
        self.software_sync=dict(software_sync) if isinstance(software_sync,dict) else None
        self.asset_containers={};self.asset_paths={}
        self.config=ReferenceConfig.parse(config)
        self.compensation=compensation or TimeCompensation(self.config.glove_compensation_ms)
        self.initial_compensation_ms=self.compensation.snapshot()[0]
        self.queue=LaneQueue(self.config.queue_capacity,self.config.queue_bytes,
            lambda job:len(job[2].payload) if job[0] in ('packet','prime')
            else sum(len(chunk[0]) for chunk in job[2]) if job[0]=='wire_batch'
            else len(job[2]))
        self.video={};self.hands={};self.hand_streams={};self.grips={};self.taps={}
        self.paths={};self.errors=[];self.done=threading.Event();self.threads={}
        self._error_lock=threading.Lock();self._reports={}
        self.window=RecordingWindow(devices,self.config,self.queue,
            self._emit_window_packet,self._prime_window_packet)
        for device in devices:
            if device.spec.type in ('glove','fingertip') and hasattr(device,'transport'):
                def _wire_cb(data,wall,mono,name=device.name):
                    if 'started_wall_ns' in self.manifest and 'started_monotonic_ns' in self.manifest:
                        wall=self.manifest['started_wall_ns']+(mono-self.manifest['started_monotonic_ns'])
                    self._submit(('wire_batch',name,[(data,wall,mono)]))
                tap=TransportTap(device.transport,_wire_cb);self.taps[device.name]=(device,tap)
                device.transport=tap

    def wall_time(self,packet):
        if 'started_wall_ns' in self.manifest and 'started_monotonic_ns' in self.manifest:
            return self.manifest['started_wall_ns']+(packet.host_ns-self.manifest['started_monotonic_ns'])
        return packet.meta.get('host_wall_ns',0)

    def configure(self,reports):
        self._reports=reports
        unit_paths={device.name:'gripper'+str(index) for index,device in enumerate(
            sorted((d for d in self.devices if d.spec.type=='umi'),key=lambda d:d.name),1)}
        wrist_paths={device.name:'hand_rgb'+str(index) for index,device in enumerate(
            sorted((d for d in self.devices if d.spec.type=='decxin'),key=lambda d:d.name),1)}
        for device in self.devices:
            kind=device.spec.type;prep=reports[device.name]['prepare']
            if kind in ('glove','fingertip'):
                side=prep.get('side')
                if side not in ('left','right'):raise ValueError(f'{device.name}: reference hand directory requires verified side')
                directory=('hand_' if kind=='glove' else 'finger_')+('1' if side=='left' else '2')
                if directory in self.paths.values():raise ValueError('multiple modules claim the same reference hand slot')
                self.paths[device.name]=directory
                sw_offsets=(self.software_sync.get('device_offsets_ms') if isinstance(self.software_sync,dict) else None) or {}
                if device.name in self.config.hand_offsets_ms:
                    hand_comp=TimeCompensation(self.config.hand_offsets_ms[device.name])
                elif device.name in sw_offsets:
                    hand_comp=TimeCompensation(float(sw_offsets[device.name]))
                elif kind=='glove':
                    hand_comp=self.compensation
                else:
                    hand_comp=TimeCompensation(0.0)
                hand_cls=HandProcess if self.config.isolate_writers else HandWriter
                self.hands[device.name]=hand_cls(self.root/directory,kind,side,prep,self.config,
                    hand_comp,self.wall_time,
                    diagnostics_root=self.diagnostics/directory if self.diagnostics else None,
                    baseline=self.baselines.get(device.name),
                    nominal_hz=self.window.source_nominal_hz if kind=='fingertip' else None)
                for stream in device.spec.streams:self.hand_streams[stream.name]=device.name
                continue
            if kind=='umi':owner=unit_paths[device.name]
            elif kind=='decxin':owner=wrist_paths[device.name]
            elif (umi_owner := device.spec.notes.get('umi_owner')) is not None:owner=unit_paths[umi_owner]
            else:owner='ego' if device.spec.sync=='source' else device.name
            self.paths[device.name]=owner
            children=getattr(device,'children',[device])
            for child in children:
                report=prep.get('children',{}).get(child.name,{}).get('prepare',prep)
                for stream in child.spec.streams:
                    if stream.encoding=='esp32_state':
                        folder=self.root/owner;folder.mkdir(parents=True,exist_ok=True)
                        self.grips[stream.name]=(folder/'grip.jsonl').open('x')
                        continue
                    if stream.encoding not in ('h264','mjpeg'):continue
                    camera=report.get('capture',report)
                    width,height=camera.get('width'),camera.get('height')
                    if not width or not height:raise ValueError(f'{stream.name}: capture resolution is missing')
                    fps=stream.nominal_hz or camera.get('fps',30)
                    channel='yctc' if stream.encoding=='h264' else stream.name.rsplit('/',1)[-1]
                    if kind=='decxin':channel='rgb'
                    folder=self.root/owner/channel
                    suffix='stereo' if channel=='yctc' else 'decxin' if channel=='rgb' else 'sightac_'+channel.removeprefix('tactile_')
                    filename='stereo.mp4' if owner=='ego' else owner+'_'+suffix+'.mp4'
                    self.video[stream.name]=VideoWriter(folder,stream.name,stream.encoding,width,height,fps,
                        filename,self.config,self.wall_time,
                        data_path(self.native,stream.name) if self.raw_payloads else None,
                        diagnostics_root=self.diagnostics/owner/channel if self.diagnostics else None,
                        imu_config=report.get('imu_config'))
        self._calibrations()
        # Import/probe/open encoder and isolated writer workers in parallel before ANY
        # capture stream is armed, overlapping startup latency across cores.
        prep_tasks={}
        for name,video in self.video.items():
            if self.config.video or getattr(video,'_isolate_meta',False):
                prep_tasks[f'video:{name}']=video.prepare
        for name,hand in self.hands.items():
            if hasattr(hand,'prepare'):
                prep_tasks[f'hand:{name}']=hand.prepare
        if prep_tasks:
            with ThreadPoolExecutor(max_workers=len(prep_tasks)) as pool:
                futures={pool.submit(fn):label for label,fn in prep_tasks.items()}
                failures=[]
                for future in as_completed(futures):
                    try:future.result()
                    except Exception as exc:failures.append(f'{futures[future]} prepare: {exc}')
                if failures:
                    for video in self.video.values():
                        if hasattr(video,'abort'):video.abort()
                    for hand in self.hands.values():
                        if hasattr(hand,'abort'):hand.abort()
                    raise RuntimeError('; '.join(failures))
        if self.diagnostics:atomic_json(self.diagnostics/'reference.json',{'status':'recording','config':self.config.as_dict(),
            'device_directories':self.paths,'raw_schema':'collector-episode/1',
            'glove_time_compensation_scope':'host_time.csv only; not applied again to SDK sync_ns',
            'raw_host_time':'raw_host_time.csv','final_sync':'sync/','reference_samples':['010','061','001']})
        for name in self.video:self._start_lane('video:'+name)
        for name in self.hands:self._start_lane('hand:'+name)
        for name in self.grips:self._start_lane('state:'+name)

    def _start_lane(self,name):
        self.queue.register(name)
        thread=self.threads[name]=threading.Thread(target=self._run,args=(name,),
                                                  name='reference:'+name,daemon=True)
        thread.start()

    def _calibrations(self):
        acquired_ms=(self.manifest.get('started_wall_ns') or time.time_ns())//1_000_000
        for device,entries in self.manifest.get('calibrations',{}).items():
            if device not in self.paths:continue
            owner=self.paths[device]
            raw_by_prefix={}
            for entry in entries:
                source=self.native/entry['path']
                relative=source.relative_to(self.native/'calib'/device)
                if relative.name=='calibration.bin':
                    raw_by_prefix[str(relative.parent)]=source.read_bytes()
            prep=(self._reports.get(device) or {}).get('prepare',{})
            device_node=(prep.get('capture') or {}).get('device')
            for entry in entries:
                source=self.native/entry['path']
                relative=source.relative_to(self.native/'calib'/device)
                name=relative.as_posix()
                if name.startswith('stereo/'):
                    target=self.root/owner/'yctc'/relative.name
                    child_node=(prep.get('children',{}).get(device+'_stereo',{}).get('prepare',{}).get('capture') or {}).get('device')
                elif name.startswith(('tactile_left/','tactile_right/')):
                    target=self.root/owner/relative;child_node=None
                elif relative.name.startswith('calibration.'):
                    target=self.root/owner/'yctc'/relative.name;child_node=device_node
                else:continue
                target.parent.mkdir(parents=True,exist_ok=True)
                if relative.name=='calibration.json':
                    write_stereo_calibration(target.parent,json.loads(source.read_bytes()),
                        raw_bytes=raw_by_prefix.get(str(relative.parent)),
                        device_node=child_node,acquired_at_ms=acquired_ms)
                elif not relative.name.startswith('calibration.'):
                    target.write_bytes(source.read_bytes())
                    self.asset_paths[entry['path']]=target.relative_to(self.root).as_posix()
                if relative.name.startswith('calibration.'):
                    container=target.parent/'calibration.json'
                    self.asset_containers[entry['path']]=container.relative_to(self.root).as_posix()
            # Embed all original calibration assets in the reference JSON. No
            # duplicate calib/ tree, and binary/YAML originals remain recoverable.
            for relative in set(self.asset_containers.values()):
                container=self.root/relative
                if not container.is_file():continue
                document=json.loads(container.read_text())
                document['sdk_assets']={entry['path']:base64.b64encode(
                    (self.native/entry['path']).read_bytes()).decode('ascii')
                    for entries2 in self.manifest.get('calibrations',{}).values() for entry in entries2
                    if self.asset_containers.get(entry['path'])==relative}
                atomic_json(container,document)

    def arm(self,name):
        if name in self.taps:self.taps[name][1].enabled=True

    def _submit(self,job):
        if self.errors:raise RuntimeError('reference writer failed: '+self.errors[0])
        kind,name=job[:2]
        lane=('hand:'+name if kind in ('wire','wire_batch') else 'hand:'+self.hand_streams[name]
              if name in self.hand_streams else 'video:'+name if name in self.video else 'state:'+name)
        try:self.queue.put_nowait(lane,job,coalesce=(kind=='wire_batch'))
        except queue.Full as exc:
            detail=(f'seq={job[2].seq}' if job[0] in ('packet','prime')
                    else f'read_bytes={sum(len(chunk[0]) for chunk in job[2])}' if job[0]=='wire_batch'
                    else f'read_bytes={len(job[2])}')
            snapshot=self.queue.snapshot()
            busy=sorted(snapshot['lanes'].items(),key=lambda row:row[1]['items']+row[1]['in_flight'],reverse=True)[:3]
            pressure=', '.join(f"{key} queued={row['items']} active_ms={row['current_processing_ms']:.0f}"
                               for key,row in busy)
            raise RuntimeError(f'{job[0]} {job[1]} {detail}: reference buffer byte/item budget exceeded; '
                f"used={snapshot['items']}/{snapshot['capacity']} packets, {snapshot['bytes']}/{snapshot['byte_capacity']} bytes; {pressure}") from exc

    def _emit_window_packet(self,packet,window_meta):
        if packet.stream in self.hand_streams or packet.stream in self.video or packet.stream in self.grips:
            self._submit(('packet',packet.stream,packet,window_meta))

    def _prime_window_packet(self,packet):
        if (packet.stream in self.video and self.video[packet.stream].encoding=='h264') or (
                packet.stream in self.hand_streams
                and self.hands[self.hand_streams[packet.stream]].kind=='glove'):
            self._submit(('prime',packet.stream,packet,None))

    def submit(self,packet):
        if packet.stream in self.hand_streams or packet.stream in self.video or packet.stream in self.grips:
            self.window.submit(packet)

    def _run(self,lane):
        while True:
            try:job,size=self.queue.get(lane)
            except EOFError:return
            failure=None
            try:
                kind,name,payload,*extra=job
                if kind=='wire_batch':
                    hand=self.hands[name]
                    for data,wall,mono in payload:hand.wire(data,wall,mono)
                elif kind=='wire':self.hands[name].wire(payload,*extra)
                elif kind=='prime':
                    if name in self.video:self.video[name].prime(payload)
                    elif name in self.hand_streams:self.hands[self.hand_streams[name]].prime(payload)
                elif name in self.hand_streams:self.hands[self.hand_streams[name]].packet(payload)
                elif name in self.video:self.video[name].packet(payload,window_meta=extra[0] if extra else None)
                else:
                    meta=payload.meta
                    row={'host_monotonic_ns':payload.host_ns,
                        'host_realtime_ns':self.wall_time(payload),'sync_ns':payload.sync_ns,
                        'percent':meta.get('PCT'),
                        'gripped':0,'gripped_valid':False,
                        'gripped_source':'reference compatibility placeholder; no verified grasp detector',
                        'controller_fields':meta,
                        'raw_state':payload.payload.decode(errors='replace').strip()}
                    wmeta=extra[0] if extra else None
                    if isinstance(wmeta,dict):
                        for key in ('reference_trigger_id','presentation_ns','window_time_ns'):
                            if key in wmeta:row[key]=wmeta[key]
                    self.grips[name].write(json.dumps(row)+'\n')
            except Exception as exc:
                failure=f'{job[0]} {job[1]}: {type(exc).__name__}: {exc}'
                with self._error_lock:self.errors.append(failure)
            finally:self.queue.task_done(lane,size,failure)
            if failure:return

    def check(self):
        if self.errors:raise RuntimeError('reference writer failed: '+self.errors[0])

    def finish(self, *, capture_failed=False, drain=True):
        self.done.set()
        window_report={}
        try:
            try:
                window_report=self.window.finish(drain=drain and not self.errors)
            except Exception as exc:
                with self._error_lock:self.errors.append(f'window finish failed: {exc}')
                try:window_report=self.window.report()
                except Exception:window_report={}
            for err in window_report.get('errors',[]):
                with self._error_lock:self.errors.append(err)
            for stream,video in self.video.items():
                video.recording_window=self.window.stream_window(stream)
            for name,hand in self.hands.items():
                hand.recording_window=self.window.stream_window(name)
            self.queue.close()
            deadline=time.monotonic()+self.config.finish_timeout_s
            for thread in self.threads.values():thread.join(max(0,deadline-time.monotonic()))
            if any(thread.is_alive() for thread in self.threads.values()):
                self.errors.append('reference queue did not drain within deadline')
                for video in self.video.values():
                    if hasattr(video,'abort'):video.abort()
                    else:
                        if video.process:video.process.abort()
                        if getattr(video,'_mpp_bridge',None) is not None:video._mpp_bridge.abort()
                for hand in self.hands.values():
                    if hasattr(hand,'abort'):hand.abort()
                for thread in self.threads.values():thread.join(3)
            results={}
            # Close EVERY input first, before waiting for any worker EOS.
            for video in self.video.values():
                if self.threads.get('video:'+video.stream) and self.threads['video:'+video.stream].is_alive():
                    self.errors.append(video.stream+': writer still active; not closing its files concurrently')
                    continue
                try:video.end_input()
                except Exception as exc:self.errors.append(str(exc))
            for name,hand in self.hands.items():
                if self.threads.get('hand:'+name) and self.threads['hand:'+name].is_alive():
                    continue
                if hasattr(hand,'end_input'):
                    try:hand.end_input()
                    except Exception as exc:self.errors.append(f'{name}: {exc}')
            close_tasks={}
            for stream,video in self.video.items():
                if not self.threads.get('video:'+stream) or not self.threads['video:'+stream].is_alive():
                    close_tasks[stream]=lambda v=video:v.close(self.config.finish_timeout_s)
            for name,hand in self.hands.items():
                if self.threads.get('hand:'+name) and self.threads['hand:'+name].is_alive():
                    self.errors.append(name+': hand writer still active; not closing concurrently')
                    continue
                close_tasks[name]=hand.close
            if close_tasks:
                with ThreadPoolExecutor(max_workers=len(close_tasks)) as pool:
                    futures={pool.submit(fn):key for key,fn in close_tasks.items()}
                    for future in as_completed(futures):
                        try:results[futures[future]]=future.result()
                        except Exception as exc:self.errors.append(f'{futures[future]}: {exc}')
            for name,handle in self.grips.items():
                if self.threads.get('state:'+name) and self.threads['state:'+name].is_alive():
                    self.errors.append(name+': state writer still active; not closing concurrently')
                else:handle.close()
        finally:
            for device,tap in self.taps.values():device.transport=tap.transport
        # _submit refuses new jobs once a writer error is recorded. Report
        # capture errors separately, after flushing any eligible window tail.
        if capture_failed:
            self.errors.append('capture failed; see manifest errors')
        result={'status':'failed' if self.errors else 'complete','errors':self.errors,
                'config':self.config.as_dict(),'device_directories':self.paths,
                'buffer':self.queue.snapshot(),'outputs':results,
                'window':window_report,
                'raw_timestamps_preserved':True,'glove_compensation_scope':'reference host_time.csv only',
                'initial_compensation_ms':self.initial_compensation_ms,
                'final_compensation_ms':self.compensation.snapshot()[0],
                'sync_timestamps':'final rows embedded in reference sync_rows.json; no second compensation'
                    if (self.native/'sync/models.json').exists() else None,
                'sync_available':(self.native/'sync/models.json').exists()}
        if self.diagnostics:atomic_json(self.diagnostics/'reference.json',result)
        return result

    def publish(self,manifest):
        """Persist essential session/sync evidence in reference metadata, not logs."""
        capture={**manifest,'schema':'collector-reference/1','raw_schema':manifest['schema']}
        capture['reference']={key:value for key,value in manifest.get('reference',{}).items()
                              if key!='outputs'}
        for entries in capture.get('calibrations',{}).values():
            for entry in entries:
                if entry['path'] in self.asset_containers:
                    entry['reference_container']=self.asset_containers[entry['path']]
                elif entry['path'] in self.asset_paths:
                    entry['reference_path']=self.asset_paths[entry['path']]
        primary=None
        for stream,video in self.video.items():
            path=video.root/'meta.json'
            if path.is_file():
                document=json.loads(path.read_text())
                document.update(capture_status=manifest['status'],capture_errors=manifest['errors'])
                atomic_json(path,document)
                if primary is None or stream==self.window.source_stream:primary=path
        for hand in self.hands.values():
            path=hand.root/'meta.json'
            if path.is_file():
                document=json.loads(path.read_text())
                document.update(capture_status=manifest['status'],capture_errors=manifest['errors'])
                atomic_json(path,document)
                if primary is None:primary=path
        source=self.native/'sync/frames.jsonl'
        if source.is_file():
            target=(primary.parent if primary else self.root)/'sync_rows.json'
            report=dict(manifest.get('software_sync',{}))
            report.pop('timelines',None);report.pop('models_path',None);report.pop('frames_path',None)
            window_report=(manifest.get('reference') or {}).get('window') or {}
            win_enabled=bool(window_report.get('enabled'))
            win_start_p=window_report.get('start_trigger')
            win_end_p=window_report.get('end_trigger')
            win_streams=window_report.get('streams') or {}
            matched_streams=set(self.window.matched_streams.keys())

            def _reference_sync_lines(raw_lines):
                if not win_enabled:
                    for raw in raw_lines:
                        if raw.strip():
                            yield raw
                    return
                if win_start_p is None or win_end_p is None:
                    return
                ref_camera_idx=0
                for raw in raw_lines:
                    if not raw.strip():
                        continue
                    row=json.loads(raw)
                    trig=row.get('trigger_id')
                    if trig is None or not (win_start_p <= trig <= win_end_p):
                        continue
                    samples=row.get('samples')
                    if isinstance(samples,dict):
                        remapped={}
                        for s_name,sample in samples.items():
                            if not isinstance(sample,dict) or sample.get('index') is None:
                                remapped[s_name]=sample
                                continue
                            s_info=win_streams.get(s_name) or win_streams.get(s_name.split('/',1)[0])
                            if s_name in matched_streams:
                                saved=int(s_info.get('saved',0)) if isinstance(s_info,dict) else 0
                                remapped[s_name]=({**sample,'index':ref_camera_idx}
                                                  if 0<=ref_camera_idx<saved else None)
                            elif isinstance(s_info,dict):
                                offset=int(s_info.get('excluded_before',0))
                                saved=int(s_info.get('saved',0))
                                adj=int(sample['index'])-offset
                                remapped[s_name]=({**sample,'index':adj}
                                                  if 0<=adj<saved else None)
                            else:
                                remapped[s_name]=sample
                        row['samples']=remapped
                    row['camera_index']=ref_camera_idx
                    ref_camera_idx+=1
                    yield json.dumps(row,separators=(',',':'))

            with source.open() as lines:
                atomic_json_records(target,{'format':'collector-reference-sync/1',
                    'index_space':'reference',
                    'device_directories':self.paths,'synchronization':report},'frames',_reference_sync_lines(lines))
            capture['software_sync']={**report,'reference_rows':target.relative_to(self.root).as_posix()}
        if primary is None:
            primary=self.root/'session.json'
            document={}
        else:document=json.loads(primary.read_text())
        document['capture']=capture
        atomic_json(primary,document)
