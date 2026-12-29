"""UMI plugin. Software/hardware modes are explicit and never auto-fallback."""
from __future__ import annotations
from collections import deque
from dataclasses import replace
import json,os,queue,subprocess,sys,threading,time
from pathlib import Path
from typing import Any

from ...core.device import CalibrationAsset,Device,DeviceSpec,StreamSpec,SYNC_HW,SYNC_NONE,PAIR_NONE
from ...core.packet import Packet,CaptureError
from ...core.sync import TriggerCounter
from ...core.registry import register
from ...core.buffers import BudgetQueue
from ..decxin.device import Decxin
from ..ego_yctc.device import EgoYctc
from ...platforms.camera import tactile_capture
from ...platforms.clock import host_time_ns


class TactileCamera(Device):
    def __init__(self,name,device,stream,capture=None,expected_side=None):
        self.name,self.stream=name,stream
        self.device,self.expected_side=device,expected_side
        self.calibration=None
        self.capture=capture or tactile_capture(device,640,480,30)
        self.spec=DeviceSpec(type='tactile',standalone=True,sync=SYNC_NONE,
                             streams=(StreamSpec(stream,'mjpeg',nominal_hz=30,device_clock='none'),))
        self.stopped=False
    def prepare(self):
        from .calibration import read_calibration
        self.calibration=read_calibration(self.device)
        if self.expected_side and self.calibration.metadata['side']!=self.expected_side:
            raise CaptureError(f"{self.name}: Flash side is {self.calibration.metadata['side']}, expected {self.expected_side}")
        report=self.capture.prepare()
        return {**report,'flash_identity':{key:self.calibration.metadata[key] for key in ('side','device_type')}}
    def calibration_assets(self):
        from .calibration import calibration_assets
        return calibration_assets(self.calibration,self.device)
    def start(self):self.capture.start();return {'free_running':True}
    def read(self,timeout):
        if self.stopped:raise EOFError(self.name)
        raw=self.capture.read(timeout)
        if raw is None:raise TimeoutError(self.name)
        if not raw.payload:raise CaptureError(f'{self.name}: bad video buffer {raw.sequence}')
        host_ns=(raw.driver_timestamp_ns
                 if raw.driver_timestamp_clock=='monotonic' and raw.driver_timestamp_ns>0
                 else raw.received_monotonic_ns)
        return Packet(self.stream,raw.sequence,host_ns,raw.payload,'mjpeg',
                      meta={'driver_ts_ns':raw.driver_timestamp_ns,'driver_ts_clock':raw.driver_timestamp_clock,
                            'capture_backend':'libuvc','driver_ts_source':raw.driver_timestamp_source,
                            'python_recv_ns':raw.received_monotonic_ns})
    def stop(self):self.stopped=True;self.capture.close();return {}


class Controller(Device):
    POLL_HZ=60
    SERIAL_TIMEOUT_S=0.010
    MAX_READ_ATTEMPTS=2

    def __init__(self,name,port,stream,*,use_subprocess=True):
        self.name,self.port,self.stream=name,port,stream
        self.use_subprocess=bool(use_subprocess)
        self.spec=DeviceSpec(type='umi_controller',standalone=True,sync=SYNC_NONE,
                            streams=(StreamSpec(stream,'esp32_state',nominal_hz=self.POLL_HZ,seq_contiguous=True),))
        self.serial=None;self.stopped=False;self.seq=0
        self.next_query=0.0;self._last_sample_mono=0.0
        self._proc=None;self._reader=None;self._stderr_reader=None
        self._queue: queue.Queue = queue.Queue()
        self._ready=threading.Event();self._ready_msg=None
        self._error=None;self._stderr_tail=deque(maxlen=16)

    @staticmethod
    def _parse_state_meta(raw: bytes) -> dict[str,int]:
        meta={}
        for field in raw.decode(errors='replace').split()[1:]:
            if '=' in field:
                key,value=field.split('=',1)
                try:meta[key]=int(value)
                except ValueError:pass
        return meta

    def _read_stdout(self,stream):
        try:
            for line in stream:
                line=line.strip()
                if not line:continue
                try:msg=json.loads(line)
                except ValueError:continue
                if 'ready' in msg:
                    self._ready_msg=msg
                    self._ready.set()
                    if not msg.get('ready'):break
                    continue
                if 'error' in msg:
                    self._error=CaptureError(f"{self.name}: {msg['error']}")
                    break
                raw_text=msg.get('raw')
                if not isinstance(raw_text,str):continue
                raw=raw_text.encode('latin1')
                packet=Packet(self.stream,int(msg['seq']),int(msg['stamp_ns']),raw,
                              'esp32_state',meta=self._parse_state_meta(raw))
                self._queue.put(packet)
        finally:
            try:stream.close()
            except Exception:pass
            self._ready.set()
            self._queue.put(None)

    def _read_stderr(self,stream):
        try:
            for line in stream:
                text=line.strip()
                if text:self._stderr_tail.append(text)
        finally:
            try:stream.close()
            except Exception:pass

    def _terminate_proc(self):
        proc=self._proc
        if proc is None:return
        try:
            if proc.stdin is not None and not proc.stdin.closed:
                try:
                    proc.stdin.write('STOP\n')
                    proc.stdin.flush()
                except Exception:pass
                try:proc.stdin.close()
                except Exception:pass
            if proc.poll() is None:
                try:proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    try:proc.wait(timeout=1.0)
                    except subprocess.TimeoutExpired:
                        proc.kill();proc.wait(timeout=1.0)
        finally:
            for thread in (self._reader,self._stderr_reader):
                if thread is not None and thread.is_alive():
                    thread.join(timeout=2.0)
            self._proc=None;self._reader=None;self._stderr_reader=None

    def prepare(self):
        if not self.use_subprocess:
            import serial
            self.serial=serial.Serial(self.port,115200,timeout=self.SERIAL_TIMEOUT_S,write_timeout=0.5,exclusive=True)
            try:self.serial.reset_input_buffer()
            except Exception:pass
            return {'port':self.port,'baudrate':115200,'query':'?','actuator_commands':False,'isolated_process':False}
        self.stopped=False;self.seq=0;self._error=None
        self._ready.clear();self._ready_msg=None;self._stderr_tail.clear()
        self._queue=queue.Queue()
        env=os.environ.copy()
        package=str(Path(__file__).resolve().parents[3])
        env['PYTHONPATH']=package+os.pathsep+env.get('PYTHONPATH','')
        args=[sys.executable,'-m','collector.devices.umi.controller_worker',
              '--port',str(self.port),'--baudrate','115200',
              '--poll-hz',str(self.POLL_HZ),
              '--serial-timeout',str(self.SERIAL_TIMEOUT_S),
              '--max-attempts',str(self.MAX_READ_ATTEMPTS)]
        popen_extra={'creationflags':subprocess.CREATE_NEW_PROCESS_GROUP} if os.name=='nt' else {'start_new_session':True}
        self._proc=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE,text=True,bufsize=1,env=env,**popen_extra)
        self._reader=threading.Thread(target=self._read_stdout,args=(self._proc.stdout,),
                                      daemon=True,name=f'stdout-{self.name}')
        self._stderr_reader=threading.Thread(target=self._read_stderr,args=(self._proc.stderr,),
                                             daemon=True,name=f'stderr-{self.name}')
        self._reader.start();self._stderr_reader.start()
        if not self._ready.wait(5.0) or not isinstance(self._ready_msg,dict) or not self._ready_msg.get('ready'):
            detail=(self._ready_msg.get('error') if isinstance(self._ready_msg,dict) else None) or '; '.join(self._stderr_tail) or 'worker failed to open serial port'
            self._terminate_proc()
            raise CaptureError(f'{self.name}: {detail}')
        return {'port':self.port,'baudrate':115200,'query':'?','actuator_commands':False,'isolated_process':True}

    def start(self):
        self.next_query=0.0;self._last_sample_mono=0.0
        if not self.use_subprocess:
            return {'poll_hz':self.POLL_HZ,'isolated_process':False}
        if self._proc is None or self._proc.poll() is not None:
            raise CaptureError(f'{self.name}: controller worker is not running')
        try:
            self._proc.stdin.write('START\n')
            self._proc.stdin.flush()
        except Exception as exc:
            raise CaptureError(f'{self.name}: failed to start controller worker: {exc}') from exc
        return {'poll_hz':self.POLL_HZ,'isolated_process':True}

    def read(self,timeout):
        if self.stopped:raise EOFError(self.name)
        if self.use_subprocess:
            try:item=self._queue.get(timeout=timeout)
            except queue.Empty:
                if self._error is not None:raise self._error
                if self._proc is not None and self._proc.poll() is not None:
                    if self.stopped:raise EOFError(self.name)
                    raise CaptureError(f'{self.name}: controller worker exited ({self._proc.returncode}): ' + '; '.join(self._stderr_tail))
                raise TimeoutError(self.name)
            if item is None:
                if self.stopped:raise EOFError(self.name)
                if self._error is not None:raise self._error
                code=self._proc.poll() if self._proc is not None else None
                raise CaptureError(f'{self.name}: controller worker exited ({code}): ' + '; '.join(self._stderr_tail))
            self.seq=item.seq+1
            return item
        period=1.0/self.POLL_HZ
        now=time.monotonic()
        if self.next_query<=0.0:
            self.next_query=now
        # Avoid back-to-back burst pairs (< 0.5 period) immediately after an OS stall.
        min_next=self._last_sample_mono+period*0.5 if self._last_sample_mono>0.0 else 0.0
        target=max(self.next_query,min_next)
        if now<target:
            wait=min(timeout,target-now)
            if wait>0:time.sleep(wait)
            now=time.monotonic()
            if now<target-0.0005:raise TimeoutError(self.name)
        # Fixed-phase schedule keeps average rate locked to exact POLL_HZ instead of drifting down.
        if now-self.next_query>period:
            self.next_query=now+period
        else:
            self.next_query+=period
        raw=b''
        for _ in range(self.MAX_READ_ATTEMPTS):
            if self.stopped:raise EOFError(self.name)
            if hasattr(self.serial,'reset_input_buffer'):
                self.serial.reset_input_buffer()
            self.serial.write(b'?\r\n')
            deadline=time.monotonic()+self.SERIAL_TIMEOUT_S
            pending=b''
            while True:
                chunk=self.serial.readline()
                if chunk:
                    pending+=chunk
                    if not pending.endswith(b'\n'):
                        if time.monotonic()>=deadline:
                            break
                        continue
                    line,pending=pending,b''
                    if line.startswith(b'STATE '):
                        raw=line
                        break
                if not chunk or time.monotonic()>=deadline:
                    break
            if raw:
                break
        if not (raw.startswith(b'STATE ') and raw.endswith(b'\n')):raise TimeoutError(self.name)
        stamp_ns=host_time_ns()
        self._last_sample_mono=time.monotonic()
        packet=Packet(self.stream,self.seq,stamp_ns,raw,'esp32_state',meta=self._parse_state_meta(raw))
        self.seq+=1;return packet

    def stop(self):
        self.stopped=True
        if self.use_subprocess:
            self._terminate_proc()
            self._queue.put(None)
            return {'queries':self.seq,'isolated_process':True}
        if self.serial is not None:self.serial.close()
        return {'queries':self.seq,'isolated_process':False}


class Umi(Device):
    def __init__(self,name,*,sync_mode,rgb_device,tactile_left,tactile_right,
                 controller_port=None,latency_ms=0.0,rgb_offset_ms=0,
                 rgb_host_anchor='driver_ts_ns',rgb_exposure_us=5000,rgb_fps=30,first_rgb_trigger=None,
                 hardware_driver_delta_ms=None,hardware_tolerance_ms=16.667,children=None,identity=None,side=None,
                 stereo_device=None,stereo_options=None,buffer_frames=1024,buffer_bytes=64*1024*1024):
        # Keep accepting old profile options. A whole UMI has no side; only its
        # tactile components do. Existing profile names remain recording aliases.
        if side is not None and side not in ('left','right'):
            raise ValueError('legacy UMI side must be left or right when supplied')
        if sync_mode not in ('software','hardware'):raise ValueError('UMI sync_mode must be software or hardware')
        if sync_mode=='hardware' and rgb_exposure_us is None:
            raise ValueError('UMI hardware exposure timestamps require fixed rgb_exposure_us')
        self.name,self.side,self.sync_mode=name,None,sync_mode
        self.identity=dict(identity or {})
        self.controller_port=controller_port
        self.hardware_driver_delta_ms=hardware_driver_delta_ms
        self.hardware_tolerance_ms=hardware_tolerance_ms
        self.rgb_stream=f'{name}/rgb';self.reports={}
        self.clock_parameters={'rgb_offset_ms':rgb_offset_ms,'tactile_receive_delay_ms':latency_ms,
                               'rgb_exposure_us':rgb_exposure_us,'rgb_fps':rgb_fps,'first_rgb_trigger':first_rgb_trigger if sync_mode=='hardware' else None}
        self.children=children or [
            Decxin(name+'_rgb',device=rgb_device,stream=self.rgb_stream,
                   mode_fps=rgb_fps if sync_mode=='software' else 120,nominal_hz=rgb_fps if sync_mode=='software' else 30,
                   sync_mode=sync_mode,exposure_us=rgb_exposure_us,first_trigger=first_rgb_trigger),
            TactileCamera(name+'_tactile_left',tactile_left,f'{name}/tactile_left',expected_side='left'),
            TactileCamera(name+'_tactile_right',tactile_right,f'{name}/tactile_right',expected_side='right')]
        if children is None and controller_port:
            self.children.append(Controller(name+'_state',controller_port,f'{name}/state'))
        if children is None and stereo_device:
            options=dict(stereo_options or {})
            if set(options) & {'name','device','stream','trigger_mode','as_source','umi_owner'}:
                raise ValueError('UMI stereo options cannot override its device, stream or trigger role')
            options.setdefault('require_calibration',True)
            if self.identity:
                options.setdefault('expected_serial',self.identity['bound_stereo_serial'])
            self.children.insert(0,EgoYctc(name+'_stereo',device=stereo_device,
                stream=f'{name}/stereo',as_source=False,
                trigger_mode='internal' if sync_mode=='software' else 'external',**options))
        self.stereo_stream=next((s.name for d in self.children for s in d.spec.streams
                                if s.name==f'{name}/stereo'),None)
        self.rgb_name=next(d.name for d in self.children if any(s.name==self.rgb_stream for s in d.spec.streams))
        streams=tuple(s for d in self.children for s in d.spec.streams)
        clocks={}
        for stream in streams:
            if stream.name==self.stereo_stream:
                clocks[name+'_stereo']={'kind':'exposure' if sync_mode=='software' else 'trigger',
                    'streams':[stream.name],
                    'trigger_field':'trigger_id','exposure_meta':'left_exposure_us',
                    'parameter_source':'YCTC_SEI_exposure' if sync_mode=='software' else 'YCTC_SEI_GPIO_trigger_counter'}
            elif stream.name==self.rgb_stream:
                # Linux libuvc timestamps DECXIN frames at end_of_frame (transfer completion),
                # and Windows backends emit FILETIME / libusbK EOF rather than Linux SOE.
                # Only Linux Nori (or injected test children with explicit driver_ts_ns) uses SOE midpoint shift.
                rgb_uses_linux_libuvc = (
                    children is None
                    and sys.platform.startswith('linux')
                    and os.environ.get('COLLECTOR_DECXIN_BACKEND', 'libuvc').strip().lower() != 'nori'
                )
                rgb_is_windows = children is None and sys.platform == 'win32'
                effective_host_meta = 'host_ns' if (sync_mode=='software' and rgb_is_windows) else rgb_host_anchor
                clocks[name+'_rgb']={'kind':'host' if sync_mode=='software' else 'trigger',
                    'streams':[stream.name],'receive_delay_ms':0,'offset_ms':rgb_offset_ms,
                    'exposure_us':rgb_exposure_us if sync_mode=='hardware' else None,
                    'exposure_midpoint_us':(
                        rgb_exposure_us/2
                        if sync_mode=='software' and effective_host_meta=='driver_ts_ns'
                           and rgb_exposure_us is not None and not rgb_uses_linux_libuvc
                        else 0
                    ),
                    'host_meta':effective_host_meta,'first_trigger':first_rgb_trigger if first_rgb_trigger is not None else 2,'nominal_hz':30,
                    'parameter_source':(
                        'DECXIN_windows_host_QPC' if rgb_is_windows
                        else 'DECXIN_linux_libuvc_end_of_frame' if rgb_uses_linux_libuvc
                        else 'DECXIN_native_driver_CLOCK_MONOTONIC'
                    ) if sync_mode=='software' else 'hardware_trigger_sequence_contract'}
            else:
                clocks[stream.name]={'kind':'host','streams':[stream.name],
                    'receive_delay_ms':latency_ms if 'tactile_' in stream.name else 0,
                    'host_meta':'host_ns','parameter_source':'user_requested_glove_RGB_reuse' if 'tactile_' in stream.name else 'controller_receipt'}
        resources=[path for child in self.children for path in child.spec.notes.get('capture_resources',[])]
        self.spec=DeviceSpec(type='umi',standalone=False,sync=SYNC_HW if sync_mode=='hardware' else SYNC_NONE,
            max_count=2,streams=streams,notes={'software_clocks':clocks,'side':None,'sync_mode':sync_mode,
                                            'capture_resources':resources})
        self.first_rgb_trigger=first_rgb_trigger;self.inbox=BudgetQueue(buffer_frames,buffer_bytes)
        self.halt=threading.Event();self.threads=[];self.failure=None;self.trigger_counter=None
    def prepare(self):
        if self.identity:
            from .identity import read_stereo_binding
            actual=read_stereo_binding(self.controller_port)
            if actual!=self.identity['bound_stereo_serial']:
                raise CaptureError(f'{self.name}: ESP32 stereo binding changed since discovery')
        for child in self.children:self.reports[child.name]={'prepare':child.prepare()}
        return {'side':self.side,'sync_mode':self.sync_mode,'identity':self.identity,'clock_parameters':self.clock_parameters,'children':{name:dict(report) for name,report in self.reports.items()}}
    def start(self):
        for child in self.children:
            self.reports[child.name]['start']=child.start()
            t=threading.Thread(target=self._read_child,args=(child,),daemon=True,name='read-'+child.name)
            t.start();self.threads.append(t)
        return {'sync_mode':self.sync_mode,'side':self.side}
    def _effective_rgb_first_trigger(self,first_buffer,child=None):
        if self.first_rgb_trigger is not None:
            return int(self.first_rgb_trigger)
        if isinstance(first_buffer,dict) and type(first_buffer.get('first_trigger')) is int:
            return first_buffer['first_trigger']
        rgb_child=child or next((c for c in self.children if c.name==self.rgb_name),None)
        if rgb_child is not None and hasattr(rgb_child,'effective_first_trigger'):
            return rgb_child.effective_first_trigger(first_buffer)
        return 2

    def _read_child(self,child):
        try:
            while not self.halt.is_set():
                try:packet=child.read(0.1)
                except TimeoutError:continue
                if packet.stream==self.rgb_stream and self.sync_mode=='hardware':
                    if self.trigger_counter is None:
                        first_buf=child.startup_report()['first_buffer']
                        self.trigger_counter=TriggerCounter(first_buf,self._effective_rgb_first_trigger(first_buf,child),30)
                    count=self.trigger_counter.update(packet.seq,packet.meta['driver_ts_ns'])
                    meta={**packet.meta,'source_trigger_id':count['trigger_id'],'hardware_trigger_count':count}
                    if count['hidden_missing']:
                        meta['integrity_warnings']=[f"hardware pulse periods missing without a driver sequence gap: {count['hidden_missing']}"]
                    packet=replace(packet,meta=meta)
                self.inbox.put_nowait(packet)
        except Exception as exc:
            if not self.halt.is_set():
                self.failure=CaptureError(f'{child.name}: acquisition failed: {exc}')
                self.halt.set()
    def read(self,timeout):
        try:item=self.inbox.get(timeout=timeout)
        except queue.Empty:
            if self.failure is not None:raise self.failure
            if self.halt.is_set():raise EOFError(self.name)
            raise TimeoutError(self.name)
        if isinstance(item,BaseException):raise CaptureError(f'{self.name}: {item}')
        return item
    def stop(self):
        self.halt.set()
        errors=[]
        lock=threading.Lock()
        def stop_child(child):
            try:
                report=child.stop()
                with lock:
                    self.reports.setdefault(child.name,{})['stop']=report
            except Exception as exc:
                with lock:
                    errors.append(f'{child.name}: {exc}')
        stop_threads=[
            threading.Thread(target=stop_child,args=(child,),daemon=True,name='stop-'+child.name)
            for child in self.children
        ]
        for st in stop_threads:
            st.start()
        for st in stop_threads:
            st.join(5)
            if st.is_alive():
                with lock:
                    errors.append(f'{st.name} did not stop')
        for t in self.threads:
            t.join(3)
            if t.is_alive():errors.append(f'{t.name} did not stop')
        if errors:raise CaptureError('; '.join(errors))
        return self.startup_report()
    def calibration_assets(self):
        assets=[]
        for child in self.children:
            component=child.stream.rsplit('/',1)[-1] if isinstance(child,(TactileCamera,EgoYctc)) else child.name
            for asset in child.calibration_assets():
                assets.append(replace(asset,name=f'{component}/{asset.name}',
                                      identity={**asset.identity,'umi':self.identity}))
        return tuple(assets)

    def finalize_episode(self,root,reports):
        if self.sync_mode!='hardware':return {}
        import json
        from pathlib import Path
        from .pairing import inspect_hardware
        manifest=json.loads((Path(root)/'manifest.json').read_text())
        source_stream=next(s for s,info in manifest['streams'].items() if info['pairing']=='source')
        source_name=manifest['streams'][source_stream]['device']
        startup=reports[self.name].get('startup',{}).get('children',{}).get(self.rgb_name,{}).get('startup',{})
        first_buf=startup.get('first_buffer')
        result=inspect_hardware(root,source_stream,self.rgb_stream,
            first_buffer=first_buf,first_trigger=self._effective_rgb_first_trigger(first_buf),
            source_exposure_us=reports[source_name]['prepare']['requested_exposure_us'],
            expected_driver_delta_ms=self.hardware_driver_delta_ms,tolerance_ms=self.hardware_tolerance_ms)
        result['trigger_anchors']={self.name+'_rgb':first_buf}
        if self.stereo_stream:
            from .pairing import inspect_stereo
            check=inspect_stereo(root,source_stream,self.stereo_stream)
            result['stereo']=check
            result['errors'].extend(check['errors'])
            result['passed']=result['passed'] and check['passed']
        return result

    def startup_report(self):
        return {'side':self.side,'sync_mode':self.sync_mode,'buffer':self.inbox.snapshot(),'clock_parameters':self.clock_parameters,'children':{
            d.name:{**self.reports.get(d.name,{}),'startup':d.startup_report()} for d in self.children}}


@register('umi')
def create(name,**options):return Umi(name,**options)
