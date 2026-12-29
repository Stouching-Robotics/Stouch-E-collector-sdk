"""Streaming reference frame/IMU tables and isolated video workers."""
import csv
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import time
import zlib

from .durability import close_all, flush_file, sync_path
from ..core.recorder import atomic_json
from ..devices.ego_yctc.sei import (
    ACC_SCALE,
    DEFAULT_ACC_FSR_G,
    DEFAULT_GYRO_FSR_DPS,
    GYRO_SCALE,
    IMU_ACC_FSR_SEL_G,
    IMU_FSR_UNKNOWN,
    IMU_GYRO_FSR_SEL_DPS,
    V3,
    acc_lsb_per_g,
    gyro_lsb_per_dps,
    normalize_imu_config,
    parse_annex_b,
)
from ..media.process import VideoProcess

IMU_NOISE_DEFAULTS={
    'update_rate':501.253133,
    'accelerometer_noise_density':0.02,
    'accelerometer_random_walk':1.92084189e-05,
    'gyroscope_noise_density':0.002,
    'gyroscope_random_walk':2.26588534e-06,
}

FRAME_COLUMNS=['frame_index','size_bytes','user_data_seq','frame_meta_generation',
    'left_exp_start_pts_us','right_exp_start_pts_us','left_exp_time_us','right_exp_time_us',
    'left_trigger_index','right_trigger_index','left_valid_flags','right_valid_flags',
    'imu_gyro_count','imu_acc_count','mag_count','capture_mono_us']
IMU_COLUMNS=['recv_ms','frame_index','sensor','pts_us','x_raw','y_raw','z_raw','temperature_raw','x','y','z']
RAW_IMU_COLUMNS=['frame_index','uvc_sequence','record_index','user_data_seq','frame_meta_generation',
    'imu_generation','sample_type','sample_index','x','y','z','temperature','pts_us',
    'left_gpio_trigger_index','right_gpio_trigger_index','left_start_line_rx_pts_us',
    'right_start_line_rx_pts_us','left_pwm_rise_pts_us','right_video_frame_time_ref_pts_us',
    'left_exposure_start_pts_us','right_exposure_start_pts_us']


def _csv(path,fields):
    handle=path.open('x',newline='',buffering=262144);writer=csv.writer(handle);writer.writerow(fields)
    return handle,writer


def _has_h264_idr(payload):
    """Return True if an Annex-B H.264 access unit contains an IDR slice (NAL type 5)."""
    index=0;length=len(payload)
    while index<length:
        pos=payload.find(b'\x00\x00\x01',index)
        if pos==-1:
            return False
        nal_start=pos+3
        if nal_start<length and (payload[nal_start]&0x1f)==5:
            return True
        index=nal_start
    return False


class VideoWriter:
    def __init__(self,root,stream,encoding,width,height,fps,filename,config,wall_time,raw_path=None,
                 diagnostics_root=None,imu_config=None,trust_sei_fsr=False):
        self.root=Path(root);self.root.mkdir(parents=True,exist_ok=True)
        self.stream,self.encoding=stream,encoding
        self.width,self.height,self.fps=width,height,fps
        self.config,self.wall_time=config,wall_time
        self.diagnostics=Path(diagnostics_root) if diagnostics_root is not None else None
        if self.diagnostics:self.diagnostics.mkdir(parents=True,exist_ok=True)
        self.imu_config=normalize_imu_config(imu_config)
        self.trust_sei_fsr=bool(trust_sei_fsr)
        self._sei_v8_confirmed=bool(trust_sei_fsr)
        self._acc_scale=self.imu_config['acc_scale'] if self.imu_config else ACC_SCALE
        self._gyro_scale=self.imu_config['gyro_scale'] if self.imu_config else GYRO_SCALE
        self.baseline_packets=[]
        self.path=self.root/filename;self.process=None;self.origin=None;self.previous_pts=None
        self._mpp_prime_buffer=[];self._mpp_bridge=None;self._mpp_prefix_bridge=None
        self._meta_process=None
        self._isolate_meta=(encoding=='h264' and bool(getattr(config,'isolate_writers',False)))
        self._mpp_bridged_frames=0;self._mpp_primed_frames=0;self._last_fsync=time.monotonic()
        self.count=self.imu_count=self.gyro_count=self.acc_count=self.mag_count=self.raw_imu_count=self.invalid_sei=0
        self.first_host=self.last_host=None
        self.first_device=self.last_device=None;self.handles=[];self.summary={}
        self.recording_window=None
        self.retained_h264=encoding=='h264' and (config.retain_h264 or not config.video)
        if encoding=='h264':
            if self._isolate_meta:
                self.frame_handle=self.frames=self.imu_handle=self.imu=self.raw_imu_handle=self.raw_imu=self.sei=None
            else:
                self.frame_handle,self.frames=_csv(self.root/'frames.csv',FRAME_COLUMNS)
                self.imu_handle,self.imu=_csv(self.root/'imu.csv',IMU_COLUMNS)
                self.raw_imu_handle,self.raw_imu=_csv(self.root/'imu_raw.csv',RAW_IMU_COLUMNS)
                self.sei=(self.diagnostics/'sei.jsonl').open('x') if self.diagnostics else None
                self.handles=[self.frame_handle,self.imu_handle,self.raw_imu_handle]
                if self.sei:self.handles.append(self.sei)
            self.raw=None
            self.sw_frame_handle=None
            if self.retained_h264 and raw_path is not None:
                try:os.link(raw_path,self.root/'video.h264')
                except OSError:self.raw=(self.root/'video.h264').open('xb')
            elif self.retained_h264:self.raw=(self.root/'video.h264').open('xb')
            if self.raw:self.handles.append(self.raw)
        else:
            self.frame_handle=(self.root/'frames.jsonl').open('x');self.handles=[self.frame_handle]

    def _resolved_backend(self):
        return self.config.resolved_backend() if hasattr(self.config,'resolved_backend') else self.config.backend

    def _prepare_meta(self):
        if self._isolate_meta and self._meta_process is None:
            from .ego_meta_worker import EgoMetaProcess
            proc=EgoMetaProcess(
                self.root,
                diagnostics_root=self.diagnostics,
                imu_config=self.imu_config,
                trust_sei_fsr=self.trust_sei_fsr,
                periodic_fsync_s=getattr(self.config,'periodic_fsync_s',None),
            )
            proc.wait_ready(self.config.finish_timeout_s)
            self._meta_process=proc

    def prepare(self):
        self._prepare_meta()
        if self.config.video and self.process is None and self._mpp_bridge is None:
            self.process=VideoProcess(self.path,self.encoding,self.width,self.height,self.fps,
                backend=self._resolved_backend(),hardware=self.config.hardware,
                encoder_path=getattr(self.config,'encoder_path','auto'),
                mpp_worker=self.config.mpp_worker,mpp_bsp=self.config.mpp_bsp,
                baseline=self.root/'baseline' if 'tactile_' in self.stream else None,
                baseline_frames=self.config.baseline_frames,
                log_path=self.diagnostics/(self.path.name+'.log') if self.diagnostics else None)
            self.process.wait_ready(self.config.finish_timeout_s)

    def prime(self,packet):
        """Feed pre-window H.264 frames to prime decoder state without recording them."""
        if self.encoding!='h264' or not self.config.video:
            return
        if self._resolved_backend()=='mpp':
            if _has_h264_idr(packet.payload):
                self._mpp_prime_buffer=[packet.payload]
            elif self._mpp_prime_buffer:
                self._mpp_prime_buffer.append(packet.payload)
                if len(self._mpp_prime_buffer)>120:
                    self._mpp_prime_buffer=self._mpp_prime_buffer[-120:]
            return
        if self.process is None:
            self.prepare()
        self.process.prime(packet.payload)

    def packet(self,packet,*,window_meta=None):
        index=self.count
        self.first_host=packet.host_ns if self.first_host is None else self.first_host
        self.last_host=packet.host_ns
        if self.encoding=='h264':
            if self.raw:self.raw.write(packet.payload)
            recv_ms=self.wall_time(packet)//1_000_000
            pkt_imu=normalize_imu_config(packet.meta.get('imu_config'))
            if pkt_imu is not None:
                self.imu_config=pkt_imu
                self._acc_scale=pkt_imu['acc_scale']
                self._gyro_scale=pkt_imu['gyro_scale']
            if self._isolate_meta:
                if self._meta_process is None:
                    self._prepare_meta()
                from .ego_meta_worker import extract_sei_bytes
                self._meta_process.write(
                    index, packet.seq, len(packet.payload),
                    packet.host_ns//1000, recv_ms,
                    extract_sei_bytes(packet.payload), pkt_imu,
                )
            else:
                records=parse_annex_b(packet.payload)
                self.invalid_sei+=int(len(records)!=1)
                first=records[0] if records else None
                if first:
                    self.frames.writerow([index,len(packet.payload),first.user_data_seq,first.frame_meta_generation,
                        first.left_exposure_start_pts_us,first.right_exposure_start_pts_us,
                        first.left_exposure_time_us,first.right_exposure_time_us,
                        first.left_gpio_trigger_index,first.right_gpio_trigger_index,
                        first.left_valid_flags,first.right_valid_flags,len(first.gyro),len(first.acc),len(first.mag),packet.host_ns//1000])
                else:self.frames.writerow([index,len(packet.payload)]+['']*13+[packet.host_ns//1000])
                for record_index,record in enumerate(records):
                    if self.sei:self.sei.write(json.dumps({'frame_index':index,**asdict(record)})+'\n')
                    if (record.version==V3 and not record.gyro and not record.acc
                            and record.imu_acc_fsr_sel==IMU_FSR_UNKNOWN
                            and record.imu_gyro_fsr_sel==IMU_FSR_UNKNOWN):
                        # V8 firmware writes 0xFF/0xFF when imu_payload_len == 0; old firmware never does.
                        self._sei_v8_confirmed=True
                    gyro_scale=self._gyro_scale
                    acc_scale=self._acc_scale
                    if self.imu_config is None and self._sei_v8_confirmed and record.version==V3:
                        acc_g=IMU_ACC_FSR_SEL_G.get(record.imu_acc_fsr_sel)
                        gyro_dps=IMU_GYRO_FSR_SEL_DPS.get(record.imu_gyro_fsr_sel)
                        if acc_g is not None or gyro_dps is not None:
                            sei_cfg=normalize_imu_config({
                                'accel_fsr_g':acc_g if acc_g is not None else DEFAULT_ACC_FSR_G,
                                'gyro_fsr_dps':gyro_dps if gyro_dps is not None else DEFAULT_GYRO_FSR_DPS,
                            },source='sei_v3_fsr')
                            if sei_cfg is not None:
                                gyro_scale=sei_cfg['gyro_scale']
                                acc_scale=sei_cfg['acc_scale']
                                self._last_sei_imu_config=sei_cfg
                    raw_lines=[];imu_lines=[]
                    seq=packet.seq;ud_seq=record.user_data_seq
                    fm_gen=record.frame_meta_generation;imu_gen=record.imu_generation
                    l_trig=record.left_gpio_trigger_index;r_trig=record.right_gpio_trigger_index
                    l_rx=record.left_start_line_rx_pts_us;r_rx=record.right_start_line_rx_pts_us
                    l_pwm=record.left_pwm_rise_pts_us;r_ref=record.right_video_frame_time_ref_pts_us
                    l_exp=record.left_exposure_start_pts_us;r_exp=record.right_exposure_start_pts_us
                    raw_prefix=f'{index},{seq},{record_index},{ud_seq},{fm_gen},{imu_gen},'
                    raw_suffix=f',{l_trig},{r_trig},{l_rx},{r_rx},{l_pwm},{r_ref},{l_exp},{r_exp}\r\n'
                    for sensor,samples,scale in [('gyro',record.gyro,gyro_scale),('acc',record.acc,acc_scale),('mag',record.mag,None)]:
                        if not samples:continue
                        if sensor=='mag':
                            for sample_index,sample in enumerate(samples):
                                x,y,z=sample[:3];temperature=sample[4];stamp=sample[-1]
                                raw_lines.append(f'{raw_prefix}mag,{sample_index},{x},{y},{z},{temperature},{stamp}{raw_suffix}')
                            n_samples=len(samples)
                            self.raw_imu_count+=n_samples;self.mag_count+=n_samples
                        else:
                            for sample_index,sample in enumerate(samples):
                                x,y,z,temperature,stamp=sample
                                raw_lines.append(f'{raw_prefix}{sensor},{sample_index},{x},{y},{z},{temperature},{stamp}{raw_suffix}')
                                imu_lines.append(f'{recv_ms},{index},{sensor},{stamp},{x},{y},{z},{temperature},{x*scale},{y*scale},{z*scale}\r\n')
                            n_samples=len(samples)
                            self.raw_imu_count+=n_samples;self.imu_count+=n_samples
                            if sensor=='gyro':self.gyro_count+=n_samples
                            else:self.acc_count+=n_samples
                    if raw_lines:self.raw_imu_handle.write(''.join(raw_lines))
                    if imu_lines:self.imu_handle.write(''.join(imu_lines))
            stamp=packet.device_ts*1000 if packet.device_ts is not None else packet.host_ns
            if window_meta and 'window_time_ns' in window_meta:
                if self.sw_frame_handle is None:
                    self.sw_frame_handle=(self.root/'frames.jsonl').open('x')
                    self.handles.append(self.sw_frame_handle)
                sw_row={
                    'kind':'frame','stream':self.stream,'frame_index':index,
                    'sequence':packet.seq,'sensor_timestamp_ns':stamp,
                    'received_monotonic_ns':packet.host_ns,'host_realtime_ns':self.wall_time(packet),
                    'sync_ns':packet.sync_ns if packet.sync_ns is not None else window_meta['window_time_ns'],
                    'trigger_id':packet.trigger_id,
                    'source_trigger_id':packet.meta.get('source_trigger_id'),
                }
                if packet.device_ts is not None:
                    sw_row['left_exp_start_pts_us']=packet.device_ts
                for key in ('reference_trigger_id','presentation_ns','window_time_ns'):
                    if key in window_meta:
                        sw_row[key]=window_meta[key]
                self.sw_frame_handle.write(json.dumps(sw_row)+'\n')
        else:
            drv_ts=packet.meta.get('driver_ts_ns')
            stamp=(drv_ts if packet.meta.get('driver_ts_clock','monotonic')=='monotonic'
                   and isinstance(drv_ts,int) and drv_ts>0 else packet.host_ns)
            source_trigger = packet.meta.get('source_trigger_id')
            if source_trigger is None and window_meta:
                source_trigger = window_meta.get('source_trigger_id')
            row={'kind':'frame','stream':self.stream,
                'frame_index':index,'sequence':packet.seq,'sensor_timestamp_ns':stamp,
                'received_monotonic_ns':packet.host_ns,'host_realtime_ns':self.wall_time(packet),
                'sync_ns':packet.sync_ns,'trigger_id':packet.trigger_id,
                'source_trigger_id':source_trigger}
            if window_meta:
                for key in ('reference_trigger_id','presentation_ns','window_time_ns'):
                    if key in window_meta:row[key]=window_meta[key]
            self.frame_handle.write(json.dumps(row)+'\n')
        self.first_device=packet.device_ts if self.count==0 else self.first_device
        self.last_device=packet.device_ts
        if self.origin is None:self.origin=stamp
        pts=stamp-self.origin
        if pts<0 or (self.previous_pts is not None and pts<=self.previous_pts):
            raise ValueError(f'{self.stream}: source timestamps reset/reversed; not rewriting media PTS')
        self.previous_pts=pts
        # Raw sensor/host timestamps are preserved verbatim in frames.jsonl.
        # For MJPEG video streams (e.g. hardware-triggered 30fps wrist RGB via libuvc),
        # USB URB arrival jitter can produce occasional ~4ms deltas between consecutive
        # packets, causing mp4mux/ffprobe to infer bogus r_frame_rate=250/1 headers.
        # Use nominal constant-fps PTS for the MP4 container while keeping raw timestamps
        # untouched in frames.jsonl.
        media_pts=round(index*1e9/self.fps) if self.encoding=='mjpeg' and self.fps else pts
        if self.config.video:
            backend=self._resolved_backend()
            duration=round(1e9/self.fps)
            if self.count==0 and self.encoding=='h264' and backend=='mpp' and self._mpp_prime_buffer:
                if _has_h264_idr(packet.payload):
                    self._mpp_prime_buffer.clear()
                else:
                    if self.process is not None:
                        self.process.abort()
                        self.process=None
                    use_ffmpeg_bridge=False
                    try:
                        import av  # noqa: F401
                        use_ffmpeg_bridge=True
                    except ImportError:
                        use_ffmpeg_bridge=False
                    if use_ffmpeg_bridge:
                        # H.264 streams do not use MPP hardware encoding; PyAV's
                        # FFmpegVideoWriter bridges only the leading non-IDR GOP
                        # (preserving SEI) and remuxes the rest zero-copy without
                        # triggering mp4mux avcC mid-stream SPS/PPS corruption.
                        self.process=VideoProcess(
                            self.path,self.encoding,self.width,self.height,self.fps,
                            backend='ffmpeg',hardware='software',
                            log_path=self.diagnostics/(self.path.name+'.log') if self.diagnostics else None)
                        self.process.wait_ready(self.config.finish_timeout_s)
                        for primed_payload in self._mpp_prime_buffer:
                            self.process.prime(primed_payload)
                        self._mpp_primed_frames=len(self._mpp_prime_buffer)
                        self._mpp_prime_buffer.clear()
                    else:
                        from ..media.window_mpp import MPPWindowBridge
                        self._mpp_bridge=MPPWindowBridge(
                            self.path,self.width,self.height,self.fps,
                            worker=self.config.mpp_worker,bsp=self.config.mpp_bsp,
                            timeout_s=self.config.finish_timeout_s)
                        for primed_payload in self._mpp_prime_buffer:
                            self._mpp_bridge.prime(primed_payload,0,duration)
                        self._mpp_prime_buffer.clear()
            if self._mpp_bridge is not None:
                self._mpp_bridge.write(packet.payload,media_pts,duration)
            else:
                if self.process is None:
                    self.prepare()
                self.process.write(packet.payload,media_pts,duration)
            if (backend=='mpp' and 'tactile_' in self.stream
                    and len(self.baseline_packets)<self.config.baseline_frames):
                self.baseline_packets.append((packet.payload,media_pts,duration))
        self.count+=1
        if self.count==1:
            self._last_fsync=time.monotonic()
        fsync_s=getattr(self.config,'periodic_fsync_s',None)
        if fsync_s is not None and (time.monotonic()-self._last_fsync)>=fsync_s:
            self._last_fsync=time.monotonic()
            for handle in self.handles:
                flush_file(handle)

    def end_input(self):
        if self._meta_process is not None:self._meta_process.end_input()
        if self._mpp_bridge is not None:self._mpp_bridge.end_input()
        if self.process:self.process.end_input()

    def abort(self):
        if self._meta_process is not None:self._meta_process.abort()
        if self._mpp_bridge is not None:self._mpp_bridge.abort()
        if self.process:self.process.abort()

    def close(self,timeout):
        failure=None
        try:
            if self._meta_process is not None:
                mres=self._meta_process.wait(timeout)
                self.invalid_sei=int(mres.get('invalid_sei',0))
                self.raw_imu_count=int(mres.get('raw_imu_count',0))
                self.imu_count=int(mres.get('imu_count',0))
                self.gyro_count=int(mres.get('gyro_count',0))
                self.acc_count=int(mres.get('acc_count',0))
                self.mag_count=int(mres.get('mag_count',0))
                if mres.get('imu_config') is not None:
                    self.imu_config=mres['imu_config']
                if mres.get('last_sei_imu_config') is not None:
                    self._last_sei_imu_config=mres['last_sei_imu_config']
            if self._mpp_bridge is not None:self.summary=self._mpp_bridge.close()
            elif self.process:
                self.summary=self.process.wait(timeout)
                if self._mpp_primed_frames and 'window_bridge' not in self.summary:
                    self.summary={**self.summary,'window_bridge':'ffmpeg_h264_prefix',
                                  'primed_frames':self._mpp_primed_frames}
            if self.baseline_packets:
                import struct,zlib
                baseline=self.root/'baseline';baseline.mkdir(exist_ok=True)
                decoded_frames=None
                try:
                    import av
                    codec=av.CodecContext.create('mjpeg','r')
                    decoded_frames=[]
                    for payload,pts,_dur in self.baseline_packets:
                        for img in codec.decode(av.Packet(payload)):
                            rgb=img.to_rgb().to_ndarray()
                            decoded_frames.append((rgb.shape[1],rgb.shape[0],rgb.tobytes()))
                except Exception:
                    decoded_frames=None
                if not decoded_frames:
                    from ..media.mpp import MPPDecoder
                    decoder=MPPDecoder('mjpeg',self.width,self.height,self.fps,
                                       worker=self.config.mpp_worker,bsp=self.config.mpp_bsp,timeout_s=timeout)
                    decoded_frames=[(f.width,f.height,f.data) for f in decoder.decode(self.baseline_packets)]
                for index,(fw,fh,fdata) in enumerate(decoded_frames):
                    def chunk(name,data):return struct.pack('>I',len(data))+name+data+struct.pack('>I',zlib.crc32(name+data)&0xffffffff)
                    stride=fw*3
                    rows=b''.join(b'\0'+fdata[offset:offset+stride] for offset in range(0,len(fdata),stride))
                    image=b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',fw,fh,8,2,0,0,0))+chunk(b'IDAT',zlib.compress(rows))+chunk(b'IEND',b'')
                    (baseline/f'frame-{index:02d}.png').write_bytes(image)
                self.baseline_packets.clear()
            for handle in self.handles:
                flush_file(handle)
            # Worker has exited: force the complete MP4 and its directory entry onto storage.
            if self.config.video and self.path.exists():
                sync_path(self.path)
                sync_path(self.root,directory=True)
        except Exception as exc:
            failure=f'{type(exc).__name__}: {exc}'
        finally:
            if self._meta_process is not None and self._meta_process.process.poll() is None:
                self._meta_process.abort()
            if self.process is not None and self.process.process.poll() is None:
                self.process.abort()
            try:
                close_all(self.handles)
            except OSError as exc:
                if failure is None:
                    failure=f'{type(exc).__name__}: {exc}'
        metadata={'format':'rv_collect_recording/2' if self.encoding=='h264' else 'collector-reference-video/1',
            'complete':failure is None and bool(self.count) and (not self.config.video or self.summary.get('closed',False)),
            'errors':[failure] if failure else [],
            'calibration':{'file':'calibration.json','available':(self.root/'calibration.json').exists()},
            'frames_csv':'frames.csv' if self.encoding=='h264' else 'frames.jsonl',
            'video':{'file':self.path.name,'frames':self.count,'width':self.width,'height':self.height,
                     'configured_fps':self.fps,'codec':'h264','streaming':True,'raw_retained':self.retained_h264,
                     'source_stream':self.stream,'available':self.config.video,**self.summary},
            'timing':{'first_host_monotonic_ns':self.first_host,'last_host_monotonic_ns':self.last_host,
                      'first_device_pts_us':self.first_device,'last_device_pts_us':self.last_device},
            'timestamp_policy':'media PTS relative to original device/driver time; CSV keeps original values',
            'recv_ms_policy':'integer Unix milliseconds (host_wall_ns // 1_000_000); paired epoch anchor when transport wall clock unavailable',
            'integrity':{'frames_with_invalid_sei':self.invalid_sei}}
        if self.encoding=='h264':
            if self.sw_frame_handle is not None:
                metadata['frames_jsonl']='frames.jsonl'
            active_imu=self.imu_config or getattr(self,'_last_sei_imu_config',None)
            metadata['imu']={'file':'imu.csv','raw_file':'imu_raw.csv',
                'samples':self.gyro_count+self.acc_count,
                'gyro_samples':self.gyro_count,'acc_samples':self.acc_count,
                'mag_samples':self.mag_count,'raw_samples':self.raw_imu_count,
                'standard_sensors':['gyro','acc'],
                'angular_velocity_unit':'rad/s','acceleration_unit':'m/s^2',
                'accel_fsr_g':active_imu['accel_fsr_g'] if active_imu else DEFAULT_ACC_FSR_G,
                'gyro_fsr_dps':active_imu['gyro_fsr_dps'] if active_imu else DEFAULT_GYRO_FSR_DPS,
                'accel_lsb_per_g':active_imu['acc_lsb_per_g'] if active_imu else acc_lsb_per_g(DEFAULT_ACC_FSR_G),
                'gyro_lsb_per_dps':active_imu['gyro_lsb_per_dps'] if active_imu else gyro_lsb_per_dps(DEFAULT_GYRO_FSR_DPS),
                'scale_source':active_imu['source'] if active_imu else 'default_icm42688p',
                'magnetic_field_scale':'not supplied; mag retained in imu_raw.csv and raw SEI only'}
        if self.recording_window is not None:
            metadata['recording_window']=self.recording_window
        atomic_json(self.root/'meta.json',metadata)
        if 'tactile_' in self.stream:
            baseline=self.root/'baseline';baseline.mkdir(exist_ok=True)
            files=list(baseline.glob('frame-*.png'))
            atomic_json(baseline/'meta.json',{'frames':len(files),'resolution':[self.width,self.height],
                'source':'first recorded images','unloaded_verified':False,
                'available':bool(files),'note':'Image snapshots only; unloaded contact state must be confirmed by the operator.'})
        if failure:raise RuntimeError(failure)
        return metadata


def _extract_imu_noise(imu_section):
    if imu_section is not None and not isinstance(imu_section,dict):
        raise ValueError('invalid imu0 section in calibration YAML')
    section=imu_section or {}
    result={};default_fields=[]
    for key,default in IMU_NOISE_DEFAULTS.items():
        value=section.get(key)
        if value is None:
            result[key]=default
            default_fields.append(key)
        else:
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or value<=0:
                raise ValueError(f'invalid calibration imu_noise parameter {key}: {value!r}')
            result[key]=float(value)
    if not default_fields:source='vendor_blob'
    elif len(default_fields)==len(IMU_NOISE_DEFAULTS):source='builtin_sdk_default'
    else:source='vendor_blob_with_builtin_sdk_defaults'
    result['source']=source
    result['default_fields']=default_fields
    return result


def write_stereo_calibration(root,parsed,*,raw_bytes=None,device_node=None,acquired_at_ms=None):
    root=Path(root)
    header=parsed.get('header',{})
    acquired=int(acquired_at_ms) if acquired_at_ms is not None else time.time_ns()//1_000_000
    common={'blob':header,'calibration_blob':header,
            'serial_number':header.get('serial_number',''),
            'acquired_at_ms':acquired,'acquired_at_source':'capture_session_archive_time',
            'source':'device_flash'}
    if device_node:common['device_node']=device_node
    if raw_bytes is not None:common['whole_blob_crc32']=zlib.crc32(raw_bytes)&0xffffffff
    if parsed.get('format')=='kalibr_camchain_imucam':
        import yaml
        text=parsed['kalibr_yaml'];camchain=yaml.safe_load(text) or {}
        transform=(camchain.get('cam1') or {}).get('T_cn_cnm1')
        baseline=math.sqrt(sum(float(transform[i][3])**2 for i in range(3))) if transform else None
        camera_names=[name for name in ('cam0','cam1') if name in camchain] or sorted(
            key for key in camchain if key.startswith('cam'))
        imu_noise=_extract_imu_noise(camchain.get('imu0'))
        result={'format':'yctc_calibration',**common,'cameras':camera_names,'camchain':camchain,
                'camera_calibration_yaml':text,'baseline_m':baseline,'translation_unit':'m',
                'imu_noise':imu_noise}
    else:
        imu_noise=_extract_imu_noise(None)
        result={'format':'yctc_calibration',**common,'calibration':parsed.get('calibration',{}),
                'imu_noise':imu_noise,'fields_not_provided':['camera_calibration_yaml','T_cam_imu']}
    atomic_json(root/'calibration.json',result)
