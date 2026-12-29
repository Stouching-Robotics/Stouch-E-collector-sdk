from dataclasses import dataclass,asdict,field
import math
import threading


class TimeCompensation:
    """Live reference host-time adjustment. Never changes Packet or sync_ns."""
    def __init__(self, milliseconds=0.0):
        self._lock=threading.Lock()
        self._version=0
        self.set_ms(milliseconds)

    def set_ms(self, milliseconds):
        if isinstance(milliseconds,bool) or not isinstance(milliseconds,(float,int)) or not math.isfinite(milliseconds) or abs(milliseconds)>10000:
            raise ValueError('compensation must be finite milliseconds within -10000..10000')
        with self._lock:
            self._milliseconds=float(milliseconds)
            self._version+=1

    def snapshot(self):
        with self._lock:return self._milliseconds,self._version


@dataclass
class ReferenceConfig:
    enabled: bool | None = None  # Legacy switch; false explicitly selects raw.
    backend: str = 'auto'
    hardware: str = 'auto'
    encoder_path: str = 'auto'
    take_index: int = 0
    glove_compensation_ms: float = 0.0
    hand_offsets_ms: dict[str, float] = field(default_factory=dict)
    queue_capacity: int = 8192
    queue_bytes: int = 256*1024*1024
    row_group_rows: int = 256
    baseline_frames: int = 5
    finish_timeout_s: float = 30.0
    video: bool = True
    retain_h264: bool = False
    align_window: bool = True
    alignment_delay_ms: float = 112.0
    alignment_delays_ms: dict[str, float] = field(default_factory=dict)
    acquire_baseline: bool = False
    baseline_samples: int = 30
    periodic_fsync_s: float | None = None
    isolate_writers: bool = False
    mpp_worker: str | None = None
    mpp_bsp: str | None = None
    format: str = 'reference'
    raw_path: str | None = None
    reference_path: str | None = None
    diagnostics_path: str | None = None

    def resolved_backend(self):
        if self.backend != 'auto':
            return self.backend
        from ..platforms.board import current_board
        board = current_board()
        if board is not None:
            return board.storage_defaults().codec_backend
        return 'ffmpeg'

    @classmethod
    def parse(cls,value=None):
        provided = set(value.keys()) if isinstance(value,dict) else (set() if value is None else None)
        result=value if isinstance(value,cls) else cls(**(value or {}))
        from ..platforms.board import current_board
        board = current_board()
        if board is not None and provided is not None:
            defaults = board.storage_defaults()
            if 'queue_capacity' not in provided:
                result.queue_capacity = defaults.queue_capacity
            if 'queue_bytes' not in provided:
                result.queue_bytes = defaults.queue_bytes
            if 'periodic_fsync_s' not in provided:
                result.periodic_fsync_s = defaults.periodic_fsync_s
            if 'isolate_writers' not in provided:
                result.isolate_writers = defaults.isolate_writers
            if 'hardware' not in provided and ('backend' not in provided or result.backend == 'auto'):
                result.hardware = defaults.hardware_mode
        if result.backend == 'auto':
            result.backend = result.resolved_backend()
            if result.backend == 'mpp' and result.hardware == 'auto':
                result.hardware = 'required'
        if result.format not in ('reference','raw','both'):
            raise ValueError('output format must be reference/raw/both')
        if result.enabled is False and result.format=='reference' and (not isinstance(value,dict) or 'format' not in value):
            result.format='raw'
        elif result.enabled is False and result.format!='raw':
            raise ValueError('enabled=false conflicts with the selected output format')
        result.enabled=result.format!='raw'
        for key in ('raw_path','reference_path','diagnostics_path'):
            path=getattr(result,key)
            if path is not None and (not isinstance(path,str) or not path.strip()):
                raise ValueError(f'{key} must be a nonempty path string')
        if result.format=='reference' and result.raw_path is not None:
            raise ValueError('raw_path requires raw or both output format')
        if result.format=='raw' and result.reference_path is not None:
            raise ValueError('reference_path requires reference or both output format')
        if result.backend not in ('ffmpeg','mpp') or result.hardware not in ('auto','software','required'):
            raise ValueError('backend must be auto/ffmpeg/mpp; hardware must be auto/software/required')
        if not isinstance(result.encoder_path,str) or not result.encoder_path.strip():
            raise ValueError('encoder_path must be a nonempty codec identifier')
        enc_norm=result.encoder_path.strip().lower()
        if any(ch in enc_norm for ch in ('/','\\',' ',':')):
            raise ValueError('encoder_path must be a codec identifier, not a filesystem path')
        result.encoder_path=enc_norm
        if result.backend=='mpp' and result.hardware=='software':
            raise ValueError('MPP never silently falls back to software')
        if result.periodic_fsync_s is not None:
            if isinstance(result.periodic_fsync_s,bool) or not isinstance(result.periodic_fsync_s,(int,float)) or not math.isfinite(result.periodic_fsync_s) or not 0<result.periodic_fsync_s<=60:
                raise ValueError('periodic_fsync_s must be within (0,60] or null')
            result.periodic_fsync_s = float(result.periodic_fsync_s)
        if not isinstance(result.retain_h264,bool):raise ValueError('retain_h264 must be boolean')
        if not isinstance(result.isolate_writers,bool):raise ValueError('isolate_writers must be boolean')
        if not isinstance(result.align_window,bool):raise ValueError('align_window must be boolean')
        if not isinstance(result.acquire_baseline,bool):raise ValueError('acquire_baseline must be boolean')
        if type(result.baseline_samples) is not int or not 1<=result.baseline_samples<=600:
            raise ValueError('baseline_samples must be an integer within 1..600')
        if isinstance(result.alignment_delay_ms,bool) or not isinstance(result.alignment_delay_ms,(int,float)) or not math.isfinite(result.alignment_delay_ms) or abs(result.alignment_delay_ms)>10000:
            raise ValueError('alignment_delay_ms must be finite milliseconds within -10000..10000')
        result.alignment_delay_ms=float(result.alignment_delay_ms)
        if not isinstance(result.alignment_delays_ms,dict):
            raise ValueError('alignment_delays_ms must be a mapping')
        checked_delays={}
        for key,val in result.alignment_delays_ms.items():
            if not isinstance(key,str) or not key.strip():
                raise ValueError('alignment_delays_ms keys must be nonempty strings')
            if isinstance(val,bool) or not isinstance(val,(int,float)) or not math.isfinite(val) or abs(val)>10000:
                raise ValueError(f'invalid alignment delay for {key}')
            checked_delays[key]=float(val)
        result.alignment_delays_ms=checked_delays
        if not isinstance(result.hand_offsets_ms,dict):
            raise ValueError('hand_offsets_ms must be a mapping')
        checked_hand={}
        for key,val in result.hand_offsets_ms.items():
            if not isinstance(key,str) or not key.strip():
                raise ValueError('hand_offsets_ms keys must be nonempty strings')
            if isinstance(val,bool) or not isinstance(val,(int,float)) or not math.isfinite(val) or abs(val)>10000:
                raise ValueError(f'invalid hand host_us offset for {key}')
            checked_hand[key]=float(val)
        result.hand_offsets_ms=checked_hand
        for key,low,high in [('take_index',0,2**31-1),('queue_capacity',4,65536),
                             ('queue_bytes',4096,2**31),('row_group_rows',1,4096),('baseline_frames',0,16)]:
            value=getattr(result,key)
            if type(value) is not int or not low<=value<=high:raise ValueError(f'invalid {key}')
        if not math.isfinite(result.finish_timeout_s) or not 0<result.finish_timeout_s<=120:
            raise ValueError('finish_timeout_s must be within (0,120]')
        TimeCompensation(result.glove_compensation_ms)
        return result

    def as_dict(self):return asdict(self)

    def delay_ms_for(self,stream,device=None,*,default=None):
        if stream in self.alignment_delays_ms:
            return self.alignment_delays_ms[stream]
        owner=device or stream.split('/')[0]
        if owner in self.alignment_delays_ms:
            return self.alignment_delays_ms[owner]
        return self.alignment_delay_ms if default is None else float(default)

    def preflight(self):
        if not self.enabled:return
        import pyarrow
        import yaml
        if self.video:
            backend = self.resolved_backend()
            if backend=='ffmpeg':import av
            else:
                from ..media.mpp import probe
                probe(self.mpp_worker,self.mpp_bsp)
