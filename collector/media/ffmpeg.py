"""FFmpeg libavcodec/libavformat through PyAV; no capture code lives here."""
from dataclasses import dataclass
from fractions import Fraction
import io

TIME_BASE=Fraction(1,1_000_000_000)
# Use 1 MHz (microsecond) track timescale for encoded MP4 streams so FFmpeg 4.4's
# mov demuxer never overflows int64 bitrate math (file_size * 8 * timescale) on >1.15 GB files.
MUX_TIME_BASE=Fraction(1,1_000_000)
MUX_TIMESCALE=MUX_TIME_BASE.denominator


def _blank(width=192,height=128):
    import av
    frame=av.VideoFrame(width,height,'yuv420p')
    for plane in frame.planes:plane.update(bytes(plane.buffer_size))
    frame.pts=0;frame.time_base=TIME_BASE
    return frame


def _encoder_options(name):
    if name=='h264_amf':
        return {'rc':'cqp','qp_i':'28','qp_p':'28'}
    if name=='h264_nvenc':
        return {'rc':'vbr','cq':'28','b':'0'}
    if name=='h264_qsv':
        return {'global_quality':'28'}
    if name=='h264_vaapi':
        return {'qp':'28'}
    if name=='libx264':
        return {'preset':'ultrafast','tune':'zerolatency','crf':'28'}
    return {}


def select_encoder(width,height,hardware='auto',preferred=None):
    import av
    failures={}
    if preferred and preferred not in ('auto', 'software'):
        candidates=[preferred]
        if hardware=='auto' and preferred!='libx264':
            candidates.append('libx264')
    else:
        candidates=[] if (hardware=='software' or preferred=='software') else ['h264_nvenc','h264_qsv','h264_amf','h264_videotoolbox','h264_vaapi']
        if hardware!='required':candidates.append('libx264')
    for name in candidates:
        if name not in av.codecs_available:continue
        try:
            context=av.CodecContext.create(name,'w')
            context.width=width;context.height=height;context.pix_fmt='yuv420p'
            context.time_base=Fraction(1,30);context.max_b_frames=0;context.thread_count=1
            frame=_blank(width,height);frame.time_base=Fraction(1,30)
            packets=context.encode(frame)+context.encode(None)
            if not packets:raise RuntimeError('encoder produced no packet during active probe')
            return name,failures
        except Exception as exc:failures[name]=str(exc)[:240]
    raise RuntimeError(f'no working FFmpeg encoder for hardware={hardware}, preferred={preferred}: {failures}')


@dataclass(frozen=True)
class DecodedFrame:
    data: bytes
    width: int
    height: int
    pts_ns: int | None
    pixel_format: str='rgb24'


class FFmpegDecoder:
    def __init__(self,encoding='mjpeg',hardware='auto'):
        import av
        if encoding not in ('mjpeg','h264'):raise ValueError('decoder input must be mjpeg or h264')
        self.encoding,self.hardware=encoding,hardware
        self.context=None;self.selected='software';self.failures={}
        # Hardware is probed against the first actual compressed packet, not just
        # the list of codecs compiled into FFmpeg. Never hide a later data error.

    def decode_frames(self,payload,pts_ns=None):
        import av
        def packet():
            value=av.Packet(payload);value.pts=value.dts=pts_ns;value.time_base=TIME_BASE
            return value
        if self.context is None:
            # MJPEG decode is fast in software; probing CUDA/QSV on auto stalls multi-camera startup.
            if self.hardware=='software' or (self.encoding=='mjpeg' and self.hardware=='auto'):
                candidates=['software']
            else:
                candidates=['cuda','qsv','videotoolbox']
                if self.hardware!='required':candidates.append('software')
            for name in candidates:
                try:
                    kwargs={}
                    if name!='software':
                        from av.codec.hwaccel import HWAccel
                        kwargs['hwaccel']=HWAccel(name,allow_software_fallback=False)
                    context=av.CodecContext.create(self.encoding,'r',**kwargs)
                    context.thread_count=1
                    frames=context.decode(packet())
                    # Hardware H.264 may legitimately buffer one packet. Keep
                    # the selected context; failures after this are real errors.
                    self.context,self.selected=context,name
                    return frames
                except Exception as exc:self.failures[name]=str(exc)[:240]
            raise RuntimeError(f'no usable FFmpeg decoder: {self.failures}')
        return self.context.decode(packet())

    def warmup(self,width,height):
        """Probe hardware/software MJPEG decoder during prepare() instead of stalling on frame 0."""
        if self.context is not None or self.encoding!='mjpeg':
            return
        import av
        try:
            ctx=av.CodecContext.create('mjpeg','w')
            ctx.width=width;ctx.height=height;ctx.pix_fmt='yuvj422p';ctx.time_base=Fraction(1,30)
            frame=av.VideoFrame(width,height,'yuvj422p')
            for plane in frame.planes:plane.update(bytes(plane.buffer_size))
            frame.pts=0;frame.time_base=Fraction(1,30)
            probe_payload=b''.join(bytes(pkt) for pkt in ctx.encode(frame)+ctx.encode(None))
            if probe_payload:
                self.decode_frames(probe_payload,0)
        except Exception:
            # Keep lazy fallback on first real packet if synthetic probe is unsupported.
            self.context=None;self.selected='software';self.failures={}

    def decode(self,payload,pts_ns=None):
        return self._frames(self.decode_frames(payload,pts_ns))

    @staticmethod
    def _frames(frames):
        return [DecodedFrame(frame.to_ndarray(format='rgb24').tobytes(),frame.width,frame.height,
                round(frame.pts*frame.time_base*1e9) if frame.pts is not None else None) for frame in frames]

    def flush(self):
        return self._frames(self.context.decode(None)) if self.context is not None else []


def png_bytes(frame):
    import av
    import numpy as np
    image=av.VideoFrame.from_ndarray(np.frombuffer(frame.data,dtype=np.uint8).reshape(frame.height,frame.width,3),'rgb24')
    context=av.CodecContext.create('png','w');context.width=frame.width;context.height=frame.height
    context.pix_fmt='rgb24';context.time_base=Fraction(1,30)
    return b''.join(bytes(packet) for packet in context.encode(image)+context.encode(None))


def frame_png_bytes(frame):
    """Baseline export only; normal encoding never materializes an RGB array."""
    import av
    image=frame.reformat(format='rgb24')
    context=av.CodecContext.create('png','w')
    context.width=image.width;context.height=image.height
    context.pix_fmt='rgb24';context.time_base=Fraction(1,30)
    return b''.join(bytes(packet) for packet in context.encode(image)+context.encode(None))


def _extract_sei_nals(payload: bytes) -> bytes:
    """Extract Annex-B SEI NAL units (type 6) so re-encoded bridge frames keep original SEI."""
    out = bytearray()
    n = len(payload)
    pos = 0
    starts = []
    while pos < n:
        idx = payload.find(b'\x00\x00\x01', pos)
        if idx < 0:
            break
        start = idx - 1 if idx > 0 and payload[idx - 1] == 0 else idx
        starts.append((start, idx + 3))
        pos = idx + 3
    for i, (start, body) in enumerate(starts):
        end = starts[i + 1][0] if i + 1 < len(starts) else n
        if body < end and (payload[body] & 0x1F) == 6:
            out.extend(payload[start:end])
    return bytes(out)


class FFmpegVideoWriter:
    """Incremental fMP4 mux/coding. One input image is never rate-converted."""
    def __init__(self,path,encoding,width,height,fps=30,hardware='auto',baseline=None,baseline_frames=0,encoder_path='auto'):
        import av
        if encoding not in ('h264','mjpeg','rgb24'):raise ValueError('unsupported video input')
        self.path,self.encoding,self.width,self.height=path,encoding,width,height
        self.fps,self.hardware=fps,hardware
        self._mp4_options={
            'movflags':'frag_keyframe+empty_moov+default_base_moof',
            'flush_packets':'1',
            'video_track_timescale':str(MUX_TIMESCALE),
        }
        self.container=av.open(str(path),'w',format='mp4',options=self._mp4_options)
        self.stream=None;self.decoder=None;self.frames_in=self.packets_out=0;self.last_pts=None;self._last_enc_pts=None
        self.encoder='copy' if encoding=='h264' else None;self.failures={}
        self._prime_decoder=None;self._bridge_encoder=None;self._bridging=False
        self._primed_frames=0;self._bridged_frames=0
        self.baseline,self.baseline_frames=baseline,baseline_frames
        self._baseline_pending=[]
        if encoding!='h264':
            pref=None if encoder_path in (None,'','auto') else encoder_path
            eff_hw='software' if pref in ('libx264','software') else hardware
            self.encoder,self.failures=select_encoder(width,height,eff_hw,preferred=pref)
            self.stream=self.container.add_stream(self.encoder,rate=Fraction(str(fps)))
            self.stream.width=width;self.stream.height=height;self.stream.pix_fmt='yuv420p'
            self.stream.time_base=MUX_TIME_BASE
            self.stream.codec_context.time_base=MUX_TIME_BASE
            self.stream.codec_context.max_b_frames=0;self.stream.codec_context.gop_size=max(1,round(fps))
            self.stream.codec_context.thread_count=1
            opts=_encoder_options(self.encoder)
            if opts:self.stream.options=opts
            try:self.stream.codec_context.open()
            except Exception as exc:
                if hardware!='auto' or self.encoder=='libx264':raise
                # Probe success is not a reservation. Other concurrent streams
                # can exhaust hardware sessions before the real context opens.
                self.failures[self.encoder]='actual encoder open: '+str(exc)[:240]
                self.container.close()
                self.container=av.open(str(path),'w',format='mp4',options=self._mp4_options)
                self.encoder='libx264'
                self.stream=self.container.add_stream(self.encoder,rate=Fraction(str(fps)))
                self.stream.width=width;self.stream.height=height;self.stream.pix_fmt='yuv420p'
                self.stream.time_base=MUX_TIME_BASE
                self.stream.codec_context.time_base=MUX_TIME_BASE
                self.stream.codec_context.max_b_frames=0
                self.stream.codec_context.gop_size=max(1,round(fps))
                self.stream.codec_context.thread_count=1
                self.stream.options=_encoder_options('libx264')
                self.stream.codec_context.open()
            if encoding=='mjpeg':
                decoder_hw='software' if hardware!='required' else hardware
                self.decoder=FFmpegDecoder('mjpeg',decoder_hw)
                self.decoder.warmup(width,height)

    def prime(self,payload):
        """Prime H.264 decoder state with pre-window frames without writing them to MP4."""
        if self.encoding!='h264':
            return
        import av
        if self._prime_decoder is None:
            self._prime_decoder=av.CodecContext.create('h264','r')
            self._prime_decoder.thread_count=1
        try:
            self._prime_decoder.decode(av.Packet(payload))
        except Exception:
            pass
        self._primed_frames+=1

    def _next_mux_pts(self,pts_ns):
        pts_us=round(pts_ns/1000)
        if self._last_enc_pts is not None and pts_us<=self._last_enc_pts:
            pts_us=self._last_enc_pts+1
        self._last_enc_pts=pts_us
        return pts_us

    def _encode_bridge(self,payload,pts_us,force_idr=False):
        import av
        if self._prime_decoder is None:
            raise ValueError('non-keyframe H.264 start requires pre-window priming frames')
        frames=self._prime_decoder.decode(av.Packet(payload))
        if len(frames)!=1:
            raise ValueError(f'H.264 window bridge expected 1 decoded frame, got {len(frames)}')
        if self._bridge_encoder is None:
            enc=av.CodecContext.create('libx264','w')
            enc.width=self.width;enc.height=self.height;enc.pix_fmt='yuv420p'
            enc.time_base=MUX_TIME_BASE;enc.framerate=Fraction(max(1,round(self.fps)),1)
            enc.max_b_frames=0
            enc.gop_size=max(1,round(self.fps));enc.thread_count=1
            enc.options={'preset':'ultrafast','tune':'zerolatency',
                         'x264-params':'repeat-headers=1:annexb=1'}
            enc.open()
            self._bridge_encoder=enc
        picture=frames[0].reformat(width=self.width,height=self.height,format='yuv420p')
        picture.pts=pts_us;picture.time_base=MUX_TIME_BASE
        picture.pict_type=1 if force_idr else 0  # AV_PICTURE_TYPE_I=1, NONE=0
        encoded=b''.join(bytes(pkt) for pkt in self._bridge_encoder.encode(picture))
        if not encoded:
            raise ValueError('H.264 window bridge encoder produced no packet')
        sei=_extract_sei_nals(payload)
        self._bridged_frames+=1
        return sei+encoded

    def write(self,payload,pts_ns,duration_ns=None):
        import av
        if self.last_pts is not None and pts_ns<=self.last_pts:
            raise ValueError('non-increasing media PTS; raw device timestamps must not be silently rewritten')
        self.last_pts=pts_ns
        if self.encoding=='h264':
            from ..devices.ego_yctc.sei import has_idr
            pts_us=self._next_mux_pts(pts_ns)
            is_idr=has_idr(payload)
            if self.stream is None and not is_idr:
                self._bridging=True
                payload=self._encode_bridge(payload,pts_us,force_idr=True)
                is_idr=True
            elif self._bridging:
                if is_idr:
                    self._bridging=False
                    self._prime_decoder=None
                    self._bridge_encoder=None
                else:
                    payload=self._encode_bridge(payload,pts_us,force_idr=False)
            elif self._prime_decoder is not None:
                self._prime_decoder=None
            if self.stream is None:
                with av.open(io.BytesIO(payload),format='h264') as template:
                    context=template.streams.video[0].codec_context
                    if not context.width:
                        raise ValueError('first H.264 access unit has no usable SPS/PPS')
                    if (context.width,context.height)!=(self.width,self.height):
                        raise ValueError('H.264 SPS dimensions disagree with capture readback')
                    self.stream=(self.container.add_stream_from_template(template.streams.video[0])
                        if hasattr(self.container,'add_stream_from_template') else
                        self.container.add_stream(template=template.streams.video[0]))
                    self.stream.time_base=MUX_TIME_BASE
            packet=av.Packet(payload);packet.stream=self.stream
            packet.is_keyframe=is_idr
            packet.pts=packet.dts=pts_us;packet.time_base=MUX_TIME_BASE
            if duration_ns is not None:
                packet.duration=max(1,round(duration_ns/1000))
            self.container.mux(packet);self.packets_out+=1
        else:
            if self.encoding=='rgb24':
                import numpy as np
                decoded=[av.VideoFrame.from_ndarray(np.frombuffer(payload,dtype=np.uint8).reshape(self.height,self.width,3),'rgb24')]
            else:decoded=self.decoder.decode_frames(payload,pts_ns)
            if len(decoded)!=1:raise ValueError('MJPEG packet did not decode to exactly one image')
            frame=decoded[0]
            if (frame.width,frame.height)!=(self.width,self.height):raise ValueError('decoded resolution changed')
            if self.baseline and self.frames_in<self.baseline_frames:
                # Defer CPU PNG encoding past the initial 2s startup burst so frame 0..4 don't stall.
                self._baseline_pending.append((self.frames_in,frame.reformat(format='rgb24')))
            elif self._baseline_pending and self.frames_in>=60:
                self._flush_one_baseline()
            picture=frame.reformat(format='yuv420p')
            # MJPEG decoded frames carry AV_PICTURE_TYPE_I (1); clear to NONE (0)
            # so H.264 encoders respect gop_size and emit P-frames instead of all-Intra.
            picture.pict_type=0
            pts_us=self._next_mux_pts(pts_ns)
            picture.pts=pts_us;picture.time_base=MUX_TIME_BASE
            for packet in self.stream.encode(picture):self.container.mux(packet);self.packets_out+=1
        self.frames_in+=1

    def _flush_one_baseline(self):
        if not self._baseline_pending or not self.baseline:
            return
        from pathlib import Path
        idx,rgb_frame=self._baseline_pending.pop(0)
        root=Path(self.baseline);root.mkdir(parents=True,exist_ok=True)
        (root/f'frame-{idx:02d}.png').write_bytes(frame_png_bytes(rgb_frame))

    def close(self):
        if self.stream is not None and self.encoding!='h264':
            for packet in self.stream.encode(None):self.container.mux(packet);self.packets_out+=1
        while self._baseline_pending:
            self._flush_one_baseline()
        self.container.close()
        if self.frames_in!=self.packets_out or not self.frames_in:
            raise ValueError(f'video input/output count differs: {self.frames_in}/{self.packets_out}')
        return self.report()

    def report(self):
        result={'backend':'ffmpeg','input':self.encoding,'encoder':self.encoder,
                'decoder':self.decoder.selected if self.decoder else None,
                'decoder_failures':self.decoder.failures if self.decoder else {},
                'hardware_failures':self.failures,'frames_in':self.frames_in,'packets_out':self.packets_out,
                'streaming':True,'container':'fragmented_mp4','faststart':False}
        if self._primed_frames or self._bridged_frames:
            result['primed_frames']=self._primed_frames
            result['bridged_frames']=self._bridged_frames
        return result
