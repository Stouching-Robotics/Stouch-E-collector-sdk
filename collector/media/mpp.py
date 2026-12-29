"""RV1126B BSP selection and the existing board's bounded RVF1 MPP worker."""
import json
import hashlib
import os
from pathlib import Path
import platform
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[2]/'vendor/rockchip'
if not (ROOT/'bsp/rv1126b-aarch64/bsp.json').is_file():
    _alt=Path(__file__).resolve().parent/'_vendor/rockchip'
    if (_alt/'bsp/rv1126b-aarch64/bsp.json').is_file():ROOT=_alt


def environment(bsp=None,env=None):
    if platform.system()!='Linux' or platform.machine().lower() not in ('aarch64','arm64'):
        raise RuntimeError('MPP requires Linux aarch64 and a matching RV1126B BSP; no software fallback')
    root=Path(bsp) if bsp else ROOT/'bsp/rv1126b-aarch64'
    metadata=json.loads((root/'bsp.json').read_text())
    for name,digest in metadata['sha256'].items():
        if hashlib.sha256((root/name).read_bytes()).hexdigest()!=digest:
            raise RuntimeError(f'MPP BSP dependency integrity check failed: {name}')
    compatible=Path('/proc/device-tree/compatible')
    actual=compatible.read_bytes().replace(b'\0',b' ').decode(errors='replace') if compatible.exists() else ''
    if not any(value in actual for value in metadata['compatible']):
        raise RuntimeError(f'MPP BSP does not match this board: {actual!r}')
    result=dict(os.environ if env is None else env)
    result['LD_LIBRARY_PATH']=str(root/'lib')+os.pathsep+result.get('LD_LIBRARY_PATH','')
    result['GST_PLUGIN_PATH']=str(root/'gstreamer')+os.pathsep+result.get('GST_PLUGIN_PATH','')
    stamp=hashlib.sha256(json.dumps(metadata['sha256'],sort_keys=True).encode()).hexdigest()[:12]
    result['GST_REGISTRY']=str(Path(tempfile.gettempdir())/f'collector-mpp-{os.getuid()}-{stamp}.bin')
    return root,result


_PROBE_CACHE={}


def probe(worker=None,bsp=None,env=None):
    cache_key=(str(worker) if worker else None,str(bsp) if bsp else None) if env is None else None
    if cache_key is not None and cache_key in _PROBE_CACHE:
        executable,cached_env,info=_PROBE_CACHE[cache_key]
        return executable,dict(cached_env),dict(info)
    root,env=environment(bsp,env)
    executable=Path(worker) if worker else ROOT/'bin/aarch64/collector-mpp-worker'
    if not executable.is_file():raise RuntimeError('build the MPP worker with vendor/rockchip/build_worker.sh')
    result=subprocess.run([str(executable),'--probe'],capture_output=True,text=True,env=env,timeout=10)
    if result.returncode:raise RuntimeError('MPP runtime probe failed: '+result.stderr[-1500:])
    lines=[line.strip() for line in result.stdout.splitlines() if line.strip().startswith('{')]
    if not lines:raise RuntimeError('MPP runtime probe returned no JSON output: '+result.stdout[-500:])
    factories=json.loads(lines[-1])
    required=('appsrc','appsink','jpegparse','h264parse','mp4mux','mppjpegdec','mppvideodec','mpph264enc')
    missing=[name for name in required if not factories.get(name)]
    if missing:raise RuntimeError(f'MPP runtime is missing required elements: {missing}')
    info={'bsp':str(root),'factories':factories,'hardware_execution_verified':False}
    if cache_key is not None:
        _PROBE_CACHE[cache_key]=(executable,dict(env),dict(info))
    return executable,env,info


def worker_command(output,encoding,width,height,fps,*,worker=None,bsp=None,env=None,decode=False):
    if round(fps)!=fps:raise ValueError('this MPP BSP requires an integer nominal frame rate')
    executable,env,_=probe(worker,bsp,env)
    if encoding=='h264':args=['h264parse','mppvideodec' if decode else 'passthrough','','raw' if decode else 'passthrough']
    elif encoding=='mjpeg':args=['jpegparse','mppjpegdec','','raw' if decode else 'mpph264enc']
    elif encoding=='rgb24' and not decode:args=['raw','passthrough','','mpph264enc']
    else:raise ValueError('MPP input must be h264/mjpeg for decode, rgb24/mjpeg/h264 for MP4')
    return [str(executable),str(output),str(width),str(height),str(round(fps)),*args],env


class MPPDecoder:
    """Decode an iterable of (payload, PTS ns, duration ns) using the board worker."""
    def __init__(self,encoding,width,height,fps=30,*,worker=None,bsp=None,timeout_s=30):
        self.args,self.env=worker_command('-',encoding,width,height,fps,worker=worker,bsp=bsp,decode=True)
        self.width,self.height,self.timeout=width,height,timeout_s

    def decode(self,packets,*,idle_timeout=False):
        from collections import deque
        import threading
        from .worker import HEADER,MAGIC,read_exact
        from .ffmpeg import DecodedFrame
        process=subprocess.Popen(self.args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                 stderr=subprocess.PIPE,env=self.env)
        errors=[];tail=deque(maxlen=16)
        def write():
            try:
                for payload,pts,duration in packets:
                    process.stdin.write(HEADER.pack(MAGIC,len(payload),pts,duration,self.width,self.height))
                    process.stdin.write(payload)
                process.stdin.close()
            except Exception as exc:errors.append(str(exc))
        def log():
            for line in iter(process.stderr.readline,b''):tail.append(line.decode(errors='replace'))
        sender=threading.Thread(target=write,daemon=True);logger=threading.Thread(target=log,daemon=True)
        sender.start();logger.start()
        watchdog_lock=threading.Lock()
        watchdog=[None]
        def arm_watchdog():
            with watchdog_lock:
                if watchdog[0] is not None:watchdog[0].cancel()
                timer=threading.Timer(self.timeout,lambda:process.kill() if process.poll() is None else None)
                timer.daemon=True;timer.start();watchdog[0]=timer
        arm_watchdog()
        try:
            while head:=read_exact(process.stdout,HEADER.size,True):
                if idle_timeout:arm_watchdog()
                magic,size,pts,duration,width,height=HEADER.unpack(head)
                if magic!=MAGIC or (width,height)!=(self.width,self.height) or size!=width*height*3:
                    raise RuntimeError('MPP returned unexpected RGB dimensions/stride')
                yield DecodedFrame(read_exact(process.stdout,size),width,height,pts)
            code=process.wait(timeout=self.timeout)
            sender.join(2);logger.join(2)
            if code or errors:raise RuntimeError(f'MPP decode failed ({code}): {errors}; '+''.join(tail))
        finally:
            with watchdog_lock:
                if watchdog[0] is not None:watchdog[0].cancel()
            if process.poll() is None:process.kill();process.wait()
            sender.join(2);logger.join(2)
            for handle in (process.stdin,process.stdout,process.stderr):
                if not handle.closed:handle.close()


def create_encoder(path,width,height,fps=30,*,worker=None,bsp=None):
    from .process import VideoProcess
    return VideoProcess(path,'rgb24',width,height,fps,backend='mpp',hardware='required',
                        mpp_worker=worker,mpp_bsp=bsp)
