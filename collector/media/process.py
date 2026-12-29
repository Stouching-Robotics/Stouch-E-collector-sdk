"""Bounded IPC to one isolated video worker; no shell, pipe or stderr deadlock."""
from collections import deque
from io import BufferedReader
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

from ..core.pipe_io import PipeWriter

from .worker import HEADER,MAGIC,MAGIC_PRIME


class VideoProcess:
    def __init__(self,path,encoding,width,height,fps,*,backend='ffmpeg',hardware='auto',
                 encoder_path='auto',mpp_worker=None,mpp_bsp=None,baseline=None,baseline_frames=0,
                 write_timeout_s=5,log_path=None):
        enc_choice=(encoder_path or 'auto').strip().lower()
        if enc_choice=='mpp':
            backend='mpp'
        elif enc_choice in ('libx264','software'):
            backend='ffmpeg'
            hardware='software'
        elif enc_choice!='auto':
            backend='ffmpeg'
        if backend=='auto':
            from ..platforms.board import current_board
            board=current_board()
            backend=board.storage_defaults().codec_backend if board is not None else 'ffmpeg'
        self.path=Path(path);self.width,self.height=width,height
        self.backend,self.encoding=backend,encoding
        self.selection={}
        self.write_timeout_s=write_timeout_s
        self.submitted=0;self.result={};self.tail=deque(maxlen=24);self.finished=False
        self._ready=threading.Event();self.started_at=time.monotonic();self.startup_ms=None
        self.total_write_ms=self.max_write_ms=0.0
        self.path.parent.mkdir(parents=True,exist_ok=True)
        env=os.environ.copy()
        package=str(Path(__file__).resolve().parents[2])
        env['PYTHONPATH']=package+os.pathsep+env.get('PYTHONPATH','')
        if backend=='ffmpeg':
            config={'path':str(self.path),'encoding':encoding,'width':width,'height':height,
                    'fps':fps,'hardware':hardware,'encoder_path':enc_choice,
                    'baseline':str(baseline) if baseline else None,
                    'baseline_frames':baseline_frames}
            args=[sys.executable,'-m','collector.media.worker','--config',json.dumps(config)]
        elif backend=='mpp':
            from .mpp import worker_command
            args,env=worker_command(self.path,encoding,width,height,fps,worker=mpp_worker,bsp=mpp_bsp,env=env)
            self.selection={'backend':'mpp','input':encoding,'decoder':args[6],
                'encoder':args[8],'hardware_used':encoding!='h264',
                'container':'fragmented_mp4','faststart':False}
        else:raise ValueError('unknown media backend')
        popen_extra={'creationflags':subprocess.CREATE_NEW_PROCESS_GROUP} if os.name=='nt' else {'start_new_session':True}
        self.process=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                      stderr=subprocess.PIPE,bufsize=0,env=env,**popen_extra)
        if log_path is not None:
            Path(log_path).parent.mkdir(parents=True,exist_ok=True)
        self.log=Path(log_path).open('xb') if log_path is not None else None
        self.readers=[threading.Thread(target=self._read,args=(self.process.stdout,False),daemon=True),
                      threading.Thread(target=self._read,args=(self.process.stderr,True),daemon=True)]
        for reader in self.readers:reader.start()
        self._input = PipeWriter(self.process, "video worker", self.write_timeout_s)

    def _read(self,handle,is_error):
        # Popen leaves stdin unbuffered for frame IPC. Buffer only the log readers.
        handle = BufferedReader(handle, buffer_size=64 * 1024)
        try:
            while line:=handle.readline():
                if is_error:
                    if self.log is not None:
                        self.log.write(line)
                    self.tail.append(line.decode(errors='replace').strip())
                    # Native worker reports actual delivered AU count at EOS.
                    if line.startswith(b'COLLECTOR_RESULT '):
                        self.result=json.loads(line[len(b'COLLECTOR_RESULT '):])
                else:
                    try:
                        self.result=json.loads(line)
                        if self.result.get('ready'):self._ready.set()
                    except ValueError:pass
        finally:handle.close()

    def check(self):
        code=self.process.poll()
        if code is not None and not self.finished:
            raise RuntimeError(f'{self.backend} worker exited early ({code}): '+ '; '.join(self.tail))

    def wait_ready(self,timeout=30):
        if self.backend=='mpp':
            self.check()  # BSP probe already ran; legacy native binary has no READY handshake.
            return
        deadline=time.monotonic()+timeout
        while not self._ready.wait(.05):
            self.check()
            if time.monotonic()>=deadline:
                self.abort()
                raise TimeoutError('encoder preparation timed out before capture')
        self.startup_ms=(time.monotonic()-self.started_at)*1000

    def _send(self,data):
        self._input.write_all(data, self.check)

    def prime(self,payload):
        if self.backend=='mpp':
            return
        self._send(HEADER.pack(MAGIC_PRIME,len(payload),0,0,self.width,self.height))
        self._send(payload)

    def write(self,payload,pts_ns,duration_ns):
        began=time.monotonic()
        self._send(HEADER.pack(MAGIC,len(payload),pts_ns,duration_ns,self.width,self.height))
        self._send(payload);self.submitted+=1
        elapsed=(time.monotonic()-began)*1000
        self.total_write_ms+=elapsed;self.max_write_ms=max(self.max_write_ms,elapsed)

    def end_input(self):
        if not self.finished:
            self.finished=True
            self._input.close()

    def wait(self,timeout=30):
        try:code=self.process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            self.abort();raise TimeoutError('video worker did not drain before deadline') from None
        for reader in self.readers:reader.join(2)
        if self.log is not None:
            self.log.close()
        if code!=0:raise RuntimeError(f'{self.backend} worker failed ({code}): '+ '; '.join(self.tail))
        if self.result.get('frames_in')!=self.submitted or self.result.get('packets_out')!=self.submitted:
            raise RuntimeError(f'video count mismatch: submitted={self.submitted}, worker={self.result}')
        return {**self.selection,**self.result,'submitted':self.submitted,'file':self.path.name,
                'startup_ms':self.startup_ms,'ready_handshake':self.backend=='ffmpeg',
                'mean_send_ms':self.total_write_ms/max(1,self.submitted),'max_send_ms':self.max_write_ms}

    def abort(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:self.process.wait(2)
            except subprocess.TimeoutExpired:self.process.kill();self.process.wait()
        try:self._input.close()
        except (OSError,ValueError):pass
        for reader in self.readers:reader.join(2)
        if self.log is not None and not self.log.closed:
            self.log.close()
