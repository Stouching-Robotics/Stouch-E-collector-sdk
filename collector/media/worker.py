"""Isolated video encoder worker. RVF1 carries complete images and explicit media PTS."""
import argparse
import json
import struct
import sys

HEADER=struct.Struct('<IIQQII')
MAGIC=0x52564631
MAGIC_PRIME=0x52564632


def read_exact(handle,size,allow_eof=False):
    result=bytearray()
    while len(result)<size:
        part=handle.read(size-len(result))
        if not part:
            if allow_eof and not result:return None
            raise EOFError('truncated RVF1 record')
        result.extend(part)
    return bytes(result)


def _create_writer(config):
    from .ffmpeg import FFmpegVideoWriter
    encoding=config.get('encoding')
    hardware=config.get('hardware','auto')
    encoder_path=(config.get('encoder_path') or 'auto').strip().lower()
    base_cfg={k:v for k,v in config.items() if k!='encoder_path'}

    # H.264 streams always use copy muxing via FFmpegVideoWriter.
    if encoding=='h264':
        return FFmpegVideoWriter(**base_cfg)

    # Explicit CPU software selection bypasses all hardware adapters.
    if hardware=='software' or encoder_path in ('libx264','software'):
        return FFmpegVideoWriter(**{**base_cfg,'hardware':'software','encoder_path':'libx264'})

    # Explicit system-FFmpeg hardware paths (rkmpp / v4l2m2m), board-agnostic.
    if encoder_path in ('rkmpp','v4l2m2m') and encoding=='mjpeg':
        from .hw_pipe import SysFfmpegVideoWriter
        return SysFfmpegVideoWriter(**base_cfg,hw_backend=encoder_path)

    # Explicit PyAV encoder selection (h264_nvenc, h264_qsv, h264_amf, h264_vaapi, h264_videotoolbox).
    if encoder_path.startswith('h264_'):
        return FFmpegVideoWriter(**{**base_cfg,'hardware':'required','encoder_path':encoder_path})

    # Explicit board Cedar selection or auto board adapter hook (H618 Cedar, etc.).
    if encoder_path in ('auto','cedar'):
        from ..platforms.board import current_board
        board=current_board()
        if board is not None:
            writer=board.create_video_writer(**base_cfg)
            if writer is not None:
                return writer
        if encoder_path=='cedar':
            raise RuntimeError('Allwinner Cedar hardware encoder is unavailable on this host')

    # Auto mode: prefer universal Linux system-FFmpeg hardware (rkmpp -> v4l2m2m) for MJPEG.
    if encoder_path=='auto' and encoding=='mjpeg':
        from .hw_pipe import SysFfmpegVideoWriter, probe_sys_ffmpeg_encoders
        probed=probe_sys_ffmpeg_encoders()
        for hw_id in ('rkmpp','v4l2m2m'):
            if (probed.get(hw_id) or {}).get('available'):
                try:
                    return SysFfmpegVideoWriter(**base_cfg,hw_backend=hw_id)
                except Exception as exc:
                    if hardware=='required':
                        raise
                    print(f'[media] {hw_id} writer init failed, falling back to PyAV: {exc}',
                          file=sys.stderr,flush=True)

    return FFmpegVideoWriter(**{**base_cfg,'encoder_path':encoder_path})


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--config',required=True)
    config=json.loads(parser.parse_args().config)
    writer=_create_writer(config)
    print(json.dumps({**writer.report(),'ready':True}),flush=True)
    while True:
        head=read_exact(sys.stdin.buffer,HEADER.size,True)
        if head is None:break
        magic,size,pts,duration,width,height=HEADER.unpack(head)
        if magic not in (MAGIC,MAGIC_PRIME) or not 0<size<=32*1024*1024 or (width,height)!=(writer.width,writer.height):
            raise ValueError('invalid RVF1 frame')
        payload=read_exact(sys.stdin.buffer,size)
        if magic==MAGIC_PRIME:
            writer.prime(payload)
            continue
        writer.write(payload,pts,duration)
        if writer.frames_in==1 or writer.frames_in%30==0:
            print(json.dumps(writer.report()),flush=True)
    print(json.dumps({**writer.close(),'closed':True}),flush=True)


if __name__=='__main__':
    try:main()
    except Exception as exc:
        print(f'{type(exc).__name__}: {exc}',file=sys.stderr,flush=True)
        raise SystemExit(1)
