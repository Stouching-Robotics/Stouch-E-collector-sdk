"""Stream reference output (default), raw output, or both using the common SDK."""
import argparse
import signal
import threading

from collector.core.profile import Profile
from collector.sdk import record,TimeCompensation


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile',required=True)
    parser.add_argument('--output',required=True,help='complete new episode path; must not exist')
    parser.add_argument('--output-format',choices=['reference','raw','both'])
    parser.add_argument('--raw-output')
    parser.add_argument('--reference-output')
    parser.add_argument('--diagnostics-output')
    parser.add_argument('--seconds',type=float,default=10)
    parser.add_argument('--backend',choices=['ffmpeg','mpp'])
    parser.add_argument('--hardware',choices=['auto','software','required'])
    parser.add_argument('--glove-compensation-ms',type=float)
    parser.add_argument('--buffer-mib',type=int)
    args=parser.parse_args()
    profile=Profile.load(args.profile)
    from collector.storage.config import ReferenceConfig
    storage=ReferenceConfig.parse(profile.storage).as_dict()
    for key,value in [('backend',args.backend),('hardware',args.hardware),
                      ('glove_compensation_ms',args.glove_compensation_ms)]:
        if value is not None:storage[key]=value
    if args.buffer_mib is not None:storage['queue_bytes']=args.buffer_mib*1024*1024
    adjustment=TimeCompensation(storage.get('glove_compensation_ms',100))
    cancelled=threading.Event()
    signal.signal(signal.SIGINT,lambda *_:cancelled.set())
    manifest=record(profile,args.output,duration_s=args.seconds,storage=storage,
                    compensation=adjustment,cancel=cancelled,output_format=args.output_format,
                    raw_output=args.raw_output,reference_output=args.reference_output,
                    diagnostics_output=args.diagnostics_output)
    print(manifest['status'],manifest.get('reference',{}).get('status'))
    return 0 if manifest['status']=='complete' else 1


if __name__=='__main__':raise SystemExit(main())
