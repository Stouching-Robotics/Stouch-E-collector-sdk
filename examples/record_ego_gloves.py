"""Record ego + gloves using the SDK; synchronized output is generated automatically.

Run from the collector directory:
    .venv/bin/python examples/record_ego_gloves.py --seconds 60 --output captures/demo
"""
import argparse
import signal
import threading

from collector.sdk import record

parser = argparse.ArgumentParser()
parser.add_argument('--profile',default='profiles/ego_gloves.json')
parser.add_argument('--seconds',type=float,default=60)
parser.add_argument('--output',required=True)
args = parser.parse_args()
cancel = threading.Event()
signal.signal(signal.SIGINT,lambda *_:cancel.set())
manifest = record(args.profile,args.output,duration_s=args.seconds,cancel=cancel)
print('recording:',manifest['status'])
sync = manifest.get('software_sync')
print('software sync:',sync['status'] if sync is not None else 'disabled by profile')
if sync is not None:
    print('synchronized frame table: sync/frames.jsonl')
raise SystemExit(0 if manifest['status']=='complete' else 1)
