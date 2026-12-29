"""Select one discovered logical UMI and call the existing SDK recording API."""
import argparse
import json
from collector.sdk import discover_devices,profile_from_devices,record

parser=argparse.ArgumentParser()
parser.add_argument('--umi',required=True,help='logical id printed by collector devices')
parser.add_argument('--name',help='recording alias; default umi1, independent of hardware identity')
parser.add_argument('--side',choices=['left','right'],help=argparse.SUPPRESS)  # Legacy, ignored.
parser.add_argument('--sync-mode',choices=['software','hardware'],required=True)
parser.add_argument('--source',help='external yctc logical id; omitted uses this UMI internal stereo')
parser.add_argument('--seconds',type=float,default=10)
parser.add_argument('--output',required=True)
args=parser.parse_args()
report=discover_devices()
if report['issues']:
    parser.error(json.dumps(report['issues'],ensure_ascii=False))
found={d['id']:d for d in report['devices']}
if args.umi not in found or found[args.umi]['type']!='umi':
    parser.error('selected UMI is not among the discovered devices')
if args.source and args.source not in found:
    parser.error('selected external source is not among the discovered devices')
profile=profile_from_devices([found[args.umi]],names={args.umi:args.name} if args.name else None,
                             source=found[args.source] if args.source else None,
                             sync_mode=args.sync_mode)
manifest=record(profile,args.output,duration_s=args.seconds)
print('recording:',manifest['status'])
umi_name=next(entry.name for entry in profile.devices if entry.type=='umi')
print('calibration files:',len(manifest.get('calibrations',{}).get(umi_name,[])))
print('software time association: disabled; provide a matching calibration/configuration through the SDK when needed')
raise SystemExit(0 if manifest['status']=='complete' else 1)
