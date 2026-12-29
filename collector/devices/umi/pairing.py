"""UMI hardware trigger association audit; driver deltas are transport checks."""
from pathlib import Path
import statistics

from ...core.recorder import load_index
from ...core.sync import TriggerCounter


def inspect_stereo(root,source_stream,stereo_stream):
    """Check SEI pulse counters; never infer association from saved frame index."""
    source=load_index(root,source_stream)
    rows=load_index(root,stereo_stream)
    triggers=[row['trigger_id'] for row in rows]
    valid=[p for p in triggers if p is not None]
    errors=[]
    if not source or not rows:
        errors.append(f'{stereo_stream}: missing source or follower stereo frames')
    if len(valid)!=len(rows) or any(row['meta'].get('left_trigger')!=row['meta'].get('right_trigger') for row in rows):
        errors.append(f'{stereo_stream}: missing or mismatched SEI trigger counters')
    if len(set(valid))!=len(valid) or any(b<=a for a,b in zip(valid,valid[1:])):
        errors.append(f'{stereo_stream}: duplicate or reversed SEI trigger counters')
    wanted=[row['trigger_id'] for row in source if row['trigger_id'] is not None]
    known=set(valid)
    paired=sum(p in known for p in wanted)
    startup=[p for p in wanted if valid and p<valid[0]]
    missing=[p for p in wanted if (not valid or p>=valid[0]) and p not in known]
    if missing:
        errors.append(f'{stereo_stream}: {len(missing)} source triggers missing stereo after startup')
    if not paired:
        errors.append(f'{stereo_stream}: no common SEI trigger with source')
    return {'passed':not errors,'errors':errors,'pairing_method':'trigger_id',
            'source_frames':len(source),'stereo_frames':len(rows),'paired_frames':paired,
            'startup_source_without_stereo':startup,'missing_after_startup':missing,
            'first_stereo_trigger':valid[0] if valid else None,
            'rule':'external cameras armed before common source; use actual SEI GPIO pulse ordinal'}


from ..decxin.pairing import inspect_hardware  # Shared native DECXIN audit, legacy import retained.
