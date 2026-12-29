"""Read optical state IDs; distinguish screen labels from estimated pair times."""
import argparse
import json
from bisect import bisect_left, bisect_right
from pathlib import Path
import statistics

import av
import cv2
import numpy as np
from collector.sdk import Episode

DETECTOR = cv2.aruco.ArucoDetector(
    cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_1000))


def images(ep, stream):
    if ep.manifest['streams'][stream]['encoding'] != 'h264':
        for index, packet in enumerate(ep.packets(stream)):
            yield index, packet, cv2.imdecode(np.frombuffer(packet.payload, np.uint8), 1)
        return
    decoder = av.CodecContext.create('h264', 'r')
    owners = {}
    for index, packet in enumerate(ep.packets(stream)):
        owners[index] = packet
        encoded = av.Packet(packet.payload)
        encoded.pts = index  # Identify the owning packet even if a codec reorders output.
        for frame in decoder.decode(encoded):
            yield frame.pts, owners.pop(frame.pts), frame.to_ndarray(format='bgr24')
    for frame in decoder.decode(None):
        yield frame.pts, owners.pop(frame.pts), frame.to_ndarray(format='bgr24')


def stats_ms(values):
    absolute = sorted(abs(x) for x in values)
    return {'count': len(values), 'min_signed_ms': min(values),
            'median_signed_ms': statistics.median(values), 'max_signed_ms': max(values),
            'abs_p95_ms': absolute[int(.95*(len(absolute)-1))],
            'max_abs_ms': absolute[-1]}


def audit(ep, decoded, rgb_stream):
    method=ep.manifest['software_sync'].get('pairing_methods',{}).get(rgb_stream,'nearest_estimated_timestamp')
    left = {r['index']: r for r in decoded.get('ego/stereo:left', [])}
    right = {r['index']: r for r in decoded.get('ego/stereo:right', [])}
    rgb = {r['index']: r for r in decoded.get(rgb_stream+':rgb', [])}
    timeline_path = ep.manifest['software_sync']['timelines'][rgb_stream]
    timeline = list(map(json.loads, (ep.path/timeline_path).read_text().splitlines()))
    by_trigger={r['trigger_id']:r for r in timeline}
    timed_timeline = [r for r in timeline if r['sync_ns'] is not None]
    frame_path = ep.manifest['software_sync']['frames_path']
    label_deltas, pair_deltas, details, mismatches = [], [], [], []
    for pair in map(json.loads, (ep.path/frame_path).read_text().splitlines()):
        chosen = pair['samples'][rgb_stream]
        if chosen is None:
            continue
        nearest = (by_trigger[pair['trigger_id']] if method=='trigger_id' else
                   min(timed_timeline,key=lambda r:abs(r['sync_ns']-pair['sync_ns'])))
        if chosen['index'] != nearest['index']:
            mismatches.append({'ego_index': pair['camera_index'],
                               'chosen_index': chosen['index'], 'nearest_index': nearest['index']})
        if chosen['delta_ns'] is not None:pair_deltas.append(chosen['delta_ns']/1e6)
        if pair['camera_index'] not in left or chosen['index'] not in rgb:
            continue
        a, b = left[pair['camera_index']], rgb[chosen['index']]
        delta = (b['label_tick_monotonic_ns']-a['label_tick_monotonic_ns'])/1e6
        label_deltas.append(delta)
        details.append({'ego_index': a['index'], 'rgb_index': b['index'],
                        'ego_display_seq': a['seq'], 'rgb_display_seq': b['seq'],
                        'screen_label_delta_ms': delta,
                        'estimated_pair_delta_ms':chosen['delta_ns']/1e6 if chosen['delta_ns'] is not None else None})
    # Ordering of observed optical states constrains a relative clock offset.
    # It does not use label tick times or assume every paint reaches the monitor.
    observed = list(rgb.values())
    seqs = [r['seq'] for r in observed]
    lower, upper = [], []
    for a in left.values():
        if a['sync_ns'] is None:
            continue
        before = bisect_left(seqs, a['seq'])-1
        after = bisect_right(seqs, a['seq'])
        if before >= 0:
            upper.append((a['sync_ns']-observed[before]['driver_ts_ns'])/1e6)
        if after < len(observed):
            lower.append((a['sync_ns']-observed[after]['driver_ts_ns'])/1e6)
    return {'estimated_pairing_delta_ms': stats_ms(pair_deltas),
            'screen_label_difference_ms': stats_ms(label_deltas),
            'association_method':method,
            'global_nearest_mismatches':mismatches if method!='trigger_id' else None,
            'trigger_identity_mismatches':mismatches if method=='trigger_id' else None,
            'optical_equal_state_pairs':sum(r['ego_display_seq']==r['rgb_display_seq'] for r in details),
            'optical_decoded_pairs':len(details),
            'stereo_equal_codes': sum(left[k]['seq'] == right[k]['seq'] for k in left.keys() & right.keys()),
            'stereo_decoded_pairs': len(left.keys() & right.keys()),
            'optical_order_relative_offset_interval_ms': [max(lower), min(upper)] if lower and upper else None,
            'physical_exposure_error_ms': None,
            'physical_exposure_validation': 'unmeasured: label ticks are not monitor presentation timestamps; source absolute latency is reused',
            'worst_label_pair': max(details, key=lambda r: abs(r['screen_label_delta_ms'])),
            'pairs_detail': details}


def analyze(episode, clock_log, output, max_frames=None):
    ep = Episode(episode)
    clock = list(map(json.loads, Path(clock_log).read_text().splitlines()))
    by_id = {}
    for row in clock:
        by_id.setdefault(row['marker_id'], []).append(row)
    decoded, counts = {}, {}
    rgb_streams=[s for s in ep.manifest['streams'] if s.endswith('/rgb')]
    for stream in ('ego/stereo', *rgb_streams):
        for index, packet, picture in images(ep, stream):
            if max_frames is not None and index>=max_frames:break
            views = {'left': picture[:, :picture.shape[1]//2], 'right': picture[:, picture.shape[1]//2:]} if stream == 'ego/stereo' else {'rgb': picture}
            for view, image in views.items():
                key = stream+':'+view
                counts[key] = counts.get(key, 0)+1
                _, ids, _ = DETECTOR.detectMarkers(image)
                if ids is None or len(ids) != 1:
                    continue
                candidates = by_id.get(int(ids[0]), [])
                if not candidates:
                    continue
                shown = min(candidates, key=lambda r: abs(r['monotonic_ns']-packet.host_ns))
                if abs(shown['monotonic_ns']-packet.host_ns) > 2e9:
                    continue
                decoded.setdefault(key, []).append({
                    'index': index, 'seq': shown['seq'], 'sync_ns': packet.sync_ns,
                    'host_ns': packet.host_ns, 'driver_ts_ns': packet.meta['driver_ts_ns'],
                    'label_tick_monotonic_ns': shown['monotonic_ns'], 'label_wall_ms': shown['wall_ms']})
    result = {'schema': 'screen-clock-audit/3', 'episode': str(episode),
              'physical_presentation_timestamp_available': False, 'decoded_frame_limit':max_frames,
              'frames': counts, 'decoded': decoded,
              'audits': {s:audit(ep,decoded,s) for s in rgb_streams}}
    Path(output).write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({stream:{k:v for k,v in check.items() if k!='pairs_detail'}
                      for stream,check in result['audits'].items()},indent=2))
    return result


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('episode')
    p.add_argument('--clock-log', required=True)
    p.add_argument('--output', required=True)
    p.add_argument('--max-frames',type=int)
    a = p.parse_args()
    analyze(a.episode,a.clock_log,a.output,a.max_frames)
