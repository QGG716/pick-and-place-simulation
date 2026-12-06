"""Box recovery per detection: outcome, rejection reason and where the time goes (round 3 task 5.2, 2026-12-06).

For every saved record (observation.npz, segmentation.npz, geometry.json): the frame's detections
go through the unchanged ``perception.recover_boxes`` once (the final classification, including the
steps after the per-detection recovery: nested duplicates, cuts, resting-lower demotion), then every
detection that reaches ``_recover_one`` is timed alone (wall, ``--repeat`` times, the median) and once
more under cProfile (the cumulative time of each function of the single_carton package).

Output (JSON): per detection the outcome (BOX / REJECTED in _recover_one / demoted or dropped after),
the reason label (text before the first ':'), the wall time, the cProfile breakdown; aggregates per
reason and the function shares over the rejected detections. Offline only: no device, nothing
written outside --output.

Usage: python tools/box_recovery_stats.py --config CFG --output OUT.json RECORD [RECORD ...]
"""
import argparse
import cProfile
import json
import pstats
import statistics
import sys
import time
from collections import defaultdict
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))

PACKAGE = 'unloading_sim/workbench/single_carton/'


def label(reason):
    return str(reason).split(':', 1)[0].strip()


def frame_of(record):
    obs = json.loads((record / 'observation.json').read_text())
    with np.load(record / 'observation.npz') as s:
        rgb, depth = s['rgb'], s['depth']
    with np.load(record / 'segmentation.npz') as s:
        masks = tuple(s[f'mask_{i}'].astype(bool) for i in range(len(s.files)))
    dets = json.loads((record / 'geometry.json').read_text()).get('detections') or [dict(label='saved')] * len(masks)
    f = SimpleNamespace(observation_id=obs['observation_id'], rgb=rgb, depth=depth, intrinsics=obs['intrinsics'],
                        depth_scale_m=obs['depth_scale_m'], stamp=None)
    return f, obs['T_world_camera'], dets, masks


def profile_rows(profile, top=40):
    st = pstats.Stats(profile)
    rows = []
    for (path, line, name), (cc, nc, tt, ct, callers) in st.stats.items():
        if PACKAGE in path.replace('\\', '/'):
            rows.append(dict(function=f"{path.split(PACKAGE)[-1]}:{name}", cumulative_s=ct, own_s=tt, calls=nc))
    rows.sort(key=lambda r: -r['cumulative_s'])
    return rows[:top]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('records', nargs='+')
    ap.add_argument('--config', required=True)
    ap.add_argument('--output', required=True)
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--no-profile', action='store_true')
    a = ap.parse_args()
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton import perception as P
    from unloading_sim.workbench.single_carton.size_policy import size_policy
    config = load(Path(a.config)); geometry = config.get('geometry'); ws = (config.get('site') or {}).get('workspace_bounds_m')
    policy = size_policy(geometry)
    rows = []; frames = []
    for r in map(Path, a.records):
        try:
            f, W, dets, masks = frame_of(r)
        except Exception as e:
            frames.append(dict(record=str(r), error=str(e)[:200])); continue
        t = time.perf_counter(); boxes, rejected = P.recover_boxes(f, W, dets, masks, geometry, ws); frame_s = time.perf_counter() - t
        final = {b['detection_index']: ('BOX', None) for b in boxes}
        for x in rejected:
            final[x['detection_index']] = ('REJECTED', x.get('reason'))
        points = P.metric_points(f)
        seen = []
        frame_rows = []
        for i, (item, mask) in enumerate(zip(dets, masks)):
            if any(np.count_nonzero(mask & prev) / max(1, np.count_nonzero(mask | prev)) >= .95 for prev in seen):
                frame_rows.append(dict(record=r.name, detection=i, stage='DUPLICATE_MASK_SKIPPED', final=final.get(i, ('ABSENT',))[0]))
                continue
            seen.append(mask)
            if final.get(i, (None, None))[1] == 'OUTSIDE_WORKSPACE_IGNORED':
                frame_rows.append(dict(record=r.name, detection=i, stage='OUTSIDE_WORKSPACE', final='REJECTED', reason='OUTSIDE_WORKSPACE_IGNORED'))
                continue
            walls = []
            for _ in range(max(1, a.repeat)):
                t = time.perf_counter(); out = P._recover_one(f, points, W, item, masks, i, geometry, policy); walls.append(time.perf_counter() - t)
            row = dict(record=r.name, detection=i, mask_pixels=int(np.count_nonzero(mask)), wall_s=statistics.median(walls),
                       recover_one=out[0], reason=None if out[0] == 'BOX' else label(out[1]), reason_text=None if out[0] == 'BOX' else str(out[1])[:300],
                       final=final.get(i, ('ABSENT', None))[0], final_reason=None if final.get(i, (None, None))[1] is None else label(final[i][1]))
            row['stage'] = ('REJECTED_IN_RECOVER_ONE' if out[0] == 'REJECTED' else
                            'BOX_KEPT' if row['final'] == 'BOX' else 'BOX_REJECTED_AFTER_RECOVERY')
            if out[0] == 'REJECTED':
                ev = out[2] or {}
                row['evidence_keys'] = sorted(ev)[:40]
                row['has_observed_face'] = bool(ev.get('observed_face')); row['measurement_failure'] = label(ev.get('measurement_failure', '')) or None
            if not a.no_profile:
                prof = cProfile.Profile(); prof.enable()
                try:
                    P._recover_one(f, points, W, item, masks, i, geometry, policy)
                finally:
                    prof.disable()
                row['profile'] = profile_rows(prof)
            frame_rows.append(row)
            print(json.dumps({k: v for k, v in row.items() if k not in ('profile', 'evidence_keys')}, ensure_ascii=False), flush=True)
        rows += frame_rows
        frames.append(dict(record=r.name, detections=len(masks), boxes=len(boxes), rejected=len(rejected), recover_boxes_serial_s=frame_s))
    timed = [x for x in rows if 'wall_s' in x]
    by_reason = defaultdict(list)
    for x in timed:
        by_reason[x['reason'] or 'BOX'].append(x['wall_s'])
    agg = {k: dict(count=len(v), total_s=sum(v), median_s=statistics.median(v), p95_s=float(np.percentile(v, 95)), max_s=max(v))
           for k, v in sorted(by_reason.items(), key=lambda kv: -sum(kv[1]))}
    shares = {}
    for group, members in (('rejected', [x for x in timed if x['recover_one'] == 'REJECTED']), ('boxes', [x for x in timed if x['recover_one'] == 'BOX'])):
        total = sum(x['wall_s'] for x in members) or 1.
        fn = defaultdict(float)
        for x in members:
            for p in x.get('profile', []):
                fn[p['function']] += p['cumulative_s']
        prof_total = sum(max((p['cumulative_s'] for p in x.get('profile', [])), default=0.) for x in members) or 1.
        shares[group] = dict(detections=len(members), wall_total_s=total,
                             cumulative_share_of_profiled=[dict(function=k, share=v / prof_total, cumulative_s=v)
                                                           for k, v in sorted(fn.items(), key=lambda kv: -kv[1])[:30]])
    out = dict(schema='eco65_box_recovery_stats_v1', config=a.config, frames=frames, detections=len(rows), timed=len(timed),
               per_frame_detections_mean=statistics.mean([f['detections'] for f in frames if 'detections' in f]) if frames else None,
               boxes=sum(1 for x in timed if x['stage'] == 'BOX_KEPT'),
               rejected_in_recover_one=sum(1 for x in timed if x['stage'] == 'REJECTED_IN_RECOVER_ONE'),
               rejected_after_recovery=sum(1 for x in timed if x['stage'] == 'BOX_REJECTED_AFTER_RECOVERY'),
               wall_total_s=sum(x['wall_s'] for x in timed),
               wall_rejected_in_recover_one_s=sum(x['wall_s'] for x in timed if x['stage'] == 'REJECTED_IN_RECOVER_ONE'),
               by_reason=agg, function_shares=shares, rows=rows)
    Path(a.output).write_text(json.dumps(out, ensure_ascii=False, indent=1, default=str))
    print(json.dumps({k: v for k, v in out.items() if k not in ('rows', 'function_shares', 'frames')}, ensure_ascii=False, default=str)[:3000])


if __name__ == '__main__':
    main()
