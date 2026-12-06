#!/usr/bin/env python3
"""Round 4 task 2.2 (copy of the round 3 check_box_recovery_r3.py with the native variants): box recovery on
saved field frames, the unchanged PYTHON path against
  both   = round 3: box_recovery_early_reject CLIPPED_MASK_SKIPS_MEASUREMENT + PYTHON_VECTORIZED
  native = box_recovery_implementation NATIVE_LIBRARY (vectorized + C++ RANSAC inner loop), no early reject
  native_early = NATIVE_LIBRARY + early reject
per frame serially (no pool): recovered boxes byte for byte (canonical float bits), rejected detection indices and reason
labels, the consumer fields observed_face and visibility_bounds of every rejection byte for byte; serial wall time per variant
(median of --repeat). Usage: PYTHONPATH=<tree>/src check_box_recovery_r3.py --config CFG --output OUT.json RECORD..."""
import argparse, hashlib, json, statistics, sys, time
from pathlib import Path
from types import SimpleNamespace
import numpy as np


def canonical(o):
    h = hashlib.sha256()
    def walk(x):
        if isinstance(x, np.ndarray):
            h.update(b'A' + str(x.dtype).encode() + str(x.shape).encode()); h.update(np.ascontiguousarray(x).tobytes())
        elif isinstance(x, (float, np.floating)):
            h.update(b'f' + np.float64(x).tobytes())
        elif isinstance(x, dict):
            h.update(b'D')
            for k in sorted(x, key=str):
                h.update(str(k).encode()); walk(x[k])
        elif isinstance(x, (list, tuple)):
            h.update(b'L%d' % len(x)); [walk(v) for v in x]
        else:
            h.update(repr(x).encode())
    walk(o)
    return h.hexdigest()


def consumers(result):
    boxes, rejected = result
    return dict(boxes=canonical(boxes),
                rejected=[(x['detection_index'], x.get('reason')) for x in rejected],
                rejected_fields=canonical([[(x.get('evidence') or {}).get(k) for k in ('observed_face', 'visibility_bounds')] for x in rejected]))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('records', nargs='+'); ap.add_argument('--config', required=True)
    ap.add_argument('--output', required=True); ap.add_argument('--repeat', type=int, default=1); a = ap.parse_args()
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton import perception as P
    config = load(Path(a.config)); geometry = config.get('geometry'); ws = (config.get('site') or {}).get('workspace_bounds_m')
    B = 'round 4 2.2 check'
    variants = dict(python=None,
                    both=dict(early_reject=dict(mode='CLIPPED_MASK_SKIPS_MEASUREMENT', basis=B), implementation='PYTHON_VECTORIZED'),
                    native=dict(implementation='NATIVE_LIBRARY'),
                    native_early=dict(early_reject=dict(mode='CLIPPED_MASK_SKIPS_MEASUREMENT', basis=B), implementation='NATIVE_LIBRARY'))
    from unloading_sim.workbench.single_carton import perception_native
    native_identity = perception_native.identity()
    rows = []
    for r in map(Path, a.records):
        obs = json.loads((r / 'observation.json').read_text())
        with np.load(r / 'observation.npz') as s:
            rgb, depth = s['rgb'], s['depth']
        with np.load(r / 'segmentation.npz') as s:
            masks = tuple(s[f'mask_{i}'].astype(bool) for i in range(len(s.files)))
        dets = json.loads((r / 'geometry.json').read_text()).get('detections') or [dict(label='saved')] * len(masks)
        f = SimpleNamespace(observation_id=obs['observation_id'], rgb=rgb, depth=depth, intrinsics=obs['intrinsics'],
                            depth_scale_m=obs['depth_scale_m'], stamp=None)
        row = dict(record=r.name, detections=len(masks)); ref = None
        for name, options in variants.items():
            walls = []
            for _ in range(max(1, a.repeat)):
                t = time.perf_counter(); out = P.recover_boxes(f, obs['T_world_camera'], dets, masks, geometry, ws, options=options)
                walls.append(time.perf_counter() - t)
            c = consumers(out)
            row[name + '_s'] = statistics.median(walls)
            if name == 'python':
                ref = c; row['boxes'] = len(out[0]); row['rejected'] = len(out[1])
                row['early_rejectable'] = 0
            else:
                row[name + '_identical'] = c == ref
                row[name + '_detail'] = {k: c[k] == ref[k] for k in c}
                if name == 'native_early':
                    row['early_rejectable'] = sum(1 for x in out[1] if (x.get('evidence') or {}).get('early_reject'))
        rows.append(row); print(json.dumps(row), flush=True)
    summary = dict(records=len(rows), **{f'{n}_identical': sum(1 for x in rows if x.get(f'{n}_identical')) for n in ('both', 'native', 'native_early')},
                   **{f'{n}_total_s': sum(x[f'{n}_s'] for x in rows) for n in variants},
                   **{f'{n}_median_frame_s': statistics.median(x[f'{n}_s'] for x in rows) for n in variants},
                   early_rejected_detections=sum(x['early_rejectable'] for x in rows))
    summary['native_library'] = native_identity
    summary['native_stats'] = dict(perception_native.STATS)
    Path(a.output).write_text(json.dumps(dict(summary=summary, rows=rows), indent=1))
    print(json.dumps(summary))


if __name__ == '__main__':
    main()
