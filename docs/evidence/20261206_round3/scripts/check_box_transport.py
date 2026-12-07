#!/usr/bin/env python3
"""Round 3 5.4: box recovery per frame - serial, pool with the pickled transport (round 2), pool with the shared-memory
transport - byte for byte (canonical float bits of boxes and rejected records), wall time per frame (median of --repeat).
Optional --options early,vec applies the 5.2/5.3 options to every run. Usage: PYTHONPATH=<tree>/src
check_box_transport.py --config CFG --processes 4 --output OUT.json RECORD..."""
import argparse, json, statistics, sys, time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_box_recovery_r3 import canonical  # noqa: E402


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('records', nargs='+'); ap.add_argument('--config', required=True)
    ap.add_argument('--processes', type=int, default=4); ap.add_argument('--repeat', type=int, default=3)
    ap.add_argument('--options', default=''); ap.add_argument('--output', required=True); a = ap.parse_args()
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton import perception as P
    from unloading_sim.workbench.single_carton.box_recovery_pool import BoxRecoveryPool
    config = load(Path(a.config)); geometry = config.get('geometry'); ws = (config.get('site') or {}).get('workspace_bounds_m')
    options = {}
    if 'early' in a.options:
        options['early_reject'] = dict(mode='CLIPPED_MASK_SKIPS_MEASUREMENT', basis='round 3 5.4 check')
    if 'vec' in a.options:
        options['implementation'] = 'PYTHON_VECTORIZED'
    options = options or None
    pools = dict(pickle=BoxRecoveryPool(a.processes), shared=BoxRecoveryPool(a.processes, transport='SHARED_MEMORY'))
    rows = []
    try:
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
            for name, pool in (('serial', None), ('pickle', pools['pickle']), ('shared', pools['shared'])):
                walls = []
                for _ in range(a.repeat):
                    t = time.perf_counter(); out = P.recover_boxes(f, obs['T_world_camera'], dets, masks, geometry, ws, pool=pool, options=options)
                    walls.append(time.perf_counter() - t)
                c = canonical(out)
                row[name + '_s'] = statistics.median(walls)
                if ref is None:
                    ref = c
                else:
                    row[name + '_identical'] = c == ref
            rows.append(row); print(json.dumps(row), flush=True)
    finally:
        for p in pools.values():
            p.close()
    summary = dict(records=len(rows), options=a.options, processes=a.processes,
                   pickle_identical=sum(1 for x in rows if x['pickle_identical']), shared_identical=sum(1 for x in rows if x['shared_identical']),
                   **{f'{n}_median_s': statistics.median(x[f'{n}_s'] for x in rows) for n in ('serial', 'pickle', 'shared')},
                   **{f'{n}_mean_s': statistics.mean(x[f'{n}_s'] for x in rows) for n in ('serial', 'pickle', 'shared')},
                   **{f'{n}_p95_s': float(np.percentile([x[f'{n}_s'] for x in rows], 95)) for n in ('serial', 'pickle', 'shared')})
    Path(a.output).write_text(json.dumps(dict(summary=summary, rows=rows), indent=1)); print(json.dumps(summary))


if __name__ == '__main__':
    main()
