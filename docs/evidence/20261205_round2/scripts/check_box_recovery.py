"""Round 2 3.2: box recovery serial vs box_recovery_processes on saved field frames, bit for bit, with timings.
Usage: PYTHONPATH=<tree>/src python check_box_recovery.py --config CFG --processes N --output OUT.json RECORD [RECORD ...]"""
import argparse, json, pickle, statistics, sys, time
from pathlib import Path
from types import SimpleNamespace
import numpy as np


def canonical(o):
    """Bitwise-faithful canonical bytes: floats by their bit pattern, arrays by dtype/shape/bytes."""
    import hashlib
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


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('records', nargs='+'); ap.add_argument('--config', required=True)
    ap.add_argument('--processes', type=int, default=4); ap.add_argument('--output', required=True); a = ap.parse_args()
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton import perception as P
    from unloading_sim.workbench.single_carton.box_recovery_pool import BoxRecoveryPool
    config = load(Path(a.config)); geometry = config.get('geometry'); ws = (config.get('site') or {}).get('workspace_bounds_m')
    pool = BoxRecoveryPool(a.processes); rows = []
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
            t = time.perf_counter(); serial = P.recover_boxes(f, obs['T_world_camera'], dets, masks, geometry, ws); ts = time.perf_counter() - t
            t = time.perf_counter(); parallel = P.recover_boxes(f, obs['T_world_camera'], dets, masks, geometry, ws, pool=pool); tp = time.perf_counter() - t
            rows.append(dict(record=r.name, detections=len(masks), boxes=len(serial[0]), rejected=len(serial[1]),
                             identical=canonical(serial) == canonical(parallel), serial_s=ts, parallel_s=tp))
            print(json.dumps(rows[-1]), flush=True)
    finally:
        pool.close()
    out = dict(processes=a.processes, records=len(rows), all_identical=all(x['identical'] for x in rows),
               serial_median_s=statistics.median(x['serial_s'] for x in rows), parallel_median_s=statistics.median(x['parallel_s'] for x in rows),
               rows=rows)
    Path(a.output).write_text(json.dumps(out, indent=1)); print(json.dumps({k: v for k, v in out.items() if k != 'rows'}))


if __name__ == '__main__':
    main()
