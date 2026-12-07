"""Round 4 task 3.3: contact candidate generation, candidate_generation_implementation PYTHON vs PYTHON_BATCHED
(kd_workers 1 and 4) on every box of saved records: the candidate list byte for byte (canonical float bits of every
field, the same failure text when generation raises), and the generation time per box (median of --repeat).
Usage: PYTHONPATH=<tree>/src check_candidates_r4.py --config CFG --output OUT.json GEOMETRY_JSON..."""
import argparse, hashlib, json, statistics, sys, time
from pathlib import Path
import numpy as np


def canonical(o):
    h = hashlib.sha256()
    def walk(x):
        if isinstance(x, np.ndarray):
            h.update(b'A' + str(x.dtype).encode() + str(x.shape).encode()); h.update(np.ascontiguousarray(x).tobytes())
        elif isinstance(x, (float, np.floating)):
            h.update(b'f' + np.float64(x).tobytes())
        elif isinstance(x, (bool, np.bool_)):
            h.update(b'b1' if x else b'b0')
        elif isinstance(x, (int, np.integer)):
            h.update(b'i' + str(int(x)).encode())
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
    ap = argparse.ArgumentParser(); ap.add_argument('geometry', nargs='+'); ap.add_argument('--config', required=True)
    ap.add_argument('--output', required=True); ap.add_argument('--repeat', type=int, default=3); a = ap.parse_args()
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    cfg = load(Path(a.config))
    inst = Installation.load(cfg['execution']['installation']); model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
    planner = SinglePlanner(cfg, load_mapping(cfg['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    planner.build()
    variants = dict(python=None, batched1=dict(mode='PYTHON_BATCHED', kd_workers=1, basis='round 4 check'),
                    batched4=dict(mode='PYTHON_BATCHED', kd_workers=4, basis='round 4 check'))
    rows = []
    for path in map(Path, a.geometry):
        for box in json.loads(path.read_text())['boxes']:
            row = dict(record=path.parent.name, box=box['id'][-10:]); ref = None
            for name, value in variants.items():
                planner.site = dict(planner.site); planner.site.pop('candidate_generation_implementation', None)
                if value is not None:planner.site['candidate_generation_implementation'] = value
                walls = []
                for _ in range(a.repeat):
                    t = time.perf_counter()
                    try:out = ('OK', planner.contact_candidates(box))
                    except ValueError as e:out = ('ERROR', str(e))
                    walls.append(time.perf_counter() - t)
                row[name + '_s'] = statistics.median(walls)
                c = canonical(out)
                if ref is None:ref = c; row['outcome'] = out[0]
                else:row[name + '_identical'] = c == ref
            rows.append(row); print(json.dumps(row), flush=True)
    summary = dict(boxes=len(rows), **{f'{n}_identical': sum(1 for r in rows if r.get(f'{n}_identical')) for n in ('batched1', 'batched4')},
                   **{f'{n}_median_s': statistics.median(r[f'{n}_s'] for r in rows) for n in variants},
                   **{f'{n}_total_s': sum(r[f'{n}_s'] for r in rows) for n in variants})
    Path(a.output).write_text(json.dumps(dict(summary=summary, rows=rows), indent=1))
    print(json.dumps(summary))


if __name__ == '__main__':
    main()
