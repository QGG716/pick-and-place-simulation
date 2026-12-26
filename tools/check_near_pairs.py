"""Equivalence of the native adaptive audit without and with adaptive_near_pair_m on saved requests.

Offline diagnostic: no device, no permit. Every saved ``*-native.json`` validate request with an adaptive
audit in the given replay directories (final audit chunks, joint lines, turns) is sent to one worker as
saved and with ``adaptive_near_pair_m``; ``--sampled`` adds the exact check of every sample. Verdict and
first path failure must be identical. ``--bent k`` adds k random variants per request whose last state is
displaced, so that paths that must be refused are compared as well.
"""
import argparse
import glob
import io
import json
import os
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'src'), str(ROOT/'tools')]


def verdict(r):
    f = r.get('path_failure') or {}
    return dict(native=r.get('native_valid'), legacy=r.get('legacy_intersection_valid'), failure=r.get('failure') if not f else None,
                **{k: f.get(k) for k in ('reason', 'edge', 'fraction', 'pair', 'surface_distance_m')})


def requests(run):
    scene = json.loads((run/'native-scene.json').read_text())
    for path in sorted(glob.glob(glob.escape(str(run))+'/*/*-native.json')):
        d = json.loads(Path(path).read_text()); q = d.get('request') or {}
        if q.get('op') != 'validate' or q.get('sent_path_audit') not in ('ADAPTIVE', 'ADAPTIVE_CONTACT') or d.get('status') != 'REPLIED':
            continue
        q = dict(q); ref = q.pop('probe_path_ref', None)
        if ref:
            data = np.load(io.BytesIO((Path(path).parent/ref['file']).read_bytes()), allow_pickle=False)
            q['probe_path'] = data[ref['start_state']:ref['end_state']+1].tolist()
        if len(q.get('probe_path') or ()) < 2:
            continue
        if q.pop('scene_handle', None) is not None:
            if q['scene_fingerprint'] != scene['scene_fingerprint']:
                continue
            q['world'] = scene['world']
        for k in ('request_budget_s', 'deadline_monotonic_s', 'planning_deadline', 'adaptive_near_pair_m'):
            q.pop(k, None)
        yield path[len(str(run))+1:], q


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument('--output', type=Path, required=True); a.add_argument('--workers', type=int, default=4)
    a.add_argument('--near', default='0.01'); a.add_argument('--sampled', action='store_true')
    a.add_argument('--bent', type=int, default=0); a.add_argument('--match', default=''); a.add_argument('--every', type=int, default=1)
    a.add_argument('--budget-s', type=float, default=60.); a.add_argument('--config', type=Path, required=True)
    a.add_argument('runs', nargs='+', type=Path); args = a.parse_args()
    out = args.output.resolve(); out.mkdir(parents=True)
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    config = load(args.config); config['record_root'] = str(out/'workers')
    installation = Installation.load(config['execution']['installation'])
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'),
                            CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool))
    planner.build(); init = planner.init
    from unloading_sim.workbench.single_carton.resident import CancellableWorkerClient, TASK_SEED
    from check_adaptive_contact_audit import rebind
    rng = np.random.default_rng(20261226); cases = []
    for run in args.runs:
        for name, q in list(requests(run.resolve()))[::args.every]:
            if args.match and args.match not in name:
                continue
            q, _ = rebind(q, init['identity']); cases.append((run.name+'/'+name, 'saved', q))
            for k in range(args.bent):
                p = np.array(q['probe_path']); n = len(p); w = np.linspace(0, 1, n)[:, None]**2
                cases.append((run.name+'/'+name, f'bent{k}', dict(q, probe_path=(p+w*rng.normal(0, .25, p.shape[1])).tolist())))
    end = time.monotonic()+args.budget_s; local = threading.local(); clients = []; rows = []; lock = threading.Lock()
    near = [float(x) for x in args.near.split(',')]

    def run_case(case):
        name, variant, q = case
        if time.monotonic() > end:
            return
        if getattr(local, 'c', None) is None:
            c = CancellableWorkerClient(['env', 'ROS_LOG_DIR='+str(out), str(ROOT/'ros2/m710_moveit_backend/worker.sh')],
                                        log_path=out/f'worker-{threading.get_ident()}.log', name='near-pairs')
            ready = c.request(init, timeout=180); assert ready['capabilities'].get('adaptive_near_pairs_v1'), 'WORKER_LACKS_NEAR_PAIRS'
            c.reset(init['identity'], TASK_SEED); local.c = c
            with lock:
                clients.append(c)
        modes = [('OFF', {})]+[(f'NEAR_{x:g}', dict(adaptive_near_pair_m=x)) for x in near]
        if args.sampled:
            modes.append(('SAMPLED', None))
        got = {}
        for label, extra in modes:
            one = dict(q, request_budget_s=300.)
            if extra is None:
                for k in ('sent_path_audit', 'adaptive_constraints', 'adaptive_rule_transforms'):
                    one.pop(k, None)
            else:
                one.update(extra)
            t = time.monotonic(); r = local.c.request(one, timeout=400); wall = time.monotonic()-t
            s = (r.get('clearance') or {}).get('sent_path_audit') or {}
            got[label] = dict(verdict=verdict(r), wall_s=wall, sampled=s.get('sampled_states'), checked=s.get('checked_states'), near=s.get('near_pairs'))
        with lock:
            rows.append(dict(name=name, variant=variant, stage=q['stage'], states=len(q['probe_path']), audit=q['sent_path_audit'], results=got,
                             identical=all(x['verdict'] == got['OFF']['verdict'] for x in got.values())))
    with ThreadPoolExecutor(args.workers) as pool:
        for f in [pool.submit(run_case, c) for c in cases]:
            f.result()
    for c in clients:
        c.close()
    labels = list(rows[0]['results'])
    summary = dict(cases=len(rows), of=len(cases), identical=sum(r['identical'] for r in rows),
                   refused=sum(not r['results']['OFF']['verdict']['native'] or r['results']['OFF']['verdict']['reason'] is not None for r in rows),
                   wall_s={k: round(sum(r['results'][k]['wall_s'] for r in rows), 2) for k in labels},
                   slowest_s={k: round(max(r['results'][k]['wall_s'] for r in rows), 2) for k in labels},
                   checked={k: sum(r['results'][k]['checked'] or 0 for r in rows) for k in labels})
    (out/'near-pairs.json').write_text(json.dumps(dict(summary=summary, rows=rows), indent=1, ensure_ascii=False))
    print(json.dumps(summary))
    for r in rows:
        if not r['identical']:
            print('DIFF', r['name'], r['variant'], {k: v['verdict'] for k, v in r['results'].items()})
    for r in sorted(rows, key=lambda r: -r['results']['OFF']['wall_s'])[:8]:
        print(r['name'][-60:], r['variant'], r['states'], {k: (round(v['wall_s'], 2), v['checked'], (v['near'] or {}).get('pair_checks')) for k, v in r['results'].items()})
    raise SystemExit(any(not r['identical'] for r in rows))


if __name__ == '__main__':
    main()
