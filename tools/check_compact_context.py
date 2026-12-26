"""Equivalence of check_context COMPACT with FULL on saved native requests.

Offline diagnostic: no device, no permit. Every saved validate and Pilz plan request of the given replay
directories is sent to one worker on the uploaded scene, once as saved (FULL) and once with
``check_context: COMPACT``. Compared: start verdict, mesh intersection verdict, first path failure (reason,
edge, fraction, pair, distance), permitted pair count, attached id, world count, eligible and exempt pair
counts; for a plan its status and every returned waypoint. ``--bent k`` adds k variants per path request
whose states drift away from the saved path (and k with a displaced start state), so that refusals are
compared as well. Wall times are of one request at a time per worker.
"""
import argparse
import glob
import io
import json
import os
import statistics
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'src'), str(ROOT/'tools')]
DROP = ('request_budget_s', 'absolute_deadline_monotonic_s', 'deadline_clock_reference_monotonic_s', 'deadline_monotonic_s',
        'planning_deadline', 'check_context', 'request_id')


def scenes_of(run):
    """{fingerprint: world} of every scene the run uploaded (the view's, and the target's own when it differs)."""
    found = [json.loads(p.read_text()) for p in sorted(run.glob('native-scene*.json'))]
    return {s['scene_fingerprint']: s['world'] for s in found}


def saved(run, scenes, digest, skipped):
    """(name, uploaded scene, request); a changed world must have the digest its own fingerprint states."""
    for path in sorted(glob.glob(glob.escape(str(run))+'/**/*-native.json', recursive=True)):
        d = json.loads(Path(path).read_text()); q = dict(d.get('request') or {})
        if d.get('status') != 'REPLIED' or q.get('op') not in ('validate', 'plan') or q.get('allowed_pairs_source') != 'NATIVE_FROM_SPEC' or q.get('pipeline_id', 'pilz_industrial_motion_planner') == 'ompl':
            continue
        if 'scene_delta' in q or 'world' in q:
            # The empty return: FULL gets its world, COMPACT the uploaded scene and the change.
            for base, rows in scenes.items():
                d = q.get('scene_delta')
                if d is None:
                    kept = {o['id'] for o in q['world']}; same = [o for o in rows if o['id'] in kept and o in q['world']]
                    d = dict(remove=[o['id'] for o in rows if o not in same], add=q['world'][len(same):])
                world = [o for o in rows if o['id'] not in d['remove']]+d['add']
                if len(d['remove'])+len(d['add']) <= 8 and digest(world) == q['scene_fingerprint']:
                    break
            else:
                skipped.append(path); continue
            q.update(scene_delta=d, world=world)
        elif q.get('scene_fingerprint') in scenes and 'scene_handle' in q:
            base = q['scene_fingerprint']
        else:
            skipped.append(path); continue
        ref = q.pop('probe_path_ref', None)
        if ref:
            data = np.load(io.BytesIO((Path(path).parent/ref['file']).read_bytes()), allow_pickle=False)
            q['probe_path'] = data[ref['start_state']:ref['end_state']+1].tolist()
        for k in DROP:
            q.pop(k, None)
        yield path[len(str(run))+1:], base, q


def answer(r):
    f = r.get('path_failure') or {}; g = r.get('failure') or {}
    w = ((r.get('clearance') or {}).get('workspace') or {})
    return dict(status=r.get('status'), detail=r.get('detail'), native=r.get('native_valid'), legacy=r.get('legacy_intersection_valid'),
                start={k: g.get(k) for k in ('reason', 'pair', 'surface_distance_m', 'link')},
                path={k: f.get(k) for k in ('reason', 'edge', 'fraction', 'pair', 'surface_distance_m', 'link', 'support')},
                permitted=(r.get('allowed_pairs_native') or {}).get('count'), attached=r.get('attached_id'), world=r.get('world_count'),
                pairs=[w.get('eligible_pairs'), w.get('exempt_pairs')], points=r.get('points'), lin=[a.get('status') for a in (r.get('lin_retry') or {}).get('attempts', [])])


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument('--output', type=Path, required=True); a.add_argument('--workers', type=int, default=4)
    a.add_argument('--bent', type=int, default=0); a.add_argument('--match', default=''); a.add_argument('--every', type=int, default=1)
    a.add_argument('--budget-s', type=float, default=60.); a.add_argument('--config', type=Path, required=True)
    a.add_argument('--sampled', action='store_true', help='path requests also with FULL and every sample checked exactly')
    a.add_argument('runs', nargs='+', type=Path); args = a.parse_args()
    out = args.output.resolve(); out.mkdir(parents=True)
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority, digest
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.single_carton.resident import CancellableWorkerClient, TASK_SEED
    from check_adaptive_contact_audit import rebind
    config = load(args.config); config['record_root'] = str(out/'workers')
    installation = Installation.load(config['execution']['installation'])
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'),
                            CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool))
    planner.build(); init = planner.init
    rng = np.random.default_rng(20261226); cases = []; scenes = {}; skipped = []
    for run in args.runs:
        run = run.resolve(); own = scenes_of(run); scenes.update({(run.name, k): v for k, v in own.items()})
        for name, base, q in [x for x in saved(run, own, digest, skipped) if args.match in x[0]][::args.every]:
            key = (run.name, base)
            q, _ = rebind(q, init['identity']); cases.append((key, name, 'saved', q))
            for k in range(args.bent if q['op'] == 'validate' else 0):
                if q.get('probe_path'):
                    p = np.array(q['probe_path']); w = np.linspace(0, 1, len(p))[:, None]**2
                    cases.append((key, name, f'bent{k}', dict(q, probe_path=(p+w*rng.normal(0, .25, p.shape[1])).tolist())))
                cases.append((key, name, f'start{k}', dict(q, q_start=(np.array(q['q_start'])+rng.normal(0, .12, 6)).tolist())))
    end = time.monotonic()+args.budget_s; local = threading.local(); clients = []; rows = []; lock = threading.Lock()

    def connect():
        c = CancellableWorkerClient(['env', 'ROS_LOG_DIR='+str(out), str(ROOT/'ros2/m710_moveit_backend/worker.sh')],
                                    log_path=out/f'worker-{threading.get_ident()}.log', name='compact')
        with lock:
            clients.append(c)
        ready = c.request(init, timeout=180); assert ready['capabilities'].get('compact_check_context_v1'), 'WORKER_LACKS_COMPACT_CONTEXT'
        c.reset(init['identity'], TASK_SEED); local.handles = {}
        for name, s in scenes.items():
            t = time.monotonic()
            r = c.request(dict(op='sc_scene_upload', identity=init['identity'], scene_fingerprint=name[1], world=s, check_context='COMPACT'), timeout=60)
            local.handles[name] = r['scene_handle']; print(f'upload {time.monotonic()-t:.3f} s')
        local.c = c

    def one(case):
        scene, name, variant, q = case
        if getattr(local, 'c', None) is None:
            connect()
        if time.monotonic() > end:
            return
        got = {}; modes = [('FULL', {}), ('COMPACT', dict(check_context='COMPACT'))]
        if args.sampled and q.get('probe_path'):
            modes.append(('SAMPLED', None))
        for label, extra in modes:
            r = dict(q, scene_handle=local.handles[scene], request_budget_s=120., **(extra or {}))
            if extra is None:
                r.pop('check_context', None)
                for k in ('sent_path_audit', 'adaptive_constraints', 'adaptive_rule_transforms', 'adaptive_near_pair_m'):
                    r.pop(k, None)
            if 'scene_delta' in q:
                for k in (('world',) if label == 'COMPACT' else ('scene_delta', 'scene_handle')):
                    r.pop(k)
            t = time.monotonic()
            try:
                reply = local.c.request(r, timeout=200)
            except Exception as error:
                reply = dict(status='ERROR', detail=str(error))
            wall = time.monotonic()-t; s = (reply.get('clearance') or {}).get('sent_path_audit') or {}
            got[label] = dict(answer=answer(reply), wall_s=wall, checked=s.get('checked_states'), context=reply.get('check_context'),
                              spans={k: round(v.get('sum_s', v.get('seconds', 0)) if isinstance(v, dict) else v, 5) for k, v in ((reply.get('native_timing') or {}).get('segments') or {}).items()})
        base = dict(got['FULL']['answer']); same = got['COMPACT']['answer'] == base
        if 'SAMPLED' in got:
            same = same and {k: got['SAMPLED']['answer'][k] for k in ('native', 'path')} == {k: base[k] for k in ('native', 'path')}
        if same:
            for g in got.values():
                g['answer'].pop('points')
        with lock:
            rows.append(dict(scene=list(scene), name=name, variant=variant, op=q['op'], stage=q.get('stage'), states=len(q.get('probe_path') or ()), identical=same,
                             refused=base['native'] is False or base['path']['reason'] is not None or (q['op'] == 'plan' and base['status'] != 'SUCCESS'), results=got))
    order = rng.permutation(len(cases)) if args.bent else range(len(cases))
    with ThreadPoolExecutor(args.workers) as pool:
        for f in [pool.submit(one, cases[i]) for i in order]:
            f.result()
    for c in clients:
        c.close()
    kinds = {}
    for r in rows:
        kinds.setdefault(r['op']+('/path' if r['states'] else ''), []).append(r)
    summary = dict(cases=len(rows), of=len(cases), requests_without_a_scene=len(skipped), scenes=len(scenes), changed_worlds=sum('scene_delta' in c[3] for c in cases), identical=sum(r['identical'] for r in rows), refused=sum(r['refused'] for r in rows),
                   wall_s={k: {m: [round(statistics.median(x), 4), round(max(x), 4)] for m in ('FULL', 'COMPACT') for x in [[r['results'][m]['wall_s'] for r in v]]} for k, v in kinds.items()})
    (out/'compact-context.json').write_text(json.dumps(dict(summary=summary, rows=rows), indent=1, ensure_ascii=False))
    print(json.dumps(summary))
    for r in [r for r in rows if not r['identical']][:6]:
        x, y = (r['results'][m]['answer'] for m in ('FULL', 'COMPACT'))
        print('DIFF', r['name'][-60:], r['variant'], {k: (str(x[k])[:260], str(y[k])[:260]) for k in x if x[k] != y[k]})
    for r in sorted(rows, key=lambda r: -r['results']['COMPACT']['wall_s'])[:6]:
        print(r['name'][-44:], r['variant'], r['states'], {k: (round(v['wall_s'], 3), v['checked'], v['context']) for k, v in r['results'].items()}, r['results']['COMPACT']['spans'])
    raise SystemExit(any(not r['identical'] for r in rows))


if __name__ == '__main__':
    main()
