#!/usr/bin/env python3
"""Step 0, measure two (read only): field per-round planning time from the continuous jobs' events.jsonl -
round_observed -> round_plan_ready (or round_planning_failed) for a batch head, batch_preplan_started ->
batch_preplan_finished for an in-batch preplan; the grip (front / top) from the task's complete-plan.json.

    python3 docs/evidence/20261218_plan_overhead_step0/field_rounds.py TREE [TREE ...] --json OUT
"""
import argparse
import json
import math
from pathlib import Path


def quantile(values, q):
    v = sorted(x for x in values if x is not None and math.isfinite(x))
    if not v:
        return None
    k = (len(v)-1)*q; lo, hi = math.floor(k), math.ceil(k)
    return v[lo]+(v[hi]-v[lo])*(k-lo)


def grip(root, task):
    plan = root/'outputs/single_carton'/task/'complete-plan.json'
    if not plan.exists():
        return None
    # The gripped face is the candidate's face (a reference to a target face); its outward normal in the base frame
    # decides: within 45 deg of +Z a top grip, else a front grip.
    try:
        root = json.loads(plan.read_text())['plan']
        # Offline records keep the cycle under binding/physical_cycle, field records of older trees at the top.
        cycle = (root.get('binding') or {}).get('physical_cycle') or root
        face = cycle['candidate']['face']
        if isinstance(face, dict) and '$same_as' in face:      # a JSON pointer into the plan
            face = root
            for part in cycle['candidate']['face']['$same_as'].strip('/').split('/'):
                face = face[int(part)] if isinstance(face, list) else face[part]
        normal = face['normal']
    except Exception:
        return 'UNKNOWN'
    return 'TOP' if normal[2] > 0.7071 else 'FRONT'


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('trees', nargs='+', type=Path)
    ap.add_argument('--json', type=Path, required=True)
    args = ap.parse_args()
    rows = []
    for tree in args.trees:
        for events in sorted((tree/'outputs/single_carton/jobs').glob('*/events.jsonl')):
            evs = []
            for line in events.read_text().splitlines():
                try:
                    evs.append(json.loads(line))
                except Exception:
                    pass
            observed = {}; preplan = None
            for e in evs:
                kind = e.get('kind'); t = e.get('host_monotonic_s')
                if kind == 'round_observed':
                    observed[e['round']] = t
                elif kind in ('round_plan_ready', 'round_planning_failed') and e.get('round') in observed:
                    task = e.get('task_id')
                    # A round whose plan is a promoted in-batch preplan (plan_source BATCH_PREPLAN*) did no planning of
                    # its own between observed and plan_ready: listed, kept out of the batch-head groups (its planning
                    # time is the preplan row's preplan_s).
                    promoted = str(e.get('plan_source') or '').startswith('BATCH_PREPLAN')
                    rows.append(dict(tree=tree.name, job=events.parent.name, round=e['round'],
                                     kind='PROMOTED_PREPLAN' if promoted else 'BATCH_HEAD', task=task, plan_source=e.get('plan_source'),
                                     outcome='PLAN_READY' if kind == 'round_plan_ready' else 'FAILED',
                                     grip=grip(tree, task) if kind == 'round_plan_ready' else None,
                                     planning_s=t-observed.pop(e['round'])))
                elif kind == 'batch_preplan_started':
                    preplan = (t, e)
                elif kind == 'batch_preplan_finished' and preplan is not None:
                    # The finish event names no task; its own preplan_s is the planning time.
                    rows.append(dict(tree=tree.name, job=events.parent.name, round=None, kind='IN_BATCH_PREPLAN', task=None,
                                     outcome='PLAN_READY' if e.get('planned') else str(e.get('error'))[:120], grip='IN_BATCH',
                                     planning_s=e.get('preplan_s', t-preplan[0])))
                    preplan = None
    groups = {}
    for r in rows:
        if r['kind'] == 'PROMOTED_PREPLAN':
            continue
        key = 'FAILED' if r['outcome'] != 'PLAN_READY' else (r['grip'] or 'UNKNOWN')
        groups.setdefault(key, []).append(r['planning_s'])
    summary = {k: dict(n=len(v), p50=quantile(v, .5), p95=quantile(v, .95), max=max(v)) for k, v in groups.items()}
    args.json.write_text(json.dumps(dict(schema='eco65_plan_overhead_field_rounds_v1', rows=rows, summary=summary),
                                    ensure_ascii=False, indent=1))
    for k, s in summary.items():
        print(f"{k:8s} n={s['n']:2d} p50={s['p50']:.1f} p95={s['p95']:.1f} max={s['max']:.1f}")


if __name__ == '__main__':
    main()
