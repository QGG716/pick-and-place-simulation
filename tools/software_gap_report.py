"""Software gap report of continuous jobs (task 2026-12-03, step 0 tool).

Reads job records (``<record_root>/jobs/<job_id>/events.jsonl``) and the task
journals (``<record_root>/<task_id>/events.jsonl``) they name, and reports for
every round boundary the software gap from the previous round's COMPLETE to the
next round's first sent segment (journal ``motion_task`` segment 0), split at:

    COMPLETE -> round observed (job event; includes any clearing wait and the
    standing capture) -> PLAN_READY (job event) -> APPROACH (cycle start) ->
    first submit.

A boundary is G_box when the next round is a later carton of the same batch
(job event field ``batch_position`` > 1), else G_batch (every boundary of the
current one-observation-per-carton job). The mean software time per carton is
the sum of all gaps of a job divided by its cartons. Plan expiries, replans,
batch sizes and recheck results are counted from the job events when present.
Reading only; nothing here touches a device.

Usage: python tools/software_gap_report.py RECORD_ROOT_OR_JOB_DIR [...] [--output OUT.json]
"""
import argparse
import json
import statistics
from collections import Counter
from pathlib import Path


def load_lines(path):
    if not path.is_file():
        return []
    out = []
    for line in path.read_text().splitlines():
        try:
            out.append(json.loads(line))
        except ValueError:
            pass
    return out


def stats(xs):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    return dict(n=len(xs), median=round(statistics.median(xs), 3), p95=round(xs[min(len(xs) - 1, int(round(.95 * (len(xs) - 1))))], 3),
                max=round(xs[-1], 3), mean=round(sum(xs) / len(xs), 3))


def job_dirs(paths):
    for p in map(Path, paths):
        if (p / 'events.jsonl').is_file() and (p.parent.name == 'jobs'):
            yield p
        else:
            yield from sorted(d for d in p.glob('**/jobs/*') if (d / 'events.jsonl').is_file())


def task_times(root, task_id):
    journal = load_lines(root / task_id / 'events.jsonl')
    t = {}
    for e in journal:
        k = e.get('kind')
        if k == 'stage':
            t.setdefault('stage_' + str(e.get('state')), e['host_monotonic_s'])
        elif k == 'motion_task' and int(e.get('segment', -1)) == 0:
            t.setdefault('first_submit', e['host_monotonic_s'])
        elif k in ('release_confirmed_at_release_pose', 'release_assumed_at_release_pose'):
            t.setdefault('release_confirmed', e['host_monotonic_s'])
        elif k == 'standing_observation':
            t.setdefault('standing', dict(receipt_age_at_bind_s=e.get('receipt_age_at_bind_s'), build_s=e.get('build_s')))
    return t


def analyse(job):
    root = job.parent.parent
    events = load_lines(job / 'events.jsonl')
    rounds = {}
    for e in events:
        r = e.get('round')
        if r is None:
            continue
        x = rounds.setdefault(r, dict(round=r))
        k = e['kind']
        if k == 'round_observed':
            x['observed'] = e['host_monotonic_s']; x['batch_position'] = e.get('batch_position'); x['batch'] = e.get('batch')
        elif k == 'round_plan_ready':
            x['plan_ready'] = e['host_monotonic_s']; x['task_id'] = e.get('task_id'); x['plan_source'] = e.get('plan_source')
        elif k == 'round_cycle_terminal':
            x['terminal'] = e['host_monotonic_s']; x['task_id'] = e.get('task_id'); x['cycle_state'] = (e.get('cycle') or {}).get('state')
    order = [rounds[k] for k in sorted(rounds)]
    for x in order:
        if x.get('task_id'):
            x['times'] = task_times(root, x['task_id'])
    boundaries = []
    for prev, nxt in zip(order, order[1:]):
        pt, nt = prev.get('times') or {}, nxt.get('times') or {}
        complete = pt.get('stage_COMPLETE')
        submit = nt.get('first_submit')
        if complete is None or submit is None:
            continue
        kind = 'G_box' if (nxt.get('batch_position') or 1) > 1 else 'G_batch'
        b = dict(kind=kind, from_round=prev['round'], to_round=nxt['round'], G_s=submit - complete,
                 complete_to_observed_s=None if nxt.get('observed') is None else nxt['observed'] - complete,
                 observed_to_plan_ready_s=None if nxt.get('observed') is None or nxt.get('plan_ready') is None else nxt['plan_ready'] - nxt['observed'],
                 plan_ready_to_approach_s=None if nxt.get('plan_ready') is None or nt.get('stage_APPROACH') is None else nt['stage_APPROACH'] - nxt['plan_ready'],
                 approach_to_submit_s=None if nt.get('stage_APPROACH') is None else submit - nt['stage_APPROACH'],
                 release_to_complete_s=None if pt.get('release_confirmed') is None else complete - pt['release_confirmed'],
                 standing=nt.get('standing'), plan_source=nxt.get('plan_source'))
        boundaries.append(b)
    cartons = sum(1 for x in order if x.get('cycle_state') == 'COMPLETE')
    kinds = Counter(e['kind'] for e in events)
    batches = Counter(x.get('batch') for x in order if x.get('batch') is not None)
    return dict(job=job.name, record_root=str(root), rounds=len(order), cartons=cartons, boundaries=boundaries,
                mean_software_s_per_carton=None if not cartons else round(sum(b['G_s'] for b in boundaries) / cartons, 3),
                boxes_per_batch=dict(Counter(batches.values())) if batches else None,
                plan_expired=kinds.get('plan_expired_reobserve', 0) + kinds.get('plan_expired_replanned', 0),
                rechecks=dict(Counter(e.get('result') for e in events if e['kind'] == 'box_recheck')) or None,
                end=next((e.get('reason') for e in events if e['kind'] == 'job_ended'), None))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('paths', nargs='+')
    ap.add_argument('--output')
    a = ap.parse_args()
    jobs = [analyse(j) for j in job_dirs(a.paths)]
    every = [b for j in jobs for b in j['boundaries']]
    parts = ('G_s', 'complete_to_observed_s', 'observed_to_plan_ready_s', 'plan_ready_to_approach_s', 'approach_to_submit_s')
    summary = {kind: {p: stats([b[p] for b in every if b['kind'] == kind]) for p in parts} for kind in ('G_batch', 'G_box')}
    out = dict(schema='eco65_software_gap_report_v1', jobs=jobs, summary=summary,
               mean_software_s_per_carton=stats([j['mean_software_s_per_carton'] for j in jobs]))
    text = json.dumps(out, indent=1, ensure_ascii=False, default=str)
    if a.output:
        Path(a.output).write_text(text)
    for kind, s in summary.items():
        if s['G_s'] is None:
            continue
        print(kind)
        for p in parts:
            if s[p]:
                print(f"  {p:28s} median {s[p]['median']:8.3f}  p95 {s[p]['p95']:8.3f}  max {s[p]['max']:8.3f}  n {s[p]['n']}")
    print('mean software s per carton', out['mean_software_s_per_carton'])


if __name__ == '__main__':
    main()
