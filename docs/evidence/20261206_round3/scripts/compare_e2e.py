#!/usr/bin/env python3
"""Round 3 task 3.2: before/after table of tools/e2e_fake_io_job.py runs, and the batch-head record-only
audit / rejected-contact records of the first batch compared between runs (decision-free records; wall
times and worker status excluded).
Usage: compare_e2e.py LABEL=DIR [LABEL=DIR ...] --output JSON"""
import argparse, json, pathlib


def head_task(run):
    """Folder of the first batch head task (the first PLAN_READY task of the job)."""
    rep = json.loads((run / 'e2e-report.json').read_text())
    job = pathlib.Path(rep['job_folder'])
    for line in (job / 'events.jsonl').read_text().splitlines():
        e = json.loads(line)
        if e.get('kind') == 'round_plan_ready':
            return run / 'records' / e['task_id']
    return None


def boundaries(run):
    """Software gap G per boundary: a cycle's COMPLETE to the next cycle's APPROACH (fake IO wall clock), split by
    whether the next cycle is a batch head (new observation + batch-head planning) or an in-batch carton."""
    rep = json.loads((run / 'e2e-report.json').read_text())
    series = json.loads((run / 'e2e-series.json').read_text()); t0 = series['t0']
    states = [(t + t0, s) for t, s, _ in series['states']]
    events = [json.loads(l) for l in (pathlib.Path(rep['job_folder']) / 'events.jsonl').read_text().splitlines()]
    ready = [(e['host_monotonic_s'], e.get('plan_source')) for e in events if e.get('kind') == 'round_plan_ready']
    out = []
    completes = [t for t, s in states if s == 'COMPLETE']
    approaches = [t for t, s in states if s == 'APPROACH']
    for c in completes:
        nxt = next((a for a in approaches if a > c), None)
        if nxt is None:
            continue
        source = next((src for t, src in reversed(ready) if t <= nxt), None)
        out.append(dict(G_s=round(nxt - c, 4), next_plan_source=source))
    import statistics
    def st(v):
        return None if not v else dict(n=len(v), median=round(statistics.median(v), 3), mean=round(statistics.mean(v), 3), max=round(max(v), 3))
    return dict(rows=out, batch_head=st([x['G_s'] for x in out if x['next_plan_source'] == 'BATCH_HEAD']),
                in_batch=st([x['G_s'] for x in out if x['next_plan_source'] != 'BATCH_HEAD']))


import re
_OBS = re.compile(r'e2e-([0-9a-f]{8})-\d+-')


def strip(x):
    """Records without run-specific fields; the frame counter inside observation ids normalised (each run's synthetic
    camera numbers its frames from its own start)."""
    if isinstance(x, dict):
        return {k: strip(v) for k, v in x.items() if k not in ('wall_s', 'worker', 'handed_over_utc_ns', 'writer', 'writer_pid')}
    if isinstance(x, list):
        return [strip(v) for v in x]
    if isinstance(x, str):
        return _OBS.sub(r'e2e-\1-N-', x)
    return x


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('runs', nargs='+'); ap.add_argument('--output', required=True)
    a = ap.parse_args()
    runs = [(r.split('=', 1)[0], pathlib.Path(r.split('=', 1)[1])) for r in a.runs]
    out = dict(rows=[], records={})
    for label, run in runs:
        rep = json.loads((run / 'e2e-report.json').read_text())
        m = rep['measurement']
        try:
            gaps = boundaries(run)
        except Exception as e:
            gaps = dict(error=str(e)[:200])
        out['rows'].append(dict(label=label, end=rep.get('end'), completed=rep.get('completed'), live_robot_stale=rep.get('live_robot_stale'),
                                gaps=gaps, perception_calls=rep.get('perception_calls'),
                                batches=[e for e in rep.get('job_events', []) if e.get('kind') == 'batch_ended'],
                                active=m['active'], moving=m['moving'], inactive=m['inactive'], per_active_window=m['per_active_window'],
                                gc_all=rep.get('gc_all', {}).get('by_generation')))
        task = head_task(run)
        recs = {}
        for name in ('record-only-audits.json', 'rejected-contact-evidence.json', 'complete-plan.json'):
            p = task / name if task else None
            recs[name] = json.loads(p.read_text()) if p and p.is_file() else None
        out['records'][label] = dict(task=str(task), worker=(recs['record-only-audits.json'] or {}).get('worker'),
                                     rejected_writer=(recs['rejected-contact-evidence.json'] or {}).get('writer', 'UI_THREAD'))
        out['records'][label]['_r'] = recs
    base = runs[0][0]
    for label, _ in runs[1:]:
        a0, a1 = out['records'][base]['_r'], out['records'][label]['_r']
        same_plan = (a0['complete-plan.json'] or {}).get('segments') is not None and \
            [s['package']['digest'] if 'digest' in s['package'] else s['package'].get('plan_id') for s in a0['complete-plan.json']['segments']] is not None
        out['records'][label]['same_record_only_results_as_' + base] = strip((a0['record-only-audits.json'] or {}).get('results')) == \
            strip((a1['record-only-audits.json'] or {}).get('results'))
        out['records'][label]['same_rejected_contact_records_as_' + base] = strip((a0['rejected-contact-evidence.json'] or {}).get('records')) == \
            strip((a1['rejected-contact-evidence.json'] or {}).get('records'))
        out['records'][label]['same_head_target_as_' + base] = ((a0['complete-plan.json'] or {}).get('target') or {}).get('id') == \
            ((a1['complete-plan.json'] or {}).get('target') or {}).get('id')
    for v in out['records'].values():
        v.pop('_r', None)
    pathlib.Path(a.output).write_text(json.dumps(out, ensure_ascii=False, indent=1, default=str))
    for r in out['rows']:
        print(r['label'], r['end'] and r['end'].get('reason'), r['completed'], 'stale', r['live_robot_stale'],
              'active tick', r['active']['cycle_tick_interval'], 'ticker', r['active']['ticker_20ms_gap'], 'gc>20ms', len(r['active']['gc']['over_20ms']))
    print(json.dumps(out['records'], ensure_ascii=False, indent=1)[:2000])


if __name__ == '__main__':
    main()
