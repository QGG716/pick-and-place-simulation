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


def strip(x):
    if isinstance(x, dict):
        return {k: strip(v) for k, v in x.items() if k not in ('wall_s', 'worker', 'handed_over_utc_ns', 'writer', 'writer_pid')}
    if isinstance(x, list):
        return [strip(v) for v in x]
    return x


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('runs', nargs='+'); ap.add_argument('--output', required=True)
    a = ap.parse_args()
    runs = [(r.split('=', 1)[0], pathlib.Path(r.split('=', 1)[1])) for r in a.runs]
    out = dict(rows=[], records={})
    for label, run in runs:
        rep = json.loads((run / 'e2e-report.json').read_text())
        m = rep['measurement']
        out['rows'].append(dict(label=label, end=rep.get('end'), completed=rep.get('completed'), live_robot_stale=rep.get('live_robot_stale'),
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
