"""0a summary (2026-12-03): planning time of the replays split along the planning task's critical path.

Each replay's timing-replay.json: the production plan_cycle entry (replay.plan_cycle_entry) is cut
into sequential parts of the planning-task thread: before the search (build, binding, layout start
check, worker begin), search_box (inside it: contact candidates, endpoint screen, the candidate lane:
segment planning + send preparation, release-region search, detach/transfer turn screen, payload
layout clearance, approach-line checks, then waiting for audits / verify), record-only audits
(target_cup_record, mast_record), register, evidence flush + plan record, Cycle.ready, rest.
Concurrent audit/scene workers are reported as work sums (not wall). Runs listed in the
interference log windows are flagged. Usage: summarize_0a.py ROOT [--interference LOG] --output OUT
"""
import argparse, json, statistics
from collections import defaultdict
from pathlib import Path


def clock_s(text):
    h, m, s = map(int, text.split(':')); return h * 3600 + m * 60 + s


def stats(xs):
    xs = sorted(x for x in xs if x is not None)
    if not xs: return None
    return dict(n=len(xs), median=round(statistics.median(xs), 3), p95=round(xs[min(len(xs) - 1, int(round(.95 * (len(xs) - 1))))], 3),
                max=round(xs[-1], 3), mean=round(sum(xs) / len(xs), 3))


def run(path):
    d = json.loads(path.read_text()); ev = [e for e in d['events'] if e.get('start_monotonic_s') is not None]
    entry = next(e for e in ev if e['name'] == 'replay.plan_cycle_entry'); t0 = entry['start_monotonic_s']; T = entry['duration_s']
    inside = [e for e in ev if t0 - 1e-3 <= e['start_monotonic_s'] <= t0 + T]
    task = [e for e in inside if e['thread'].startswith('planning-task')]
    tot = lambda name, es=inside: sum(e['duration_s'] for e in es if e['name'] == name)
    search = [e for e in task if e['name'] == 'plan_cycle.search_box']
    s0 = min((e['start_monotonic_s'] for e in search), default=t0 + T)
    s1 = max((e['start_monotonic_s'] + e['duration_s'] for e in search), default=s0)
    lane = [e for e in inside if e['thread'].startswith(('candidate', 'release-region', 'screen-lane'))]
    row = dict(record=path.parent.name, rep=path.parent.parent.name, entry_to_plan_ready_s=T,
               before_search_s=s0 - t0, search_box_s=sum(e['duration_s'] for e in search),
               targets_searched=len(search),
               contact_candidates_s=tot('search.contact_candidates'), endpoint_screen_s=tot('search.screen_candidate'),
               lane_plan_candidate_s=tot('lane.plan_candidate'),
               release_region_points_s=tot('search.release_region_point', lane), approach_line_checks_s=tot('search.approach_line_check', lane),
               payload_layout_clearance_s=tot('search.payload_layout_clearance'), turn_screen_s=tot('plan.detach_transfer_turn_screen'),
               prepare_send_s=tot('plan.prepare_send_search'), lin_retime_s=tot('plan.lin_retime'),
               holding_postcheck_s=tot('holding.wait_started_postcheck'),
               verify_candidate_s=tot('main.verify_candidate'), wait_audits_s=tot('pipeline.wait_audits'),
               record_only_target_cup_s=tot('plan_cycle.target_cup_record', task), record_only_mast_s=tot('plan_cycle.mast_record', task),
               register_s=tot('plan_cycle.register', task), evidence_flush_s=tot('plan_cycle.evidence_flush', task),
               cycle_ready_s=tot('prepare_plan.cycle_ready'),
               audit_work_s=tot('pipeline.audit_chunk'), native_request_work_s=tot('native.request'), gc_pause_s=tot('python.gc_pause'),
               worker_prewarm_s=tot('replay.worker_prewarm', ev), observe_planner_build_s=tot('observe.planner_build', ev))
    row['after_search_s'] = t0 + T - s1
    row['rest_after_search_s'] = row['after_search_s'] - sum(row[k] for k in ('record_only_target_cup_s', 'record_only_mast_s', 'register_s',
                                                                                 'evidence_flush_s', 'cycle_ready_s'))
    report = json.loads((path.parent / 'replay-report.json').read_text())
    pce = report.get('plan_cycle_entry') or {}
    row.update(outcome=pce.get('outcome'), candidate_index=pce.get('candidate_index'),
               wall_utc_mtime=path.stat().st_mtime)
    return row


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('root'); ap.add_argument('--interference'); ap.add_argument('--output', required=True)
    a = ap.parse_args()
    rows = [run(p) for p in sorted(Path(a.root).glob('rep*/*/timing-replay.json'))]
    windows = []
    if a.interference and Path(a.interference).exists():
        import time as _t
        for line in Path(a.interference).read_text().splitlines():
            part = line.split()[0]
            if '-' in part and part.count(':') >= 2:
                lo, hi = part.split('-', 1)
                windows.append((clock_s(lo), clock_s(hi) if hi else clock_s(lo) + 1800))
    import time as _t
    for r in rows:
        lt = _t.localtime(r['wall_utc_mtime']); end = lt.tm_hour * 3600 + lt.tm_min * 60 + lt.tm_sec; start = end - 120
        r['interfered'] = any(not (hi < start or lo > end) for lo, hi in windows)
    keys = [k for k in rows[0] if k.endswith('_s') and k not in ('wall_utc_mtime',)]
    clean = [r for r in rows if not r['interfered']]
    summary = {}
    for name, rs in (('all', rows), ('clean', clean)):
        if not rs: continue
        total = statistics.median([r['entry_to_plan_ready_s'] for r in rs])
        summary[name] = {k: dict(stats([r[k] for r in rs]), share_of_median_total=round(statistics.median([r[k] for r in rs]) / total, 3)) for k in keys}
        summary[name]['outcomes'] = dict(defaultdict(int, {o: sum(1 for r in rs if r['outcome'] == o) for o in {r['outcome'] for r in rs}}))
    per_record = defaultdict(list)
    for r in rows: per_record[r['record']].append(r['entry_to_plan_ready_s'])
    out = dict(schema='eco65_0a_planning_breakdown_v1', runs=len(rows), clean_runs=len(clean), summary=summary,
               per_record={k: stats(v) for k, v in sorted(per_record.items())}, rows=rows)
    Path(a.output).write_text(json.dumps(out, indent=1))
    s = summary.get('clean') or summary['all']
    for k in keys:
        print(f"{k:32s} median {s[k]['median']:7.3f}  p95 {s[k]['p95']:7.3f}  max {s[k]['max']:7.3f}  share {s[k]['share_of_median_total']:.3f}")
    print('runs', len(rows), 'clean', len(clean), s['outcomes'])


if __name__ == '__main__':
    main()
