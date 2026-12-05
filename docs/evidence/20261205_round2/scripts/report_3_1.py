"""Round 2 3.1 report from a 0a replay set: (a) the steps before the search (plan_cycle.pre.* laps when present,
native requests, the unattributed rest), (b) evidence on disk before PLAN_READY: the files written before the
plan record (mtime <= complete plan), their count and size by kind, the plan record write and the evidence flush.
Usage: report_3_1.py ROOT --output OUT.json   (ROOT/rep1/<record>/)"""
import argparse, collections, json, statistics
from pathlib import Path

AFTER = ('-mast-', '-target-cup-', 'record-only-audits', 'rejected-contact', 'timing-', 'replay-report', 'planning-task-lifecycle',
         'complete-plan-NOT-EXECUTABLE', 'tail-measurement')


def kind(name):
    for k in ('-native.json', '-sent-check.json', 'scene-upload', 'native-scene', '-probe-path.npy', '-candidates.json',
              'target-world', 'payload-rest-check', 'release-endpoint', 'complete-plan'):
        if k in name:
            return k.strip('-')
    return 'other'


ap = argparse.ArgumentParser(); ap.add_argument('root'); ap.add_argument('--output', required=True); a = ap.parse_args()
pre = collections.defaultdict(list); total = []; files = []; spans = collections.defaultdict(list)
for d in sorted(Path(a.root).glob('rep1/*/')):
    t = d / 'timing-replay.json'
    if not t.exists():
        continue
    j = json.loads(t.read_text()); ev = sorted((e for e in j['events'] if e.get('start_monotonic_s') is not None), key=lambda e: e['start_monotonic_s'])
    entry = next(e for e in ev if e['name'] == 'replay.plan_cycle_entry'); sb = next((e for e in ev if e['name'] == 'plan_cycle.search_box'), None)
    if sb is None:
        continue
    t0, t1 = entry['start_monotonic_s'], sb['start_monotonic_s']; total.append(t1 - t0)
    acc = collections.Counter()
    for e in ev:
        if t0 <= e['start_monotonic_s'] < t1 and e['name'] != 'replay.plan_cycle_entry':
            acc[e['name'] if e['name'].startswith('plan_cycle.pre.') else ('native.request' if e['name'] == 'native.request' else 'other_spans')] += \
                min(e['duration_s'], t1 - e['start_monotonic_s'])
    laps = sum(v for k, v in acc.items() if k.startswith('plan_cycle.pre.'))
    acc['unattributed_after_laps' if laps else 'unattributed'] = (t1 - t0) - laps - (0 if laps else acc['native.request'] + acc['other_spans'])
    for k, v in acc.items():
        pre[k].append(v)
    for e in ev:
        if e['name'] in ('plan_record.write', 'plan_cycle.evidence_flush', 'prepare_plan.cycle_ready', 'authority.register_digest'):
            spans[e['name']].append(e['duration_s'])
    plan = next((p for p in d.glob('complete-plan-arrays')), None)
    marker = max((p.stat().st_mtime for p in d.glob('complete-plan*') if p.is_file()), default=None)
    rows = []
    for p in d.rglob('*'):
        if p.is_file() and not any(x in p.name for x in AFTER):
            rows.append((p.relative_to(d).as_posix(), p.stat().st_size))
    files.append(dict(record=d.name, count=len(rows), bytes=sum(s for _, s in rows),
                      by_kind={k: dict(count=sum(1 for n, _ in rows if kind(n) == k), bytes=sum(s for n, s in rows if kind(n) == k))
                               for k in sorted({kind(n) for n, _ in rows})},
                      largest=sorted(rows, key=lambda x: -x[1])[:5]))
med = lambda v: statistics.median(v) if v else None
out = dict(pre_search=dict(median_s=med(total), mean_s=statistics.mean(total) if total else None,
                           parts={k: dict(median_s=med(v), mean_s=sum(v) / len(total)) for k, v in sorted(pre.items(), key=lambda x: -sum(x[1]))}),
           evidence=dict(spans={k: dict(median_s=med(v), mean_s=statistics.mean(v), count_per_record=len(v) / max(1, len(total))) for k, v in spans.items()},
                         files_before_plan_ready=dict(median_count=med([f['count'] for f in files]), median_bytes=med([f['bytes'] for f in files])),
                         records=files))
Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False)); print(json.dumps(dict(pre_search=out['pre_search'], files=out['evidence']['files_before_plan_ready'], spans=out['evidence']['spans']), ensure_ascii=False, indent=1))
