"""0b (2026-12-04): first-choice targets that failed, on current-layout records (the 0a baseline runs).

The 11-23 frames do not fit the current layout (LAYOUT_REGISTRATION_MISMATCH / no measurable box), so 0b uses
the 0a baseline replays (381e8c2, current field variant, 25 records x 5): every run whose plan_cycle searched a
target that failed before the accepted one. Per failed target: the search_box time spent on it, the failure
reason class (first stage and rejection), the spans inside its search window, and what the early-reject question
of 5f needs (was the rejection decided by the detach end / sent path or by the release region?).
Usage: python summarize_0b.py RUN_ROOT [RUN_ROOT...] --output OUT.json   (RUN_ROOT holds rep*/<task>/)
"""
import argparse, collections, json, re, statistics
from pathlib import Path


def classify(reason):
    stage = reason.split(':', 1)[0]
    m = re.search(r"'reason': '([A-Z_]+)'", reason) or re.search(r'([A-Z][A-Z_]{8,})', reason)
    return stage, (m.group(1) if m else None)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('roots', nargs='+'); ap.add_argument('--output', required=True)
    a = ap.parse_args()
    rows = []
    for root in a.roots:
        for rep in sorted(Path(root).glob('rep*')):
            for run in sorted(p for p in rep.iterdir() if p.is_dir()):
                rf, tf = run / 'replay-report.json', run / 'timing-replay.json'
                if not rf.exists() or not tf.exists():
                    continue
                report = json.loads(rf.read_text()); failures = report.get('failures') or []
                if not failures:
                    continue
                events = json.loads(tf.read_text())['events']
                boxes = [e for e in events if e['name'] == 'plan_cycle.search_box']
                for f in failures:
                    box = next((e for e in boxes if e.get('target') == f['target']), None)
                    stage, why = classify(f['reason'])
                    spans = collections.defaultdict(float)
                    if box:
                        t0, t1 = box['start_monotonic_s'], box['start_monotonic_s'] + box['duration_s']
                        for e in events:
                            if e['name'].startswith(('search.', 'lane.', 'pipeline.', 'plan.')) and t0 <= e['start_monotonic_s'] < t1:
                                spans[e['name']] += e['duration_s']
                    rows.append(dict(run=f'{rep.name}/{run.name}', target=f['target'][-8:], candidate=f.get('candidate'),
                                     stage=stage, rejection=why, search_box_s=box and box['duration_s'],
                                     spans={k: round(v, 3) for k, v in sorted(spans.items(), key=lambda x: -x[1])[:8]},
                                     reason=f['reason'][:600]))
    by = collections.defaultdict(list)
    for r in rows:
        by[(r['stage'], r['rejection'])].append(r)
    summary = []
    for (stage, why), rs in sorted(by.items(), key=lambda x: -len(x[1])):
        ts = [r['search_box_s'] for r in rs if r['search_box_s'] is not None]
        summary.append(dict(stage=stage, rejection=why, count=len(rs), records=sorted({r['run'].split('/')[1][:8] for r in rs}),
                            search_box_s=dict(median=round(statistics.median(ts), 3), max=round(max(ts), 3)) if ts else None))
    out = dict(schema='eco65_0b_first_target_failures_v1', roots=[str(Path(r).name) for r in a.roots], failed_targets=len(rows),
               runs_with_failures=len({r['run'] for r in rows}), summary=summary, rows=rows,
               scope='MEASUREMENT_ONLY_SAVED_RECORDS_NO_DEVICE')
    Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps(dict(failed_targets=len(rows), runs=out['runs_with_failures'], summary=summary), indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
