"""0f summary (2026-12-04): batch feasibility runs (tools/batch_feasibility.py outputs, one folder per record).

Per run set: queue sizes, batch sizes, stop reasons, per-carton planning time (by position in the batch), the
first-in-order targets skipped by carton 1 (the planner chose a later target of the queue), carton >= 2 failure
classes (stage and rejection), fast-tier outcomes, 5f precheck rejections and 5d job-cache statistics.
Usage: python summarize_0f.py NAME=DIR [NAME=DIR ...] --output OUT.json
"""
import argparse, collections, json, re, statistics
from pathlib import Path


def stats(xs):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    p95 = xs[min(len(xs) - 1, int(round(.95 * (len(xs) - 1))))]
    return dict(n=len(xs), median=round(statistics.median(xs), 3), p95=round(p95, 3), max=round(xs[-1], 3))


def failure_class(error):
    if not error:
        return None
    m = re.search(r"'reason': '([A-Z_]+)'", error)
    stage = re.search(r'NO_COMPLETE_FEASIBLE_SINGLE_CARTON_PLAN: ([a-z_]+:[A-Z_]+)', error)
    head = stage.group(1) if stage else error.split(':', 1)[0]
    return head + (':' + m.group(1) if m else '')


def summarize(folder):
    rows = []
    for f in sorted(Path(folder).glob('*/batch-feasibility.json')):
        j = json.loads(f.read_text())
        rows.append((f.parent.name, j))
    cartons = collections.defaultdict(list); failures = collections.Counter(); fast = collections.Counter()
    skipped = []; precheck = collections.Counter(); cache = []
    for name, j in rows:
        for c in j['cartons']:
            cartons[c['carton']].append(c['planning_s'] if c['outcome'] == 'PLAN_READY' else None)
            if c['outcome'] != 'PLAN_READY':
                failures[(c['carton'], failure_class(c.get('error')))] += 1
            if c['carton'] == 1 and c.get('skipped_before'):
                skipped.append(dict(record=name, skipped=c['skipped_before'], planning_s=round(c['planning_s'], 3)))
            for t in ((c.get('fast_planning') or {}).get('targets') or []):
                fast[(c['carton'], t.get('result'))] += 1
            if c['outcome'] != 'PLAN_READY' and (c.get('fast_planning') is None) and 'FAST_TIER' in str(c.get('error')):
                fast[(c['carton'], 'FAST_TIER_IN_ERROR')] += 1
        for p in Path(folder, name).rglob('*-end-precheck.json'):
            precheck[json.loads(p.read_text()).get('result')] += 1
        if j.get('job_cache'):
            cache.append(dict(record=name, **{k: j['job_cache'].get(k) for k in ('hits', 'misses', 'stored', 'verified', 'verify')}))
    all_s = collections.defaultdict(list)
    for name, j in rows:
        for c in j['cartons']:
            all_s[c['carton']].append(c['planning_s'])
    return dict(frames=len(rows), queue_sizes=collections.Counter(len(j['queue']) for _, j in rows),
                batch_sizes=collections.Counter(j['batch_size'] for _, j in rows),
                stops=collections.Counter(j['stop'] for _, j in rows),
                planning_s_plan_ready={k: stats([x for x in v if x is not None]) for k, v in sorted(cartons.items())},
                planning_s_all={k: stats(v) for k, v in sorted(all_s.items())},
                failures={f'carton{k[0]}:{k[1]}': n for k, n in failures.most_common()},
                carton1_skipped_first_targets=skipped,
                fast_tier={f'carton{k[0]}:{k[1]}': n for k, n in sorted(fast.items(), key=str)},
                detach_end_precheck=dict(precheck),
                job_cache=dict(records=cache, hits=sum(c['hits'] or 0 for c in cache), misses=sum(c['misses'] or 0 for c in cache),
                               verified=sum(c['verified'] or 0 for c in cache)) if cache else None)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('sets', nargs='+'); ap.add_argument('--output', required=True)
    a = ap.parse_args()
    out = {}
    for item in a.sets:
        name, folder = item.split('=', 1)
        out[name] = summarize(folder)
    Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False, default=str))
    for name, s in out.items():
        print(name, json.dumps({k: s[k] for k in ('frames', 'batch_sizes', 'stops', 'planning_s_plan_ready', 'failures', 'fast_tier',
                                                  'detach_end_precheck')}, ensure_ascii=False, default=str))


if __name__ == '__main__':
    main()
