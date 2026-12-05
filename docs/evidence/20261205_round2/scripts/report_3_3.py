"""Round 2 3.3: the tails of search.release_region_point and search.approach_line_check on a 0a set.
For the slowest 25 % of records of each: per record the region points tried, where each was rejected
(IK, loaded endpoint, loaded line, reach-over, layout clearance, empty-return line, plan/audit after the
screen) and the time of each step (native record elapsed_s); the approach line checks with their results.
Usage: report_3_3.py ROOT --output OUT.json   (ROOT/rep1/<record>/)"""
import argparse, collections, json, re, statistics
from pathlib import Path


def category(reason, result):
    if result and result.startswith('CHOSEN'):
        return 'CHOSEN'
    r = str(reason or '')
    for key, cat in (('NO_IK_SOLUTION_AT_THE_RELEASE', 'IK'), ('LOADED_ENDPOINT', 'LOADED_ENDPOINT'), ('TRANSFER_LINE_REACH_OVER', 'REACH_OVER'),
                     ('TRANSFER_LINE_LAYOUT', 'LAYOUT_CLEARANCE'), ('TRANSFER_LINE', 'LOADED_LINE'), ('RETURN_EMPTY_LINE', 'RETURN_LINE'),
                     ('WITHDRAW', 'WITHDRAW_IK'), ('J1', 'J1_DIRECTION'), ('CANCELLED', 'CANCELLED'), ('MINIMUM_ONLY', 'LAYOUT_MINIMUM_FALLBACK')):
        if key in r:
            return cat
    return 'PLAN_OR_AUDIT_AFTER_SCREEN' if r else ('NOT_REACHED' if not result else result)


def elapsed(path):
    try:
        j = json.loads(path.read_text()); return float(j.get('elapsed_s') or 0.)
    except Exception:
        return None


ap = argparse.ArgumentParser(); ap.add_argument('root'); ap.add_argument('--output', required=True); a = ap.parse_args()
records = []
for d in sorted(Path(a.root).glob('rep1/*/')):
    t = d / 'timing-replay.json'
    if not t.exists():
        continue
    ev = json.loads(t.read_text())['events']
    span = lambda n: [e['duration_s'] for e in ev if e.get('name') == n and e.get('start_monotonic_s') is not None]
    rec = dict(record=d.name, release_region_point_s=sum(span('search.release_region_point')), release_points_screened=len(span('search.release_region_point')),
               approach_line_check_s=sum(span('search.approach_line_check')), approach_line_checks=len(span('search.approach_line_check')),
               candidates=[])
    for c in sorted(x for x in d.iterdir() if x.is_dir() and re.search(r'-\d+$', x.name)):
        row = dict(candidate=c.name.rsplit('-', 1)[-1], target=c.name.rsplit('-', 1)[0][-10:], regions=[], approach_lines=[])
        for f in sorted(c.glob('release-region-*.json')):
            if f.name.endswith('-native.json'):
                continue
            j = json.loads(f.read_text()); prof = j.get('profile', '').lower()
            pts = []
            for s in j.get('screened', []):
                tag = f"{prof}-{s['order']}"
                steps = {k: elapsed(c / f'release-region-{k}-{tag}-native.json') for k in ('ik', 'loaded', 'transfer-line', 'return-line', 'withdraw-ik')}
                pts.append(dict(point=s['point'], order=s['order'], rejected_at=category(s.get('reason'), s.get('result')),
                                reason=str(s.get('reason'))[:160] if s.get('reason') else None,
                                step_s={k: round(v, 4) for k, v in steps.items() if v is not None}))
            row['regions'].append(dict(profile=j.get('profile'), result=j.get('result'), wall_s=j.get('wall_s'), points=pts))
        for f in sorted(c.glob('*approach-line*-native.json')):
            j = json.loads(f.read_text()); res = j.get('result') or {}
            row['approach_lines'].append(dict(record=f.name[:-12], elapsed_s=j.get('elapsed_s'), clear=bool(res.get('native_valid') and res.get('legacy_intersection_valid')),
                                              failure=(res.get('path_failure') or res.get('failure') or {}).get('reason') if isinstance(res.get('path_failure') or res.get('failure'), dict) else None))
        if row['regions'] or row['approach_lines']:
            rec['candidates'].append(row)
    pts = [p for c in rec['candidates'] for r in c['regions'] for p in r['points']]
    rec['points_tried'] = len(pts)
    rec['rejected_at'] = dict(collections.Counter(p['rejected_at'] for p in pts))
    rec['step_time_s'] = {k: round(sum(p['step_s'].get(k, 0.) for p in pts), 3) for k in ('ik', 'loaded', 'transfer-line', 'return-line', 'withdraw-ik')}
    lines = [l for c in rec['candidates'] for l in c['approach_lines']]
    rec['approach_line_native_s'] = round(sum(l['elapsed_s'] or 0. for l in lines), 3)
    rec['approach_lines_clear'] = sum(l['clear'] for l in lines); rec['approach_lines_blocked'] = sum(not l['clear'] for l in lines)
    records.append(rec)


def tail(key):
    xs = sorted(records, key=lambda r: -r[key]); n = max(1, round(len(xs) * .25))
    return [x['record'] for x in xs[:n]]


out = dict(records=len(records),
           release_region_point=dict(median_s=statistics.median(r['release_region_point_s'] for r in records),
                                     mean_s=statistics.mean(r['release_region_point_s'] for r in records), slowest_25pct=tail('release_region_point_s')),
           approach_line_check=dict(median_s=statistics.median(r['approach_line_check_s'] for r in records),
                                    mean_s=statistics.mean(r['approach_line_check_s'] for r in records), slowest_25pct=tail('approach_line_check_s')),
           all_rejections=dict(collections.Counter(k for r in records for k, v in r['rejected_at'].items() for _ in range(v))),
           detail={r['record']: r for r in records if r['record'] in set(tail('release_region_point_s')) | set(tail('approach_line_check_s'))},
           summary_rows=[{k: r[k] for k in ('record', 'release_region_point_s', 'release_points_screened', 'points_tried', 'rejected_at', 'step_time_s',
                                             'approach_line_check_s', 'approach_line_checks', 'approach_lines_clear', 'approach_lines_blocked')} for r in records])
Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False, default=str))
print(json.dumps({k: out[k] for k in ('records', 'release_region_point', 'approach_line_check', 'all_rejections')}, ensure_ascii=False, indent=1))
