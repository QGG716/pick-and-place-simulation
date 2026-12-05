"""Round 2, user decision D8: per-record comparison of two 0a runs (baseline vs concurrent_native_checks /
tcp_fk on), with the release region screens read from each record (points screened, speculative checks of
the grouped requests, wall time of the region screen). Reads the *-summary.json of summarize_0a.py and the
release-region-*.json files under <run>/rep1/<record>/<candidate>/."""
import argparse, json, statistics as st
from pathlib import Path


def summary_rows(path):
    return {r['record']: r for r in json.loads(Path(path).read_text())['rows']}


def region(run, record):
    points = speculative = 0
    wall = 0.
    for f in sorted((Path(run) / 'rep1' / record).glob('*/release-region-*.json')):
        d = json.loads(f.read_text())
        wall += d.get('wall_s', 0.)
        for row in d.get('screened', []):
            points += 1
            speculative += len(row.get('speculative_checks') or [])
    return dict(points=points, speculative_checks=speculative, wall_s=round(wall, 3))


def stats(values):
    return dict(n=len(values), median=round(st.median(values), 3), mean=round(st.mean(values), 3)) if values else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--baseline-run', required=True)
    ap.add_argument('--baseline-summary', required=True)
    ap.add_argument('--candidate-run', required=True)
    ap.add_argument('--candidate-summary', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    b, c = summary_rows(a.baseline_summary), summary_rows(a.candidate_summary)
    keys = ('entry_to_plan_ready_s', 'lane_plan_candidate_s', 'lin_retime_s')
    rows = []
    for rec in sorted(b):
        rb, rc = region(a.baseline_run, rec), region(a.candidate_run, rec)
        row = dict(record=rec, baseline_region=rb, candidate_region=rc)
        for k in keys:
            row[k] = dict(baseline=b[rec][k], candidate=c[rec][k], diff=round(c[rec][k] - b[rec][k], 3))
        row['region_wall_diff_s'] = round(rc['wall_s'] - rb['wall_s'], 3)
        rows.append(row)
    groups = {'all': rows, 'one_point_screened': [r for r in rows if r['baseline_region']['points'] <= 1],
              'several_points_screened': [r for r in rows if r['baseline_region']['points'] > 1]}
    agg = {}
    for name, rs in groups.items():
        agg[name] = {k: stats([r[k]['diff'] for r in rs]) for k in keys}
        agg[name]['region_wall_diff_s'] = stats([r['region_wall_diff_s'] for r in rs])
        agg[name]['speculative_checks'] = sum(r['candidate_region']['speculative_checks'] for r in rs)
        agg[name]['points'] = sum(r['candidate_region']['points'] for r in rs)
    out = dict(schema='eco65_d8_0a_per_record_v1', baseline=a.baseline_run, candidate=a.candidate_run,
               aggregates=agg, rows=rows)
    Path(a.out).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    for name, g in agg.items():
        print(name, json.dumps(g, ensure_ascii=False))


if __name__ == '__main__':
    main()
