"""Round 4: per-record paired comparison of 0a runs against one baseline run (round 1.2 measurement rule).

For each candidate run: entry -> PLAN_READY and the critical-path segments (critical_path_4_1.py output) as
per-record differences candidate - baseline, median / p95 / mean, for all records and split into
"first release-region point passes" (the baseline record screened at most one release-region point) and
"several points tried". Also the identity verdict from <run>-vs-base.json when present.
Usage: paired_0a.py --queue Q --baseline 0a-base --runs 0a-s_seg 0a-s_dt ... --output out.json
"""
import argparse, json, math, statistics as st
from pathlib import Path

KEYS = ('entry_to_plan_ready_s', 'search_box_s', 'before_search_s', 'contact_candidates_s', 'endpoint_screen_s',
        'lane_plan_candidate_s', 'release_region_points_s', 'lin_retime_s', 'prepare_send_s', 'turn_screen_s',
        'verify_candidate_s', 'wait_audits_s', 'audit_work_s')
CP = ('search_s', 'candidates_wall_s', 'screen_wall_s', 'lane_wall_s', 'lane_native_handled_s', 'lane_ipc_overhead_s',
      'lane_python_s', 'verify_wall_s', 'handoff_s')


def p95(v):
    v = sorted(v)
    return v[min(len(v) - 1, math.ceil(.95 * len(v)) - 1)]


def stats(v):
    v = [x for x in v if x is not None]
    if not v:
        return None
    return dict(n=len(v), median=round(st.median(v), 3), p95=round(p95(v), 3), mean=round(st.mean(v), 3),
                faster=sum(1 for x in v if x < 0))


def points(run, record):
    n = 0
    for f in sorted((Path(run) / 'rep1' / record).glob('*/release-region-*.json')):
        n += len(json.loads(f.read_text()).get('screened', []))
    return n


def load(queue, name):
    s = {r['record']: r for r in json.loads((queue / f'{name}-summary.json').read_text())['rows']}
    c = {r['record']: r for r in json.loads((queue / f'{name}-critical-path.json').read_text())['rows']}
    return s, c


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--queue', required=True)
    ap.add_argument('--baseline', default='0a-base')
    ap.add_argument('--runs', nargs='+', required=True)
    ap.add_argument('--output', required=True)
    a = ap.parse_args()
    q = Path(a.queue)
    bs, bc = load(q, a.baseline)
    base_points = {r: points(q / a.baseline, r) for r in bs}
    groups = {'all': sorted(bs), 'first_point_passes': sorted(r for r in bs if base_points[r] <= 1),
              'several_points': sorted(r for r in bs if base_points[r] > 1)}
    out = dict(schema='eco65_round4_paired_0a_v1', queue=str(q), baseline=a.baseline, base_points=base_points,
               groups={k: len(v) for k, v in groups.items()},
               baseline_absolute={k: stats([bs[r][k] for r in bs]) for k in KEYS}, runs={})
    for name in a.runs:
        cs, cc = load(q, name)
        verdict = None
        vb = q / f'{name}-vs-base.json'
        if vb.exists():
            v = json.loads(vb.read_text())
            verdict = {k: v[k] for k in v if k in ('identical', 'different', 'records', 'summary')} or None
        res = dict(absolute={k: stats([cs[r][k] for r in cs]) for k in KEYS}, identity=verdict, paired={})
        for g, recs in groups.items():
            recs = [r for r in recs if r in cs]
            res['paired'][g] = {**{k: stats([cs[r][k] - bs[r][k] for r in recs]) for k in KEYS},
                                **{'cp.' + k: stats([cc[r][k] - bc[r][k] for r in recs if r in cc and r in bc]) for k in CP}}
        out['runs'][name] = res
    Path(a.output).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    for name, res in out['runs'].items():
        for g in groups:
            p = res['paired'][g]
            print(f"{name:18s} {g:20s} plan {p['entry_to_plan_ready_s']}  lane {p['lane_plan_candidate_s']}")


if __name__ == '__main__':
    main()
