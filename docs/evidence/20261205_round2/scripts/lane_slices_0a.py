"""Round 2 section 4 step 1, in-process lane slices: timing of the 25 0a records with the slices on, from queues
q20261206e (SEGMENT, dev16), q20261206f (SEGMENT + DETACH_TRANSFER, dev17) and q20261206g (all three, dev18),
paired per record against both switch-off baselines (baseline-dev16 in queue e, baseline-dev17 in queue f).
Reads <run>-summary.json (summarize_0a.py), <run>-critical-path.json (critical_path_4_1.py) and, for the release
region threads, every record's timing-replay.json (native.request events grouped by op, payload layout clearance).
Usage: python lane_slices_0a.py QUEUE_ROOT --out OUT.json"""
import argparse, collections, json, math, statistics as st
from pathlib import Path

RUNS = {'baseline-dev16': 'q20261206e-9ff6312/0a-baseline-dev16', 'seg': 'q20261206e-9ff6312/0a-seg',
        'baseline-dev17': 'q20261206f-091df30/0a-baseline-dev17', 'segdt': 'q20261206f-091df30/0a-segdt',
        'segdtrp': 'q20261206g-091df30/0a-segdtrp'}
STAGES = ('entry_to_plan_ready_s', 'search_box_s', 'lane_plan_candidate_s', 'release_region_points_s',
          'prepare_send_s', 'lin_retime_s', 'payload_layout_clearance_s', 'verify_candidate_s', 'wait_audits_s')
LANE = ('lane_wall_s', 'lane_native_handled_s', 'lane_ipc_overhead_s', 'lane_python_s', 'lane_requests')


def p95(v):
    v = sorted(v)
    return v[min(len(v) - 1, int(math.ceil(.95 * len(v))) - 1)]


def region(run_dir, record):
    p = next((run_dir / 'rep1' / record).rglob('timing-replay.json'))
    ev = [e for e in json.loads(p.read_text())['events'] if e.get('duration_s') is not None]
    ops = collections.defaultdict(lambda: dict(n=0, duration_s=0., handled_s=0., request_mb=0.))
    for e in ev:
        if e['name'] == 'native.request' and (e.get('thread') or '').startswith('release-region'):
            o = ops[e.get('op')]
            o['n'] += 1; o['duration_s'] += e['duration_s']
            o['handled_s'] += (e.get('native') or {}).get('handled_s') or 0.
            o['request_mb'] += (e.get('request_bytes') or 0) / 1e6
    pl = [e for e in ev if e['name'] == 'search.payload_layout_clearance']
    pts = [e for e in ev if e['name'] == 'search.release_region_point']
    return dict(points=len(pts), points_sum_s=round(sum(e['duration_s'] for e in pts), 3),
                payload_layout_clearance=dict(n=len(pl), sum_s=round(sum(e['duration_s'] for e in pl), 3)),
                ops={k: {kk: round(vv, 3) for kk, vv in v.items()} for k, v in ops.items()})


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('queue_root'); ap.add_argument('--out', required=True)
    a = ap.parse_args()
    root = Path(a.queue_root)
    S = {k: {r['record']: r for r in json.loads((root / (v + '-summary.json')).read_text())['rows']} for k, v in RUNS.items()}
    C = {k: {r['record']: r for r in json.loads((root / (v + '-critical-path.json')).read_text())['rows']} for k, v in RUNS.items()}
    records = sorted(S['baseline-dev16'])
    runs = {}
    for k in RUNS:
        runs[k] = {s: dict(median=round(st.median([S[k][r][s] for r in records]), 3), p95=round(p95([S[k][r][s] for r in records]), 3))
                   for s in STAGES}
        runs[k].update({s: round(st.median([C[k][r][s] for r in records]), 3) for s in LANE})
    paired = {}
    for k in ('seg', 'segdt', 'segdtrp', 'baseline-dev17'):
        for base in ('baseline-dev16', 'baseline-dev17'):
            if k == base:
                continue
            row = {}
            for s in STAGES:
                d = [S[k][r][s] - S[base][r][s] for r in records]
                row[s] = dict(median=round(st.median(d), 3), mean=round(st.mean(d), 3), faster=sum(x < 0 for x in d))
            for s in LANE:
                d = [C[k][r][s] - C[base][r][s] for r in records]
                row[s] = dict(median=round(st.median(d), 3), mean=round(st.mean(d), 3))
            paired[f'{k}_vs_{base}'] = row
    many = [r for r in records if S['baseline-dev16'][r]['release_region_points_s'] > 4.]
    many_points = {k: {r: dict(release_region_points_s=round(S[k][r]['release_region_points_s'], 3),
                                region=region(root / RUNS[k], r)) for r in many} for k in ('baseline-dev17', 'segdt', 'segdtrp')}
    out = dict(schema='eco65_lane_slices_0a_v1', queue_root=str(root), runs=RUNS, records=len(records),
               per_run=runs, paired=paired, many_region_point_records=many, many_points=many_points)
    Path(a.out).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    for k, v in paired.items():
        print(k, 'entry', v['entry_to_plan_ready_s'], 'lane python', v['lane_python_s'], 'ipc', v['lane_ipc_overhead_s'])


if __name__ == '__main__':
    main()
