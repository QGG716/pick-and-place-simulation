"""Round 4 goal table (task section 5), same method as round 3's table (docs/evidence/20261206_round3/README.md):

  batch head  = detection + segmentation + (segmentation arrives -> scene ready) + planning (entry -> PLAN_READY, 0a) + pre-execute,
                summed frame by frame (the 25 0a records; the perception path measured on the same frame, median of its repeats)
  in-batch    = fake-IO end-to-end job (tools/e2e_fake_io_job.py): a cycle's COMPLETE -> the next in-batch cycle's APPROACH, with the
                preplan's own planning time (planning process, while the previous carton moves) next to it
  per carton  = (batch head x batches + in-batch gap x in-batch cartons) / cartons, with 0f's batch proportions

  --percep NAME=FILE   tools/perception_path_bench.py output (task 2.1)
  --plan NAME=DIR      0a run folder (its NAME-summary.json next to it)
  --batch NAME=DIR     0f run folder (batch proportions; planning times shown as measured)
  --e2e NAME=DIR       tools/e2e_fake_io_job.py output folder
  --head NAME PERCEP PLAN E2E BATCH   one column of the table (names given above); repeatable

Stages not re-measured in round 4 keep round 3's sources (detection + segmentation 0.61 s and pre-execute 0.02 s, task 1.1).
"""
import argparse, importlib.util, json, statistics
from pathlib import Path

DETECTION_S = 0.61    # task 1.1 / round 3 table (remote GPU, model input unchanged, not re-measured)
PRE_EXECUTE_S = 0.02  # task 1.1 / round 3 table (fake IO, not re-measured)
_spec = importlib.util.spec_from_file_location('compare_e2e', Path(__file__).resolve().parents[2] / '20261206_round3/scripts/compare_e2e.py')
compare_e2e = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(compare_e2e)


def stats(xs):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    p95 = xs[min(len(xs) - 1, int(round(.95 * (len(xs) - 1))))]
    return dict(n=len(xs), median=round(statistics.median(xs), 3), p95=round(p95, 3), mean=round(statistics.mean(xs), 3))


def fmt(s):
    if not s:
        return '—'
    return ' / '.join('—' if s.get(k) is None else f"{s[k]:.3f}" for k in ('median', 'p95', 'mean'))


def percep(path):
    j = json.loads(Path(path).read_text())
    per = {}
    for r in j['rows']:
        per.setdefault(r['record'][:8], []).append(r['arrival_to_scene_ready_s'])
    return dict(file=str(path), summary=j['summary']['arrival_to_scene_ready_s'], machine=j.get('machine'),
                per_record={k: statistics.median(v) for k, v in per.items()})


def plan(folder):
    folder = Path(folder)
    j = json.loads(folder.with_name(folder.name + '-summary.json').read_text())
    per = {}
    for r in j['rows']:
        per.setdefault(r['record'][:8], []).append(r['entry_to_plan_ready_s'])
    return dict(folder=str(folder), summary=stats([statistics.median(v) for v in per.values()]),
                per_record={k: statistics.median(v) for k, v in per.items()}, clean_runs=j.get('clean_runs'), runs=j.get('runs'))


def batch(folder):
    head, inner, ready = [], [], [0, 0]
    for f in sorted(Path(folder).glob('*/batch-feasibility.json')):
        for c in json.loads(f.read_text())['cartons']:
            (head if c['carton'] == 1 else inner).append(c['planning_s'] if c['outcome'] == 'PLAN_READY' else None)
            ready[c['carton'] != 1] += c['outcome'] == 'PLAN_READY'
    return dict(folder=str(folder), head_planning=stats(head), inbatch_preplan=stats(inner), heads=len(head), inbatch=len(inner),
                heads_ready=ready[0], inbatch_ready=ready[1])


def e2e(folder):
    """Gaps (round 3 compare_e2e.boundaries) and, per task, the perception / planning durations from its events; the job's
    first task (warm-up of every pool and cache) is listed apart from the later batch heads."""
    folder = Path(folder)
    gaps = compare_e2e.boundaries(folder)
    heads, pre = [], []
    for ev_file in folder.glob('records/*/events.jsonl'):
        ev = [e for e in (json.loads(l) for l in ev_file.read_text().splitlines()) if e['kind'] != 'robot_status']
        dur = {e['kind']: e['duration_s'] for e in ev if e.get('duration_s') is not None}
        if any(e['kind'] == 'batch_preplan' for e in ev):
            pre.append((ev[0]['host_monotonic_s'], dur.get('planning')))
        else:
            heads.append((ev[0]['host_monotonic_s'], dur.get('perception'), dur.get('planning')))
    heads.sort(); pre.sort()
    later = heads[1:]
    return dict(folder=str(folder), gaps=gaps, first_head=dict(perception_s=heads[0][1], planning_s=heads[0][2]) if heads else None,
                later_heads=dict(perception_s=[h[1] for h in later], planning_s=[h[2] for h in later]),
                preplan_planning_s=[p[1] for p in pre])


def main():
    ap = argparse.ArgumentParser()
    for k in ('percep', 'plan', 'batch', 'e2e'):
        ap.add_argument('--' + k, action='append', default=[])
    ap.add_argument('--head', nargs=5, action='append', default=[], metavar=('NAME', 'PERCEP', 'PLAN', 'E2E', 'BATCH'))
    ap.add_argument('--output', required=True, type=Path)
    a = ap.parse_args()
    split = lambda xs: dict(x.split('=', 1) for x in xs)
    P = {k: percep(v) for k, v in split(a.percep).items()}
    L = {k: plan(v) for k, v in split(a.plan).items()}
    B = {k: batch(v) for k, v in split(a.batch).items()}
    E = {k: e2e(v) for k, v in split(a.e2e).items()}
    cols = []
    for name, pn, ln, en, bn in a.head:
        p, l, e, b = P[pn], L[ln], E[en], B[bn]
        recs = sorted(set(p['per_record']) & set(l['per_record']))
        head = stats([DETECTION_S + p['per_record'][r] + l['per_record'][r] + PRE_EXECUTE_S for r in recs])
        gap = e['gaps']['in_batch']
        n = b['heads'] + b['inbatch']
        per = {k: round((b['heads'] * head[k] + b['inbatch'] * gap['median']) / n, 2) for k in ('median', 'mean')}
        cols.append(dict(name=name, percep=pn, plan=ln, e2e=en, batch=bn, records=len(recs), head=head, in_batch_gap=gap,
                         per_carton=per, heads=b['heads'], inbatch=b['inbatch']))
    hdr = '| 环节（s，中位 / p95 / 平均） | 目标 | ' + ' | '.join(f"`{c['name']}`" for c in cols) + ' | 来源 |'
    md = [hdr, '|---|---|' + '---|' * len(cols) + '---|']
    row = lambda label, goal, vals, src: md.append(f"| {label} | {goal} | " + ' | '.join(vals) + f" | {src} |")
    row('检测 + 分割', '0.5', [f'{DETECTION_S:.2f}'] * len(cols), '任务书 1.1，未重测（远端 GPU，模型输入不变）')
    row('箱体恢复 + 场景（分割到达 → 场景就绪）', '0.5', [fmt(P[c['percep']]['summary']) for c in cols], '2.1 真实路径，25 帧 × 3')
    row('首箱规划（入口 → PLAN_READY，0a 25 条）', '2.4', [fmt(L[c['plan']]['summary']) for c in cols], '0a，确定性 IK 关')
    row('执行前', '0.3', [f'{PRE_EXECUTE_S:.2f}'] * len(cols), '任务书 1.1，未重测')
    row('**批首合计**（逐帧相加）', '约 3.8', [f"**{fmt(c['head'])}**" for c in cols], '同一帧的感知与规划相加')
    row('**批内箱间**（假 IO 端到端：COMPLETE → 下一箱接近段开始）', '—',
        [f"**{c['in_batch_gap']['median']:.2f}**（{c['in_batch_gap']['n']} 次，最大 {c['in_batch_gap']['max']:.2f}）" for c in cols],
        '假 IO 作业，978aac04，6 箱 3 批')
    row('批内预规划本身（规划进程，上一箱运动期间）', '—',
        [' / '.join(f'{x:.2f}' for x in E[c['e2e']]['preplan_planning_s']) for c in cols], '同上，每个预规划一个数；上一箱运动约 63 s')
    row('**平均每箱**（按批首中位 / 按批首平均）', '4', [f"**{c['per_carton']['median']:.2f} / {c['per_carton']['mean']:.2f}**" for c in cols],
        f"(批首 × {cols[0]['heads']} + 批内箱间 × {cols[0]['inbatch']}) / {cols[0]['heads'] + cols[0]['inbatch']}，0f 的成批比例" if cols else '')
    row('端到端对照：批首箱间（含新观测、检测、恢复、场景、规划、晋升）', '—',
        [' / '.join(f'{x:.2f}' for x in [r['G_s'] for r in E[c['e2e']]['gaps']['rows'] if r['next_plan_source'] == 'BATCH_HEAD']) for c in cols],
        '假 IO 作业，第 1 箱（含预热）不在这里')
    row('端到端对照：批首的感知 / 规划（第 2、3 批）', '—',
        [' / '.join(f'{x:.2f}' for x in E[c['e2e']]['later_heads']['perception_s']) + '；' +
         ' / '.join(f'{x:.2f}' for x in E[c['e2e']]['later_heads']['planning_s']) for c in cols], '同上，任务事件里的时长')
    machine = next((v['machine'] for v in P.values() if v.get('machine')), None)
    out = dict(schema='eco65_round4_goal_table_v2', columns=cols, perception=P, planning=L, batch=B, e2e=E,
               detection_s=DETECTION_S, pre_execute_s=PRE_EXECUTE_S, machine=machine, markdown='\n'.join(md))
    a.output.write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print('\n'.join(md))


if __name__ == '__main__':
    main()
