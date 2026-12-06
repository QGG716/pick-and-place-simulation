"""Round 4 goal table (task section 5): batch head per stage (median / p95 / mean), the per-carton average software time and
the in-batch row with the preplan's own time, from the queue outputs.

  --percep NAME=FILE   tools/perception_path_bench.py output ("segmentation result arrives -> scene ready", task 2.1)
  --plan NAME=DIR      0a run folder (its NAME-summary.json next to it: entry -> PLAN_READY)
  --batch NAME=DIR     0f run folder (one batch-feasibility.json per record: carton 1 = batch head, carton >= 2 = in-batch)
  --head PERCEP PLAN   the pair used for the batch head total (names given above); repeatable

Stages not re-measured in round 4 keep the round 2 table's sources (frame 0.010 s and pre-execute + first segment 0.016 s
fake IO 12-04, detection + segmentation 0.606 / 0.717 s 12-04 4c with the unchanged model input, in-batch hand-over 0.03 s).
Usage: python goal_table_r4.py --percep base=a.json --plan base=q/0a-base --batch base=q/0f-base --head base base --output OUT
"""
import argparse, json, statistics
from pathlib import Path

FIXED = dict(frame=dict(median=0.010, p95=None, mean=None, source='12-04 fake IO (not re-measured)'),
             detection=dict(median=0.606, p95=0.717, mean=None, source='12-04 4c, GPU inference, model input unchanged'),
             pre_execute=dict(median=0.016, p95=None, mean=None, source='12-04 fake IO (not re-measured)'))
HANDOVER_S = 0.03   # in-batch: the next carton's plan is ready when the previous one's motion ends (round 2 table)


def stats(xs):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    p95 = xs[min(len(xs) - 1, int(round(.95 * (len(xs) - 1))))]
    return dict(n=len(xs), median=round(statistics.median(xs), 3), p95=round(p95, 3), mean=round(statistics.mean(xs), 3))


def percep(path):
    j = json.loads(Path(path).read_text())
    s = j['summary']
    return dict(arrival_to_scene_ready=s['arrival_to_scene_ready_s'], machine=j.get('machine'), switches=j.get('switches'),
                reconstruct=s['spans'].get('observe.reconstruct'), build_scene=s['spans'].get('scene.build_scene')
                or s['spans'].get('observe.build_scene'))


def plan(folder):
    folder = Path(folder)
    j = json.loads(folder.with_name(folder.name + '-summary.json').read_text())
    rows = [r['entry_to_plan_ready_s'] for r in j['rows']]
    return dict(entry_to_plan_ready=stats(rows), clean_runs=j.get('clean_runs'), runs=j.get('runs'))


def batch(folder):
    head, inner, ready = [], [], [0, 0]
    for f in sorted(Path(folder).glob('*/batch-feasibility.json')):
        for c in json.loads(f.read_text())['cartons']:
            (head if c['carton'] == 1 else inner).append(c['planning_s'] if c['outcome'] == 'PLAN_READY' else None)
            ready[c['carton'] != 1] += c['outcome'] == 'PLAN_READY'
    return dict(head_planning=stats(head), inbatch_preplan=stats(inner), heads=len(head), inbatch=len(inner),
                heads_ready=ready[0], inbatch_ready=ready[1])


def fmt(s):
    if not s:
        return '—'
    return ' / '.join('—' if s.get(k) is None else f"{s[k]:.3f}" for k in ('median', 'p95', 'mean'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--percep', action='append', default=[]); ap.add_argument('--plan', action='append', default=[])
    ap.add_argument('--batch', action='append', default=[]); ap.add_argument('--head', nargs=2, action='append', default=[])
    ap.add_argument('--output', required=True, type=Path)
    a = ap.parse_args()
    P = {k: percep(v) for k, v in (x.split('=', 1) for x in a.percep)}
    L = {k: plan(v) for k, v in (x.split('=', 1) for x in a.plan)}
    B = {k: batch(v) for k, v in (x.split('=', 1) for x in a.batch)}
    heads = []
    for pn, ln in a.head:
        p, l = P[pn]['arrival_to_scene_ready'], L[ln]['entry_to_plan_ready']
        total = {k: round(sum(x for x in (FIXED['frame'][k], FIXED['detection'][k], p[k], l[k], FIXED['pre_execute'][k])
                              if x is not None), 3) for k in ('median', 'mean')}
        heads.append(dict(perception=pn, planning=ln, total_median_sum=total['median'],
                          total_mean_sum_where_known=total['mean']))
    per_carton = []
    for h in heads:
        for bn, b in B.items():
            n = b['heads'] + b['inbatch']
            if n:
                per_carton.append(dict(head=h, batch=bn, heads=b['heads'], inbatch=b['inbatch'],
                                       per_carton_s=round((b['heads'] * h['total_median_sum'] + b['inbatch'] * HANDOVER_S) / n, 3)))
    md = ['| 环节 | 目标（批首） | 本轮（中位 / p95 / 平均，s） | 来源 |', '|---|---|---|---|',
          f"| 取帧 | 0.1 | {fmt(FIXED['frame'])} | {FIXED['frame']['source']} |",
          f"| 检测 + 分割 | 0.5 | {fmt(FIXED['detection'])} | {FIXED['detection']['source']} |"]
    for k, v in P.items():
        md.append(f"| 箱体恢复 + 场景（分割到达 → 场景就绪）`{k}` | 0.5 | {fmt(v['arrival_to_scene_ready'])} | 2.1 实测 |")
    for k, v in L.items():
        md.append(f"| 规划（入口 → PLAN_READY，0a）`{k}` | 2.4 | {fmt(v['entry_to_plan_ready'])} | 0a，{v['clean_runs']}/{v['runs']} 条 |")
    for k, v in B.items():
        md.append(f"| 规划（0f 批首）`{k}` | 2.4 | {fmt(v['head_planning'])} | 0f，{v['heads_ready']}/{v['heads']} 箱 PLAN_READY |")
    md.append(f"| 执行前检查 + 首段提交 | 0.3 | {fmt(FIXED['pre_execute'])} | {FIXED['pre_execute']['source']} |")
    for h in heads:
        md.append(f"| **批首合计（中位相加）** `{h['perception']}` + `{h['planning']}` | **约 3.8** | **{h['total_median_sum']:.2f}** | |")
    for k, v in B.items():
        md.append(f"| 箱间：衔接 / 预规划本身 `{k}` | — | {HANDOVER_S:.2f} / {fmt(v['inbatch_preplan'])} | 0f 第 2 箱起，{v['inbatch_ready']}/{v['inbatch']} 箱 |")
    for c in per_carton:
        md.append(f"| 平均每箱软件时间 `{c['head']['perception']}`+`{c['head']['planning']}`，`{c['batch']}` | 4 | "
                  f"{c['per_carton_s']:.2f}（({c['heads']} × {c['head']['total_median_sum']:.2f} + {c['inbatch']} × {HANDOVER_S}) / "
                  f"{c['heads'] + c['inbatch']}） | |")
    machine = next((v['machine'] for v in P.values() if v.get('machine')), None)
    out = dict(schema='eco65_round4_goal_table_v1', perception=P, planning=L, batch=B, heads=heads, per_carton=per_carton,
               fixed=FIXED, handover_s=HANDOVER_S, machine=machine, markdown='\n'.join(md))
    a.output.write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print('\n'.join(md))


if __name__ == '__main__':
    main()
