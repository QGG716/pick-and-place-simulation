#!/usr/bin/env python3
"""Markdown tables of the step-0 README from aggregate.py outputs (read only): groups (p50 / p95 per label), every
carton's phases and wall-clock shares, request classes (count, elapsed, fixed / collision / solve per round), native
segment totals (with the nested sub-spans of a build that has them).

    python3 tables.py BASELINE.json [--labels base-n1,base-n2] [--native-detail OTHER.json --native-label off-n1]
"""
import argparse
import json
from pathlib import Path

PHASES = ('preparation', 'candidate_generation', 'endpoint_screen', 'candidate_chain', 'plan_ready_registration')


def f(x, d=1):
    return '' if x is None else f'{x:.{d}f}'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('aggregate', type=Path)
    ap.add_argument('--labels', default='base-n1,base-n2')
    ap.add_argument('--native-detail', type=Path)
    ap.add_argument('--native-label', default='off-n1')
    ap.add_argument('--readme', type=Path, help='replace the block between <!-- TABLES --> and <!-- /TABLES --> of this file')
    a = ap.parse_args()
    d = json.loads(a.aggregate.read_text()); labels = a.labels.split(',')
    rows = [r for r in d['rows'] if r['label'] in labels]
    out = ['### 离线基线：按组', '', '| 轮 | 组 | n | p50 s | p95 s | 最大 s | 固定 | 碰撞 | 求解 | 传输 | Python |', '|---|---|---|---|---|---|---|---|---|---|---|']
    for label in labels + ['ALL']:
        for g in ('FRONT', 'TOP', 'FAILED'):
            s = (d['summary'].get(label) or {}).get(g)
            if not s:
                continue
            w = s.get('wall_share_fraction') or {}
            out.append(f"| {label} | {g} | {s['n']} | {f(s['planning_s']['p50'])} | {f(s['planning_s']['p95'])} | {f(s['planning_s']['max'])} | "
                       + ' | '.join(f"{100*(w.get(k) or 0):.0f} %" for k in ('fixed', 'collision', 'solve', 'transport', 'python_scheduling')) + ' |')
    out += ['', '"固定"= 请求入口的拷贝、场景 diff / ACM / 附着、许可推导、Clearance 与工作区构造、轨迹转换、回复；"碰撞"= 状态与路径的碰撞检查'
            '（含 legacy）；"求解"= Pilz / OMPL / IK；"传输"= 请求在 Python 与 worker 之间的往返和排队；"Python"= 没有原生请求在飞的时间。', '',
            '### 离线基线：每箱', '',
            '| 轮 | 帧 | 箱 | 组 | 结果 | 用时 s | 准备 | 候选生成 | 预检 | 候选链 | 就绪登记 | 固定 | 碰撞 | 求解 | 传输 | Python | 请求数 | 写盘 MB |',
            '|' + '---|'*18]
    for r in sorted(rows, key=lambda r: (r['frame'], r['carton'], r['label'])):
        ph = r.get('phases_s') or {}; ws = r.get('wall_share_s') or {}
        out.append(f"| {r['label']} | {r['frame']} | {r['carton']} | {r['group']} | {r['outcome']} | {f(r['planning_s'])} | "
                   + ' | '.join(f(ph.get(p)) for p in PHASES) + ' | '
                   + ' | '.join(f(ws.get(k)) for k in ('fixed', 'collision', 'solve', 'transport', 'python_scheduling'))
                   + f" | {r['requests']} | {f((r['disk_bytes'] or 0)/1e6)} |")
    cls = {}
    for r in rows:
        for c, v in (r.get('class_sums') or {}).items():
            t = cls.setdefault(c, dict(count=0, elapsed_s=0., request_wall_s=0., fixed_s=0., collision_s=0., solve_s=0.))
            for k in t:
                t[k] += (v.get(k) or 0.)/len(labels)
    out += ['', '### 请求类别（每轮平均）', '', '| 类别 | 次数 | elapsed 合计 s | request_wall 合计 s | 固定+传输 s | 碰撞 s | 求解 s | 固定/碰撞 |',
            '|---|---|---|---|---|---|---|---|']
    for c, t in sorted(cls.items(), key=lambda x: -x[1]['elapsed_s']):
        ratio = t['fixed_s']/t['collision_s'] if t['collision_s'] > 1e-9 else None
        out.append(f"| {c} | {t['count']:.0f} | {f(t['elapsed_s'])} | {f(t['request_wall_s'])} | {f(t['fixed_s'])} | {f(t['collision_s'])} | "
                   f"{f(t['solve_s'])} | {f(ratio)} |")
    tot = {k: sum(t[k] for t in cls.values()) for k in ('count', 'elapsed_s', 'fixed_s', 'collision_s', 'solve_s')}
    out.append(f"| 合计 | {tot['count']:.0f} | {f(tot['elapsed_s'])} | | {f(tot['fixed_s'])} | {f(tot['collision_s'])} | {f(tot['solve_s'])} | "
               f"{f(tot['fixed_s']/tot['collision_s'])} |")

    def seg_table(rows_, title, n):
        seg = {}
        for r in rows_:
            for k, v in (r.get('native_segment_totals_s') or {}).items():
                seg[k] = seg.get(k, 0.)+v/n
        out.extend(['', title, '', '| 原生计时段 | 合计 s（每轮） |', '|---|---|'])
        for k, v in sorted(seg.items(), key=lambda x: -x[1]):
            if v >= 0.05:
                out.append(f'| `{k}` | {v:.1f} |')
    seg_table(rows, '### 原生计时段合计（基线 dev25，嵌套段与上层段重叠，不能相加）', len(labels))
    if a.native_detail:
        other = [r for r in json.loads(a.native_detail.read_text())['rows'] if r['label'] == a.native_label]
        seg_table(other, f'### 原生细分计时段（{a.native_label}：带 `sub.*` 细分段的构建、模板关）', 1)
    text = '\n'.join(out)
    if a.readme:
        doc = a.readme.read_text(); i = doc.index('<!-- TABLES -->'); j = doc.find('<!-- /TABLES -->')
        j = i+len('<!-- TABLES -->') if j < 0 else j+len('<!-- /TABLES -->')
        a.readme.write_text(doc[:i]+'<!-- TABLES -->\n'+text+'\n<!-- /TABLES -->'+doc[j:])
    else:
        print(text)


if __name__ == '__main__':
    main()
