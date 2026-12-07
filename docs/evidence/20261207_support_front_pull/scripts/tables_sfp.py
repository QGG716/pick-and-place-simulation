"""Markdown tables for the support_front_pull evidence from the per-variant summaries (summarize_sfp.py).
Usage: tables_sfp.py Q_DIR OUT.md   (Q_DIR holds V0-summary.json, V1-summary.json, ...)"""
import json, sys
from pathlib import Path
import numpy as np
SHORT = {'21610fb9', 'a4fd78b6', 'bf0ab8b6', 'ca7aee32', 'f2482243'}
Q = Path(sys.argv[1]); V = [v for v in ('V0', 'V1', 'V2', 'V2b', 'V3') if (Q/f'{v}-summary.json').exists()]
data = {v: json.loads((Q/f'{v}-summary.json').read_text()) for v in V}
def key(r):return r['record'] if r['record'] != 'be8ad081' else 'be8ad081-'+('left' if 'be8-left' in r['folder'] else 'right')
rows = {v: {key(r): r for r in data[v]} for v in V}
records = sorted(rows[V[0]], key=lambda k: (k.startswith('be8'), k in SHORT, k))
group = lambda k: 'be8ad081' if k.startswith('be8') else '矮箱' if k in SHORT else '高箱'
out = []
def mm(x):return '–' if x is None else f'{x*1e3:.1f}'
out.append('| 记录 | 组 | ' + ' | '.join(f'{v} 结果 / 用时 s' for v in V) + ' |')
out.append('|---|---|' + '---|'*len(V))
for k in records:
    out.append(f'| {k} | {group(k)} | ' + ' | '.join(
        (f"{rows[v][k]['outcome']} / {rows[v][k]['plan_ready_s']:.1f}" if rows[v].get(k) and rows[v][k].get('plan_ready_s') else (rows[v].get(k) or {}).get('outcome', '未跑')) for v in V) + ' |')
out.append('')
out.append('| 记录 | ' + ' | '.join(f'{v} 包络 mm（厚度来源）' for v in V) + ' |'); out.append('|---|' + '---|'*len(V))
for k in records:
    def env(r):
        if not r or not r.get('envelope_m'):return '–'
        return '×'.join(f'{x*1e3:.0f}' for x in r['envelope_m'])+f"（{r.get('thickness_source')}）"
    out.append(f'| {k} | ' + ' | '.join(env(rows[v].get(k)) for v in V) + ' |')
out.append('')
out.append('| 记录 | ' + ' | '.join(f'{v} 外拉档 / 直线 mm / 段时长 s / split s' for v in V) + ' |'); out.append('|---|' + '---|'*len(V))
for k in records:
    def pull(r):
        if not r or not r.get('detach_profile'):return '–'
        return f"{r['detach_profile']} / {mm(r.get('straight_pull_m'))} / {r['detach_transfer_s']:.2f} / {r['split_time_s']:.2f}"
    out.append(f'| {k} | ' + ' | '.join(pull(rows[v].get(k)) for v in V) + ' |')
out.append('')
out.append('| 记录 | ' + ' | '.join(f'{v} 释放点序号 / 拒收（自身支撑/072/其他） / 离自身支撑最小 mm' for v in V) + ' |'); out.append('|---|' + '---|'*len(V))
for k in records:
    def rel(r):
        if not r:return '–'
        c = r['rejected_release_points']; ch = r.get('chosen_release') or {}
        return f"{ch.get('order', '–')} / {c['own_support']}/{c['layout_072']}/{c['other']} / {mm(r.get('transfer_min_to_own_support_m'))}"
    out.append(f'| {k} | ' + ' | '.join(rel(rows[v].get(k)) for v in V) + ' |')
out.append('')
# group sums
out.append('| 组 | 变体 | PLAN_READY | 用时中位 s | 拒收 自身支撑 / 072 / 其他 | 外拉直线中位 mm | detach_transfer 中位 s | split 中位 s | 离自身支撑最小 mm（最小值） | 10 cm 档次数 |')
out.append('|---|---|---|---|---|---|---|---|---|---|')
for g in ('高箱', '矮箱', 'be8ad081'):
    ks = [k for k in records if group(k) == g]
    for v in V:
        rs = [rows[v][k] for k in ks if k in rows[v]]
        ready = [r for r in rs if r['outcome'] == 'PLAN_READY']
        med = lambda xs: '–' if not xs else f'{float(np.median(xs)):.2f}'
        rej = [sum(r['rejected_release_points'][c] for r in rs) for c in ('own_support', 'layout_072', 'other')]
        d = [r['transfer_min_to_own_support_m'] for r in ready if r.get('transfer_min_to_own_support_m') is not None]
        out.append(f"| {g} | {v} | {len(ready)}/{len(rs)} | {med([r['plan_ready_s'] for r in ready])} | {rej[0]} / {rej[1]} / {rej[2]} | "
                   f"{med([r['straight_pull_m']*1e3 for r in ready if r.get('straight_pull_m')])} | {med([r['detach_transfer_s'] for r in ready])} | "
                   f"{med([r['split_time_s'] for r in ready])} | {'–' if not d else f'{min(d)*1e3:.1f}'} | {sum(r.get('detach_profile') == 'OUTWARD_100MM' for r in ready)} |")
Path(sys.argv[2]).write_text('\n'.join(out)+'\n')
print('\n'.join(out[-14:]))
