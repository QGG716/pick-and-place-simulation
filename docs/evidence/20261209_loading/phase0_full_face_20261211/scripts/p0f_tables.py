"""Tables of the 12-11 full-face supplement (reads static / scan / refine / back / refine_back / wall .json, writes tables.md).

No planner, no native call: plain JSON reading. Run from anywhere: python p0f_tables.py
"""
import json
from pathlib import Path

EVID = Path(__file__).resolve().parent.parent
J = lambda n: json.loads((EVID / n).read_text(encoding='utf-8')) if (EVID / n).exists() else None
static, scan, refine, back, refine_back, wall = (J(n) for n in ('static.json', 'scan.json', 'refine.json', 'back.json',
                                                                    'refine_back.json', 'wall.json'))
MODE_CN = dict(gated='套门', ungated='不套门')
REASON_CN = {None: '可放', 'NO_HEADROOM_AND_PUSH_BLOCKED': '竖放、推放都不行', 'WITHDRAW_BLOCKED': '放得下，直上撤离不行',
             'SLOT_UNREACHABLE(NO_IK)': '放下位无逆解', 'SLOT_UNREACHABLE(POSTURE_GATED_OUT)': '放下位被姿态门去掉',
             'SLOT_UNREACHABLE(COLLISION)': '放下位碰撞', 'SLOT_UNREACHABLE(COLLISION/POSTURE_GATED_OUT)': '放下位碰撞或被门去掉',
             'SLOT_UNREACHABLE(NO_IK/POSTURE_GATED_OUT)': '放下位无逆解或被门去掉'}


def cn(reason):
    return REASON_CN.get(reason, reason)


def segments(layer, mode, rows=None, override=None):
    """Consecutive scan points of one layer with the same verdict, as 'y_a…y_b 理由'."""
    pts = []
    for r in (rows or scan['rows']):
        if r['layer'] != layer:
            continue
        reason = r.get('reason_' + mode)
        if override and (layer, round(r['y_m'], 3), mode) in override:
            reason = override[(layer, round(r['y_m'], 3), mode)]
        pts.append((r['y_m'], reason))
    out, cur = [], None
    for y, rs in pts:
        if cur and cur[2] == rs:
            cur[1] = y
        else:
            if cur:
                out.append(cur)
            cur = [y, y, rs]
    out.append(cur)
    return ' · '.join((f'{a:+.2f}' if a == b else f'{a:+.2f}…{b:+.2f}') + ' ' + cn(rs) for a, b, rs in out)


def edge(ref, mode, k):
    e = (ref or {}).get('edges', {}).get(f'{mode}_L{k + 1}')
    if not e:
        return '—'
    return f"{e['minus_y']['last_placeable_y_m']:+.4f}…{e['plus_y']['last_placeable_y_m']:+.4f}"


lines = ['# 12-11 一整面：表格（`scripts/p0f_tables.py` 由 json 生成）', '']
w = static['wall']
lines += [f"墙前面 x {w['near_face_x_m']:+.4f}（升降最近处 {w['lift_edge_x_m']:+.4f} 再留 {1000 * w['gap_m']:.0f} mm），箱中心 x {w['carton_centre_x_m']:+.4f}，"
          f"箱长边沿 X（175 沿 X、133 沿 Y、113 高），地面 z {w['floor_z_m']:+.2f}（假设），各层箱顶 z "
          + ' / '.join(f'{z:+.3f}' for z in w['layer_tops_z_m']) + '。', '']

# 1. per-layer runs
lines += ['## 1. 每层可放区间（箱中心 y，m）', '',
          '2 cm 扫描时同一列下面各层的箱当作已码；"加密"是在最宽那段两端的 2 cm 分界里二分到 2.5 mm（只取最后一个可放点，偏保守）。', '',
          '| 层 | 套门 · 2 cm | 套门 · 加密 | 不套门 · 2 cm | 不套门 · 加密 | 不套门 + 沿 +X 退出 · 加密 |', '|---|---|---|---|---|---|']
for k in range(scan['layers']):
    def run2(mode, rows=None, merged=False):
        ok = []
        for r in (rows or scan['rows']):
            if r['layer'] != k:
                continue
            p = r['modes'][mode]['placeable']
            if merged and back:
                b = [x for x in back['rows'] if x['layer'] == k and abs(x['y_m'] - r['y_m']) < 1e-6 and x['mode'] == mode]
                if b:
                    p = b[0]['modes'][mode]['placeable']
            if p:
                ok.append(r['y_m'])
        if not ok:
            return '无'
        return f'{min(ok):+.2f}…{max(ok):+.2f}'
    back_cell = edge(refine_back, 'ungated', k) if (refine_back or {}).get('edges', {}).get(f'ungated_L{k + 1}') else edge(refine, 'ungated', k)
    lines.append(f"| {k + 1} | {run2('gated')} | {edge(refine, 'gated', k)} | {run2('ungated')} | {edge(refine, 'ungated', k)} | {back_cell} |")
lines += ['', '套门的第 3 层加沿 +X 退出后：' + edge(refine_back, 'gated', 2) + '（第 1 层套门仍然整层不行，所以套门码不起一整面）。', '']

# 2. reasons along y
lines += ['## 2. 每层沿 y 的结论（2 cm 扫描）', '']
ov = {(b['layer'], round(b['y_m'], 3), b['mode']): ('沿 +X 退出后可放' if b['modes'][b['mode']]['placeable'] else b['reason'])
      for b in (back or {}).get('rows', [])}
REASON_CN['沿 +X 退出后可放'] = '直上撤不出，沿 +X 退出可放'
for k in range(scan['layers']):
    for mode in ('gated', 'ungated'):
        lines.append(f"- 第 {k + 1} 层 {MODE_CN[mode]}：{segments(k, mode)}")
        if any(key[0] == k and key[2] == mode for key in ov):
            lines.append(f"  - 加沿 +X 退出：{segments(k, mode, override=ov)}")
lines.append('')

# 3. options and runs
lines += ['## 3. 整面方案和逐槽位检查', '',
          '每个方案按程序顺序逐槽位查（从 +Y 起、一层码满再上一层），查第 n 个槽位时前面 n−1 个箱都当作已码的障碍；两种吸具朝向都算，表里列第一个可放的。', '']
NAME_CN = {'ungated': '不套门', 'ungated_back': '不套门 + 沿 +X 退出', 'ungated_gap9mm': '不套门 · 列间隙 9 mm',
           'ungated_back_gap9mm': '不套门 + 沿 +X 退出 · 列间隙 9 mm'}
lines += ['| 方案 | 每种高度能排的列数 | 最多 |', '|---|---|---|']
for key, opts in (wall.get('options') or {}).items():
    if key.startswith('gated'):
        lines.append(f"| 套门{key[5:].replace('_back', ' + 沿 +X 退出').replace('_gap9mm', ' · 列间隙 9 mm')} | 第 1 层没有可放位置 | 0 |")
        continue
    best = max(opts, key=lambda o: (o['cartons'], o['layers']))
    lines.append(f"| {NAME_CN.get(key, key)} | " + '；'.join(f"{o['layers']} 层：y {o['y_run_m'][0]:+.4f}…{o['y_run_m'][1]:+.4f} → {o['columns']} 列"
                                                    for o in opts) + f" | {best['layers']} × {best['columns']} = **{best['cartons']}** |")
lines.append('')
for name, run in wall['runs'].items():
    c = run['choice']
    lines += [f"### {name}：{c['layers']} 层 × {c['columns']} 列 = {c['cartons']} 箱 · 列间隙 {1000 * run.get('gap_side_m', 0.01):.0f} mm · "
              f"撤离 {'直上 5 cm，不行时沿 +X 原路退出' if run.get('withdraw') == 'UP_OR_BACK' else '直上 5 cm'} · "
              f"{'全部可放' if run.get('all_placeable') else '有槽位不可放'}", '',
              f"列中心 y：" + ' / '.join(f'{y:+.4f}' for y in c['column_centres_y_m']) + f"（区间 {c['y_run_m'][0]:+.4f}…{c['y_run_m'][1]:+.4f}，{c['run_source']}）", '',
              '| # | 层 | 列 | 箱中心 y | 结论 | 朝向 | 放法 | 撤离 | 箱顶离 J1 m | 携箱离布局 mm（最近） | 机械臂最高 z m（不含桅杆） |', '|---|---|---|---|---|---|---|---|---|---|---|']
    for i, x in enumerate(run['rows']):
        m = x['modes'][run.get('mode', 'ungated')]
        o = next((o for o in m['options'] if o.get('placeable')), (m['options'] or [{}])[0])
        pl = o.get('payload_layout') or {}
        d = pl.get('min_lower_bound_m')
        near = ((pl.get('nearest') or {}).get('id') or '').replace('site_layout_', '')
        top = o.get('robot_top_z_at_release') or {}
        top_z = max((v for k2, v in top.items() if k2 != 'mast_camera'), default=None)
        lines.append(f"| {i + 1} | {x['layer'] + 1} | {x['column']} | {x['y_m']:+.4f} | {cn(x.get('reason'))} | {o.get('orientation', '')} | "
                     f"{dict(VERTICAL='竖放', PUSH='推放').get(o.get('method'), '—')} | "
                     f"{dict(UP='直上', BACK_ALONG_PLUS_X='沿 +X 退出').get(o.get('withdraw'), '—')} | {x['r_top_centre_m']:.3f} | "
                     + (f"{1000 * d:.1f}（{near}）" if d is not None else ('≥ 20（范围内没有）' if pl.get('status') == 'PREFERRED' else '—'))
                     + (f" | {top_z:.3f} |" if top_z is not None else ' | — |'))
    lines.append('')
if wall.get('earlier_runs'):
    lines += ['被取代的较早一轮（2 cm 扫描区间选列，加密前）：' + '；'.join(
        f"{e.get('name') or e.get('mode')} {e['choice']['layers']}×{e['choice']['columns']}，"
        f"{'全部可放' if all(x['modes'][e.get('mode', 'ungated')]['placeable'] for x in e['rows']) else '有不可放'}" for e in wall['earlier_runs']), '']

(EVID / 'tables.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
print('\n'.join(lines))
