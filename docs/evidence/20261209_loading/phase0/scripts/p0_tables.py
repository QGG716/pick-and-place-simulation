"""Phase 0 tables (task 2026-12-09 装箱程序): static.json + native.json -> tables.md and report.json.

Usage: python p0_tables.py --phase0 docs/evidence/20261209_loading/phase0
"""
import argparse
import json
from pathlib import Path

import numpy as np

TABLE_31 = {-0.25: .661, -0.20: .678, -0.15: .690, -0.10: .697, -0.05: .698, 0.00: .695, 0.05: .686, 0.10: .672, 0.15: .652,
            0.20: .626, 0.25: .591, 0.30: .546, 0.35: .486, 0.40: .397, 0.45: None}
YAW_CLASS = dict(X0='X', X180='X', Y90='Y', Y270='Y')


def f(v, n=3):
    return '—' if v is None else f'{v:.{n}f}'


def pick_rows(native):
    p = native['pick']
    lines = ['| 前端面 x | 箱中心 (x, y, z) | 箱顶中心到 J1 轴 r | 朝向 | W | 预接触 | 接触 | 上提 | 同一分支最大关节跳变 ° | 进入取箱区的部件 |',
             '|---|---|---|---|---|---|---|---|---|---|']
    for r in p['rows']:
        for o in r['options']:
            zone = o.get('in_pick_zone') or {}
            zone_txt = '; '.join(f"{k}: {','.join(v) if v else '无'}" for k, v in zone.items())
            lines.append(f"| {r['x_lead_m']:+.4f} | {', '.join(f'{v:+.3f}' for v in r['carton_centre_m'])} | {r['r_from_j1_m']:.3f} | "
                         f"{o['orientation']} | {o['W']['status']} | {(o.get('precontact') or {}).get('status', '—')} | "
                         f"{(o.get('contact') or {}).get('status', '—')} | {(o.get('lift') or {}).get('status', '—')} | "
                         f"{o.get('same_branch_max_joint_jump_deg', '—')} | {zone_txt} |")
    return lines


def ray_rows(native):
    lines = ['| TCP z (m) | 任务书 3.1 运动学上限 r | 本工程逆解（任意分支）r | 加姿态门 r | 加姿态门 + STEP 碰撞 r |', '|---|---|---|---|---|']
    for row in native['reach']['ray']:
        z = round(row['z_m'], 2)
        lines.append(f"| {z:+.2f} | {f(TABLE_31.get(z))} | {f(row['ik_r_max_m'])} | {f(row['gated_r_max_m'])} | {f(row['clear_r_max_m'])} |")
    return lines


def grid_summary(native):
    """Per z and yaw class: per y column the farthest (most -X) and nearest OK x; r range of OK points."""
    g = native['reach']['grid']
    zs = sorted({e['z_m'] for e in g})
    ys = sorted({e['y_m'] for e in g})
    out = {}
    for z in zs:
        for cls in ('X', 'Y'):
            cols = {}
            rs = []
            causes = {}
            for e in g:
                if e['z_m'] != z or YAW_CLASS[e['yaw']] != cls:
                    continue
                ok = [p['x'] for p in e['xs'] if p['s'] == 'OK']
                for p in e['xs']:
                    if p['s'] == 'COLLISION':
                        key = '/'.join(sorted(str(v) for v in (p.get('pair') or ['?'])))
                        causes[key] = causes.get(key, 0) + 1
                cur = cols.setdefault(e['y_m'], [None, None])
                if ok:
                    cur[0] = min(ok) if cur[0] is None else min(cur[0], min(ok))
                    cur[1] = max(ok) if cur[1] is None else max(cur[1], max(ok))
                    rs += [float(np.hypot(x, e['y_m'])) for x in ok]
            out[(z, cls)] = dict(columns=cols, r_range=[min(rs), max(rs)] if rs else None,
                                 top_collisions=sorted(causes.items(), key=lambda kv: -kv[1])[:5])
    return zs, ys, out


def grid_rows(native):
    zs, ys, s = grid_summary(native)
    lines = []
    for cls, title in (('X', '吸具 x 沿 base ±X（箱长边沿 X）'), ('Y', '吸具 x 沿 base ±Y（箱长边沿 Y）')):
        lines += [f'\n**{title}**：每格 = 该列 y 上能放的最远 x（最 −X），两种 180° 朝向取并集；— = 这一列没有可达点（x ≤ −0.30 范围内）\n',
                  '| y \\ TCP z | ' + ' | '.join(f'{z:+.2f}' for z in zs) + ' |', '|---|' + '---|' * len(zs)]
        for y in ys:
            cells = []
            for z in zs:
                c = s[(z, cls)]['columns'].get(y)
                cells.append('—' if not c or c[0] is None else f'{c[0]:+.2f}')
            lines.append(f'| {y:+.2f} | ' + ' | '.join(cells) + ' |')
        lines += ['', '| TCP z | 可达点离 J1 轴 r 范围 | 碰撞最多的配对（次数） |', '|---|---|---|']
        for z in zs:
            e = s[(z, cls)]
            rr = '—' if e['r_range'] is None else f"{e['r_range'][0]:.3f}–{e['r_range'][1]:.3f}"
            lines.append(f"| {z:+.2f} | {rr} | {'; '.join(f'{k} ({v})' for k, v in e['top_collisions'][:3]) or '—'} |")
    return lines


def slot_rows(block):
    lines = [f"区域 `{block['region']}`，箱长边沿 {block['long_edge_along']}，最近一面墙前面 x {block['near_face_x_m']:+.4f}（{block['basis']}），"
             f"列中心 y：{', '.join(f'{y:+.4f}' for y in block['columns_y_m'])}（从 +Y 侧开始）\n",
             '| 序号 | 墙（0=最近） | 层 | 列 | 箱中心 (x, y, z) | 箱顶 z | r | 释放位 A/B | 竖放 | 推放 | 释放后上提 | 携箱离布局 | 原因码 | 不加姿态门：释放/竖放/推放 |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in block['rows']:
        def st(key):
            return '/'.join(f"{o['orientation']}:{'✓' if (o.get(key) or {}).get('ok') or (o.get(key) or {}).get('status') == 'OK' else '✗'}"
                            for o in r['options'] if o.get('posture_gates_applied')) or '—'
        rel = '/'.join(f"{o['orientation']}:{o.get('release', {}).get('status', '—')}" for o in r['options'])
        lay = '/'.join(f"{o['orientation']}:{(o.get('payload_layout') or {}).get('status', '—')}" for o in r['options']
                       if 'posture_gates_applied' in o) or '—'
        w = r.get('without_posture_gates') or {}
        ng = ' / '.join(''.join(w.get(k) or []) or '✗' for k in ('release_ok', 'vertical_ok', 'push_ok'))
        lines.append(f"| {r['index']} | {r['wall_from_near']} | {r['layer'] + 1} | {r['column'] + 1} | "
                     f"{', '.join(f'{v:+.3f}' for v in r['centre_m'])} | {r['top_z_m']:+.3f} | {r['r_top_centre_m']:.3f} | {rel} | "
                     f"{st('vertical')} | {st('push')} | {st('withdraw_up')} | {lay} | {r['reason'] or '可放'} | {ng} |")
    return lines


def failure_detail(block):
    """First failure pair per slot option (release / vertical / push) for the record."""
    out = []
    for r in block['rows']:
        for o in r['options']:
            rel = o.get('release', {})
            if rel.get('status') != 'OK':
                pairs = [x.get('pair') for x in rel.get('failures', [])]
                out.append(dict(index=r['index'], orientation=o['orientation'], stage='release', status=rel.get('status'), pairs=pairs,
                                gate_removed=rel.get('gate_removed')))
                continue
            for key in ('vertical', 'push'):
                L = o.get(key) or {}
                if not L.get('ok'):
                    res = L.get('result') or {}
                    out.append(dict(index=r['index'], orientation=o['orientation'], stage=key, status=res.get('status'),
                                    at=f"{L.get('failed_at')}/{L.get('of')}", point_m=L.get('point_m'),
                                    pairs=[x.get('pair') for x in res.get('failures', [])], gate_removed=res.get('gate_removed')))
    return out


def headroom_rows(native, static):
    """Per layer of the nearest wall (ONE_WALL regions): placeable counts, the vertical P0 height, and how high the tool,
    wrist and forearm stand above the TCP at the release poses (the link_1 camera mast top is listed apart)."""
    cover = static['cover']['underside_z_m']
    lines = ['| 区域/朝向 | 层 | 箱顶 z | 竖放起点 TCP z | 释放位：吸具/腕/小臂最高点比 TCP 高（m） | 释放位：除桅杆外最高点离上盖板 | '
             '桅杆相机最高点 z | 竖放可放列（带门/不带门） | 推放可放列（带门/不带门） |', '|---|---|---|---|---|---|---|---|---|']
    for key, block in native['slots'].items():
        if 'ONE_WALL' not in key:
            continue
        for layer in sorted({r['layer'] for r in block['rows']}):
            rows = [r for r in block['rows'] if r['layer'] == layer and r['wall_from_near'] == 0]
            above, top, mast = [], [], []
            for r in rows:
                for o in r['options']:
                    t = o.get('robot_top_z_at_release')
                    if not t:
                        continue
                    tcp_z = r['top_z_m'] + native['values']['release_gap_m']
                    for g in ('tool', 'wrist', 'forearm'):
                        if g in t:
                            above.append(t[g] - tcp_z)
                    top.append(max(v for k, v in t.items() if k != 'mast_camera'))
                    mast.append(t.get('mast_camera'))
            p0 = next((o['vertical'].get('p0_tcp_z_m') for r in rows for o in r['options'] if o.get('vertical')), None)
            cnt = lambda key, ng: (sum(1 for r in rows if (r.get('without_posture_gates') or {}).get(key)) if ng
                                   else sum(1 for r in rows if r[key]))
            lines.append(f"| {key.replace('BEYOND_LIFT_TOP_ONE_WALL_', '')} | {layer + 1} | {rows[0]['top_z_m']:+.3f} | {f(p0)} | "
                         f"{f(max(above) if above else None)} | {f(cover - max(top) if top else None)} | {f(max(mast) if mast else None)} | "
                         f"{cnt('vertical_ok', 0)}/{cnt('vertical_ok', 1)} of {len(rows)} | {cnt('push_ok', 0)}/{cnt('push_ok', 1)} of {len(rows)} |")
    return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--phase0', required=True)
    a = ap.parse_args()
    d = Path(a.phase0)
    static = json.loads((d / 'static.json').read_text(encoding='utf-8'))
    native = json.loads((d / 'native.json').read_text(encoding='utf-8'))
    md = ['# 阶段 0 逐项表格（自动生成：scripts/p0_tables.py）', '',
          '数值全部是 STEP 设计几何（纵带水平的升降状态）+ 现场变体 field_merge 的规划设置下的原生逆解 / 碰撞结果，不是现场实测。', '']
    md += ['## 1. 取箱位（3.2 第 1 项）', ''] + pick_rows(native) + ['']
    t = native['tool']
    md += ['## 2. 吸具与箱顶面（3.2 第 2 项）', '',
           f"- 吸盘中心（TCP 系，mm）：x ∈ {{±22.5, ±67.5}}，y ∈ {{0, ±45}}；唇口外半径 {t['lip_outer_radius_mm']} mm；密封判据 {t['seal_rule']}。",
           f"- 居中抓取时唇口超出箱边：沿 175 方向 {t['lip_beyond_carton_edge_centred']['x_mm']} mm，沿 133 方向 {t['lip_beyond_carton_edge_centred']['y_mm']} mm（负数 = 在边内）。",
           f"- 吸具本体（规划模型里的全部吸具凸体，已去掉 part_001 / part_026）在 TCP 系：x {t['tool_body_tcp_frame']['x_mm'][0]:.1f}…{t['tool_body_tcp_frame']['x_mm'][1]:.1f} mm，"
           f"y {t['tool_body_tcp_frame']['y_mm'][0]:.1f}…{t['tool_body_tcp_frame']['y_mm'][1]:.1f} mm，z {t['tool_body_tcp_frame']['z_mm'][0]:.1f}…{t['tool_body_tcp_frame']['z_mm'][1]:.1f} mm。", '',
           '| 朝向 | 居中时通气孔在面上 | 12 个都在面上的最大停位误差 +x / −x / +y / −y（mm） | 斜向 | 本体超出箱投影 +x / −x / +y / −y（mm，箱坐标） |',
           '|---|---|---|---|---|']
    for name, v in t['vents'].items():
        o = t['body_overhang_beyond_carton'][name]
        m = v['max_shift_all_12_mm']
        md.append(f"| {name} | {v['vents_on_face_centred']}/12 | {m['plus_x']} / {m['minus_x']} / {m['plus_y']} / {m['minus_y']} | "
                  f"{v['max_diagonal_shift_all_12_mm']} | {o['+x_mm']} / {o['-x_mm']} / {o['+y_mm']} / {o['-y_mm']} |")
    md += ['', '## 3. 吸具朝下的可达性（3.2 第 3 项）', '', '### 3a. 沿 base −X 射线（y = 0）的最远 r', ''] + ray_rows(native)
    md += ['', '### 3b. 机械臂 −X 前方网格（空吸具，逆解 + 姿态门 + STEP 静态层与工作空间边界碰撞）', ''] + grid_rows(native)
    md += ['', '## 4. 槽位表（3.2 第 4 项）', '']
    for key, block in native['slots'].items():
        md += [f'### {key}', ''] + slot_rows(block) + ['']
    md += ['## 5. 净空与 k（3.2 第 5 项）', '', f"上盖板 `{static['cover']['part']['part_id']}` 下表面 z {static['cover']['underside_z_m']:+.3f}。", ''] + headroom_rows(native, static)
    (d / 'tables.md').write_text('\n'.join(md) + '\n', encoding='utf-8')
    details = {k: failure_detail(b) for k, b in native['slots'].items()}
    (d / 'slot_failures.json').write_text(json.dumps(details, ensure_ascii=False, indent=1), encoding='utf-8')
    print('\n'.join(md)[:3000])


if __name__ == '__main__':
    main()
