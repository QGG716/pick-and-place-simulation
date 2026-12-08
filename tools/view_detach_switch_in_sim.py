"""Show the detach_profile_switch k=1 test (2026-12-07) in the 3D simulation environment.

    python tools/view_detach_switch_in_sim.py [--case a4fd78b6] [--variant k1] [--config CONFIG]

User request 2026-12-07: "外拉距离按失败原因决定。如果第一个点就拒在'本箱自身支撑体'上，直接换
100 mm ... 把 k 设为 1 即可。你去测试一下，看是否有收益。" and 2026-12-08 "把现有工作，呈现到三维查看器中".

Cases (left): the five 0a records whose first 60 mm release point was rejected on the
carton's own support (21610fb9 a4fd78b6 bf0ab8b6 ca7aee32 f2482243) and the two 0f
cartons the switch changed (0289b141 carton 2, lost under k=1; cbf75e19 carton 1).
Variants of every case, each shown in the scene it was planned in:

  base  variant 20261207 (round 3/4 merged), switch record-only: the 60 mm grid is screened to its end
  k1    the same variant with the switch at k=1: first point on the own support -> straight to 100 mm
  V3    variant 20261208 support_front_pull (support front vertical, pull = extent along the pull + 6 cm,
        one profile); 0a replays rebuild the scene, its 0f is the support_front_pull session's run with
        the scene rebuilt per variant

Right: the same 3D view as the workbench (STEP layer, the variant's registered target scene,
robot with tool and mast) replaying the variant's sent points. Overlays: the release grid of
one profile (green chosen, red own support, orange layout part, purple other, grey not
screened), the carton's own support outlined in red, the other variants' TCP paths, and on
request the state where a release point's transfer line was rejected (robot there, the
carried carton in red, the line it was checked on).

Display only: no device import or connection, no permit, no motion or valve command. Plans
are offline replays (NOT EXECUTABLE). Motion durations are at the 0.10 rad/s field limit and
are never added to or subtracted from planning time. ``--summary`` prints the cases without a
window; ``--screenshot`` writes PNG frames for ``--shots`` (case:variant[:collision[=order]]
[:grid=100][:end|:t=<s>][:near]) and exits.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))

OUT = ROOT/'outputs/software-gap-20261203'
K1Q = OUT/'q20261207k1-ee0889a'          # this test: 0a-base / 0a-k1 / 0a-k5, 0f-k1 / 0f-k5
R4C = OUT/'q20261206r4c-ee0889a'         # round 4 0f-base (frozen scenes), the 0f reference of this test
SFP = OUT/'q20261207sfp-1a9d172'         # support_front_pull session: V3 0a, 0f-V3 (scenes rebuilt)
CONFIG = ROOT/'outputs/workbench/single_carton.field_obsR_20261208_support_front_pull.json'
PREFIX = ROOT/'install/moveit-dev19'        # the replays' native prefix (kernel libraries checked at planner start)
A_RECORDS = ('21610fb9', 'a4fd78b6', 'bf0ab8b6', 'ca7aee32', 'f2482243')
F_CASES = (('0289b141', 2), ('cbf75e19', 1))
PLAN_FILES = ('complete-plan.json', 'complete-plan-NOT-EXECUTABLE.json')
PROFILES = (('outward', '60 mm 档'), ('outward_100mm', '100 mm 档'))
VARIANTS = (
    ('base', '改动前', '#4ea8de',
     '变体 20261207（第三/四轮合并变体），开关只记录不生效：60 mm 档的 21 个释放点筛到底，全被拒才换 100 mm。'),
    ('k1', 'k=1', '#ff9f1c',
     '同一变体，detach_profile_switch k=1：60 mm 档第 0 个释放点的转运线撞本箱支撑体，就不再试这一档的其他点，直接换 100 mm。'),
    ('V3', '新变体 20261208', '#7bd88f',
     'support_front_pull：支撑体正面竖直、与上箱正面对齐；外拉 = 沿外拉方向的厚度 + 6 cm，只有这一档（k=1 开关在这里被配置拒绝）。'))
VARIANT_NAMES = {k: n for k, n, _, _ in VARIANTS}
VARIANT_COLOURS = {k: c for k, _, c, _ in VARIANTS}
GRID_COLOURS = dict(CHOSEN='#3ddc84', OWN='#ff3b3b', LAYOUT='#ff9f1c', OTHER='#c77dff', SKIP='#7d8a99')
GRID_NAMES = dict(CHOSEN='选中', OWN='撞本箱支撑体', LAYOUT='撞布局件', OTHER='其他原因拒收', SKIP='未筛查')
STAGE_NAMES = dict(TRANSFER_LINE='转运线', LOADED_ENDPOINT='带载终点', RETURN_LINE='空载返回线', LAYOUT_CLEARANCE='布局间隙')
SWITCHED = 'SWITCHED_AFTER_K_OWN_SUPPORT_TRANSFER_LINE_REJECTS'
MOTION_NOTE = '动作时长按 0.10 rad/s 限速（现场速度）计，不能和规划时间相加减'


# -- data ---------------------------------------------------------------------------
def own_support(oid, target):
    """The target's own resting support: rgbd_resting_support_*_for_<target>, with support_front_policy's
    _top / _body parts (same rule as planner.own_resting_support_id; beside pieces are not it)."""
    if not isinstance(oid, str) or not oid.startswith('rgbd_resting_support_') or not target: return False
    for s in ('_top', '_body'):
        if oid.endswith(s) and oid[:-len(s)].endswith('_for_' + target): return True
    return oid.endswith('_for_' + target)


def short(oid, target=None):
    if oid is None: return '—'
    if target and own_support(oid, target):
        name = oid[len('rgbd_resting_support_'):].split('_for_')[0]
        tail = oid.rsplit('_', 1)[-1] if oid.endswith(('_top', '_body')) else ''
        return f'本箱支撑体 support_{name}' + (f' {tail}' if tail else '')
    if oid.startswith('site_layout_layout_'): return 'STEP ' + oid[len('site_layout_layout_'):]
    return oid if len(oid) < 48 else oid[:22] + '…' + oid[-20:]


def row_info(row, target):
    result = str(row.get('result') or '')
    if result.startswith('CHOSEN'): return dict(kind='CHOSEN', stage=None, pair=None, other=None, dist=None, fraction=None, text=result)
    if result != 'REJECTED': return dict(kind='OTHER', stage=None, pair=None, other=None, dist=None, fraction=None, text=result or '—')
    reason = str(row.get('reason') or ''); stage, _, rest = reason.partition(':')
    try: detail = json.loads(rest) if rest.startswith('{') else {}
    except ValueError: detail = {}
    pair = detail.get('pair') or []
    other = next((x for x in pair if x != target), None)
    kind = 'OWN' if own_support(other, target) else 'LAYOUT' if str(other).startswith('site_layout') else 'OTHER'
    return dict(kind=kind, stage=stage, pair=pair, other=other, dist=detail.get('surface_distance_m'), fraction=detail.get('fraction'),
                text=reason[:200])


def tcp_of(model, q):
    return np.asarray(model.tcp(np.asarray(q, float)), float)[:3, 3]


def load_grid(path, profile, target, model):
    d = json.loads(path.read_text()); policy = d.get('policy') or {}
    rows = []
    for r in d.get('screened', []):
        tcp = None
        if r.get('q_release') is not None:
            try: tcp = tcp_of(model, r['q_release'])
            except Exception: tcp = None
        rows.append(dict(order=r.get('order'), point=r.get('point'), q_release=r.get('q_release'), tcp=tcp, **row_info(r, target)))
    z = next((r['tcp'][2] for r in rows if r['tcp'] is not None), None)
    grid_xy = []
    if policy.get('x_m') and policy.get('y_m') and policy.get('step_m'):
        step = float(policy['step_m'])
        xs = np.arange(policy['x_m'][0], policy['x_m'][1] + step / 2, step); ys = np.arange(policy['y_m'][0], policy['y_m'][1] + step / 2, step)
        grid_xy = [(round(float(x), 6), round(float(y), 6)) for x in xs for y in ys]
    return dict(profile=profile, result=d.get('result'), rows=rows, z=z, grid_xy=grid_xy, points=d.get('points'),
                wall_s=d.get('wall_s'), folder=path.parent, failures={})


def transfer_failure(grid, order, model):
    """Where the transfer line of one release point was rejected: the state, the line, the carried carton."""
    if order in grid['failures']: return grid['failures'][order]
    info = None
    f = grid['folder']/f"release-region-transfer-line-{grid['profile']}-{order}-native.json"
    if f.is_file():
        j = json.loads(f.read_text()); req = j.get('request') or {}; fail = (j.get('result') or {}).get('path_failure') or {}
        path = np.asarray(req.get('probe_path') or [], float); att = req.get('attachment') or {}
        if fail.get('q_rad') is not None and len(path) >= 2 and att.get('pose') is not None:
            qs = np.vstack([a + np.linspace(0., 1., 32)[:, None] * (b - a) for a, b in zip(path[:-1], path[1:])])
            q = np.asarray(fail['q_rad'], float)
            info = dict(q=q, tcp=tcp_of(model, q), trace=np.array([tcp_of(model, x) for x in qs]), pair=fail.get('pair') or [],
                        dist=fail.get('surface_distance_m'), required=fail.get('required_pair_clearance_m'), fraction=fail.get('fraction'),
                        attachment=np.asarray(att['pose'], float), size=np.asarray(att['size'], float), reason=fail.get('reason'))
    grid['failures'][order] = info
    return info


def frame_dir(root, frame, carton):
    base = root/frame
    if not base.is_dir():
        found = sorted(p for p in root.glob(frame + '*') if p.is_dir())
        base = found[0] if found else base
    return base/f'carton-{carton}'


def case_list():
    cases = []
    for rec in A_RECORDS:
        cases.append(dict(key=rec, title=f'0a · {rec}（单箱重放，第 1 箱）', kind='0a',
                          folders=dict(base=K1Q/'0a-base/rep1'/rec, k1=K1Q/'0a-k1/rep1'/rec, V3=SFP/'V3/rep1'/rec)))
    for frame, n in F_CASES:
        cases.append(dict(key=f'{frame}-{n}', title=f'0f · {frame} 第 {n} 箱（批量）', kind='0f',
                          folders=dict(base=frame_dir(R4C/'0f-base', frame, n), k1=frame_dir(K1Q/'0f-k1', frame, n),
                                       V3=frame_dir(SFP/'0f-V3', frame, n))))
    return cases


def failure_text(folder):
    f = folder/'planning-failures.json'
    if not f.is_file(): return '没有完整计划'
    out = []
    for r in json.loads(f.read_text())[:2]:
        reason = str(r.get('reason') or '')
        head, _, rest = reason.partition('[')
        try:
            for p in json.loads('[' + rest):
                out.append(f"{dict(OUTWARD='60 mm 档', OUTWARD_100MM='100 mm 档').get(p.get('profile'), p.get('profile'))}：{p.get('reason')}")
        except ValueError:
            out.append(reason[:200])
    return '；'.join(out) or '没有完整计划'


def batch_start(folder):
    f = folder.parent/'batch-feasibility.json'
    if not f.is_file(): return None
    n = int(folder.name.split('-')[-1])
    c = next((c for c in json.loads(f.read_text()).get('cartons', []) if c.get('carton') == n), None)
    return None if c is None or c.get('start') is None else np.asarray(c['start'], float)


def load_variant(key, folder, model):
    from unloading_sim.workbench import plan_record
    from unloading_sim.workbench.single_carton.scene_motion import PlanTimeline
    v = dict(key=key, folder=folder, plan=None, scene=dict(world=[]), boxes=[], target=None, target_obj=None, own=[], grids={},
             chosen=None, motion=None, q_start=None, traces=[], error=None)
    if folder is None or not folder.is_dir():
        v['error'] = f'没有这个重放目录：{folder}'; return v
    path = next((folder/n for n in PLAN_FILES if (folder/n).is_file()), None)
    plan = plan_record.load(path) if path is not None else None
    scenes = sorted(p for p in folder.glob('native-scene-*.json'))
    target = ((plan or {}).get('target') or {}).get('id') or (scenes[0].name[len('native-scene-'):-len('.json')] if scenes else None)
    scene_file = folder/f'native-scene-{target}.json'
    if not scene_file.is_file(): scene_file = folder/'site-scene.json'
    world = json.loads(scene_file.read_text())['world'] if scene_file.is_file() else []
    target_obj = next((o for o in world if o.get('id') == target), None)
    v.update(plan=plan, target=target, target_obj=target_obj, scene_file=scene_file.name,
             scene=dict(world=[o for o in world if o.get('id') != target]),
             boxes=[dict(id=target, pose=target_obj['pose'], size_m=target_obj['size'], detection_index='目标包络')]
             if target_obj is not None and 'size' in target_obj else [],
             own=[o for o in world if own_support(o.get('id'), target)])
    cands = sorted((d for d in folder.iterdir() if d.is_dir() and target and d.name.startswith(target + '-') and d.name[len(target) + 1:].isdigit()),
                   key=lambda d: int(d.name[len(target) + 1:]))
    grids_of = []
    for d in cands:
        grids = {p: load_grid(d/f'release-region-{p}.json', p, target, model) for p, _ in PROFILES if (d/f'release-region-{p}.json').is_file()}
        if grids: grids_of.append((d, grids))
    chosen = [(d, g) for d, g in grids_of if any(r['kind'] == 'CHOSEN' for x in g.values() for r in x['rows'])]
    if plan is not None and chosen: v['candidate'], v['grids'] = chosen[-1]
    elif grids_of: v['candidate'], v['grids'] = grids_of[0]
    for p, g in v['grids'].items():
        row = next((r for r in g['rows'] if r['kind'] == 'CHOSEN'), None)
        if row is not None and plan is not None: v['chosen'] = (p, row)
    if plan is not None:
        segs = [(s['stage'], float(s['package']['prepared'].get('send_duration_s') or s['package']['prepared']['points'][-1]['t']))
                for s in plan['segments']]
        v['motion'] = segs
        v['q_start'] = np.asarray(plan['q_start'], float)
        try: v['traces'] = [t['xyz'] for t in PlanTimeline(plan, model).traces]
        except Exception as e: v['error'] = f'TCP 路径：{type(e).__name__}: {e}'
    else:
        v['q_start'] = batch_start(folder)
        if v['q_start'] is None and (folder/'replay-report.json').is_file():
            q = (json.loads((folder/'replay-report.json').read_text()).get('plan_cycle_entry') or {}).get('q_start')
            v['q_start'] = None if q is None else np.asarray(q, float)
        v['failure'] = failure_text(folder)
    return v


def plan_text(v):
    if v['plan'] is None: return '无计划'
    if v['chosen'] is None: return '有计划（释放网格记录缺失）'
    p, row = v['chosen']; x, y = row['point']
    return f"{dict(PROFILES)[p]} 第 {row['order']} 点 ({x:+.2f}, {y:+.2f})"


def motion_total(v):
    return None if not v['motion'] else sum(d for _, d in v['motion'])


def first_point_text(v):
    g = v['grids'].get('outward')
    if not g or not g['rows']: return '—'
    r = g['rows'][0]
    if r['kind'] == 'CHOSEN': return '60 mm 第 0 点即选中'
    return f"60 mm 第 0 点{GRID_NAMES[r['kind']]}"


def grid_line(v, p):
    g = v['grids'].get(p); name = dict(PROFILES)[p]
    if g is None: return None
    counts = Counter(r['kind'] for r in g['rows'])
    total = len(g['grid_xy']) or g['points'] or '?'
    text = f"{name}：筛查 {len(g['rows'])}/{total} 点（" + '，'.join(f'{GRID_NAMES[k]} {n}' for k, n in counts.items()) + '）'
    if g['rows'] and g['rows'][0]['kind'] != 'CHOSEN':
        r = g['rows'][0]
        text += f"；第 0 点 {STAGE_NAMES.get(r['stage'], r['stage'] or '')} ↔ {short(r['other'], v['target'])}"
        if r['dist'] is not None: text += f"（首个不足状态 {1000 * r['dist']:.3f} mm）"
    if g['result'] == SWITCHED: text += ' → 开关触发，不再试这一档'
    elif g['result'] == 'CHOSEN' and g['rows']: text += f" → 选第 {g['rows'][-1]['order']} 点"
    return text


def variant_detail(case, v):
    desc = dict((k, d) for k, _, _, d in VARIANTS)[v['key']]
    if case['kind'] == '0f' and v['key'] == 'base': desc += ' 0f 参照是第四轮 0f-base（冻结场景）。'
    if case['kind'] == '0f' and v['key'] == 'V3': desc += ' 这里是支撑体会话按变体重建场景后的 0f（936dbb0）。'
    lines = [f"【{VARIANT_NAMES[v['key']]}】{desc}"]
    if v['error']: lines.append('⚠ ' + v['error'])
    for p, _ in PROFILES:
        t = grid_line(v, p)
        if t: lines.append(t)
    if v['plan'] is not None:
        segs = '、'.join(f'{s} {d:.1f} s' for s, d in v['motion'])
        lines.append(f"计划：{plan_text(v)}；各段发送时长 {segs}，合计 {motion_total(v):.1f} s（{MOTION_NOTE}）。")
    else:
        lines.append('没有完整计划：' + v.get('failure', ''))
    lines.append(f"场景：{v.get('scene_file', '—')}（这一箱注册的规划场景），本箱支撑体 {len(v['own'])} 块（红框）。")
    return '\n'.join(lines)


def case_detail(case):
    vs = case['variants']; out = [case['title']]
    for k, name, _, _ in VARIANTS:
        v = vs[k]; total = motion_total(v)
        out.append(f"  {name}：{plan_text(v)}" + (f"，动作 {total:.1f} s" if total else '') + f"；{first_point_text(v)}")
    if case['kind'] == '0a':
        out.append('k=5 的计划与 k=1 在这 25 条 0a 上逐条相同，这里不单列。')
    else:
        g = vs['base']['grids'].get('outward') or {}
        lead = next((i for i, r in enumerate(g.get('rows') or []) if r['kind'] != 'OWN'), len(g.get('rows') or []))
        out.append(f'k=5 与改动前相同：改动前 60 mm 档前 {lead} 个点撞本箱支撑体，第 {lead} 点就选中，不到 5 个，开关不触发。')
    out.append('间隙数字是转运线上第一个低于 1.5 mm 要求的采样状态的值，不是整条线上的最小间隙。')
    out.append(MOTION_NOTE + '。')
    return '\n'.join(x for x in out if x)


# -- display decor ----------------------------------------------------------------------
def box_edges(pose, size, radius, rgba):
    P = np.asarray(pose, float); h = np.asarray(size, float) / 2
    corners = np.array([[sx * h[0], sy * h[1], sz * h[2]] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    W = corners @ P[:3, :3].T + P[:3, 3]
    return [('line', W[i], W[j], radius, rgba) for i in range(8) for j in range(i + 1, 8) if bin(i ^ j).count('1') == 1]


def object_edges(o, radius, rgba):
    P = np.asarray(o['pose'], float)
    if 'size' in o: return box_edges(P, o['size'], radius, rgba)
    if 'convex_mesh' in o:
        v = np.asarray(o['convex_mesh']['vertices'], float) @ P[:3, :3].T + P[:3, 3]
        lo, hi = v.min(0), v.max(0); B = np.eye(4); B[:3, 3] = (lo + hi) / 2
        return box_edges(B, hi - lo, radius, rgba)
    return []


def polyline(xyz, radius, rgba):
    return [('line', a, b, radius, rgba) for a, b in zip(xyz[:-1], xyz[1:]) if np.linalg.norm(b - a) > 1e-6]


def grid_decor(grid, rgba):
    if grid is None: return []
    out = []; screened = {tuple(np.round(r['point'], 6)) for r in grid['rows'] if r.get('point') is not None}
    z = grid['z']
    if z is not None:
        for xy in grid['grid_xy']:
            if tuple(np.round(xy, 6)) not in screened: out.append(('sphere', np.array([xy[0], xy[1], z]), .005, rgba(GRID_COLOURS['SKIP'], .9)))
    for r in grid['rows']:
        p = r['tcp'] if r['tcp'] is not None else (None if z is None or r.get('point') is None else np.array([*r['point'], z]))
        if p is None: continue
        big = r['kind'] == 'CHOSEN' or r['order'] == 0
        out.append(('sphere', p, .011 if big else .008, rgba(GRID_COLOURS[r['kind']], 1.)))
    return out


# -- window -------------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', type=Path, default=CONFIG)
    parser.add_argument('--prefix', type=Path, default=None, help=f'native install prefix (default: M710_MOVEIT_INSTALL_PREFIX, else {PREFIX.name})')
    parser.add_argument('--case', default='a4fd78b6', help='case shown first (record id, or <frame>-<carton> for 0f)')
    parser.add_argument('--variant', default='k1', choices=[k for k, *_ in VARIANTS])
    parser.add_argument('--summary', action='store_true', help='print every case and variant, no window')
    parser.add_argument('--size', default='1800x1020')
    parser.add_argument('--screenshot', type=Path, help='write <stem>-<shot>.png for every --shots item, then exit')
    parser.add_argument('--shots', nargs='*', default=[])
    args = parser.parse_args()
    if args.prefix is not None: os.environ['M710_MOVEIT_INSTALL_PREFIX'] = str(args.prefix)
    else: os.environ.setdefault('M710_MOVEIT_INSTALL_PREFIX', str(PREFIX))

    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    config = load(args.config)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    cases = case_list()
    for case in cases:
        case['variants'] = {k: load_variant(k, case['folders'][k], model) for k, *_ in VARIANTS}
    by_key = {c['key']: c for c in cases}
    if args.summary:
        for case in cases:
            print(case_detail(case))
            for k, *_ in VARIANTS:
                print('   ' + variant_detail(case, case['variants'][k]).replace('\n', '\n   '))
            print()
        return

    import tkinter as tk
    from tkinter import ttk
    from unloading_sim.workbench.single_carton import scene_gpu
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.single_carton.scene_motion import _flange
    from unloading_sim.workbench.controlled.trajectory import Authority
    rgba = scene_gpu._rgba
    original_decor = scene_gpu.motion_decor

    def motion_decor(frame, show_path=True):          # this tool's overlays ride on the frame (display only)
        return original_decor(frame, show_path) + list(frame.get('extra_decor') or ())
    scene_gpu.motion_decor = motion_decor
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    first = by_key.get(args.case) or next((c for c in cases if c['key'].startswith(args.case)), cases[0])
    v0 = first['variants'][args.variant]
    manager = SimpleNamespace(plan=v0['plan'], reset=None, scene=v0['scene'], boxes=v0['boxes'], cycle=None, phase='PLAN_READY',
                              observation=SimpleNamespace(q_start=v0['q_start']), vacuum=SimpleNamespace(holding=False))

    root = tk.Tk(); root.title('三维仿真环境 · 外拉档切换 k=1 对比（离线重放的计划，只读，不连接设备）'); root.geometry(args.size)
    panes = ttk.PanedWindow(root, orient='horizontal'); panes.pack(fill='both', expand=True, padx=6, pady=6)
    left = ttk.Frame(panes, width=600); panes.add(left, weight=0)
    view = scene_gpu.make_scene_view(panes, config=config, planner=planner, model=model, manager=manager,
                                     backend=SimpleNamespace(joint=None), standalone=True)
    panes.add(view, weight=1)
    if not isinstance(view, scene_gpu.SceneViewGPU):
        print('GPU 视图不可用：Tk 画布视图不显示本工具的叠加层（释放网格、支撑体红框、碰撞状态）', flush=True)

    ttk.Label(left, text='外拉档切换 k=1：同一箱的三套计划', font=('TkDefaultFont', 12, 'bold')).pack(anchor='w')
    ttk.Label(left, wraplength=580, justify='left',
              text='选一个变体：右侧按它自己的规划场景回放计划。释放网格：绿 = 选中 · 红 = 转运线撞本箱支撑体 · 橙 = 撞布局件 · '
                   '紫 = 其他原因 · 灰 = 未筛查（大球 = 第 0 点）。红框 = 本箱支撑体；细线 = 另两套计划的 TCP 路径'
                   '（蓝 改动前 · 橙 k=1 · 绿 新变体）。').pack(anchor='w', pady=(2, 6))
    tree = ttk.Treeview(left, columns=('plan', 'motion', 'first'), show='tree headings', height=19)
    for col, text, width in (('#0', '记录 / 变体', 210), ('plan', '计划（外拉档 · 释放点）', 200), ('motion', '动作 s', 60), ('first', '60 mm 第 0 点', 170)):
        tree.heading(col, text=text); tree.column(col, width=width, anchor='w' if col in ('#0', 'plan', 'first') else 'e')
    tree.tag_configure('none', foreground='#c0392b'); tree.tag_configure('case', font=('TkDefaultFont', 10, 'bold'))
    tree.pack(fill='x')
    items = {}
    for case in cases:
        parent = tree.insert('', 'end', text=case['title'], open=case is first, tags=('case',)); items[parent] = (case['key'], None)
        for k, name, _, _ in VARIANTS:
            v = case['variants'][k]; total = motion_total(v)
            iid = tree.insert(parent, 'end', text=name, values=(plan_text(v), '' if total is None else f'{total:.1f}', first_point_text(v)),
                              tags=('none',) if v['plan'] is None else ())
            items[iid] = (case['key'], k)
    controls = ttk.Frame(left); controls.pack(fill='x', pady=(6, 2))
    state = dict(case=None, var=None, grid='outward', row=None)
    grid_var = tk.StringVar(value='outward'); row_var = tk.StringVar(value='')
    others_var = tk.BooleanVar(value=True); old_var = tk.BooleanVar(value=True); speed_set = [False]
    ttk.Label(controls, text='显示释放网格：').pack(side='left')
    radios = {p: ttk.Radiobutton(controls, text=name, value=p, variable=grid_var, command=lambda: set_grid(grid_var.get())) for p, name in PROFILES}
    for r in radios.values(): r.pack(side='left', padx=2)
    row_bar = ttk.Frame(left); row_bar.pack(fill='x', pady=2)
    ttk.Label(row_bar, text='看转运线在哪被拒：').pack(side='left')
    row_box = ttk.Combobox(row_bar, textvariable=row_var, state='readonly', width=62); row_box.pack(side='left', fill='x', expand=True)
    buttons = ttk.Frame(left); buttons.pack(fill='x', pady=2)
    detail = tk.Text(left, height=16, wrap='word', relief='flat', font=('TkDefaultFont', 10))
    options = ttk.Frame(left)

    def current():
        if state['case'] is None: return None, None
        case = by_key[state['case']]
        return case, (case['variants'][state['var']] if state['var'] else None)

    def set_detail(text):
        detail.configure(state='normal'); detail.delete('1.0', 'end'); detail.insert('1.0', text); detail.configure(state='disabled')

    def transfer_rows(v, p):
        g = v['grids'].get(p) if v else None
        return [] if g is None else [r for r in g['rows'] if r['kind'] != 'CHOSEN' and r['stage'] == 'TRANSFER_LINE']

    def row_label(r, v):
        x, y = r['point']
        return (f"第 {r['order']} 点 ({x:+.2f}, {y:+.2f}) · {GRID_NAMES[r['kind']]} · {short(r['other'], v['target'])}"
                + ('' if r['dist'] is None else f"（首个不足状态 {1000 * r['dist']:.3f} mm）"))

    def refresh_controls(v):
        for p, r in radios.items(): r.state(['!disabled'] if p in v['grids'] else ['disabled'])
        grid_var.set(state['grid'])
        rows = transfer_rows(v, state['grid'])
        row_box['values'] = [row_label(r, v) for r in rows]
        row_var.set('' if state['row'] is None else next((row_label(r, v) for r in rows if r['order'] == state['row']), ''))

    def set_grid(p):
        _, v = current()
        if v is None or p not in v['grids']: return
        state['grid'] = p; state['row'] = None; refresh_controls(v); view._motion_changed()

    def play():
        _, v = current()
        if v is None or v['plan'] is None: return
        state['row'] = None; refresh_controls(v)
        view.motion.sync(manager); view.motion.stop(); view.motion.play()
        if not speed_set[0] and view.motion.speed == 1.: view.motion.speed = 4.; speed_set[0] = True
        view._motion_changed()

    def show_row(order):
        case, v = current()
        if v is None: return
        g = v['grids'].get(state['grid'])
        if g is None or transfer_failure(g, order, model) is None: return
        state['row'] = order; refresh_controls(v); view.motion.stop(); view._motion_changed()

    def first_reject():
        """The 60 mm profile's first transfer-line rejection (what the switch acts on), else the shown grid's."""
        _, v = current()
        if v is None: return
        if 'outward' in v['grids'] and transfer_rows(v, 'outward'): state['grid'] = 'outward'
        rows = transfer_rows(v, state['grid'])
        if rows: show_row(rows[0]['order'])

    def to_release():
        _, v = current()
        if v is None or v['plan'] is None: return
        state['row'] = None; refresh_controls(v)
        view.motion.sync(manager); tl = view.motion.timeline
        t = tl.release_t if tl is not None and tl.release_t is not None else (tl.total if tl is not None else 0.)
        view.motion.seek(t); view.motion.playing = False; view._motion_changed()

    def near():
        _, v = current()
        if v is None or getattr(view, 'camera', None) is None: return
        pts = [np.asarray(v['target_obj']['pose'], float)[:3, 3]] if v['target_obj'] is not None else []
        g = v['grids'].get(state['grid'])
        if g is not None and g['z'] is not None and g['grid_xy']: pts.append(np.array([*np.mean(g['grid_xy'], 0), g['z']]))
        if not pts: return
        c = view.camera; c.lookat[:] = np.mean(pts, 0); c.distance = 1.35; c.azimuth = 150.; c.elevation = -28.; view.draw()

    def side():
        """Look along base +Y (from the -Y side) at the carried carton of the shown rejection, else at the target's bottom-front edge."""
        _, v = current()
        if v is None or getattr(view, 'camera', None) is None: return
        g = v['grids'].get(state['grid']); info = transfer_failure(g, state['row'], model) if g is not None and state['row'] is not None else None
        if info is not None:
            T = _flange(model, info['q']) @ info['attachment']; h = info['size'] / 2
            corners = np.array([[sx * h[0], sy * h[1], sz * h[2]] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) @ T[:3, :3].T + T[:3, 3]
            at = np.array([corners[:, 0].min(), T[1, 3], corners[:, 2].min()])
        elif v['target_obj'] is not None:
            P = np.asarray(v['target_obj']['pose'], float); h = np.asarray(v['target_obj']['size'], float) / 2
            corners = np.array([[sx * h[0], sy * h[1], sz * h[2]] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) @ P[:3, :3].T + P[:3, 3]
            at = np.array([corners[:, 0].max(), P[1, 3], corners[:, 2].min()])
        else: return
        c = view.camera; c.lookat[:] = at; c.distance = .7; c.azimuth = 90.; c.elevation = -6.; view.draw()

    def on_row(_=None):
        _, v = current(); text = row_var.get()
        for r in transfer_rows(v, state['grid']):
            if row_label(r, v) == text: show_row(r['order']); return

    def select(case_key, var_key, autoplay=True):
        case = by_key[case_key]; state.update(case=case_key, var=var_key, row=None)
        if var_key is None:
            set_detail(case_detail(case)); return
        v = case['variants'][var_key]
        state['grid'] = v['chosen'][0] if v['chosen'] else ('outward' if 'outward' in v['grids'] else next(iter(v['grids']), 'outward'))
        manager.plan = v['plan']; manager.scene = v['scene']; manager.boxes = v['boxes']
        manager.observation = SimpleNamespace(q_start=v['q_start'])
        set_detail(case_detail(case) + '\n\n' + variant_detail(case, v))
        refresh_controls(v)
        view.motion.sync(manager)
        if v['plan'] is None:
            state['grid'] = 'outward' if 'outward' in v['grids'] else state['grid']; refresh_controls(v); first_reject()
        elif autoplay: play()
        else: view.motion.stop(); view._motion_changed()

    def on_select(_=None):
        sel = tree.selection()
        if sel and sel[0] in items: select(*items[sel[0]])
    tree.bind('<<TreeviewSelect>>', on_select)
    row_box.bind('<<ComboboxSelected>>', on_row)
    for text, command in (('▶ 播放计划', play), ('⚠ 60 mm 第 0 点撞在哪', first_reject), ('⏭ 到释放', to_release), ('🔍 近景', near),
                          ('◧ 侧视支撑体前沿', side)):
        ttk.Button(buttons, text=text, command=command).pack(side='left', padx=(0, 6))
    options.pack(fill='x', pady=2)
    ttk.Checkbutton(options, text='叠加另两套计划的 TCP 路径', variable=others_var, command=lambda: view._motion_changed()).pack(side='left')
    ttk.Checkbutton(options, text='新变体里叠加改动前的本箱支撑体（灰框）', variable=old_var, command=lambda: view._motion_changed()).pack(side='left', padx=8)
    detail.pack(fill='both', expand=True, pady=(4, 0))

    original_frame = view.motion.frame

    def frame(mgr, fallback):
        f = original_frame(mgr, fallback); case, v = current()
        if v is None: return f
        extra = []
        for o in v['own']: extra += object_edges(o, .0022, rgba('#ff3b3b', 1.))
        if v['key'] == 'V3' and old_var.get():
            for o in case['variants']['base']['own']: extra += object_edges(o, .0013, rgba('#c9d1d9', .9))
        if others_var.get():
            for k, *_ in VARIANTS:
                if k == v['key']: continue
                for xyz in case['variants'][k]['traces']: extra += polyline(xyz, .0018, rgba(VARIANT_COLOURS[k], .8))
        g = v['grids'].get(state['grid'])
        extra += grid_decor(g, rgba)
        lines = [f"{case['title']} · {VARIANT_NAMES[v['key']]} · {plan_text(v)}"
                 + ('' if motion_total(v) is None else f" · 动作 {motion_total(v):.1f} s（0.10 rad/s）")]
        if g is not None: lines.append(grid_line(v, state['grid']))
        info = transfer_failure(g, state['row'], model) if g is not None and state['row'] is not None else None
        if info is not None:
            other = next((x for x in info['pair'] if x != v['target']), None)
            T = _flange(model, info['q']) @ info['attachment']
            extra += polyline(info['trace'], .0028, rgba('#ff3b3b', .95))
            extra.append(('box', T, info['size'] / 2, rgba('#ff3b3b', .55)))
            extra.append(('sphere', info['tcp'], .012, rgba('#ff3b3b', 1.)))
            hit = next((o for o in v['scene']['world'] if o.get('id') == other), None)
            if hit is not None: extra += object_edges(hit, .0045, rgba('#ffe066', 1.))
            req = '' if info['required'] is None else f" < 要求 {1000 * info['required']:.1f} mm"
            lines.append(f"⚠ 第 {state['row']} 点的转运线（脱离终点 → 释放位姿的关节直线）在 {100 * (info['fraction'] or 0):.0f}% 处首次不足："
                         f"箱 ↔ {short(other, v['target'])} {1000 * (info['dist'] or 0):.3f} mm{req}（黄框 = 被撞物体，红箱 = 该状态下吸着的箱）")
            f = dict(f, robot_q=info['q'], source=f"第 {state['row']} 点转运线被拒的状态", ghost_q=None, carton=None, hide_box=v['target'],
                     current=None, marker=None, playback=False, traces=f['traces'])
        elif v['plan'] is None:
            lines.append('这一变体没有完整计划：' + v.get('failure', ''))
        return dict(f, lines=lines + list(f['lines']), extra_decor=extra)
    view.motion.frame = frame
    view.pack(fill='both', expand=True); view.load()

    def tick():
        try:
            if not root.winfo_exists(): return
            view.refresh(); root.after(200, tick)
        except tk.TclError: pass
    tick()
    start_item = next(i for i, kv in items.items() if kv == (first['key'], args.variant))
    tree.selection_set(start_item); tree.see(start_item)
    if args.screenshot is None:
        root.mainloop(); return
    import time
    deadline = time.monotonic() + 240
    while (getattr(view, 'display', None) is None or getattr(view, '_loading', False)) and time.monotonic() < deadline:
        root.update(); time.sleep(.05)
    for _ in range(20): root.update(); time.sleep(.05)
    for shot in args.shots:
        parts = shot.split(':'); case = by_key.get(parts[0]) or next(c for c in cases if c['key'].startswith(parts[0]))
        key = parts[1] if len(parts) > 1 else 'k1'
        iid = next(i for i, kv in items.items() if kv == (case['key'], key))
        tree.selection_set(iid); root.update(); select(case['key'], key, autoplay=False)
        for p in parts[2:]:
            if p == 'grid=100': set_grid('outward_100mm')
            elif p == 'grid=60': set_grid('outward')
        for p in parts[2:]:
            if p == 'near': near()
            elif p == 'side': side()
            elif p.startswith('cam='):            # cam=azimuth,elevation,distance around the current look-at point
                az, el, dist = map(float, p[4:].split(',')); c = view.camera
                c.azimuth, c.elevation, c.distance = az, el, dist; view.draw()
            elif p == 'end': to_release()
            elif p.startswith('t='):
                view.motion.sync(manager); view.motion.seek(float(p[2:])); view.motion.playing = False; view._motion_changed()
            elif p == 'collision': first_reject()
            elif p.startswith('collision='): show_row(int(p.split('=')[1]))
        for _ in range(12): root.update(); time.sleep(.03)
        image = getattr(view, 'photo', None)
        target = args.screenshot.with_name(f"{args.screenshot.stem}-{shot.replace(':', '_').replace('=', '')}.png")
        if image is not None:
            from PIL import ImageTk
            ImageTk.getimage(image).convert('RGB').save(target); print(target, flush=True)
        else:
            print('no rendered image (Tk canvas fallback view)', flush=True)
    root.destroy()


if __name__ == '__main__':
    main()
