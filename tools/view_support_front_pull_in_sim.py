"""3D comparison viewer of the support_front_pull work (task 2026-12-07; user 2026-12-08 "把目前的进展，呈现到三维查看器中").

    M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev19 python tools/view_support_front_pull_in_sim.py [--first a4fd78b6]

The workbench's 3D simulation view (STEP static layer, task scene, measured cartons, robot with tool and mast,
playback bar) on the offline replays of this task, with a V0 / V3 switch for the same record that keeps the camera:

- V0 = ``single_carton.field_obsR_20261207_default_size.json`` (before: support box tilted with its fitted plane,
  straight pull = largest extent + 6 cm);
- V3 = ``single_carton.field_obsR_20261208_support_front_pull.json`` (after: support front vertical and aligned to
  the upper's face, drawn as top slab + body; pull = extent along the pull + 6 cm; thickness check).

Records: the 25 0a frames and the two be8ad081 cartons (single-frame replays, scene = the record's site scene),
and the rebuilt 0f batch (25 frames x 2 cartons; carton 1 on the rebuilt frame scene, carton 2 on its batch
predicted task scene). The panel above the view lists, per variant, the numbers of the evidence summaries
(docs/evidence/20261207_support_front_pull/replay: V0/V3-summary.json, 0f/0f-analysis.json). The target's own
support bodies are coloured orange (display copy of the scene only).

Display only: no device import or connection, no permit, no motion or valve command; every plan shown is an
offline replay result (NOT EXECUTABLE), not robot feedback and not physical acceptance. ``--screenshot PREFIX``
writes the rendered view of the given records and variants at the given playback times and exits.
"""
import argparse
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))

QUEUE = ROOT/'outputs/software-gap-20261203/q20261207sfp-1a9d172'
EVIDENCE = ROOT/'docs/evidence/20261207_support_front_pull/replay'
CONFIG = ROOT/'outputs/workbench/single_carton.field_obsR_20261208_support_front_pull.json'
PLAN_FILES = ('complete-plan-NOT-EXECUTABLE.json', 'complete-plan.json')
SHORT = ('21610fb9', 'a4fd78b6', 'bf0ab8b6', 'ca7aee32', 'f2482243')   # long edge inward (the task's 96 / 125 rejections)
VARIANTS = ('V0', 'V3')
VARIANT_TEXT = dict(V0='V0 改前（20261207 默认尺寸变体）：支撑体随拟合支撑面倾斜，外拉 = 最大尺寸 + 6 cm',
                    V3='V3 改后（20261208 变体）：支撑体正面竖直并对齐上箱正面，外拉 = 沿拉出方向的厚度 + 6 cm，厚度校核')
OWN_TOP, OWN_BODY, OWN_TILTED = '本箱支撑体·顶板（顶面 = 支撑面）', '本箱支撑体·主体（正面竖直）', '本箱支撑体（随支撑面倾斜）'
OWN_COLOURS = {OWN_TOP: '#ff9f43', OWN_BODY: '#e8803a', OWN_TILTED: '#e8803a'}
SIDE_CAMERA = dict(distance=.75, elevation=-10., below_m=.05, front_share=.5, az_offset=20.)
SECTION_MARGIN_M = .03


def own_support(x, box):
    """The box's own support body or its two parts (support_front_policy), not a shared lower's clipped piece."""
    end = '_for_' + str(box)
    return (isinstance(x, str) and x.startswith('rgbd_resting_support_') and '_adj_for_' not in x
            and (x.endswith(end) or x.endswith(end + '_top') or x.endswith(end + '_body')))


def plan_file(folder):
    return next((folder/n for n in PLAN_FILES if folder is not None and (folder/n).is_file()), None)


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default


# -- records -----------------------------------------------------------------------------------------------------
def items(queue):
    """[dict(key, group, frame, carton, label, runs={V0: dict(plan, scene_dir, scene_file)}, ...)] in display order."""
    out = []
    rep = sorted(p.name for p in (queue/'V3'/'rep1').iterdir() if p.is_dir()) if (queue/'V3'/'rep1').is_dir() else []
    for rec in sorted(rep, key=lambda r: (r not in SHORT, r)):
        runs = {v: dict(plan=queue/v/'rep1'/rec, scene_dir=queue/v/'rep1'/rec, scene_file=None) for v in VARIANTS}
        out.append(dict(key=f'0a/{rec}', group='0a', frame=rec, carton=None, runs=runs,
                        kind='矮箱（长边朝里）' if rec in SHORT else '高箱', summary_key={v: f'{v}/rep1/{rec}' for v in VARIANTS}))
    for side in ('left', 'right'):
        if (queue/'V3'/f'be8-{side}'/'be8ad081').is_dir():
            runs = {v: dict(plan=queue/v/f'be8-{side}'/'be8ad081', scene_dir=queue/v/f'be8-{side}'/'be8ad081', scene_file=None) for v in VARIANTS}
            out.append(dict(key=f'be8/{side}', group='be8', frame='be8ad081', carton=None, runs=runs,
                            kind='左箱' if side == 'left' else '右箱', summary_key={v: f'{v}/be8-{side}/be8ad081' for v in VARIANTS}))
    frames = sorted(p.name for p in (queue/'0f-V3').iterdir() if p.is_dir()) if (queue/'0f-V3').is_dir() else []
    for fr in frames:
        for k in (1, 2):
            runs = {v: dict(plan=queue/f'0f-{v}'/fr/f'carton-{k}', scene_dir=queue/f'0f-scene-{v}'/fr,
                            scene_file=None if k == 1 else 'native') for v in VARIANTS}
            out.append(dict(key=f'0f/{fr}/{k}', group='0f', frame=fr, carton=k, runs=runs, kind=f'第 {k} 箱', summary_key=None))
    return out


class Facts:
    """Numbers of the evidence summaries per item and variant (read only)."""

    def __init__(self, evidence):
        self.rows = {}
        for v in VARIANTS:
            for r in read_json(evidence/f'{v}-summary.json', []) or []:
                key = r['folder'].split('q20261207sfp-1a9d172/')[-1]
                self.rows[key] = r
        self.f0 = read_json(evidence/'0f'/'0f-analysis.json', {}) or {}

    def get(self, item, variant):
        if item['summary_key'] is not None:
            return ('0a', self.rows.get(item['summary_key'][variant]))
        f = ((self.f0.get('frames') or {}).get(item['frame']) or {}).get(variant) or {}
        c = next((c for c in f.get('cartons', []) if str(c.get('carton')) == str(item['carton'])), None)
        return ('0f', dict(c, batch_size=f.get('batch_size'), stop=f.get('stop')) if c else (dict(missing=True, batch_size=f.get('batch_size'), stop=f.get('stop')) if f else None))


def fmt_m(x, unit='mm', k=1000., nd=1):
    return '—' if x is None else f'{k * float(x):.{nd}f} {unit}'


def fact_lines(kind, r):
    if r is None:
        return ['没有这条记录的汇总']
    if kind == '0a':
        lines = [f"结果 {r.get('outcome')}" + (f" · 规划 {r['plan_ready_s']:.1f} s（离线回放）" if r.get('plan_ready_s') else '')]
        if r.get('error'): lines.append('失败：' + str(r['error'])[:110])
        if r.get('envelope_m'):
            lines.append('箱包络 ' + '×'.join(f'{1000 * x:.0f}' for x in r['envelope_m']) + f" mm（厚度来源：{r.get('thickness_source')}）")
        if r.get('straight_pull_m') is not None:
            pull = r.get('pull_record') or {}
            rule = '沿拉出方向的厚度' if pull.get('mode') == 'ALONG_PULL_DIRECTION' else '最大尺寸'
            lines.append(f"外拉直线 {r['straight_pull_m']:.3f} m（{rule} + {'60' if r.get('detach_profile') == 'OUTWARD' else '100'} mm）"
                         + (f" · 脱离+转运段 {r['detach_transfer_s']:.1f} s" if r.get('detach_transfer_s') else ''))
        ch = r.get('chosen_release') or {}; rej = r.get('rejected_release_points') or {}
        if ch:
            lines.append(f"释放点：第 {ch.get('order')} 个 {tuple(ch.get('point') or ())}（之前被本箱支撑体拒 {rej.get('own_support', 0)} 个、"
                         f"被 072 挡板拒 {rej.get('layout_072', 0)} 个、其它 {rej.get('other', 0)} 个）")
        if r.get('transfer_min_to_own_support_m') is not None:
            lines.append(f"转运段货箱离本箱支撑体最近 {fmt_m(r['transfer_min_to_own_support_m'])}")
        sup = [s for s in r.get('supports') or [] if s.get('applied')]
        if sup:
            over = ' / '.join(f"{s['original_overhang_mm']:.1f}" for s in sup if s.get('original_overhang_mm') is not None)
            al = '对齐上箱正面' if all(s.get('aligned') for s in sup) else '部分未对齐（LOWER_FRONT_NOT_ALIGNED）'
            lines.append(f"本箱支撑体 {len(sup)} 个：正面竖直、{al}；改前顶面前棱超出上箱正面 {over} mm")
        elif r.get('supports') is not None:
            lines.append(f"本箱支撑体 {len(r['supports'])} 个：随拟合支撑面倾斜（改前做法）")
        return lines
    if r.get('missing'):
        return [f"这一批只有 {r.get('batch_size')} 箱（{r.get('stop')}），没有这一箱"]
    lines = [f"结果 {r.get('outcome')}" + (f" · 规划 {r['planning_s']:.1f} s（离线 0f）" if r.get('planning_s') is not None else '')
             + f" · 本批 {r.get('batch_size')} 箱，{r.get('stop')}" + (f" · 目标 …{str(r['target'])[-9:]}" if r.get('target') else '')]
    if r.get('error'): lines.append('失败：' + str(r['error'])[:150])
    ch = r.get('chosen')
    if ch:
        prof = ch[0].split('/')[-1]
        lines.append(f"外拉档 {'60 mm' if prof == 'outward' else '100 mm' if prof.endswith('100mm') else prof} · 释放点第 {ch[1][0]} 个 {tuple(ch[1][1])}")
    grids = r.get('grids') or {}
    if grids:
        own = sum(g.get('own', 0) for g in grids.values()); first = [g.get('first') for g in grids.values()]
        lines.append(f"释放点网格 {len(grids)} 个：被本箱支撑体拒 {own} 个；第一点 " + '、'.join(str(x) for x in first))
    if r.get('motion_s') is not None: lines.append(f"计划动作（接近→空载返回，0.10 rad/s）{r['motion_s']:.1f} s")
    lines.append(f"本箱支撑体：顶板+主体 {r.get('own_parts', 0)} 块 · 整块倾斜体 {r.get('own_whole', 0)} 块")
    return lines


def short_label(item, facts):
    """Selector line: record, kind and the V0 -> V3 change in one glance."""
    k0, r0 = facts.get(item, 'V0'); _, r3 = facts.get(item, 'V3')
    head = {'0a': '0a 单帧', 'be8': 'be8ad081', '0f': '0f 批内'}[item['group']] + f" · {item['frame']} · {item['kind']}"

    def tag(kind, r):
        if r is None: return '?'
        if kind == '0a':
            if r.get('outcome') != 'PLAN_READY': return '无计划'
            ch = r.get('chosen_release') or {}
            return f"释放点{ch.get('order', '?')}"
        if r.get('missing'): return '—'
        if r.get('outcome') != 'PLAN_READY': return '无计划'
        return f"释放点{r['chosen'][1][0]}" if r.get('chosen') else 'PLAN_READY'
    differ = item['group'] == '0f' and r0 and r3 and r0.get('target') and r3.get('target') and r0['target'] != r3['target']
    return f"{head} · V0 {tag(k0, r0)} → V3 {tag(k0, r3)}" + (' · 目标不同（V0 跳过了 V3 抓的那箱）' if differ else '')


def load_variant(item, variant):
    """(plan or None, scene dict, boxes, target id, plan file) of one item and variant, display copy of the scene."""
    from unloading_sim.workbench import plan_record
    run = item['runs'][variant]
    path = plan_file(run['plan'])
    plan = plan_record.load(path) if path is not None else None
    target = (plan or {}).get('binding', {}).get('physical_cycle', {}).get('target', {}).get('id') if plan else None
    if target is None and item['group'] == '0f':
        r = Facts.cache.get(item, variant)[1] if Facts.cache else None
        target = (r or {}).get('target')
    if target is None and run['plan'].is_dir():
        # A carton without a plan: the target its search used (<target>-candidates.json of the carton folder).
        names = sorted(p.name[:-len('-candidates.json')] for p in run['plan'].glob('*-candidates.json'))
        target = names[0] if len(names) == 1 else None
    scene = None
    if run['scene_file'] == 'native' and target is not None:
        scene = read_json(run['plan']/f'native-scene-{target}.json')
    if scene is None:
        scene = read_json(run['scene_dir']/'site-scene.json')
    boxes = (read_json(run['scene_dir']/'geometry.json', {}) or {}).get('boxes', [])
    world = []
    for o in (scene or {}).get('world', []):
        o = dict(o)
        if target is not None and o.get('category') == 'confirmed_stack_support' and own_support(o.get('id'), target):
            o['category'] = OWN_TOP if o['id'].endswith('_top') else OWN_BODY if o['id'].endswith('_body') else OWN_TILTED
        world.append(o)
    return plan, dict(scene or {}, world=world), boxes, target, path


def manager_of(plan, scene, boxes):
    """The read-only fields the 3D view reads from a TaskManager."""
    q_start = np.asarray(plan['q_start'], float) if plan is not None else None
    return SimpleNamespace(plan=plan, reset=None, scene=scene, boxes=boxes, cycle=None, phase='PLAN_READY' if plan is not None else 'NO_PLAN',
                           observation=SimpleNamespace(q_start=q_start), vacuum=SimpleNamespace(holding=False))


def face_normal(plan):
    try:
        return np.asarray(plan['binding']['physical_cycle']['candidate']['face']['normal'], float)
    except (KeyError, TypeError):
        return None


def lateral_of(normal):
    """Horizontal unit vector perpendicular to the gripped face normal (base +X when no plan gives one)."""
    n = np.array([1., 0., 0.]) if normal is None else np.asarray(normal, float)
    h = np.array([n[0], n[1], 0.]); h = h / (np.linalg.norm(h) or 1.)
    return np.array([-h[1], h[0], 0.])


def section_scene(scene, boxes, target, normal, margin=SECTION_MARGIN_M):
    """Display copy for the section view: only the target's own support bodies, each cut along its lateral axis to the
    target's width plus ``margin`` per side, and only the target's measured box. Nothing here is a planning object."""
    box = next((b for b in boxes if b.get('id') == target and 'pose' in b and 'size_m' in b), None)
    if box is None:
        return None, None
    B = np.asarray(box['pose'], float); half = np.asarray(box['size_m'], float) / 2
    lat = lateral_of(normal); centre = B[:3, 3]
    half_width = float(np.abs(lat @ B[:3, :3]) @ half)
    world = []
    for o in scene.get('world', []):
        if not str(o.get('category', '')).startswith('本箱') or 'size' not in o:
            continue
        P = np.asarray(o['pose'], float); size = np.asarray(o['size'], float)
        k = int(np.argmax(np.abs(P[:3, :3].T @ lat))); a = P[:3, k]
        d = float(a @ (centre - P[:3, 3]))
        lo, hi = max(d - half_width - margin, -size[k] / 2), min(d + half_width + margin, size[k] / 2)
        if hi <= lo:
            continue
        Q = P.copy(); Q[:3, 3] = P[:3, 3] + a * (lo + hi) / 2; cut = size.copy(); cut[k] = hi - lo
        world.append(dict(o, pose=Q.tolist(), size=cut.tolist(), id=o['id'] + '（剖面显示：本箱宽度内的一段）'))
    return dict(scene, world=world), [box]


def side_camera(view, plan, boxes, target):
    """Look at the target from its side (horizontal, perpendicular to the gripped face normal): the support's front
    profile under the carton is seen in silhouette (use with the section view, the full support is 1.6 m wide)."""
    box = next((b for b in boxes if b.get('id') == target), None)
    if not box or 'pose' not in box:
        return False
    B = np.asarray(box['pose'], float); half = np.asarray(box['size_m'], float) / 2
    n = face_normal(plan); lat = lateral_of(n)
    h = np.array([-lat[1], lat[0], 0.])                    # horizontal face normal (out of the gripped face)
    depth = float(np.abs(h @ B[:3, :3]) @ half); height = float(np.abs(np.array([0., 0., 1.]) @ B[:3, :3]) @ half)
    # Aim at the carton's bottom-front edge, where the support's top-front edge sits (V0 leans out, V3 is flush).
    c = view.camera
    c.lookat[:] = B[:3, 3] + h * depth * SIDE_CAMERA['front_share'] - np.array([0., 0., height + SIDE_CAMERA['below_m']])
    c.distance = SIDE_CAMERA['distance']
    c.azimuth = math.degrees(math.atan2(lat[1], lat[0])) + SIDE_CAMERA['az_offset']; c.elevation = SIDE_CAMERA['elevation']
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--queue', type=Path, default=QUEUE, help='replay queue folder of the task (V0/V3, 0f-V0/V3, 0f-scene-V0/V3)')
    parser.add_argument('--evidence', type=Path, default=EVIDENCE, help='evidence replay folder (V0/V3-summary.json, 0f/0f-analysis.json)')
    parser.add_argument('--config', type=Path, default=CONFIG)
    parser.add_argument('--first', default='a4fd78b6', help='record shown first (key or frame prefix, e.g. a4fd78b6, 0f/3d6ec7b8/1)')
    parser.add_argument('--variant', choices=VARIANTS, default='V3')
    parser.add_argument('--screenshot', type=Path, help='write <prefix>-<item>-<variant>-<t>s.png for --items x V0/V3 x --at, then exit')
    parser.add_argument('--items', nargs='*', default=None, help='items for --screenshot (default: --first)')
    parser.add_argument('--at', type=float, nargs='*', default=None, help='playback times for --screenshot (default 0 and the transfer)')
    parser.add_argument('--side', action='store_true', help='--screenshot with the side camera on the target')
    parser.add_argument('--cams', default=None, help='--screenshot: side cameras "distance,elevation,az_offset,below_m;..." (tuning)')
    parser.add_argument('--size', default='1600x1000')
    args = parser.parse_args()
    all_items = items(args.queue)
    if not all_items: raise SystemExit(f'{args.queue} 里没有本任务的回放记录')
    facts = Facts(args.evidence); Facts.cache = facts

    def find_item(key):
        return next((i for i in all_items if i['key'] == key), None) or next((i for i in all_items if i['frame'].startswith(key) or i['key'].startswith(key)), None)
    start = find_item(args.first) or all_items[0]

    import tkinter as tk
    from tkinter import ttk
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.single_carton.scene_gpu import make_scene_view
    from unloading_sim.workbench.single_carton.scene_view import SCENE_COLOURS
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    SCENE_COLOURS.update(OWN_COLOURS)   # display colours of this tool's own categories (display copy of the scene)
    config = load(args.config)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)

    root = tk.Tk(); root.geometry(args.size)
    root.title('三维仿真环境 · support_front_pull 对照（V0 改前 / V3 改后，离线回放，只读，不连接设备）')
    state = dict(item=start, variant=args.variant, view=None, data=None, full=None)
    section = tk.BooleanVar(value=bool(args.side))

    top = ttk.Frame(root); top.pack(side='top', fill='x', padx=6, pady=(6, 0))
    ttk.Label(top, text='记录').pack(side='left', padx=(0, 6))
    labels = [short_label(i, facts) for i in all_items]
    choice = tk.StringVar(value=labels[all_items.index(start)])
    combo = ttk.Combobox(top, textvariable=choice, values=labels, state='readonly', width=78); combo.pack(side='left')
    variant = tk.StringVar(value=args.variant)
    for v in VARIANTS:
        ttk.Radiobutton(top, text={'V0': 'V0 改前', 'V3': 'V3 改后'}[v], value=v, variable=variant,
                        command=lambda: show(state['item'], variant.get())).pack(side='left', padx=(12, 0))
    ttk.Checkbutton(top, text='剖面侧视（只看本箱和本箱支撑体）', variable=section, command=lambda: toggle_section()).pack(side='left', padx=(16, 0))
    ttk.Button(top, text='对准本箱', command=lambda: focus()).pack(side='left', padx=(6, 0))
    ttk.Button(top, text='重新回放', command=lambda: state['view'] and state['view'].display is not None and state['view'].manager.plan is not None
               and state['view'].play_plan()).pack(side='left', padx=(6, 0))

    panel = ttk.Frame(root); panel.pack(side='top', fill='x', padx=6, pady=(4, 0))
    cols = {}
    for i, v in enumerate(VARIANTS):
        frame = tk.Frame(panel, bd=2, relief='groove', padx=6, pady=3); frame.grid(row=0, column=i, sticky='nsew', padx=(0 if i == 0 else 6, 0))
        panel.columnconfigure(i, weight=1, uniform='c')
        title = tk.Label(frame, anchor='w', justify='left', font=('Noto Sans CJK SC', 10, 'bold'), wraplength=760)
        body = tk.Label(frame, anchor='w', justify='left', font=('Noto Sans CJK SC', 9), wraplength=760)
        title.pack(fill='x'); body.pack(fill='x'); cols[v] = (frame, title, body)
    legend = ttk.Label(root, foreground='#556', text='橙色 = 被抓箱自己的支撑体（V3：顶板 + 竖直正面的主体；V0：随支撑面倾斜的整块）· 棕色 = 其它支撑体 · 黄色 = 实测纸箱包络 · '
                       '剖面侧视只画本箱宽度内的一段支撑体（显示用，不是规划对象）· 回放的是离线计划（NOT EXECUTABLE），不是真机反馈 · 键 v 切换 V0 / V3')
    legend.pack(side='top', fill='x', padx=8, pady=(2, 0))

    def fill_panel(item, active):
        for v in VARIANTS:
            frame, title, body = cols[v]
            kind, r = facts.get(item, v)
            on = v == active
            bg = '#fff4e0' if on else root.cget('bg')
            for w in (frame, title, body): w.configure(bg=bg)
            frame.configure(relief='solid' if on else 'groove')
            title.configure(text=('▶ 正在显示 · ' if on else '') + VARIANT_TEXT[v])
            body.configure(text='\n'.join(fact_lines(kind, r)))

    def apply(aim=False):
        """Put the current record into the view (full scene or the section copy); the plan object is kept, so a
        running playback goes on when only the section mode changes."""
        plan, scene, boxes, target = state['full']
        sc, bx = scene, boxes
        cut_ok = False
        if section.get():
            cut = section_scene(scene, boxes, target, face_normal(plan))
            if cut[0] is not None: sc, bx = cut; cut_ok = True
        manager = manager_of(plan, sc, bx)
        view = state['view']
        if view is None:
            view = make_scene_view(root, config=config, planner=planner, model=model, manager=manager, backend=SimpleNamespace(joint=None), standalone=True)
            view.pack(fill='both', expand=True, padx=6, pady=6); view.load(); state['view'] = view
        else:
            view.manager = manager
            if hasattr(view, '_args'): view._args['manager'] = manager
        if hasattr(view, 'vis') and 0 in view.vis: view.vis[0].set(not section.get())   # STEP parts hidden in the section view
        if aim and section.get() and hasattr(view, 'camera'):
            if not (cut_ok and side_camera(view, plan, boxes, target)) and hasattr(view, 'reset_view'): view.reset_view(draw=False)
        view._sig = None; view.refresh(); view.draw()
        return view, manager

    def show(item, v):
        new_item = state['item'] is not item or state['view'] is None
        state.update(item=item, variant=v); variant.set(v); choice.set(labels[all_items.index(item)])
        plan, scene, boxes, target, path = load_variant(item, v)
        state['full'] = (plan, scene, boxes, target); state['data'] = (plan, boxes, target)
        view, manager = apply(aim=new_item)
        fill_panel(item, v)
        root.title(f"三维仿真环境 · support_front_pull 对照 · {item['key']} · {v}"
                   + (f" · {path.name}" if path is not None else ' · 没有完整计划') + '（离线回放，只读，不连接设备）')
        if args.screenshot is None and plan is not None:
            def autoplay(tries=0):
                cur = state['view']
                if cur is not view or cur.manager.plan is not plan: return
                if getattr(cur, 'display', None) is not None: cur.play_plan()
                elif tries < 600: root.after(200, lambda: autoplay(tries + 1))
            root.after(800, autoplay)

    def toggle_section():
        if state['full'] is None: return
        view, _ = apply(aim=True)
        if not section.get() and hasattr(view, 'reset_view'): view.reset_view()

    def focus():
        view = state['view']
        if view is None or not hasattr(view, 'camera') or state['data'] is None: return
        plan, boxes, target = state['data']
        if side_camera(view, plan, boxes, target): view.draw()

    combo.bind('<<ComboboxSelected>>', lambda _: show(all_items[labels.index(choice.get())], variant.get()))
    root.bind('<KeyPress-v>', lambda _: show(state['item'], 'V0' if variant.get() == 'V3' else 'V3'))

    def tick():
        try:
            if not root.winfo_exists(): return
            if state['view'] is not None: state['view'].refresh()
            root.after(200, tick)
        except tk.TclError: pass
    show(start, args.variant); tick()
    if args.screenshot is None:
        root.mainloop(); return

    # -- screenshot mode -------------------------------------------------------------------------------------------
    import time
    view = state['view']; deadline = time.monotonic() + 300
    while getattr(view, 'display', None) is None and time.monotonic() < deadline:
        root.update(); time.sleep(.05)
    if getattr(view, 'display', None) is None:
        raise SystemExit('三维模型没有加载出来（无 GPU 渲染时请直接开窗口查看）')
    keys = args.items or [start['key']]
    for key in keys:
        item = find_item(key)
        if item is None: print('没有这条记录', key); continue
        for v in VARIANTS:
            show(item, v)
            for _ in range(10): root.update(); time.sleep(.03)
            view.motion.sync(view.manager); tl = view.motion.timeline
            times = args.at if args.at is not None else ([0.] if tl is None else [0., tl.total * .45])
            cams = [tuple(float(x) for x in c.split(',')) for c in args.cams.split(';')] if args.cams else [None]
            for t, cam in [(t, cam) for cam in cams for t in times]:
                if cam is not None:
                    SIDE_CAMERA.update(distance=cam[0], elevation=cam[1], az_offset=cam[2], below_m=cam[3])
                if args.side: focus()
                else: view.reset_view(draw=False)
                if tl is not None:
                    view.motion.seek(min(t, tl.total)); view.motion.playing = False; view._motion_changed()
                else:
                    view._sig = None; view.refresh()
                for _ in range(8): root.update(); time.sleep(.03)
                tag = '' if cam is None else '-cam' + '_'.join(f'{x:g}' for x in cam)
                target = args.screenshot.with_name(f"{args.screenshot.stem}-{item['key'].replace('/', '_')}-{v}{tag}-{t:05.1f}s.png")
                try:
                    from PIL import ImageGrab
                    root.update(); x, y = root.winfo_rootx(), root.winfo_rooty()
                    ImageGrab.grab(bbox=(x, y, x + root.winfo_width(), y + root.winfo_height())).save(target)
                except Exception:
                    from PIL import ImageTk
                    if getattr(view, 'photo', None) is not None: ImageTk.getimage(view.photo).convert('RGB').save(target)
                print(target)
    root.destroy()


Facts.cache = None

if __name__ == '__main__':
    main()
