"""Show the loaded-return retry chain of one replay in the 3D simulation environment.

    python tools/view_return_retry_in_sim.py <retry-probe folder | return-retry-probe.json> --config <single-carton config>

Input: the output of ``tools/probe_return_retry.py`` (a replay in which every
stage of the chain was screened on its own). Left: the chain in its production
order with every screened option and its result:

  0. direct return        Pilz PTP detach end -> release (a joint straight line)
  1. mirrored vias        arm tilted back toward the J1 axis, J1 / wrist kept, J4 keeps the carton attitude
  2. above the release    a point 2 / 5 / 10 cm straight above the release, then down
  3. free-lane centre     pull out along the face normal, slide to the lane centre, then turn
  4. lift / retreat       TCP up / out by 6 / 12 cm first, alone or with a mirrored via
  5. OMPL                 the same goal searched by OMPL, only when 1-4 find nothing
  *  the plan's actual loaded return (planned and fully audited)

Selecting an option plays the record's approach, contact and detach and then
that option's joint lines (Pilz PTP moves along joint straight lines) on the
display robot with the carried carton; "跳到碰撞处" puts the robot where the
screen found the first shortfall. TCP traces of every option of the selected
stage are drawn (green clear, red rejected, grey not reached).

Display only: no device import or connection, no motion or valve command. Option
timing is an estimate (trapezoid at 0.10 rad/s, 0.20 rad/s^2); option paths are
joint-line SCREEN results, not planned or audited paths. ``--screenshot`` writes
PNG frames for ``--shots`` and exits.
"""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))

V_MAX, A_MAX = .10, .20           # display timing estimate only
LEG_SAMPLES = 60
TRACE_SAMPLES = 40
STAGE_TITLES = {'DIRECT': '0 直连（Pilz PTP）', 'MIRRORED': '1 镜像中间点', 'ABOVE': '2 释放点正上方', 'CENTRE': '3 通道中线',
                'LIFT': '4 抬升 / 外退', 'OMPL': '5 OMPL（同一终点）', 'PLAN': '★ 实际计划的带载返回'}
STAGE_NOTES = {
    'DIRECT': '从脱离终点直接 PTP 到释放位姿（关节空间直线）。规划或发送路径审计没通过，才进入重试。',
    'MIRRORED': '中间点 = 释放位姿的大臂/小臂 + 脱离终点的 J1 和手腕；大臂按 5° 一档向后（J2 +、J3 −）倒到 J2 上限，'
                'J4 补偿使箱子姿态不变。先试两段（脱离终点→中间点→释放），再试三段（中间点→只转 J1→释放）。',
    'ABOVE': '释放位姿正上方 2 / 5 / 10 cm（吸具姿态不变，取最接近释放位姿的 IK 解，关节跳变 > 30° 不用）；'
             '先直接去正上方再竖直落下，再试“镜像中间点 → 正上方 → 落下”。',
    'CENTRE': '箱子先沿吸附面法向外退 6 / 12 cm，再保持姿态横移到两侧障碍之间的通道中线（每 8 cm 一个 IK 节点），'
              '然后直接去释放位姿，或再经镜像中间点。',
    'LIFT': 'TCP 先上抬 6 / 12 cm、外退 6 / 12 cm 或外退加上抬 6 cm（IK 取最接近脱离终点的解），'
            '单独一个中间点，或再接镜像中间点。',
    'OMPL': '1–4 级都没有通过筛查的选项时，同一终点改用 OMPL 搜索（预算同现场配置）。本工具不搜索它。',
    'PLAN': '这次重放最终使用的带载返回：经中间点的 Pilz PTP 逐段规划，并通过完整发送路径审计。'}
OPTION_COLOURS = dict(PASS='#7bd88f', FAIL='#ff5a5a', SKIP='#8a96a6')
RESULT_NAMES = dict(PASS='通过', FAIL='被拒', SKIP='—')


def trapezoid(q0, q1):
    """(times, q) of one joint straight line, synchronised trapezoid (display estimate)."""
    q0 = np.asarray(q0, float); q1 = np.asarray(q1, float); d = float(np.max(np.abs(q1 - q0)))
    if d < 1e-9: return np.array([0., .05]), np.array([q0, q1])
    if d >= V_MAX**2/A_MAX: T = d/V_MAX + V_MAX/A_MAX; ta = V_MAX/A_MAX
    else: ta = np.sqrt(d/A_MAX); T = 2*ta
    t = np.linspace(0., T, LEG_SAMPLES); vp = d/(T - ta)

    def s(x):
        if x < ta: return .5*vp/ta*x*x
        if x > T - ta: return d - .5*vp/ta*(T - x)**2
        return .5*vp*ta + vp*(x - ta)
    f = np.array([s(x)/d for x in t])
    return t, q0 + f[:, None]*(q1 - q0)


def knots_points(knots):
    """Sent-point-like list over consecutive joint lines; also the time each leg starts."""
    points = []; starts = []; t0 = 0.
    for a, b in zip(knots[:-1], knots[1:]):
        t, q = trapezoid(a, b); starts.append(t0)
        points += [dict(t=float(t0 + ti), q=list(map(float, qi))) for ti, qi in zip(t, q)][1 if points else 0:]
        t0 += float(t[-1])
    return points, starts, t0


def load_probe(path):
    path = Path(path)
    if path.is_dir(): path = path/'return-retry-probe.json'
    probe = json.loads(path.read_text())
    folder = Path(probe['replay_folder'])
    plan_file = next((folder/n for n in ('complete-plan-NOT-EXECUTABLE.json', 'complete-plan.json') if (folder/n).is_file()), None)
    if plan_file is None: raise SystemExit(f'{folder} 没有完整计划，无法显示接近 / 接触 / 脱离')
    from unloading_sim.workbench import plan_record
    plan = plan_record.load(plan_file)
    scene = json.loads((folder/'site-scene.json').read_text()) if (folder/'site-scene.json').is_file() else None
    geometry = folder/'geometry.json'
    boxes = json.loads(geometry.read_text()).get('boxes', []) if geometry.is_file() else []
    return probe, plan, scene, boxes


def plan_call(probe, plan):
    """The probe call of the accepted candidate: its detach end is the plan's detach end."""
    detach = next((s for s in plan['segments'] if s['stage'] == 'detach'), None)
    if detach is None or not probe['calls']: return probe['calls'][0] if probe['calls'] else None
    qe = np.asarray(detach['package']['prepared']['points'][-1]['q'], float)
    return min(probe['calls'], key=lambda c: float(np.max(np.abs(np.asarray(c['qe']) - qe))))


def failure_text(failure):
    if not failure: return ''
    pair = failure.get('pair'); text = '碰撞/间隙不足' if pair else str(failure.get('reason') or failure)
    if pair: text += ' ' + ' ↔ '.join(map(str, pair))
    if failure.get('surface_distance_m') is not None: text += f" 距离 {1000*float(failure['surface_distance_m']):.1f} mm"
    return text


def options_of(call, plan):
    """[(stage key, [option dict])] in the chain's order."""
    qe, goal = call['qe'], call['goal']
    ret = next((s for s in plan['segments'] if s['stage'] in ('return', 'transfer')), None)
    retry = (((ret or {}).get('package') or {}).get('evidence') or {}).get('planner', {}).get('loaded_return_retry') if ret else None
    after = (retry or {}).get('after') or ''
    # The direct return's rejection names the pair and the rejected state (q_rad): its place on the joint line.
    import re
    pair = re.search(r"'pair': \[([^\]]*)\]", after); state = re.search(r"'q_rad': \[([^\]]*)\]", after)
    fraction = None
    if state:
        q = np.array([float(x) for x in state.group(1).split(',')]); a = np.asarray(qe); b = np.asarray(goal)
        fraction = float(np.clip(np.dot(q - a, b - a)/max(np.dot(b - a, b - a), 1e-12), 0., 1.))
    what = ('碰撞/间隙不足 ' + ' ↔ '.join(x.strip(" '") for x in pair.group(1).split(','))) if pair else after[:200]
    out = [('DIRECT', [dict(label='脱离终点 → 释放', knots=[qe, goal], result='FAIL', legs=None, fail_leg=0 if fraction is not None else None,
                            fraction=fraction,
                            detail=(f"{'发送路径审计' if 'SENT_PATH' in after else '规划'}未通过：{what}"
                                    + (f'（路径约 {100*fraction:.0f}% 处）' if fraction is not None else '')) if after else
                                   '直连未通过（见重放记录）')])]
    chosen = call.get('chain_choice'); reached = True
    for stage in call['stages']:
        rows = []
        for k, row in enumerate(stage.get('rows') or []):
            vias = row.get('vias'); legs = row.get('legs') or []
            label = ' '.join(x for x in (
                f"{1000*row['height_m']:.0f} mm 高" if row.get('height_m') is not None else '',
                f"外退 {1000*row['retreat_m']:.0f} mm" if row.get('retreat_m') is not None else '',
                f"上抬/外退 {row['outward_up_mm']} mm" if row.get('outward_up_mm') is not None else '',
                ('直接' if row.get('arm_back_deg') is None else f"大臂后倒 {row['arm_back_deg']:g}°") if 'arm_back_deg' in row else '',
                f"{len(vias)} 个中间点" if vias else '') if x)
            if not vias:
                rows.append(dict(label=label or f'选项 {k+1}', knots=None, result='FAIL', detail=row.get('conclusion', ''))); continue
            clear = row.get('conclusion') == 'PASS'
            bad = next((i for i, l in enumerate(legs) if not l.get('clear')), None)
            failure = legs[bad].get('failure') if bad is not None else None
            fraction = (failure or {}).get('fraction')
            detail = '通过筛查（所有关节直线段无碰撞）' if clear else \
                f"第 {bad+1 if bad is not None else '?'} 段被拒 {failure_text(failure)}" + (f'（该段 {100*float(fraction):.0f}% 处）' if fraction is not None else '')
            rows.append(dict(label=label or f'选项 {k+1}', knots=[qe] + vias + [goal], result='PASS' if clear else 'FAIL',
                             legs=legs, fail_leg=bad, fraction=fraction, detail=detail))
        if stage.get('error'): rows.append(dict(label='出错', knots=None, result='FAIL', detail=stage['error']))
        if not rows: rows.append(dict(label='无可用选项', knots=None, result='FAIL', detail='没有生成选项（例如没有有界通道 / IK）'))
        note = '' if reached else '（生产流程到不了这一级：前一级已通过；这里单独筛查以便查看）'
        for r in rows: r['note'] = note
        out.append((stage['key'], rows))
        if stage['key'] == chosen: reached = False
    out.append(('OMPL', [dict(label='同一终点 OMPL 搜索', knots=None, result='SKIP',
                              detail='1–4 级都失败时才用；' + ('本记录用到了' if chosen == 'OMPL_SAME_GOAL' else '本记录没有用到'))]))
    if ret is not None:
        out.append(('PLAN', [dict(label=f"实际计划（{(retry or {}).get('planner', '直连')}）", knots=None, result='PASS', segment=ret,
                                  detail='已规划并通过完整发送路径审计')]))
    return out


def option_plan(plan, option):
    """The record's approach, contact, detach plus this option as its loaded return (display copy)."""
    keep = [s for s in plan['segments'] if s['stage'] in ('approach', 'contact', 'detach')]
    if option.get('segment') is not None:
        segment = option['segment']
    else:
        points, starts, total = knots_points(option['knots'])
        option['leg_starts'] = starts; option['duration'] = total
        segment = dict(stage='return', package=dict(prepared=dict(points=points, send_duration_s=total)))
    return dict(plan, segments=keep + [segment])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('probe', help='output folder of tools/probe_return_retry.py, or its return-retry-probe.json')
    parser.add_argument('--config', type=Path, default=ROOT/'configs/workbench/single_carton.example.json')
    parser.add_argument('--size', default='1750x1000')
    parser.add_argument('--screenshot', type=Path, help='write <stem>-<shot>.png for every --shots item, then exit')
    parser.add_argument('--shots', nargs='*', default=[], help='STAGE:index[:collision|:end|:t=<s>] e.g. MIRRORED:0:collision')
    args = parser.parse_args()
    probe, plan, scene, boxes = load_probe(args.probe)
    call = plan_call(probe, plan)
    if call is None: raise SystemExit('探测结果里没有带载返回重试（这次重放的直连返回一次就通过了）')
    chain = options_of(call, plan)

    import tkinter as tk
    from tkinter import ttk
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.single_carton import scene_motion
    from unloading_sim.workbench.single_carton.scene_gpu import make_scene_view
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    config = load(args.config)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    for key, colour in OPTION_COLOURS.items(): scene_motion.STAGE_COLOURS['option_' + key] = colour
    manager = SimpleNamespace(plan=plan, reset=None, scene=scene, boxes=boxes, cycle=None, phase='PLAN_READY',
                              observation=SimpleNamespace(q_start=np.asarray(plan['q_start'], float)), vacuum=SimpleNamespace(holding=False))

    def tcp_trace(knots):
        q = np.vstack([trapezoid(a, b)[1][::max(1, LEG_SAMPLES//TRACE_SAMPLES)] for a, b in zip(knots[:-1], knots[1:])])
        return np.array([np.asarray(model.tcp(x), float)[:3, 3] for x in q])
    for _, rows in chain:
        for r in rows:
            if r.get('knots'): r['trace'] = tcp_trace(r['knots'])

    root = tk.Tk(); root.title(f"三维仿真环境 · 带载返回重试链 · 记录 {Path(probe['source_record']).name[:8]}（只读，不连接设备）")
    root.geometry(args.size)
    panes = ttk.PanedWindow(root, orient='horizontal'); panes.pack(fill='both', expand=True, padx=6, pady=6)
    left = ttk.Frame(panes, width=520); panes.add(left, weight=0)
    view = make_scene_view(panes, config=config, planner=planner, model=model, manager=manager, backend=SimpleNamespace(joint=None), standalone=True)
    panes.add(view, weight=1)
    ttk.Label(left, text=f"脱离终点 → 释放位姿；本次生产顺序选中：{STAGE_TITLES.get(call.get('chain_choice'), call.get('chain_choice'))}",
              wraplength=500, font=('TkDefaultFont', 11, 'bold')).pack(anchor='w', pady=(0, 4))
    tree = ttk.Treeview(left, columns=('result', 'detail'), show='tree headings', height=24)
    tree.heading('#0', text='级 / 选项'); tree.heading('result', text='结果'); tree.heading('detail', text='说明')
    tree.column('#0', width=230); tree.column('result', width=60, anchor='center'); tree.column('detail', width=520)
    tree.tag_configure('PASS', foreground='#1f8a3b'); tree.tag_configure('FAIL', foreground='#c0392b'); tree.tag_configure('SKIP', foreground='#6c7a89')
    scroll = ttk.Scrollbar(left, orient='vertical', command=tree.yview); tree.configure(yscrollcommand=scroll.set)
    tree.pack(side='top', fill='both', expand=True);
    items = {}
    for key, rows in chain:
        passed = sum(r['result'] == 'PASS' for r in rows)
        parent = tree.insert('', 'end', text=STAGE_TITLES[key], values=('', f'{len(rows)} 个选项，{passed} 个通过' if key not in ('OMPL', 'PLAN', 'DIRECT') else ''),
                             open=key in ('DIRECT', call.get('chain_choice'), 'PLAN'))
        items[parent] = (key, None)
        first_pass = next((k for k, r in enumerate(rows) if r['result'] == 'PASS'), None)
        for k, r in enumerate(rows):
            tag = r['result'] if r.get('knots') or r.get('segment') is not None or r['result'] == 'SKIP' else 'SKIP'
            mark = RESULT_NAMES[r['result']] + (' ★' if k == first_pass and key not in ('PLAN',) else '')
            iid = tree.insert(parent, 'end', text=f'{k+1}. {r["label"]}', values=(mark, r['detail'] + r.get('note', '')), tags=(tag,))
            items[iid] = (key, k)
    info = tk.StringVar(value='选一个选项：在右侧播放它；红色/绿色/灰色细线是同一级所有选项的 TCP 轨迹。')
    ttk.Label(left, textvariable=info, wraplength=500, justify='left').pack(anchor='w', fill='x', pady=4)
    buttons = ttk.Frame(left); buttons.pack(anchor='w', fill='x')
    state = dict(stage=None, option=None)

    def select(key, k, at='return'):
        rows = dict(chain)[key]; state.update(stage=key, option=None if k is None else rows[k])
        option = state['option']
        info.set(STAGE_NOTES[key] + ('' if option is None else f"\n\n选中：{option['label']} — {option['detail']}{option.get('note', '')}"))
        if option is None or (option.get('knots') is None and option.get('segment') is None):
            view._motion_changed(); return
        manager.plan = option_plan(plan, option)
        view.motion.sync(manager); tl = view.motion.timeline
        start = next(e['t0'] for e in tl.entries if e['kind'] == 'move' and e['stage'] in ('return', 'transfer'))
        option['t_start'] = start
        if at == 'collision' and option.get('fail_leg') is not None:
            # The screen's fraction is along the joint line; the display time of that state on the trapezoid.
            leg = option['fail_leg']; f = float(option.get('fraction') or 0.)
            times, q = trapezoid(option['knots'][leg], option['knots'][leg + 1])
            progress = np.linalg.norm(q - q[0], axis=1)/max(np.linalg.norm(q[-1] - q[0]), 1e-12)
            view.motion.seek(start + option['leg_starts'][leg] + float(np.interp(f, progress, times))); view.motion.playing = False
        elif at == 'end':
            view.motion.seek(tl.total); view.motion.playing = False
        elif isinstance(at, float):
            view.motion.seek(start + at); view.motion.playing = False
        else:
            view.motion.seek(max(0., start - 2.)); view.motion.playing = True; view.motion._wall = view.motion.clock()
            if view.motion.speed == 1.: view.motion.speed = 2.
        view._motion_changed()

    def on_select(_=None):
        sel = tree.selection()
        if sel and sel[0] in items: select(*items[sel[0]])
    tree.bind('<<TreeviewSelect>>', on_select)
    ttk.Button(buttons, text='▶ 从脱离终点播放', command=lambda: state['option'] and select(state['stage'], dict(chain)[state['stage']].index(state['option']))).pack(side='left')
    ttk.Button(buttons, text='⚠ 跳到碰撞处', command=lambda: state['option'] and select(state['stage'], dict(chain)[state['stage']].index(state['option']), 'collision')).pack(side='left', padx=6)
    ttk.Button(buttons, text='▶ 播放完整计划', command=lambda: (setattr(manager, 'plan', plan), view.play_plan())).pack(side='left')

    original_frame = view.motion.frame

    def frame(*a, **k):
        f = original_frame(*a, **k); key, option = state['stage'], state['option']
        if key is None: return f
        extra = []
        for r in dict(chain)[key]:
            if r.get('trace') is None or r is option: continue
            extra.append(dict(stage='option_' + r['result'], index=-1, xyz=r['trace'], fractions=np.linspace(0, 1, len(r['trace']))))
        traces = list(f['traces'])
        if option is not None and option.get('knots') is not None and traces:
            # The selected option is the last (loaded-return) segment: drawn in its result's colour.
            traces[-1] = dict(traces[-1], stage='option_' + option['result'])
        f = dict(f, traces=traces + extra)
        text = f'重试链 · {STAGE_TITLES[key]}'
        if option is not None:
            text += f" · {option['label']} · {RESULT_NAMES[option['result']]}"
            if option.get('knots') is not None: text += ' · 关节直线筛查结果（时间为估算，不是规划结果）'
        lines = [text] + ([option['detail'][:160]] if option is not None and option.get('detail') else []) + list(f['lines'])
        return dict(f, lines=lines)
    view.motion.frame = frame
    view.pack(fill='both', expand=True); view.load()

    def tick():
        try:
            if not root.winfo_exists(): return
            view.refresh(); root.after(200, tick)
        except tk.TclError: pass
    tick()
    if args.screenshot is None:
        root.mainloop(); return
    import time
    deadline = time.monotonic() + 180
    while (getattr(view, 'display', None) is None or getattr(view, '_loading', False)) and time.monotonic() < deadline:
        root.update(); time.sleep(.05)
    for _ in range(20): root.update(); time.sleep(.05)
    for shot in args.shots:
        parts = shot.split(':'); key = parts[0]; k = int(parts[1]) if len(parts) > 1 and parts[1] else None
        at = 'end' if 'end' in parts[2:] else 'collision' if 'collision' in parts[2:] else \
            next((float(p[2:]) for p in parts[2:] if p.startswith('t=')), 0.)
        if key == 'PLAN' and at == 0.: at = 'end'
        for iid, (s, j) in items.items():
            if s == key and j == k: tree.selection_set(iid); tree.see(iid)
        root.update(); select(key, k, at)
        for _ in range(10): root.update(); time.sleep(.03)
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
