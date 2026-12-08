"""Open the 3D simulation environment on one saved task record and replay its complete plan.

    python tools/view_plan_in_sim.py <task id | record folder | folder of record folders> --config <single-carton config>

The same view as the workbench's "三维仿真环境" (STEP static layer of the given
configuration, the record's task scene and measured cartons, robot with tool and
mast), with the playback bar: the plan's exact sent points of every segment, the
target carton riding the tool from the contact to the release.

Offline plans (``complete-plan-NOT-EXECUTABLE.json``, e.g. the replays of the task
2026-12-07) are shown too. A plan A result of that task (TRANSVERSE_SYNC_KEEP_GRASP)
is shown in the world it was planned in: the lift at that plan's H_sync, the plan A
task scene, the transverse belt highlighted and the released carton at its landing
pose on the belt; a plan B result names why plan A failed. Given a folder of record
folders, a selector switches between them.

Display only: no device import or connection, no permit, no motion or valve
command exists in this path. A plan shown here is the record's planning result,
not robot feedback and not physical acceptance. ``--screenshot`` writes PNG
frames at the given playback times and exits (needs a display or xvfb-run).
"""
import argparse
import glob
import json
from pathlib import Path
import re
from types import SimpleNamespace
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))

PLAN_FILES = ('complete-plan.json', 'complete-plan-NOT-EXECUTABLE.json')
RAISED_ROLES = ('LIFT_TOP', 'BELT_INCLINED', 'BELT_SLIDER', 'LIFT_INTERIOR')
PAIR = re.compile(r"""["']pair["']:\s*\[\s*["']([^"']+)["']\s*,\s*["']([^"']+)["']\s*\]""")
PLAN_A_CAMERA = dict(lookat=(-.2, -.1, .35), distance=1.6, azimuth=250., elevation=-35.)
STAGES = {'approach': '接近', 'contact': '接触', 'detach': '脱离', 'transfer': '转运', 'withdraw': '退离', 'return_empty': '空载返回',
          'release': '释放位', 'candidates': '候选'}


def plan_file(folder):
    return next((folder/name for name in PLAN_FILES if (folder/name).is_file()), None)


def is_record(folder):
    return folder.is_dir() and (plan_file(folder) is not None or (folder/'replay-report.json').is_file() or (folder/'geometry.json').is_file())


def strategy_record(folder):
    f = sorted(glob.glob(str(folder/'*-release-strategy.json')))
    return json.loads(Path(f[0]).read_text()) if f else None


def plan_a_scene(folder, h_m):
    """World of the plan A group planned at ``h_m`` (its registered native scene), or None."""
    for f in sorted(glob.glob(str(folder/'*-plan-a-*'/'native-scene-*-plan-a.json'))):
        world = json.loads(Path(f).read_text())['world']
        hs = {round(float(o['lift_h_m']), 9) for o in world if o.get('lift_h_m') is not None and o.get('role') in RAISED_ROLES}
        if round(float(h_m), 9) in hs:
            return dict(world=world, source=Path(f).name)
    return None


def plan_a_failure_notes(folder, strategy):
    """Why plan A failed, per H_sync group: stage, code and the colliding pair (raised lift parts named)."""
    a = (strategy or {}).get('plan_a') or {}
    status = a.get('status')
    if (strategy or {}).get('lift_interface', {}).get('status') == 'NOT_AVAILABLE' or status is None:
        return ['◎ 方案 A 未搜索（升降接口不可用）']
    notes = []
    for g in a.get('groups') or []:
        scene = glob.glob(str(folder/g['folder']/'native-scene-*-plan-a.json'))
        raised = {o['id'] for o in json.loads(Path(scene[0]).read_text())['world'] if o.get('role') in RAISED_ROLES} if scene else set()
        screened = []
        for f in sorted(glob.glob(str(folder/g['folder']/'*-[0-9]*'/'endpoint-precheck*.json'))):
            for r in json.loads(Path(f).read_text()):
                pair = (r.get('failure') or {}).get('pair') if isinstance(r, dict) else None
                if pair and set(pair) & raised: screened.append((r.get('stage'), pair))
        for r in (g.get('failures') or [])[:2]:
            m = PAIR.search(r.get('reason') or ''); pair = list(m.groups()) if m else None
            if pair and set(pair) & raised: why = '撞升起的横带机构 ' + ' ↔ '.join(p.replace('site_layout_layout_', '') for p in pair)
            elif screened: why = '终态预检里撞升起的横带机构 ' + ' ↔ '.join(p.replace('site_layout_layout_', '') for p in screened[0][1])
            elif pair: why = '碰撞 ' + ' ↔ '.join(pair)
            else: why = (r.get('reason') or '')[:80]
            notes.append(f"◎ 方案 A 在 h = {1000 * g['h_m']:.0f} mm 未成功：{STAGES.get(r.get('stage'), r.get('stage'))} {r.get('code')} · {why}")
    for r in a.get('reasons') or []:
        if r.get('stage') == 'release':
            notes.append(f"◎ 方案 A 未成功：{r.get('code')} · {(r.get('reason') or '')[:110]}")
    return (notes or [f'◎ 方案 A：{status}'])[:4]


def load_record(folder):
    """(plan, scene, boxes, notes) of one record folder; plan None without a complete plan."""
    from unloading_sim.workbench import plan_record
    from unloading_sim.workbench.single_carton import transverse_view as tv
    path = plan_file(folder)
    plan = plan_record.load(path) if path is not None else None
    scene = json.loads((folder/'site-scene.json').read_text()) if (folder/'site-scene.json').is_file() else None
    boxes = json.loads((folder/'geometry.json').read_text()).get('boxes', []) if (folder/'geometry.json').is_file() else []
    notes = [f"记录 {folder.name} · {path.name if path else '没有完整计划'}"
             + (' · 离线计划（NOT EXECUTABLE），不连接设备' if path is not None and path.name != PLAN_FILES[0] else '')]
    strategy = strategy_record(folder)
    a = tv.plan_a(plan)
    if a is not None:
        own = plan_a_scene(folder, a['h_m'])
        if own is not None:
            scene = dict(world=own['world']); notes.append(f"◎ 任务场景 = 方案 A 实际规划用的场景（{own['source']}，升降在 H_sync）")
        else:
            notes.append('◎ 没找到方案 A 的场景文件：任务场景按观测场景显示（升降在 home）')
    elif plan is not None and (tv.strategy(plan) or {}).get('plan') == tv.PLAN_B:
        notes += plan_a_failure_notes(folder, strategy)
    return plan, scene, boxes, notes


def record_manager(plan, scene, boxes, notes=()):
    """The read-only fields the 3D view reads from a TaskManager."""
    q_start = np.asarray(plan['q_start'], float) if plan is not None else None
    return SimpleNamespace(plan=plan, reset=None, scene=scene, boxes=boxes, cycle=None, phase='PLAN_READY' if plan is not None else 'NO_PLAN',
                           observation=SimpleNamespace(q_start=q_start), vacuum=SimpleNamespace(holding=False), display_notes=list(notes))


def record_label(folder):
    """One selector line from the record's replay report and release strategy (no plan loading)."""
    entry = {}
    if (folder/'replay-report.json').is_file():
        entry = json.loads((folder/'replay-report.json').read_text()).get('plan_cycle_entry') or {}
    plan = entry.get('release_strategy_plan')
    strategy = strategy_record(folder) or {}
    name = {'TRANSVERSE_SYNC_KEEP_GRASP': '方案 A 横带', 'LONGITUDINAL_TOOL_DOWN_AT_HOME_LIFT': '方案 B 纵带'}.get(plan, plan or '')
    if plan == 'TRANSVERSE_SYNC_KEEP_GRASP':
        g = next((g for g in (strategy.get('plan_a') or {}).get('groups') or [] if g.get('h_m') is not None), None)
        a = (strategy.get('plan_a') or {})
        k = a.get('accepted_group')
        if k is not None and k < len(a.get('groups') or []): g = a['groups'][k]
        if g: name += f" · h {1000 * g['h_m']:.0f} mm"
    if plan_file(folder) is None: name = (name + ' · ' if name else '') + '无完整计划'
    return f"{folder.name} · {name}" if name else folder.name


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('record', help='task id under outputs/single_carton, a record folder, or a folder of record folders')
    parser.add_argument('--config', type=Path, default=ROOT/'configs/workbench/single_carton.example.json')
    parser.add_argument('--first', help='record shown first when a folder of records is given (name prefix)')
    parser.add_argument('--screenshot', type=Path, help='write <stem>-<seconds>.png for every --at time, then exit')
    parser.add_argument('--at', type=float, nargs='*', default=None, help='playback times in seconds for --screenshot (default: 6 evenly spaced)')
    parser.add_argument('--size', default='1500x950')
    args = parser.parse_args()
    given = Path(args.record) if Path(args.record).is_dir() else ROOT/'outputs/single_carton'/args.record
    if is_record(given):
        records = [given]
    else:
        records = sorted(p for p in given.iterdir() if is_record(p)) if given.is_dir() else []
        if not records: raise SystemExit(f'{given} 里没有任务记录')
    start = next((r for r in records if args.first and r.name.startswith(args.first)), None) or \
        next((r for r in records if plan_file(r) is not None), records[0])
    if len(records) == 1 and plan_file(start) is None:
        raise SystemExit(f'{start} 没有完整计划（{" / ".join(PLAN_FILES)}）')
    import tkinter as tk
    from tkinter import ttk
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.single_carton.scene_gpu import make_scene_view
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    config = load(args.config)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    root = tk.Tk(); root.geometry(args.size)
    state = dict(view=None, folder=None)
    if len(records) > 1:
        bar = ttk.Frame(root); bar.pack(side='top', fill='x', padx=6, pady=(6, 0))
        ttk.Label(bar, text='记录').pack(side='left', padx=(0, 6))
        labels = [record_label(r) for r in records]
        choice = tk.StringVar(value=labels[records.index(start)])
        box = ttk.Combobox(bar, textvariable=choice, values=labels, state='readonly', width=72); box.pack(side='left')
        ttk.Label(bar, text=f'{given}（{len(records)} 条）', foreground='#667').pack(side='left', padx=10)
        box.bind('<<ComboboxSelected>>', lambda _: show(records[labels.index(choice.get())]))

    from unloading_sim.workbench.single_carton import transverse_view as tv

    def show(folder):
        if state['view'] is not None:
            state['view'].destroy(); state['view'] = None
        plan, scene, boxes, notes = load_record(folder)
        manager = record_manager(plan, scene, boxes, notes)
        root.title(f'三维仿真环境 · 记录 {folder.name[:8]} 的计划回放（只读，不连接设备）')
        view = make_scene_view(root, config=config, planner=planner, model=model, manager=manager, backend=SimpleNamespace(joint=None), standalone=True)
        if tv.plan_a(plan) is not None and hasattr(view, 'reset_view'):
            # The release onto the transverse belt seen from the robot's side (the stack, the raised belt and the arm).
            view.default_camera = PLAN_A_CAMERA; view.reset_view(draw=False)
        view.pack(fill='both', expand=True, padx=6, pady=6); view.load()
        state.update(view=view, folder=folder, manager=manager)
        if args.screenshot is None and plan is not None:
            def autoplay(tries=0):
                v = state['view']
                if v is not view: return
                if getattr(v, 'display', None) is not None: v.play_plan()
                elif tries < 600: root.after(200, lambda: autoplay(tries + 1))
            root.after(1500, autoplay)

    def tick():
        try:
            if not root.winfo_exists(): return
            if state['view'] is not None: state['view'].refresh()
            root.after(200, tick)
        except tk.TclError: pass
    show(start); tick()
    if args.screenshot is None:
        root.mainloop(); return
    import time
    view, manager = state['view'], state['manager']
    deadline = time.monotonic() + 180
    while getattr(view, 'display', None) is None and getattr(view, '_loading', True) is not False and time.monotonic() < deadline:
        root.update(); time.sleep(.05)
    while getattr(view, '_loading', False) and time.monotonic() < deadline:
        root.update(); time.sleep(.05)
    for _ in range(20): root.update(); time.sleep(.05)
    view.motion.sync(manager); total = view.motion.timeline.total
    times = args.at if args.at else list(np.linspace(0, total, 6))
    for t in times:
        view.motion.seek(min(t, total)); view.motion.playing = False; view._motion_changed()
        for _ in range(6): root.update(); time.sleep(.03)
        image = getattr(view, 'photo', None)
        target = args.screenshot.with_name(f'{args.screenshot.stem}-{t:06.1f}s.png')
        if image is not None:
            from PIL import ImageTk
            ImageTk.getimage(image).convert('RGB').save(target); print(target)
        else:
            print('no rendered image (Tk canvas fallback view); use a screen capture instead')
    root.destroy()


if __name__ == '__main__':
    main()
