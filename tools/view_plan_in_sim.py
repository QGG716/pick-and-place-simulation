"""Open the 3D simulation environment on one saved task record and replay its complete plan.

    .venv/bin/python tools/view_plan_in_sim.py <task id | record folder> --config <single-carton config>

The same view as the workbench's "三维仿真环境" (STEP static layer of the given
configuration, the record's task scene and measured cartons, robot with tool and
mast), with the playback bar: the plan's exact sent points of every segment, the
target carton riding the tool from the contact to the release.

Display only: no device import or connection, no permit, no motion or valve
command exists in this path. A plan shown here is the record's planning result,
not robot feedback and not physical acceptance. ``--screenshot`` writes PNG
frames at the given playback times and exits (needs a display or xvfb-run).
"""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))


def load_record(folder):
    from unloading_sim.workbench import plan_record
    path = folder/'complete-plan.json'
    if not path.is_file():
        raise SystemExit(f'{folder} 没有 complete-plan.json（该任务没有完整计划）')
    plan = plan_record.load(path)
    scene = json.loads((folder/'site-scene.json').read_text()) if (folder/'site-scene.json').is_file() else None
    boxes = json.loads((folder/'geometry.json').read_text()).get('boxes', []) if (folder/'geometry.json').is_file() else []
    return plan, scene, boxes


def record_manager(plan, scene, boxes):
    """The read-only fields the 3D view reads from a TaskManager."""
    return SimpleNamespace(plan=plan, reset=None, scene=scene, boxes=boxes, cycle=None, phase='PLAN_READY',
                           observation=SimpleNamespace(q_start=np.asarray(plan['q_start'], float)), vacuum=SimpleNamespace(holding=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('record', help='task id under outputs/single_carton, or a record folder')
    parser.add_argument('--config', type=Path, default=ROOT/'configs/workbench/single_carton.example.json')
    parser.add_argument('--screenshot', type=Path, help='write <stem>-<seconds>.png for every --at time, then exit')
    parser.add_argument('--at', type=float, nargs='*', default=None, help='playback times in seconds for --screenshot (default: 6 evenly spaced)')
    parser.add_argument('--size', default='1500x950')
    args = parser.parse_args()
    folder = Path(args.record) if Path(args.record).is_dir() else ROOT/'outputs/single_carton'/args.record
    plan, scene, boxes = load_record(folder)
    import tkinter as tk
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
    manager = record_manager(plan, scene, boxes)
    root = tk.Tk(); root.title(f'三维仿真环境 · 记录 {folder.name[:8]} 的计划回放（只读，不连接设备）'); root.geometry(args.size)
    view = make_scene_view(root, config=config, planner=planner, model=model, manager=manager, backend=SimpleNamespace(joint=None), standalone=True)
    view.pack(fill='both', expand=True, padx=6, pady=6); view.load()

    def tick():
        try:
            if not root.winfo_exists(): return
            view.refresh(); root.after(200, tick)
        except tk.TclError: pass
    tick()
    if args.screenshot is None:
        root.after(1500, lambda: view.display is not None and view.play_plan())
        root.mainloop(); return
    import time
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
