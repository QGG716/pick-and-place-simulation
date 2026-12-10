"""Why a carton was not planned, in the 3D view (user 2026-12-09 "把规划不出来的原因做到三维查看器里").

    M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev20 .venv/bin/python tools/view_field_failures_in_sim.py [--tree DIR] [--job ID]

Opens a field job of a field tree (default: the tree /home/jd/eco65-field/start.sh starts and its newest job with
rounds). For each round (one task record) the search order of that round is listed with each carton's outcome:

- 规划成功 (the plan of the round; it plays back in the 3D view);
- 规划失败 + reason in words, from ``planning-failures.json`` (nothing planned), ``skipped-target-failures.json`` (the
  targets searched before the planned one, written since 2026-12-09) or, for older records, the target's own files
  (its at-rest check, its release-region screen, its search folder);
- 被压 / 被拒 for detections that were not searchable (their reason from geometry.json).

Selecting a carton highlights in the 3D view what stopped it: the carton itself magenta, the objects its envelope overlaps
at rest red (labelled with the overlap in mm), the layout part its transfer line came closest to red. The right panel
is the frame's colour image with every detection labelled by its outcome. Click it for a larger window.

Display only: reads records, no device import or connection, no permit, no motion or valve command; every plan shown
is the record's (or an offline replay's) planning result, not robot feedback and not physical acceptance.
``--screenshot PREFIX`` writes the window for each round and target and exits.
"""
import argparse
import collections
import json
import re
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))
sys.path.insert(0, str(ROOT/'tools'))

import view_multi_type_in_sim as M  # noqa: E402  (helpers: colours, RGB fonts, camera placement, type colouring)

OVERLAP, TARGET_CAT, CLOSE = '静止重叠的对象', '没规划出来的这一箱', '转运线最近的挡板'
EXTRA_COLOURS = {OVERLAP: '#ff2e2e', TARGET_CAT: '#ff4fd8', CLOSE: '#ff2e2e'}
PAYLOAD_REST_DEPTH_M = .001
MORE_REASONS = {'NO_TRUSTWORTHY_DOMINANT_VISIBLE_PLANE': '找不到可靠的主可见平面', 'DUPLICATE_OF_NESTED_INSTANCE_SAME_MEASURED_BOX': '与另一检测是同一箱',
                'OUTSIDE_WORKSPACE_IGNORED': '在工作空间外（忽略）'}
STAGE = dict(approach='接近段', contact='接触段', detach='脱垛', transfer='转运', detach_transfer='脱垛转运', release='释放',
             return_empty='空载回程', withdraw='退离', loaded_return='带载返回')
CODE = {'NATIVE_SOLVER_BUDGET_EXHAUSTED': '原生规划超时', 'ALL_PROFILES_REJECTED': '所有外拉方案都被否',
        'IK_NOT_FOUND': '找不到逆解', 'NATIVE_IK_FAILED': '找不到逆解', 'CLEARANCE_INSUFFICIENT': '间隙不足',
        'HOLDING_CAPACITY_INSUFFICIENT': '吸附力余量不足', 'FAST_TIER_TIME_BOX': '快速档超时（未搜完）',
        'NO_CONTACT_CANDIDATE': '没有可用的吸附位置', 'SENT_PATH': '下发路径审核没过', 'J1_DIRECTION_REJECTED': 'J1 方向不符'}


def tree_of_start(default=Path('/home/jd/eco65-field/start.sh')):
    try:
        for line in default.read_text().splitlines():
            if line.startswith('TREE='):
                return Path(line.split('=', 1)[1].strip().strip('"'))
    except OSError:
        pass
    trees = sorted(Path('/home/jd/eco65-field').glob('2026*'))
    return trees[-1] if trees else None


def jobs(records):
    out = []
    for d in sorted((records/'jobs').glob('*'), key=lambda p: p.stat().st_mtime):
        j = M.read_json(d/'job.json', {}) or {}
        if j.get('rounds'):
            out.append(dict(id=d.name, job=j, mtime=d.stat().st_mtime))
    return out


def short_id(oid):
    m = re.search(r'carton-(\d+)$', str(oid))
    return f"{m.group(1)} 号" if m else str(oid).replace('site_layout_', '').replace('layout_part_', '挡板 ')


def words(reason, evidence=None):
    """A failure reason in words (Chinese)."""
    r = str(reason)
    if r.startswith('GEOMETRY_UNCERTAINTY_OVERLAP_AT_REST'):
        hits = (evidence or {}).get('intersections') or []
        if hits:
            return '静止时包络与 ' + '、'.join(f"{short_id(h['id'])} 重叠 {1000*h['overlap_depth_m']:.1f} mm" for h in hits
                                          if h['overlap_depth_m'] > PAYLOAD_REST_DEPTH_M) + '（未搜索路径）'
        m = re.search(r'与 (\S+) 的模型包络重叠 ([\d.]+) mm', r)
        return f"静止时包络与 {short_id(m.group(1))} 重叠 {m.group(2)} mm（未搜索路径）" if m else '静止时包络重叠（未搜索路径）'
    stage = r.split(':', 1)[0]
    text = STAGE.get(stage, '')
    codes = [v for k, v in CODE.items() if k in r]
    if 'TRANSFER_LINE' in r:
        m = re.search(r'"pair": \["([^"]+)", "([^"]+)"\].*?"surface_distance_m": ([\d.e-]+)', r)
        if m:
            return f"转运直线离 {short_id(m.group(2))} 只有 {1000*float(m.group(3)):.1f} mm"
    return (text + '：' if text else '') + ('、'.join(dict.fromkeys(codes)) if codes else r[:90])


def target_failures(task_dir, target_ids):
    """{target id: [reason in words, ...]} and {target id: dict(overlap=[ids], close=[ids])} for one task record."""
    reasons = collections.defaultdict(list); marks = collections.defaultdict(lambda: dict(overlap=[], close=[]))
    record = M.read_json(task_dir/'planning-failures.json')
    skipped = M.read_json(task_dir/'skipped-target-failures.json')
    failures = record if isinstance(record, list) else (record or {}).get('failures') if record else None
    if failures is None and skipped:
        failures = skipped.get('failures')
    for f in failures or []:
        t = f.get('target'); ev = f.get('evidence') or {}
        reasons[t].append(words(f.get('reason'), ev) + (f"（候选 {f['candidate']}）" if f.get('candidate') is not None else ''))
        for h in ev.get('intersections') or []:
            if h['overlap_depth_m'] > PAYLOAD_REST_DEPTH_M:
                marks[t]['overlap'].append(h['id'])
    for t in target_ids:
        if reasons.get(t):
            continue
        # Older records (before skipped-target-failures.json): the target's own files.
        rest = M.read_json(task_dir/f'{t}-payload-rest-check.json') or {}
        hits = [h for h in rest.get('intersections') or [] if h['overlap_depth_m'] > PAYLOAD_REST_DEPTH_M]
        if hits:
            reasons[t].append(words('GEOMETRY_UNCERTAINTY_OVERLAP_AT_REST', dict(intersections=hits)))
            marks[t]['overlap'] += [h['id'] for h in hits]
            continue
        search = task_dir/f'{t}-0'
        if search.is_dir():
            notes = []
            for region in sorted(search.glob('release-region-*.json')):
                rows = (M.read_json(region) or {}).get('screened') or []
                bad = [r for r in rows if r.get('result') == 'REJECTED']
                if bad:
                    near = [r for r in bad if 'TRANSFER_LINE' in str(r.get('reason'))]
                    pairs = collections.Counter(re.findall(r'"pair": \["[^"]+", "([^"]+)"\]', ' '.join(str(r.get('reason')) for r in near)))
                    if pairs:
                        part, n = pairs.most_common(1)[0]
                        dist = min(float(x) for x in re.findall(r'"surface_distance_m": ([\d.e-]+)', ' '.join(str(r.get('reason')) for r in near)))
                        notes.append(f"{len(bad)}/{len(rows)} 个释放点被否，{n} 个是转运直线离 {short_id(part)} 只有 {1000*dist:.1f} mm")
                        marks[t]['close'].append(part)
            if (search/'approach-after-pilz-audit-native.json').exists():
                notes.append('接近段 Pilz 审核没过，换 OMPL / 另一组关节分支')
            if (search/'endpoint-precheck-alt1.json').exists():
                alt = json.dumps(M.read_json(search/'endpoint-precheck-alt1.json') or {})
                if 'IK_NOT_FOUND' in alt:
                    notes.append('另一组关节分支的接触位找不到逆解')
            reasons[t].append('搜索后没成功（这份记录只在整轮失败时写原因，以下按该箱的检查文件推断）：' + ('；'.join(notes) if notes else '原因未写盘'))
    return reasons, marks


def round_rows(records, rnd, task_dir, geo_dir=None):
    """[(detection index, target id, outcome, words)] in the round's search order, and the 3D marks per target.
    ``task_dir`` holds the plan and the failure records, ``geo_dir`` the frame's geometry (default the same folder)."""
    g = M.read_json((geo_dir or task_dir)/'geometry.json', {}) or {}
    boxes = {b['detection_index']: b for b in g.get('boxes') or []}
    rejected = {r['detection_index']: r for r in g.get('rejected') or []}
    order = (rnd.get('target_order') or {}).get('order') or ([rnd.get('target_detection_index')] if rnd.get('target_detection_index') is not None else [])
    skipped = {s['detection_index']: s for s in (rnd.get('target_order') or {}).get('skipped') or []}
    queue = rnd.get('batch_queue') or order
    planned = rnd.get('target_detection_index') if rnd.get('planning') == 'PLAN_READY' else None
    ids = {i: boxes[i]['id'] for i in boxes}
    # Searched and not planned: every queue carton without a plan, or the ones before the planned one.
    before = queue[:queue.index(planned)] if planned in queue else queue
    searched = [ids[i] for i in before if i in ids]
    reasons, marks = target_failures(task_dir, searched)
    rows = []
    for i in queue:
        t = ids.get(i)
        if i == planned:
            rows.append((i, t, 'PLANNED', '规划成功（本轮抓它）'))
        elif t in reasons:
            rows.append((i, t, 'FAILED', '；'.join(reasons[t])))
        elif planned is not None and queue.index(i) > queue.index(planned):
            rows.append((i, t, 'NOT_SEARCHED', '排在本轮目标之后，这一轮没搜（批内下一箱的规划另见下一轮）'))
        else:
            rows.append((i, t, 'FAILED', '规划失败（原因未写盘）'))
    for i in order:
        if i not in queue and i in ids:
            rows.append((i, ids[i], 'OTHER_LAYER', '不在本批（另一层或另一视角），本轮不搜'))
    for i, s in skipped.items():
        rows.append((i, ids.get(i), 'SKIPPED', '跳过：' + ('上面压着 ' + '、'.join(f'{a} 号' for a in s.get('above', [])) if s.get('reason') == 'CARTON_RESTING_ON_TOP'
                                                       else '本次作业吸附失败过' if s.get('reason') == 'GRIP_FAILED_EARLIER_IN_JOB' else str(s.get('reason')))))
    for i, r in rejected.items():
        reason = M.failure_reason(r)
        rows.append((i, None, 'LOWER' if reason == M.LOWER_REASON else 'REFUSED', M.REASON_TEXT.get(reason, MORE_REASONS.get(reason, reason))))
    return rows, marks


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--tree', type=Path, default=None)
    parser.add_argument('--job', default=None, help='job id (prefix); default the newest job with rounds')
    parser.add_argument('--config', type=Path, default=None, help='configuration for the 3D model (default: the tree\'s start.sh variant)')
    parser.add_argument('--replay', type=Path, action='append', default=[],
                        help='offline batch replays (tools/batch_feasibility.py outputs: <dir>/<frame>/batch-feasibility.json); '
                             'may be given twice (e.g. 改前 base and 改后 new) - each carton k of each frame is one entry'),
    parser.add_argument('--size', default='1600x1000')
    parser.add_argument('--screenshot', type=Path)
    args = parser.parse_args()
    tree = args.tree or tree_of_start()
    records = tree/'outputs/single_carton'
    items = []
    if args.replay:
        for root_dir in args.replay:
            for summary_path in sorted(root_dir.glob('*/batch-feasibility.json')):
                d = M.read_json(summary_path, {}) or {}
                geo = Path(d['record'])
                for c in d.get('cartons') or []:
                    k = int(c['carton'])
                    rnd = dict(round=k, task_id=f"{summary_path.parent.name}/carton-{k}", plan_source=f"离线 {root_dir.name} · {summary_path.parent.name}",
                               target_order=d.get('order'), batch_queue=c.get('remaining'), planning=c.get('outcome'),
                               target_detection_index=c.get('detection_index'), reason=c.get('error'),
                               observation_id=d.get('observation_id'))
                    folder = summary_path.parent/f'carton-{k}'
                    rows, marks = round_rows(records, rnd, folder, geo)
                    taken = [x.get('target') for x in d['cartons'] if int(x['carton']) < k and x.get('target')]
                    items.append(dict(rnd=rnd, task=rnd['task_id'], dir=folder, geo=geo, rows=rows, marks=marks, taken=taken,
                                      time=f"{root_dir.name} {summary_path.parent.name} 批内第 {k} 箱", kind=rnd['plan_source']))
        job = dict(id='离线重放', job={})
    else:
        all_jobs = jobs(records)
        if not all_jobs:
            raise SystemExit(f'{records}/jobs 下没有带轮次的作业')
        job = next((j for j in reversed(all_jobs) if args.job and j['id'].startswith(args.job)), all_jobs[-1])
        for rnd in job['job']['rounds']:
            task = rnd.get('task_id')
            if not task or not (records/task).is_dir():
                continue
            rows, marks = round_rows(records, rnd, records/task)
            items.append(dict(rnd=rnd, task=task, dir=records/task, geo=records/task, rows=rows, marks=marks, taken=[],
                              time=f"第 {rnd['round']} 轮", kind=rnd.get('plan_source', '')))
    if not items:
        raise SystemExit('没有可显示的轮次')
    config_path = args.config
    if config_path is None:
        for line in (tree/'start-field.sh').read_text().splitlines():
            if line.startswith('CFG='):
                config_path = Path(line.split('=', 1)[1].strip().strip('"').replace('$T', str(tree)))

    import tkinter as tk
    from tkinter import ttk
    from unloading_sim.workbench import plan_record
    from unloading_sim.workbench.single_carton.config import load as load_config
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.single_carton import scene_gpu
    from unloading_sim.workbench.single_carton.scene_gpu import make_scene_view, _rgba
    from unloading_sim.workbench.single_carton.scene_view import SCENE_COLOURS
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    SCENE_COLOURS.update(EXTRA_COLOURS)
    state = dict(item=items[0], row=0, view=None, highlight=dict(target=None, overlap=set(), close=set()))
    typed = M.typed_task_objects(scene_gpu.task_objects)

    def highlighted(manager, hide=None):
        out = []
        h = state['highlight']
        for item in typed(manager, hide):
            oid = item[0]
            if oid == h['target']:
                item = (oid, item[1] + ' · ' + TARGET_CAT, item[2], item[3], _rgba(EXTRA_COLOURS[TARGET_CAT], .75))
            elif oid in h['overlap'] or oid in h['close']:
                cat = OVERLAP if oid in h['overlap'] else CLOSE
                item = (oid, item[1] + ' · ' + cat, item[2], item[3], _rgba(EXTRA_COLOURS[cat], .95))
            out.append(item)
        return out
    scene_gpu.task_objects = highlighted
    config = load_config(config_path)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)

    root = tk.Tk(); root.geometry(args.size)
    labels = [f"{i['time']} · {i['task'][:8] if not args.replay else ''} · {i['kind'] if not args.replay else ''} · {i['rnd'].get('planning', '')}"
              + (f" → {i['rnd'].get('target_detection_index')} 号" if i['rnd'].get('planning') == 'PLAN_READY' else '') for i in items]
    top = ttk.Frame(root); top.pack(side='top', fill='x', padx=6, pady=(6, 0))
    ttk.Label(top, text=f"作业 {job['id'][:8]}（{tree.name}）" if not args.replay else '离线批量重放').pack(side='left', padx=(0, 6))
    rvar = tk.StringVar(value=labels[0])
    rbox = ttk.Combobox(top, textvariable=rvar, values=labels, state='readonly', width=56); rbox.pack(side='left')
    ttk.Label(top, text='箱').pack(side='left', padx=(10, 2))
    tvar = tk.StringVar()
    tbox = ttk.Combobox(top, textvariable=tvar, values=[], state='readonly', width=70); tbox.pack(side='left')
    def camera():
        M.FIELD = state['item']['geo'].parent
        return state['view'] is not None and M.camera_view(state['view'], state['item']['geo'].name, state['view'].manager.boxes) and state['view'].draw()
    ttk.Button(top, text='相机视角', command=camera).pack(side='left', padx=(10, 0))
    panel = ttk.Frame(root); panel.pack(side='top', fill='x', padx=6, pady=(4, 0))
    text = tk.Label(panel, anchor='nw', justify='left', font=('Noto Sans CJK SC', 9), wraplength=900, bd=2, relief='groove', padx=6, pady=4)
    text.grid(row=0, column=0, sticky='nsew'); panel.columnconfigure(0, weight=1)
    rgb_label = tk.Label(panel, cursor='hand2', bd=2, relief='groove'); rgb_label.grid(row=0, column=1, sticky='ne', padx=(6, 0))
    ttk.Label(root, foreground='#556', text='品红 = 选中的这一箱 · 红 = 它静止时包络重叠的对象 / 转运线最近的挡板 · 黄 原箱 / 蓝 大箱 · '
              'RGB：绿 = 本轮规划成功 · 红 = 规划失败 · 灰蓝 = 本轮没搜 · 浅紫 = 下层被压 · 灰 = 被拒 · 只读，回放的是记录里的计划').pack(fill='x', padx=8)

    OUT_RGB = dict(PLANNED=(61, 220, 132), FAILED=(255, 70, 70), NOT_SEARCHED=(120, 160, 220), OTHER_LAYER=(120, 160, 220),
                   SKIPPED=M.LOWER_RGB, LOWER=M.LOWER_RGB, REFUSED=(170, 170, 170))
    OUT_TEXT = dict(PLANNED='成功', FAILED='失败', NOT_SEARCHED='未搜', OTHER_LAYER='本批外', SKIPPED='被压', LOWER='被压', REFUSED='拒')

    def rgb(scale):
        from PIL import Image, ImageDraw
        d = state['item']['geo']
        try:
            with np.load(d/'observation.npz', allow_pickle=False) as z: img = z['rgb']
        except OSError:
            return None
        dets = (M.read_json(d/'geometry.json', {}) or {}).get('detections') or []
        pil = Image.fromarray(img).resize((int(img.shape[1]*scale), int(img.shape[0]*scale)))
        draw = ImageDraw.Draw(pil); font = M._font(max(11, int(13*scale)))
        selected = state['item']['rows'][state['row']][0] if state['item']['rows'] else None
        for i, out, _ in [(r[0], r[2], r[3]) for r in state['item']['rows']]:
            if i is None or i >= len(dets) or 'bbox_xyxy' not in dets[i]:
                continue
            x0, y0, x1, y1 = [v*scale for v in dets[i]['bbox_xyxy']]
            colour = OUT_RGB[out]; label = f"{i} {OUT_TEXT[out]}"
            draw.rectangle((x0, y0, x1, y1), outline=colour, width=4 if i == selected else 2)
            tw = draw.textlength(label, font=font) if hasattr(draw, 'textlength') else 8*len(label)
            draw.rectangle((x0, y0, x0+tw+6, y0+font.size+4), fill=(20, 24, 32)); draw.text((x0+3, y0+1), label, fill=colour, font=font)
        return pil

    def show_rgb():
        from PIL import ImageTk
        pil = rgb(.55)
        if pil is None:
            rgb_label.configure(image='', text='没有这一帧的 RGB'); return
        photo = ImageTk.PhotoImage(pil); rgb_label.configure(image=photo, text=''); rgb_label.image = photo

    def enlarge(_=None):
        from PIL import ImageTk
        pil = rgb(1.5)
        if pil is None: return
        win = tk.Toplevel(root); win.title(f"RGB · {state['item']['time']} {state['item']['task'][:8]}")
        photo = ImageTk.PhotoImage(pil); lab = tk.Label(win, image=photo); lab.image = photo; lab.pack()
    rgb_label.bind('<Button-1>', enlarge)

    def show(item, row):
        new = state['item'] is not item or state['view'] is None
        state.update(item=item, row=row)
        rows = item['rows']
        tlabels = [f"{r[0]} 号 · {OUT_TEXT[r[2]]} · {r[3][:60]}" for r in rows]
        tbox.configure(values=tlabels); tvar.set(tlabels[row] if tlabels else '')
        rvar.set(labels[items.index(item)])
        sel = rows[row] if rows else None
        marks = item['marks'].get(sel[1], dict(overlap=[], close=[])) if sel and sel[1] else dict(overlap=[], close=[])
        state['highlight'] = dict(target=sel[1] if sel and sel[2] != 'PLANNED' else None, overlap=set(marks['overlap']),
                                  close={c if str(c).startswith('site_layout') else 'site_layout_' + str(c) for c in marks['close']} | set(marks['close']))
        d, geo = item['dir'], item['geo']
        path = M.plan_file(d)
        plan = plan_record.load(path) if path is not None and sel and sel[2] == 'PLANNED' else None
        scene = M.read_json(geo/'site-scene.json', {}) or {}
        taken = set(item.get('taken') or [])
        scene = dict(scene, world=[o for o in scene.get('world', []) if o.get('id') not in taken])
        boxes = [b for b in (M.read_json(geo/'geometry.json', {}) or {}).get('boxes') or [] if b.get('id') not in taken]
        manager = SimpleNamespace(plan=plan, reset=None, scene=scene, boxes=boxes, cycle=None, phase='PLAN_READY' if plan else 'NO_PLAN',
                                  observation=SimpleNamespace(q_start=np.asarray(plan['q_start'], float) if plan else None),
                                  vacuum=SimpleNamespace(holding=False))
        view = state['view']
        if view is None:
            view = make_scene_view(root, config=config, planner=planner, model=model, manager=manager, backend=SimpleNamespace(joint=None), standalone=True)
            view.pack(fill='both', expand=True, padx=6, pady=6); view.load(); state['view'] = view
        else:
            view.manager = manager
            if hasattr(view, '_args'): view._args['manager'] = manager
        if new:
            M.FIELD = geo.parent; M.camera_view(view, geo.name, boxes)
        rnd = item['rnd']
        head = [f"{item['time']} · 任务 {item['task'][:8]} · {rnd.get('plan_source', '')} · 观测 {str(rnd.get('observation_id', ''))[:8]}",
                f"顺序 {(rnd.get('target_order') or {}).get('order')} · 本批 {rnd.get('batch_queue')} · 结果 {rnd.get('planning')}"
                + (f" → {rnd.get('target_detection_index')} 号" if rnd.get('planning') == 'PLAN_READY' else '')
                + (f" · 原因 {str(rnd.get('reason'))[:120]}" if rnd.get('reason') else '')]
        body = [f"{'▶ ' if k == row else '  '}{r[0]} 号 {OUT_TEXT[r[2]]}：{r[3]}" for k, r in enumerate(rows)]
        text.configure(text='\n'.join(head + body))
        view._sig = None; view.refresh(); view.draw(); show_rgb()
        root.title(f"三维仿真 · 规划不出来的原因 · 作业 {job['id'][:8]} · {item['time']} · {sel[0] if sel else ''} 号（只读）")
        if plan is not None and args.screenshot is None:
            def autoplay(tries=0):
                cur = state['view']
                if cur is not view or cur.manager.plan is not plan: return
                if getattr(cur, 'display', None) is not None: cur.play_plan()
                elif tries < 600: root.after(200, lambda: autoplay(tries + 1))
            root.after(800, autoplay)

    rbox.bind('<<ComboboxSelected>>', lambda _: show(items[labels.index(rvar.get())], 0))
    tbox.bind('<<ComboboxSelected>>', lambda _: show(state['item'], list(tbox.cget('values')).index(tvar.get())))

    def tick():
        try:
            if not root.winfo_exists(): return
            if state['view'] is not None: state['view'].refresh()
            root.after(200, tick)
        except tk.TclError: pass
    show(items[0], 0); tick()
    if args.screenshot is None:
        root.mainloop(); return
    import time
    view = state['view']; deadline = time.monotonic() + 300
    while getattr(view, 'display', None) is None and time.monotonic() < deadline:
        root.update(); time.sleep(.05)
    for item in items:
        for k, r in enumerate(item['rows']):
            if r[2] not in ('PLANNED', 'FAILED'):
                continue
            show(item, k)
            for _ in range(15): root.update(); time.sleep(.03)
            out = args.screenshot.with_name(f"{args.screenshot.stem}-{item['task'].replace('/', '-')[:20]}-{r[0]}.png")
            try:
                from PIL import ImageGrab
                root.update(); x, y = root.winfo_rootx(), root.winfo_rooty()
                ImageGrab.grab(bbox=(x, y, x + root.winfo_width(), y + root.winfo_height())).save(out)
            except Exception:
                from PIL import ImageTk
                if getattr(view, 'photo', None) is not None: ImageTk.getimage(view.photo).convert('RGB').save(out)
            print(out)
    root.destroy()


if __name__ == '__main__':
    main()
