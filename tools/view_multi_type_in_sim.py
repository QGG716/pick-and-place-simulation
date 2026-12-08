"""3D comparison viewer of the 2026-12-08 evening work (user 2026-12-08 "把你的改动弄到三维查看器里给我看").

    M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev20 python tools/view_multi_type_in_sim.py [--first 37ddd327]

The workbench's 3D simulation view (STEP static layer, task scene, measured cartons, robot with tool and mast,
playback bar) on the nine field frames of 2026-12-08 (tree 20261208-a86f6eb, 18:12-18:23), with a switch that keeps
the camera between:

- 改前 = the field task record itself (variant ``field_merge``: one carton type 175x133x113, maximum extent 0.20 m,
  length x width toward the robot, own supports by "top at the bottom", clipped cartons refused);
- 改后 = the offline replay of the same frame with ``single_carton.field_obsR_20261208_multi_type.json`` (two carton
  types matched by the measured face in any orientation, maximum extent 0.23 m, the common-edge cut, image-border
  completion, own supports = bound supports only).

Colours (display copy of the scene only): measured cartons by matched type (yellow = 原箱 175x133x113, blue =
大箱 213x140x113, red = no type); the target's own supports orange; in 改前 the observed returns the old rule took as
own supports (the record-only list the native worker refused) red. The panel lists, per variant, the box recovery
(boxes, types, completed / cut, rejected with reasons) and the planning result.

Display only: no device import or connection, no permit, no motion or valve command; every plan shown is an offline
replay result (NOT EXECUTABLE), not robot feedback and not physical acceptance. ``--screenshot PREFIX`` writes the
rendered view of --items x both variants and exits.
"""
import argparse
import collections
import json
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))

FIELD = Path('/home/jd/eco65-field/20261208-a86f6eb/outputs/single_carton')
REPLAYS = ROOT/'outputs/multi-type-20261208/field-tree-d0112d7/replays'
CONFIG = ROOT/'outputs/workbench/single_carton.field_obsR_20261208_multi_type.json'
PLAN_FILES = ('complete-plan-NOT-EXECUTABLE.json', 'complete-plan.json')
FRAMES = [  # (task id, time, what the user put there)
    ('9d777b6e192f454fa53a3945fac2d7c4', '18:12', '混放'), ('8843d85b6d3242afb6b288c1a2aa988c', '18:13', '混放'),
    ('e095ad87af3142e78d4463b09dd8030a', '18:14', '混放'), ('b323b91b590c43d99d2869894f7e3355', '18:17', '大箱'),
    ('9e8ed770ea574521b9b855c4149368a8', '18:17', '大箱'), ('32f0ed7796304cbc9d94f01b68bc97a4', '18:18', '大箱'),
    ('2984519ae1954223989f25be0a07f6d5', '18:18', '大箱'), ('e8d32881574141d09d40892bbcab6f4e', '18:22', '原箱'),
    ('37ddd3275a4449e9a01f3463cab392b2', '18:23', '原箱（中排横放大箱）')]
VARIANTS = ('old', 'new')
VARIANT_NAME = dict(old='改前（现场 18:1x，a86f6eb 树）', new='改后（离线回放，现场树 20261208-d0112d7）')
VARIANT_TEXT = dict(old='改前：现场当时的结果（field_merge：单一箱型 175×133×113、最大尺寸 0.20 m、长宽面朝机器人、'
                        '"顶面贴箱底就算支撑"、被画面截断的箱子拒绝）',
                    new='改后：同一帧离线回放（multi_type：原箱/大箱两种箱型按测得的面匹配、最大尺寸 0.23 m、'
                        '公共棱剔除、截断边按箱型补全、本箱支撑只认绑定支撑）')
TYPE_COLOURS = {'SMALL_175': '#ffd166', 'LARGE_213': '#4cc9f0', None: '#ffd166', 'MISMATCH': '#ff6b6b'}
TYPE_TEXT = {'SMALL_175': '原箱', 'LARGE_213': '大箱'}
OWN, WRONG = '本箱支撑', '旧规则误认的支撑'
EXTRA_COLOURS = {OWN: '#ff9f43', WRONG: '#ff2e2e'}
REASON_TEXT = {'HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD': '看不全的尺寸无法确定', 'RESTING_UNDER_RESOLVED_UPPER': '上面压着已识别的箱子',
               'MEASURED_BOX_EXCEEDS_CONFIGURED_MAXIMUM_EXTENT': '超过最大尺寸', 'BOX_ENVELOPE_CLIPPED_BY_IMAGE': '被画面边缘截断',
               'INSUFFICIENT_INTERIOR_DEPTH': '深度点太少', 'MASK_MIXED_NEIGHBOR_OR_NONCUBOID': '掩码混入邻箱'}


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default


def folder(task, variant, replays):
    return FIELD/task if variant == 'old' else replays/task[:8]/'run'


def plan_file(path):
    return next((path/n for n in PLAN_FILES if (path/n).is_file()), None)


def carton_type(box):
    tc = (box.get('uncertainty') or {}).get('thickness_check') or {}
    if tc.get('result') == 'CARTON_SIZE_MISMATCH': return 'MISMATCH'
    return (tc.get('carton_type') or {}).get('name')


def failure_reason(rejected):
    e = rejected.get('evidence') or {}
    r = str(e.get('measurement_failure') or rejected.get('reason') or '')
    return r.split(':')[0]


def outcome(task, variant, replays):
    """(outcome, reason, seconds, target) of the variant: the field result.json, or the replay report."""
    d = folder(task, variant, replays)
    if variant == 'old':
        r = read_json(d/'result.json', {}) or {}
        return r.get('state'), r.get('reason'), None, None
    rep = read_json(d/'replay-report.json', {}) or {}
    pc = rep.get('plan_cycle_entry') or {}
    plan = plan_file(d)
    target = None
    if plan is not None:
        from unloading_sim.workbench import plan_record
        record = plan_record.load(plan)
        target = (record.get('target') or {}).get('id') or (((record.get('binding') or {}).get('physical_cycle') or {}).get('target') or {}).get('id')
    reason = None
    if pc.get('outcome') != 'PLAN_READY':
        fails = read_json(d/'planning-failures.json', []) or []
        reason = '；'.join(str(f.get('reason') or f)[:90] for f in fails[:2]) if fails else (rep.get('error') or None)
    return pc.get('outcome') or ('REPLAY_MISSING' if not d.exists() else None), reason, pc.get('entry_to_plan_ready_s'), target


def facts(task, variant, replays):
    d = folder(task, variant, replays)
    g = read_json(d/'geometry.json', {}) or {}
    boxes, rejected = g.get('boxes') or [], g.get('rejected') or []
    lines = []
    state, reason, secs, target = outcome(task, variant, replays)
    head = f'规划：{state}' + (f'（离线入口→PLAN_READY {secs:.1f} s）' if secs else '')
    if target: head += f' · 抓 …{target[-8:]}'
    lines.append(head)
    if reason: lines.append('原因：' + str(reason)[:150])
    types = collections.Counter(TYPE_TEXT.get(carton_type(b), '未分型' if carton_type(b) is None else '对不上箱型') for b in boxes)
    lines.append(f'识别出 {len(boxes)} 箱' + ('（' + '、'.join(f'{k} {v}' for k, v in types.items()) + '）' if boxes else '')
                 + f' · 拒绝 {len(rejected)} 个')
    for b in boxes:
        q = b.get('quality') or {}; t = carton_type(b); tc = (b.get('uncertainty') or {}).get('thickness_check') or {}
        notes = []
        if q.get('image_border'): notes.append('截断补全（' + '、'.join({'top': '上', 'bottom': '下', 'left': '左', 'right': '右'}[s]
                                                                    for s in q['image_border']['clipped_image_sides']) + '边）')
        ce = q.get('face_common_edge') or {}
        if ce.get('samples_beyond_adjacent_face'): notes.append(f"公共棱剔除 {ce['samples_beyond_adjacent_face']} 点")
        if tc.get('measured_thickness_conflict'): notes.append(f"侧面量深 {1000 * tc['measured_thickness_conflict']['measured_thickness_m']:.0f} mm 只记录")
        face = '×'.join(f'{1000 * x:.0f}' for x in (tc.get('face_spans_m') or b.get('measured_size_m', [])[:2]))
        env = '×'.join(f'{1000 * x:.0f}' for x in b['size_m'])
        thick = f"，朝里 {1000 * tc['thickness_m']:.0f}" if tc.get('thickness_m') else ''
        lines.append(f"  {b.get('detection_index')} 号 {TYPE_TEXT.get(t, '未分型' if t is None else '对不上箱型')}：面 {face}{thick} → 包络 {env} mm"
                     + ('；' + '；'.join(notes) if notes else ''))
    why = collections.Counter(REASON_TEXT.get(failure_reason(r), failure_reason(r)) for r in rejected)
    if why: lines.append('拒绝原因：' + '、'.join(f'{k} {v}' for k, v in why.most_common()))
    return lines, boxes, target


def wrong_supports(task):
    """Observed returns the old rule put into the record-only list (the request the native worker refused)."""
    out = set()
    for f in (FIELD/task).glob('*/loaded-release-native.json'):
        req = (read_json(f, {}) or {}).get('request') or {}
        out |= set(((req.get('single_carton_contact') or {}).get('payload_support_record_only') or {}).get('object_ids') or [])
    return out


def own_support(oid, target):
    if not target or not isinstance(oid, str): return False
    return oid == 'rgbd_support_' + target or (oid.startswith('rgbd_resting_support_') and '_for_' + target in oid and '_adj_for_' not in oid)


def load_variant(task, variant, replays):
    d = folder(task, variant, replays)
    from unloading_sim.workbench import plan_record
    path = plan_file(d)
    plan = plan_record.load(path) if path is not None else None
    lines, boxes, target = facts(task, variant, replays)
    scene = read_json(d/f'native-scene-{target}.json') if target else None
    scene = scene or read_json(d/'site-scene.json', {}) or {}
    wrong = wrong_supports(task) if variant == 'old' else set()
    world = []
    for o in scene.get('world', []):
        o = dict(o)
        if variant == 'old' and o['id'] in wrong and o.get('category') == 'observed': o['category'] = WRONG
        elif own_support(o['id'], target): o['category'] = OWN
        world.append(o)
    return plan, dict(scene, world=world), boxes, lines, path


def typed_task_objects(original):
    """scene_gpu.task_objects with the measured cartons coloured by their matched type (display only)."""
    from unloading_sim.workbench.single_carton.scene_gpu import _rgba

    def wrapped(manager, hide=None):
        out = original(manager, hide)
        by = {b.get('id'): b for b in getattr(manager, 'boxes', []) or []}
        res = []
        for item in out:
            b = by.get(item[0])
            if b is not None and item[1].startswith('实测纸箱'):
                t = carton_type(b)
                label = item[1] + f" · {TYPE_TEXT.get(t, '对不上箱型' if t == 'MISMATCH' else '未分型')}"
                item = (item[0], label, item[2], item[3], _rgba(TYPE_COLOURS.get(t, '#ffd166'), .9))
            elif OWN in item[1] or WRONG in item[1]:
                rgba = list(item[4]); rgba[3] = .22 if OWN in item[1] else 1.
                item = (item[0], item[1], item[2], item[3], tuple(rgba))
            res.append(item)
        return res
    return wrapped


SHORT_REASON = {'HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD': '看不全', 'RESTING_UNDER_RESOLVED_UPPER': '被压',
                'MEASURED_BOX_EXCEEDS_CONFIGURED_MAXIMUM_EXTENT': '超尺寸', 'BOX_ENVELOPE_CLIPPED_BY_IMAGE': '截断',
                'INSUFFICIENT_INTERIOR_DEPTH': '深度少', 'MASK_MIXED_NEIGHBOR_OR_NONCUBOID': '混邻箱'}
TARGET_RGB = (61, 220, 132)


def _font(size):
    from PIL import ImageFont
    for path in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc', '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                 '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc'):
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            continue
    return ImageFont.load_default()


def rgb_overlay(task, variant, replays, target, scale=1.):
    """The frame's colour image (observation.npz) with the saved masks of the variant: recovered cartons filled with their
    matched type colour and labelled index + type, the planned target outlined green, rejected detections outlined grey
    with a short reason. Display only (PIL image)."""
    from PIL import Image, ImageDraw
    d = FIELD/task
    try:
        with np.load(d/'observation.npz', allow_pickle=False) as z: rgb = z['rgb']
        with np.load(d/'segmentation.npz', allow_pickle=False) as z: masks = [z[f'mask_{i}'].astype(bool) for i in range(len(z.files))]
    except OSError:
        return None
    dets = (read_json(d/'geometry.json', {}) or {}).get('detections') or []
    g = read_json(folder(task, variant, replays)/'geometry.json', {}) or {}
    boxes = {b.get('detection_index'): b for b in g.get('boxes') or []}
    rejected = {r.get('detection_index'): r for r in g.get('rejected') or []}
    img = rgb.astype(float).copy()
    hexrgb = lambda h: np.array([int(h[i:i+2], 16) for i in (1, 3, 5)], float)
    for i, m in enumerate(masks):
        if i in boxes:
            col, a = hexrgb(TYPE_COLOURS.get(carton_type(boxes[i]), '#ffd166')), .5
        else:
            col, a = np.array([90., 90., 90.]), .35
        img[m] = img[m]*(1-a)+col*a
    pil = Image.fromarray(img.clip(0, 255).astype(np.uint8))
    if scale != 1.:
        pil = pil.resize((int(pil.width*scale), int(pil.height*scale)))
    draw = ImageDraw.Draw(pil); font = _font(max(11, int(13*scale)))
    for i, det in enumerate(dets):
        if 'bbox_xyxy' not in det: continue
        x0, y0, x1, y1 = [v*scale for v in det['bbox_xyxy']]
        if i in boxes:
            b = boxes[i]; t = carton_type(b); hit = target is not None and b.get('id') == target
            colour = TARGET_RGB if hit else tuple(int(c) for c in hexrgb(TYPE_COLOURS.get(t, '#ffd166')))
            text = f"{i} {TYPE_TEXT.get(t, '?' if t == 'MISMATCH' else '箱')}" + (' 抓' if hit else '')
            width = 4 if hit else 2
        else:
            r = rejected.get(i); colour = (170, 170, 170); width = 1
            text = f"{i} 拒·{SHORT_REASON.get(failure_reason(r), failure_reason(r)[:6]) if r else ''}"
        draw.rectangle((x0, y0, x1, y1), outline=colour, width=width)
        tw = draw.textlength(text, font=font) if hasattr(draw, 'textlength') else 8*len(text)
        draw.rectangle((x0, y0, x0+tw+6, y0+font.size+4), fill=(20, 24, 32))
        draw.text((x0+3, y0+1), text, fill=colour, font=font)
    return pil


def camera_view(view, task, boxes, back_m=.35, az_offset=0., elevation=-28.):
    """Put the 3D camera where the D435i was for this frame (observation.json T_world_camera), looking at the measured
    cartons (or 0.7 m ahead), pulled back by back_m so the stack fills the view like the colour image. Display only."""
    import math
    obs = read_json(FIELD/task/'observation.json', {}) or {}
    if 'T_world_camera' not in obs or not hasattr(view, 'camera'): return False
    T = np.asarray(obs['T_world_camera'], float); c = T[:3, 3]; f = T[:3, 2]
    centres = [np.asarray(b['pose'], float)[:3, 3] for b in boxes if 'pose' in b]
    look = np.mean(centres, 0) if centres else c+.7*f
    d = look-c; dist = float(np.linalg.norm(d)); fwd = d/dist
    cam = view.camera
    cam.lookat[:] = look; cam.distance = dist+back_m
    # beside the camera's own line of sight: the mast and the arm carrying the camera stand on that line
    cam.azimuth = math.degrees(math.atan2(fwd[1], fwd[0]))+az_offset; cam.elevation = elevation
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--replays', type=Path, default=REPLAYS, help='replay folder (<task8>/run) of the multi_type variant')
    parser.add_argument('--config', type=Path, default=CONFIG)
    parser.add_argument('--first', default='37ddd327')
    parser.add_argument('--variant', choices=VARIANTS, default='new')
    parser.add_argument('--screenshot', type=Path, help='write <prefix>-<task8>-<variant>.png for --items x both variants, then exit')
    parser.add_argument('--items', nargs='*', default=None)
    parser.add_argument('--size', default='1600x1000')
    parser.add_argument('--cam', default=None, help='camera "back_m,az_offset_deg,elevation_deg" (default .35,0,-28)')
    args = parser.parse_args()
    if args.cam:
        bk, az, el = (float(x) for x in args.cam.split(','))
        camera_view.__defaults__ = (bk, az, el)
    items = [dict(task=t, time=h, kind=k) for t, h, k in FRAMES]
    labels = []
    for i in items:
        o = outcome(i['task'], 'old', args.replays)[0]; n = outcome(i['task'], 'new', args.replays)[0]
        nb = len((read_json(folder(i['task'], 'old', args.replays)/'geometry.json', {}) or {}).get('boxes') or [])
        mb = len((read_json(folder(i['task'], 'new', args.replays)/'geometry.json', {}) or {}).get('boxes') or [])
        labels.append(f"{i['time']} · {i['kind']} · {i['task'][:8]} · 改前 {nb} 箱 {o} → 改后 {mb} 箱 {n}")
    find = lambda key: next((i for i in items if i['task'].startswith(key)), None)
    start = find(args.first) or items[0]

    import tkinter as tk
    from tkinter import ttk
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.single_carton import scene_gpu
    from unloading_sim.workbench.single_carton.scene_gpu import make_scene_view
    from unloading_sim.workbench.single_carton.scene_view import SCENE_COLOURS
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    SCENE_COLOURS.update(EXTRA_COLOURS)
    scene_gpu.task_objects = typed_task_objects(scene_gpu.task_objects)
    config = load(args.config)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)

    root = tk.Tk(); root.geometry(args.size)
    root.title('三维仿真环境 · 多箱型 / 本箱支撑 / 公共棱 / 截断补全（改前现场 / 改后离线回放，只读，不连接设备）')
    state = dict(item=start, variant=args.variant, view=None)
    top = ttk.Frame(root); top.pack(side='top', fill='x', padx=6, pady=(6, 0))
    ttk.Label(top, text='现场帧').pack(side='left', padx=(0, 6))
    choice = tk.StringVar(value=labels[items.index(start)])
    combo = ttk.Combobox(top, textvariable=choice, values=labels, state='readonly', width=86); combo.pack(side='left')
    variant = tk.StringVar(value=args.variant)
    for v in VARIANTS:
        ttk.Radiobutton(top, text=VARIANT_NAME[v], value=v, variable=variant, command=lambda: show(state['item'], variant.get())).pack(side='left', padx=(12, 0))
    ttk.Button(top, text='相机视角', command=lambda: state['view'] is not None and camera_view(state['view'], state['item']['task'], state['view'].manager.boxes)
               and state['view'].draw()).pack(side='left', padx=(10, 0))
    ttk.Button(top, text='重新回放', command=lambda: state['view'] and state['view'].display is not None and state['view'].manager.plan is not None
               and state['view'].play_plan()).pack(side='left', padx=(10, 0))
    panel = ttk.Frame(root); panel.pack(side='top', fill='x', padx=6, pady=(4, 0))
    cols = {}
    for i, v in enumerate(VARIANTS):
        frame = tk.Frame(panel, bd=2, relief='groove', padx=6, pady=3); frame.grid(row=0, column=i, sticky='nsew', padx=(0 if i == 0 else 6, 0))
        panel.columnconfigure(i, weight=1, uniform='c')
        title = tk.Label(frame, anchor='w', justify='left', font=('Noto Sans CJK SC', 10, 'bold'), wraplength=560)
        body = tk.Label(frame, anchor='w', justify='left', font=('Noto Sans CJK SC', 9), wraplength=560)
        title.pack(fill='x'); body.pack(fill='x'); cols[v] = (frame, title, body)
    # The frame's colour image with the active variant's masks (click: a larger window).
    rgb_frame = tk.Frame(panel, bd=2, relief='groove', padx=4, pady=3); rgb_frame.grid(row=0, column=2, sticky='nsew', padx=(6, 0))
    rgb_title = tk.Label(rgb_frame, anchor='w', font=('Noto Sans CJK SC', 9, 'bold')); rgb_title.pack(fill='x')
    rgb_label = tk.Label(rgb_frame, cursor='hand2'); rgb_label.pack()
    RGB_SCALE = .5

    def show_rgb(item, v, target):
        from PIL import ImageTk
        pil = rgb_overlay(item['task'], v, args.replays, target, RGB_SCALE)
        rgb_title.configure(text=f"当帧 RGB（D435i）· {VARIANT_NAME[v].split('（')[0]} · 点击放大")
        if pil is None:
            rgb_label.configure(image='', text='没有这一帧的 RGB'); return
        photo = ImageTk.PhotoImage(pil); rgb_label.configure(image=photo, text=''); rgb_label.image = photo

    def enlarge(_=None):
        from PIL import ImageTk
        item, v = state['item'], state['variant']
        pil = rgb_overlay(item['task'], v, args.replays, state.get('target'), 1.5)
        if pil is None: return
        top_w = tk.Toplevel(root); top_w.title(f"RGB · {item['time']} {item['task'][:8]} · {VARIANT_NAME[v]}")
        photo = ImageTk.PhotoImage(pil); lab = tk.Label(top_w, image=photo); lab.image = photo; lab.pack()
        tk.Label(top_w, anchor='w', justify='left', font=('Noto Sans CJK SC', 9),
                 text='填色 = 识别出的箱子（黄 原箱 · 蓝 大箱 · 红 对不上箱型）· 绿色粗框 = 计划抓的箱子 · 灰框 = 被拒的检测（"拒·"后是原因）').pack(fill='x', padx=6, pady=4)
    rgb_label.bind('<Button-1>', enlarge)
    ttk.Label(root, foreground='#556', text='黄色 = 原箱 175×133×113 · 蓝色 = 大箱 213×140×113 · 红箱 = 对不上箱型 · 橙色 = 被抓箱自己的支撑 · '
              '亮红小块 = 改前旧规则误认的支撑（只记录列表里被原生进程拒绝的那些）· 改前现场只有失败记录、没有轨迹 · 回放的是离线计划（NOT EXECUTABLE）· 键 v 切换'
              ).pack(side='top', fill='x', padx=8, pady=(2, 0))

    def fill(item, active):
        for v in VARIANTS:
            frame, title, body = cols[v]; on = v == active
            lines, _, _ = facts(item['task'], v, args.replays)
            bg = '#fff4e0' if on else root.cget('bg')
            for w in (frame, title, body): w.configure(bg=bg)
            frame.configure(relief='solid' if on else 'groove')
            title.configure(text=('▶ 正在显示 · ' if on else '') + VARIANT_TEXT[v]); body.configure(text='\n'.join(lines))

    def show(item, v):
        new_item = state['item'] is not item or state['view'] is None
        state.update(item=item, variant=v); variant.set(v); choice.set(labels[items.index(item)])
        plan, scene, boxes, _, path = load_variant(item['task'], v, args.replays)
        state['target'] = ((plan or {}).get('target') or {}).get('id')
        show_rgb(item, v, state['target'])
        q_start = np.asarray(plan['q_start'], float) if plan is not None else None
        manager = SimpleNamespace(plan=plan, reset=None, scene=scene, boxes=boxes, cycle=None, phase='PLAN_READY' if plan else 'NO_PLAN',
                                  observation=SimpleNamespace(q_start=q_start), vacuum=SimpleNamespace(holding=False))
        view = state['view']
        if view is None:
            view = make_scene_view(root, config=config, planner=planner, model=model, manager=manager, backend=SimpleNamespace(joint=None), standalone=True)
            view.pack(fill='both', expand=True, padx=6, pady=6); view.load(); state['view'] = view
        else:
            view.manager = manager
            if hasattr(view, '_args'): view._args['manager'] = manager
        if new_item:
            # the camera frames the stack once per frame and keeps it when the variant is switched
            _, _, other, _, _ = load_variant(item['task'], 'new', args.replays)
            camera_view(view, item['task'], other or boxes)
        view._sig = None; view.refresh(); view.draw(); fill(item, v)
        root.title(f"三维仿真环境 · {item['time']} {item['task'][:8]} · {VARIANT_NAME[v]}" + (f' · {path.name}' if path else ' · 没有完整计划') + '（只读）')
        if args.screenshot is None and plan is not None:
            def autoplay(tries=0):
                cur = state['view']
                if cur is not view or cur.manager.plan is not plan: return
                if getattr(cur, 'display', None) is not None: cur.play_plan()
                elif tries < 600: root.after(200, lambda: autoplay(tries + 1))
            root.after(800, autoplay)

    combo.bind('<<ComboboxSelected>>', lambda _: show(items[labels.index(choice.get())], variant.get()))
    root.bind('<KeyPress-v>', lambda _: show(state['item'], 'old' if variant.get() == 'new' else 'new'))

    def tick():
        try:
            if not root.winfo_exists(): return
            if state['view'] is not None: state['view'].refresh()
            root.after(200, tick)
        except tk.TclError: pass
    show(start, args.variant); tick()
    if args.screenshot is None:
        root.mainloop(); return
    import time
    view = state['view']; deadline = time.monotonic() + 300
    while getattr(view, 'display', None) is None and time.monotonic() < deadline:
        root.update(); time.sleep(.05)
    if getattr(view, 'display', None) is None:
        raise SystemExit('三维模型没有加载出来（无 GPU 渲染时请直接开窗口查看）')
    for key in args.items or [start['task'][:8]]:
        item = find(key)
        if item is None: print('没有这一帧', key); continue
        for v in VARIANTS:
            show(item, v)
            for _ in range(10): root.update(); time.sleep(.03)
            view._sig = None; view.refresh()
            for _ in range(8): root.update(); time.sleep(.03)
            target = args.screenshot.with_name(f"{args.screenshot.stem}-{item['task'][:8]}-{v}.png")
            try:
                from PIL import ImageGrab
                root.update(); x, y = root.winfo_rootx(), root.winfo_rooty()
                ImageGrab.grab(bbox=(x, y, x + root.winfo_width(), y + root.winfo_height())).save(target)
            except Exception:
                from PIL import ImageTk
                if getattr(view, 'photo', None) is not None: ImageTk.getimage(view.photo).convert('RGB').save(target)
            print(target)
    root.destroy()


if __name__ == '__main__':
    main()
