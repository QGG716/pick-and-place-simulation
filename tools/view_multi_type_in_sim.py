"""3D comparison viewer of the 2026-12-08 evening work (user 2026-12-08 "把你的改动弄到三维查看器里给我看", "三维查看器里，
要把rgb图像附上", and on the 3D view "我要的是连续规划，按层从上到下，把一面箱子都卸完").

    M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev20 .venv/bin/python tools/view_multi_type_in_sim.py [--first 37ddd327]

The workbench's 3D simulation view (STEP static layer, task scene, measured cartons, robot with tool and mast,
playback bar) on the field frames of 2026-12-08 (tree 20261208-a86f6eb, 18:12-18:23), with a switch that keeps the
camera between:

- 改前 = the field task record itself (variant ``field_merge``: one carton type, maximum extent 0.20 m, length x width
  toward the robot, own supports by "top at the bottom", clipped cartons refused);
- 改后 = the batch of that frame planned offline with ``single_carton.field_obsR_20261208_multi_type.json``
  (tools/batch_feasibility.py on the scene rebuilt with the variant: the first layer's cartons in the job's order,
  carton k on the predicted scene with cartons 1..k-1 taken, from carton k-1's end pose). "批内第 k 箱" selects the
  carton; its plan plays back, the cartons already taken are not drawn.

Colours (display copy of the scene only): measured cartons by matched type (yellow = 原箱 175x133x113, blue = 大箱
213x140x113, red = no type); the target's own supports orange; in 改前 the observed returns the old rule took as own
supports red. The right panel shows the frame's colour image with the variant's masks: type colours, the batch's
targets numbered (current one thick green), lower cartons with a recognised carton resting on them light purple, refused
detections grey with a short reason. Click it for a larger window.

Display only: no device import or connection, no permit, no motion or valve command; every plan shown is an offline
planning result (NOT EXECUTABLE), not robot feedback and not physical acceptance. ``--screenshot PREFIX`` writes the
rendered window of --items x (改前, 改后 carton 1..n) and exits.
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
BATCH = ROOT/'outputs/multi-type-20261208/batch-final'
CONFIG = ROOT/'outputs/workbench/single_carton.field_obsR_20261208_multi_type.json'
PLAN_FILES = ('complete-plan-NOT-EXECUTABLE.json', 'complete-plan.json')
FRAMES = [  # (task id, time, what the user put there)
    ('9d777b6e192f454fa53a3945fac2d7c4', '18:12', '混放'), ('8843d85b6d3242afb6b288c1a2aa988c', '18:13', '混放'),
    ('e095ad87af3142e78d4463b09dd8030a', '18:14', '混放'), ('32f0ed7796304cbc9d94f01b68bc97a4', '18:18', '大箱'),
    ('2984519ae1954223989f25be0a07f6d5', '18:18', '大箱'), ('e8d32881574141d09d40892bbcab6f4e', '18:22', '原箱'),
    ('37ddd3275a4449e9a01f3463cab392b2', '18:23', '原箱（中排是前后两排大箱）')]
VARIANTS = ('old', 'new')
VARIANT_NAME = dict(old='改前（现场 18:1x，a86f6eb 树）', new='改后（同一帧批量规划，多箱型变体）')
VARIANT_TEXT = dict(old='改前：现场当时的结果（field_merge：单一箱型 175×133×113、最大尺寸 0.20 m、长宽面朝机器人、'
                        '"顶面贴箱底就算支撑"、被画面截断的箱子拒绝）',
                    new='改后：同一帧离线批量规划（multi_type：原箱/大箱按测得的面匹配、公共棱剔除、截断补全、后排箱不并入、'
                        '本箱支撑只认绑定支撑）——第一层能抓的箱子按作业顺序依次规划，第 k 箱用前面已取走后的预测场景')
TYPE_COLOURS = {'SMALL_175': '#ffd166', 'LARGE_213': '#4cc9f0', None: '#ffd166', 'MISMATCH': '#ff6b6b'}
TYPE_TEXT = {'SMALL_175': '原箱', 'LARGE_213': '大箱'}
OWN, WRONG = '本箱支撑', '旧规则误认的支撑'
EXTRA_COLOURS = {OWN: '#ff9f43', WRONG: '#ff2e2e'}
LOWER_REASON = 'RESTING_UNDER_RESOLVED_UPPER'     # recovered, but a recognised carton rests on it: a lower layer, not this round
LOWER_RGB = (179, 157, 219)
TARGET_RGB = (61, 220, 132)
REASON_TEXT = {'HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD': '看不全的尺寸无法确定', LOWER_REASON: '上面压着已识别的箱子',
               'MEASURED_BOX_EXCEEDS_CONFIGURED_MAXIMUM_EXTENT': '超过最大尺寸', 'BOX_ENVELOPE_CLIPPED_BY_IMAGE': '被画面边缘截断',
               'INSUFFICIENT_INTERIOR_DEPTH': '深度点太少', 'MASK_MIXED_NEIGHBOR_OR_NONCUBOID': '掩码混入邻箱'}
SHORT_REASON = {'HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD': '看不全', LOWER_REASON: '被压',
                'MEASURED_BOX_EXCEEDS_CONFIGURED_MAXIMUM_EXTENT': '超尺寸', 'BOX_ENVELOPE_CLIPPED_BY_IMAGE': '截断',
                'INSUFFICIENT_INTERIOR_DEPTH': '深度少', 'MASK_MIXED_NEIGHBOR_OR_NONCUBOID': '混邻箱'}
STOP_TEXT = {'QUEUE_DONE': '第一层能抓的都规划完了', 'NO_PLAN': '有一箱规划失败，批次停在这里', 'MAX_CARTONS': '到了最大箱数'}


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default


def plan_file(path):
    return next((path/n for n in PLAN_FILES if path is not None and (path/n).is_file()), None)


def carton_type(box):
    tc = (box.get('uncertainty') or {}).get('thickness_check') or {}
    if tc.get('result') == 'CARTON_SIZE_MISMATCH': return 'MISMATCH'
    return (tc.get('carton_type') or {}).get('name')


def failure_reason(rejected):
    e = (rejected or {}).get('evidence') or {}
    r = str(e.get('measurement_failure') or (rejected or {}).get('reason') or '')
    return r.split(':')[0]


# -- data per variant ------------------------------------------------------------------------------------------------
def geometry_folder(task, variant, batch_root):
    return FIELD/task if variant == 'old' else batch_root/'scene'/task[:8]


def batch_info(task, batch_root):
    """[dict(k, target, detection_index, outcome, planning_s, error, folder)] of the frame's batch, and the summary."""
    d = batch_root/'batch'/task[:8]
    summary = read_json(d/'batch-feasibility.json', {}) or {}
    cartons = []
    for c in summary.get('cartons') or []:
        cartons.append(dict(k=int(c['carton']), target=c.get('target'), detection_index=c.get('detection_index'),
                            outcome=c.get('outcome'), planning_s=c.get('planning_s'), error=c.get('error'),
                            folder=d/f"carton-{c['carton']}"))
    return cartons, summary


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


def box_lines(boxes, rejected):
    lines = []
    for b in boxes:
        q = b.get('quality') or {}; t = carton_type(b); tc = (b.get('uncertainty') or {}).get('thickness_check') or {}
        notes = []
        if q.get('image_border'):
            notes.append('截断补全（' + '、'.join({'top': '上', 'bottom': '下', 'left': '左', 'right': '右'}[s]
                                               for s in q['image_border']['clipped_image_sides']) + '边）')
        ce = q.get('face_common_edge') or {}
        if ce.get('samples_beyond_adjacent_face'): notes.append(f"公共棱剔除 {ce['samples_beyond_adjacent_face']} 点")
        sc = (q.get('thickness_evidence') or {}).get('side_beyond_type_thickness')
        if sc: notes.append(f"侧面量深 {1000 * sc['measured_thickness_m']:.0f} mm，超出箱型的部分是后排箱（截到 {1000 * sc['cut_m']:.0f}）")
        elif tc.get('measured_thickness_conflict'):
            notes.append(f"侧面量深 {1000 * tc['measured_thickness_conflict']['measured_thickness_m']:.0f} mm 只记录")
        face = '×'.join(f'{1000 * x:.0f}' for x in (tc.get('face_spans_m') or b.get('measured_size_m', [])[:2]))
        env = '×'.join(f'{1000 * x:.0f}' for x in b['size_m'])
        thick = f"，朝里 {1000 * tc['thickness_m']:.0f}" if tc.get('thickness_m') else ''
        lines.append(f"  {b.get('detection_index')} 号 {TYPE_TEXT.get(t, '未分型' if t is None else '对不上箱型')}：面 {face}{thick} → 包络 {env} mm"
                     + ('；' + '；'.join(notes) if notes else ''))
    lower = [r for r in rejected if failure_reason(r) == LOWER_REASON]
    refused = [r for r in rejected if failure_reason(r) != LOWER_REASON]
    if lower:
        lines.append(f"  下层被压：{'、'.join(str(r.get('detection_index')) for r in lower)} 号（上面压着已识别的箱子，这一轮不抓，上层卸完重新观测再规划）")
    why = collections.Counter(REASON_TEXT.get(failure_reason(r), failure_reason(r)) for r in refused)
    if why: lines.append('  拒绝：' + '、'.join(f'{k} {v}' for k, v in why.most_common()))
    return lines


def facts(task, variant, k, batch_root):
    g = read_json(geometry_folder(task, variant, batch_root)/'geometry.json', {}) or {}
    boxes, rejected = g.get('boxes') or [], g.get('rejected') or []
    types = collections.Counter(TYPE_TEXT.get(carton_type(b), '未分型' if carton_type(b) is None else '对不上箱型') for b in boxes)
    head = f'识别出 {len(boxes)} 箱' + ('（' + '、'.join(f'{a} {n}' for a, n in types.items()) + '）' if boxes else '')
    if variant == 'old':
        r = read_json(FIELD/task/'result.json', {}) or {}
        return [f"现场规划：{r.get('state')}", '原因：' + str(r.get('reason'))[:150] if r.get('reason') else '', head] + box_lines(boxes, rejected)
    cartons, summary = batch_info(task, batch_root)
    lines = []
    if cartons:
        seq = '；'.join(f"第 {c['k']} 箱 {c['detection_index']} 号 {c['outcome']}" + (f" {c['planning_s']:.1f} s" if c.get('planning_s') else '')
                       for c in cartons)
        lines.append(f"批量规划（同一帧）：{seq}；{STOP_TEXT.get(summary.get('stop'), summary.get('stop'))}")
        cur = next((c for c in cartons if c['k'] == k), None)
        if cur and cur.get('error'): lines.append(f"第 {k} 箱失败：{str(cur['error'])[:140]}")
    else:
        lines.append('没有这一帧的批量规划结果')
    return lines + [head] + box_lines(boxes, rejected)


def load(task, variant, k, batch_root):
    """(plan or None, scene, boxes shown, current target, taken ids, plan path)."""
    from unloading_sim.workbench import plan_record
    g = read_json(geometry_folder(task, variant, batch_root)/'geometry.json', {}) or {}
    boxes = g.get('boxes') or []
    if variant == 'old':
        scene = read_json(FIELD/task/'site-scene.json', {}) or {}
        wrong = wrong_supports(task)
        world = [dict(o, category=WRONG) if o['id'] in wrong and o.get('category') == 'observed' else o for o in scene.get('world', [])]
        return None, dict(scene, world=world), boxes, None, set(), None
    cartons, _ = batch_info(task, batch_root)
    cur = next((c for c in cartons if c['k'] == k), None)
    taken = {c['target'] for c in cartons if c['k'] < k}
    path = plan_file(cur['folder']) if cur else None
    plan = plan_record.load(path) if path is not None else None
    target = cur['target'] if cur else None
    scene = (read_json(cur['folder']/f'native-scene-{target}.json') if cur and target else None) or \
        read_json(geometry_folder(task, variant, batch_root)/'site-scene.json', {}) or {}
    world = [dict(o, category=OWN) if own_support(o['id'], target) else o for o in scene.get('world', [])]
    return plan, dict(scene, world=world), [b for b in boxes if b.get('id') not in taken], target, taken, path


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


# -- colour image -----------------------------------------------------------------------------------------------------
def _font(size):
    from PIL import ImageFont
    for path in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc', '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                 '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc'):
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            continue
    return ImageFont.load_default()


def rgb_overlay(task, variant, k, batch_root, scale=1.):
    """The frame's colour image with the variant's masks (see the module text). Display only (PIL image)."""
    from PIL import Image, ImageDraw
    d = FIELD/task
    try:
        with np.load(d/'observation.npz', allow_pickle=False) as z: rgb = z['rgb']
        with np.load(d/'segmentation.npz', allow_pickle=False) as z: masks = [z[f'mask_{i}'].astype(bool) for i in range(len(z.files))]
    except OSError:
        return None
    dets = (read_json(d/'geometry.json', {}) or {}).get('detections') or []
    g = read_json(geometry_folder(task, variant, batch_root)/'geometry.json', {}) or {}
    boxes = {b.get('detection_index'): b for b in g.get('boxes') or []}
    rejected = {r.get('detection_index'): r for r in g.get('rejected') or []}
    order = {} if variant == 'old' else {c['detection_index']: c for c in batch_info(task, batch_root)[0]}
    img = rgb.astype(float).copy()
    hexrgb = lambda h: np.array([int(h[i:i+2], 16) for i in (1, 3, 5)], float)
    for i, m in enumerate(masks):
        if i in boxes: col, a = hexrgb(TYPE_COLOURS.get(carton_type(boxes[i]), '#ffd166')), .5
        elif failure_reason(rejected.get(i)) == LOWER_REASON: col, a = np.array(LOWER_RGB, float), .45
        else: col, a = np.array([90., 90., 90.]), .35
        img[m] = img[m]*(1-a)+col*a
    pil = Image.fromarray(img.clip(0, 255).astype(np.uint8))
    if scale != 1.: pil = pil.resize((int(pil.width*scale), int(pil.height*scale)))
    draw = ImageDraw.Draw(pil); font = _font(max(11, int(13*scale)))
    for i, det in enumerate(dets):
        if 'bbox_xyxy' not in det: continue
        x0, y0, x1, y1 = [v*scale for v in det['bbox_xyxy']]
        if i in boxes:
            b = boxes[i]; t = carton_type(b); c = order.get(i)
            text = f"{i} {TYPE_TEXT.get(t, '?' if t == 'MISMATCH' else '箱')}"
            if c is not None:
                text += f" 批{c['k']}" + ('·已取' if c['k'] < k else '·当前' if c['k'] == k else '') + ('' if c['outcome'] == 'PLAN_READY' else '·无计划')
                colour = TARGET_RGB; width = 4 if c['k'] == k else 2
            else:
                colour = tuple(int(v) for v in hexrgb(TYPE_COLOURS.get(t, '#ffd166'))); width = 2
        elif failure_reason(rejected.get(i)) == LOWER_REASON:
            colour = LOWER_RGB; width = 2; text = f"{i} 下层·被压（这轮不抓）"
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
    cartons (or 0.7 m ahead), pulled back by back_m. Display only."""
    import math
    obs = read_json(FIELD/task/'observation.json', {}) or {}
    if 'T_world_camera' not in obs or not hasattr(view, 'camera'): return False
    T = np.asarray(obs['T_world_camera'], float); c = T[:3, 3]; f = T[:3, 2]
    centres = [np.asarray(b['pose'], float)[:3, 3] for b in boxes if 'pose' in b]
    look = np.mean(centres, 0) if centres else c+.7*f
    d = look-c; dist = float(np.linalg.norm(d)); fwd = d/dist
    cam = view.camera
    cam.lookat[:] = look; cam.distance = dist+back_m
    cam.azimuth = math.degrees(math.atan2(fwd[1], fwd[0]))+az_offset; cam.elevation = elevation
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--batch', type=Path, default=BATCH, help='batch root (scene/<task8>, batch/<task8>/carton-k)')
    parser.add_argument('--config', type=Path, default=CONFIG)
    parser.add_argument('--first', default='37ddd327')
    parser.add_argument('--variant', choices=VARIANTS, default='new')
    parser.add_argument('--screenshot', type=Path, help='write <prefix>-<task8>-<old|new-k>.png for --items, then exit')
    parser.add_argument('--items', nargs='*', default=None)
    parser.add_argument('--size', default='1600x1000')
    parser.add_argument('--cam', default=None, help='camera "back_m,az_offset_deg,elevation_deg" (default .35,0,-28)')
    args = parser.parse_args()
    if args.cam:
        camera_view.__defaults__ = tuple(float(x) for x in args.cam.split(','))
    items = [dict(task=t, time=h, kind=kind) for t, h, kind in FRAMES]
    labels = []
    for i in items:
        old = (read_json(FIELD/i['task']/'result.json', {}) or {}).get('state')
        nb = len((read_json(FIELD/i['task']/'geometry.json', {}) or {}).get('boxes') or [])
        mb = len((read_json(geometry_folder(i['task'], 'new', args.batch)/'geometry.json', {}) or {}).get('boxes') or [])
        cartons, _ = batch_info(i['task'], args.batch)
        ok = sum(c['outcome'] == 'PLAN_READY' for c in cartons)
        labels.append(f"{i['time']} · {i['kind']} · {i['task'][:8]} · 改前 {nb} 箱 {old} → 改后 {mb} 箱，同帧规划出 {ok} 箱")
    find = lambda key: next((i for i in items if i['task'].startswith(key)), None)
    start = find(args.first) or items[0]

    import tkinter as tk
    from tkinter import ttk
    from unloading_sim.workbench.single_carton.config import load as load_config
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.single_carton import scene_gpu
    from unloading_sim.workbench.single_carton.scene_gpu import make_scene_view
    from unloading_sim.workbench.single_carton.scene_view import SCENE_COLOURS
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    SCENE_COLOURS.update(EXTRA_COLOURS)
    scene_gpu.task_objects = typed_task_objects(scene_gpu.task_objects)
    config = load_config(args.config)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)

    root = tk.Tk(); root.geometry(args.size)
    root.title('三维仿真环境 · 多箱型 / 前后排 / 截断补全 / 同帧批量规划（改前现场 / 改后离线，只读，不连接设备）')
    state = dict(item=start, variant=args.variant, k=1, view=None)
    top = ttk.Frame(root); top.pack(side='top', fill='x', padx=6, pady=(6, 0))
    ttk.Label(top, text='现场帧').pack(side='left', padx=(0, 6))
    choice = tk.StringVar(value=labels[items.index(start)])
    combo = ttk.Combobox(top, textvariable=choice, values=labels, state='readonly', width=78); combo.pack(side='left')
    variant = tk.StringVar(value=args.variant)
    for v in VARIANTS:
        ttk.Radiobutton(top, text=VARIANT_NAME[v], value=v, variable=variant,
                        command=lambda: show(state['item'], variant.get(), 1)).pack(side='left', padx=(10, 0))
    ttk.Label(top, text='批内第').pack(side='left', padx=(10, 2))
    kvar = tk.StringVar(value='1')
    kbox = ttk.Combobox(top, textvariable=kvar, values=['1'], state='readonly', width=3); kbox.pack(side='left')
    ttk.Label(top, text='箱').pack(side='left', padx=(2, 0))
    ttk.Button(top, text='相机视角', command=lambda: state['view'] is not None and camera_view(state['view'], state['item']['task'], state['view'].manager.boxes)
               and state['view'].draw()).pack(side='left', padx=(10, 0))
    ttk.Button(top, text='重新回放', command=lambda: state['view'] and state['view'].display is not None and state['view'].manager.plan is not None
               and state['view'].play_plan()).pack(side='left', padx=(6, 0))
    panel = ttk.Frame(root); panel.pack(side='top', fill='x', padx=6, pady=(4, 0))
    cols = {}
    for i, v in enumerate(VARIANTS):
        frame = tk.Frame(panel, bd=2, relief='groove', padx=6, pady=3); frame.grid(row=0, column=i, sticky='nsew', padx=(0 if i == 0 else 6, 0))
        panel.columnconfigure(i, weight=1, uniform='c')
        title = tk.Label(frame, anchor='w', justify='left', font=('Noto Sans CJK SC', 10, 'bold'), wraplength=560)
        body = tk.Label(frame, anchor='w', justify='left', font=('Noto Sans CJK SC', 9), wraplength=560)
        title.pack(fill='x'); body.pack(fill='x'); cols[v] = (frame, title, body)
    rgb_frame = tk.Frame(panel, bd=2, relief='groove', padx=4, pady=3); rgb_frame.grid(row=0, column=2, sticky='nsew', padx=(6, 0))
    rgb_title = tk.Label(rgb_frame, anchor='w', font=('Noto Sans CJK SC', 9, 'bold')); rgb_title.pack(fill='x')
    rgb_label = tk.Label(rgb_frame, cursor='hand2'); rgb_label.pack()
    ttk.Label(root, foreground='#556', text='黄 = 原箱 175×133×113 · 蓝 = 大箱 213×140×113 · 红 = 对不上箱型 · 橙 = 被抓箱自己的支撑 · '
              '亮红小块 = 改前旧规则误认的支撑 · RGB：绿框 = 本批要抓的箱子（批 k，粗框 = 当前），浅紫 = 下层被压（这一轮不抓），灰 = 被拒 · '
              '回放的是离线计划（NOT EXECUTABLE）· 键 v 切换改前/改后，键 n 下一箱').pack(side='top', fill='x', padx=8, pady=(2, 0))

    def show_rgb():
        from PIL import ImageTk
        item, v, k = state['item'], state['variant'], state['k']
        pil = rgb_overlay(item['task'], v, k, args.batch, .5)
        rgb_title.configure(text=f"当帧 RGB（D435i）· {VARIANT_NAME[v].split('（')[0]}" + (f' · 批内第 {k} 箱' if v == 'new' else '') + ' · 点击放大')
        if pil is None:
            rgb_label.configure(image='', text='没有这一帧的 RGB'); return
        photo = ImageTk.PhotoImage(pil); rgb_label.configure(image=photo, text=''); rgb_label.image = photo

    def enlarge(_=None):
        from PIL import ImageTk
        item, v, k = state['item'], state['variant'], state['k']
        pil = rgb_overlay(item['task'], v, k, args.batch, 1.5)
        if pil is None: return
        win = tk.Toplevel(root); win.title(f"RGB · {item['time']} {item['task'][:8]} · {VARIANT_NAME[v]}" + (f' · 批内第 {k} 箱' if v == 'new' else ''))
        photo = ImageTk.PhotoImage(pil); lab = tk.Label(win, image=photo); lab.image = photo; lab.pack()
        tk.Label(win, anchor='w', justify='left', font=('Noto Sans CJK SC', 9),
                 text='填色 = 识别出的箱子（黄 原箱 · 蓝 大箱 · 红 对不上箱型）· 绿框 = 本批要抓的箱子（批 k，粗框 = 当前，已取 = 前面已经抓走）'
                      ' · 浅紫 = 下层被压（上面压着已识别的箱子，这一轮不抓，上层卸完重新观测再规划）· 灰框 = 被拒的检测').pack(fill='x', padx=6, pady=4)
    rgb_label.bind('<Button-1>', enlarge)

    def fill():
        item, active, k = state['item'], state['variant'], state['k']
        for v in VARIANTS:
            frame, title, body = cols[v]; on = v == active
            bg = '#fff4e0' if on else root.cget('bg')
            for w in (frame, title, body): w.configure(bg=bg)
            frame.configure(relief='solid' if on else 'groove')
            title.configure(text=('▶ 正在显示 · ' if on else '') + VARIANT_TEXT[v] + (f'（当前：第 {k} 箱）' if v == 'new' and on else ''))
            body.configure(text='\n'.join(x for x in facts(item['task'], v, k, args.batch) if x))

    def show(item, v, k):
        new_item = state['item'] is not item or state['view'] is None
        cartons, _ = batch_info(item['task'], args.batch)
        ks = [str(c['k']) for c in cartons] or ['1']
        k = k if str(k) in ks else 1
        state.update(item=item, variant=v, k=k); variant.set(v); choice.set(labels[items.index(item)])
        kbox.configure(values=ks, state='readonly' if v == 'new' else 'disabled'); kvar.set(str(k))
        plan, scene, boxes, target, taken, path = load(item['task'], v, k, args.batch)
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
            camera_view(view, item['task'], load(item['task'], 'new', 1, args.batch)[2] or boxes)
        view._sig = None; view.refresh(); view.draw(); fill(); show_rgb()
        root.title(f"三维仿真环境 · {item['time']} {item['task'][:8]} · {VARIANT_NAME[v]}" + (f' · 批内第 {k} 箱' if v == 'new' else '')
                   + (f' · {path.name}' if path else ' · 没有计划') + '（只读）')
        if args.screenshot is None and plan is not None:
            def autoplay(tries=0):
                cur = state['view']
                if cur is not view or cur.manager.plan is not plan: return
                if getattr(cur, 'display', None) is not None: cur.play_plan()
                elif tries < 600: root.after(200, lambda: autoplay(tries + 1))
            root.after(800, autoplay)

    combo.bind('<<ComboboxSelected>>', lambda _: show(items[labels.index(choice.get())], variant.get(), 1))
    kbox.bind('<<ComboboxSelected>>', lambda _: show(state['item'], 'new', int(kvar.get())))
    root.bind('<KeyPress-v>', lambda _: show(state['item'], 'old' if variant.get() == 'new' else 'new', 1))
    root.bind('<KeyPress-n>', lambda _: show(state['item'], 'new', state['k']+1 if state['variant'] == 'new' else 1))

    def tick():
        try:
            if not root.winfo_exists(): return
            if state['view'] is not None: state['view'].refresh()
            root.after(200, tick)
        except tk.TclError: pass
    show(start, args.variant, 1); tick()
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
        cartons, _ = batch_info(item['task'], args.batch)
        for v, k in [('old', 1)] + [('new', c['k']) for c in cartons or [dict(k=1)]]:
            show(item, v, k)
            for _ in range(10): root.update(); time.sleep(.03)
            view._sig = None; view.refresh()
            for _ in range(8): root.update(); time.sleep(.03)
            out = args.screenshot.with_name(f"{args.screenshot.stem}-{item['task'][:8]}-{v if v == 'old' else f'new-{k}'}.png")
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
