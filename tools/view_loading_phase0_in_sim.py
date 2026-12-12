"""3D viewer of the loading task phase 0 (task 2026-12-09 装箱程序; user 2026-12-10 "在三维里给我看").

    M710_MOVEIT_INSTALL_PREFIX=<main>/install/moveit-dev20 python tools/view_loading_phase0_in_sim.py [--block OW_Y] [--row 2]

The workbench's 3D simulation view (STEP static layer at phase 0's BEZ01-horizontal lift state, robot with tool and
mast) with the phase-0 results of ``docs/evidence/20261209_loading/phase0/native.json``:

- 取箱位: the belt carton at each of the 9 stops, the upstream queue, the pick zone, the robot at W / precontact /
  contact / lift for both tool orientations, and the back-to-back (2 mm) queue contact that collides;
- 垛区 (the six slot tables): every slot coloured by its verdict, the slots before the selected one as the placed
  cartons the check saw, the carried carton and the robot at the release, the vertical start P0, the push (end or
  first failing point) and the withdraw;
- 可达范围: the tool-down grid points (OK / posture gated out / collision / no IK) per height and tool yaw, and the
  three -X ray limits;
- 12-11 一整面 (``docs/evidence/20261209_loading/phase0_full_face_20261211``, shown once its results exist; user
  2026-12-11 "一是箱长边沿X，二是装箱时去掉横带，…，四是先考虑码一整面"): the scan of each layer along base Y (every
  point a sphere at the carton top, coloured by its verdict) and the chosen full face slot by slot in program order,
  gated and ungated, plus the implementer's diagnostics (withdraw back along +X when the straight-up withdraw fails,
  column gap 9 mm; FF_WALL_UB / FF_WALL_U9 / FF_WALL_UB9); the transverse belt is not drawn in these blocks.
  Since 2026-12-12 (user "做到三维查看器里") also: the scan with the straight-up-blocked points re-checked by the
  withdraw back along +X (FF_SCAN_B, ``back.json`` / ``refine_back.json``), the 2.5 mm bisection points at both ends
  of each layer's widest run (FF_REFINE, ``refine.json`` / ``refine_back.json``) with the refined edges drawn as bars
  on every scan block, and the smaller faces of each variant (1 x 4, 3 x 1, 2 x 2, 2 x 3; FF_WALL_O) slot by slot.

The colliding pair of the selected pose is drawn red (STEP part, robot or tool part, queue, placed or carried carton).

Display only: no device import or connection, no plan, no permit, no motion, valve, conveyor or lift command. Every
pose shown is a phase-0 offline IK / state-validation result (endpoints and 1 cm samples; no path planning, no
sent-path audit), not robot feedback and not physical acceptance. ``--screenshot PREFIX --shots BLOCK:ROW:ORIENT:POSE``
writes the rendered views and exits.
"""
import argparse
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PHASE0 = ROOT / 'docs/evidence/20261209_loading/phase0'
FULL_FACE = ROOT / 'docs/evidence/20261209_loading/phase0_full_face_20261211'
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(PHASE0 / 'scripts'))

import lib  # noqa: E402  (phase-0 helpers: the in-memory lift range, the config, carton geometry)
import p0_native as P  # noqa: E402  (constants and carton_pose only; nothing runs on import)

CARTON = np.asarray(lib.CARTON, float)
H = float(CARTON[2])
BLOCKS = [('PICK', 'PICK', '取箱位 · 纵带 BEZ01 水平 · 9 个停位'),
          ('OW_Y', 'BEYOND_LIFT_TOP_ONE_WALL_long_edge_along_Y', '垛区 · 升降顶板外只一面墙 · 箱长边沿 Y（3 列 × 5 层）'),
          ('OW_X', 'BEYOND_LIFT_TOP_ONE_WALL_long_edge_along_X', '垛区 · 升降顶板外只一面墙 · 箱长边沿 X（4 列 × 5 层）'),
          ('BL_Y', 'BEYOND_LIFT_TOP_long_edge_along_Y', '垛区 · 升降顶板外三面墙（远→近）· 箱长边沿 Y'),
          ('BL_X', 'BEYOND_LIFT_TOP_long_edge_along_X', '垛区 · 升降顶板外三面墙（远→近）· 箱长边沿 X'),
          ('OS_Y', 'ORIGINAL_STACK_long_edge_along_Y', '垛区 · 原卸箱箱堆位置（两面墙）· 箱长边沿 Y'),
          ('OS_X', 'ORIGINAL_STACK_long_edge_along_X', '垛区 · 原卸箱箱堆位置（两面墙）· 箱长边沿 X'),
          ('REACH', 'REACH', '可达范围 · 空吸具朝下（逆解 + 姿态门 + 碰撞）'),
          ('FF_SCAN', 'FF_SCAN', '12-11 一整面 · 扫描：每层箱中心沿 Y 每 2 cm（去横带、箱长边沿 X）'),
          ('FF_SCAN_B', 'FF_SCAN_back', '12-11 一整面 · 扫描 · 直上撤不出的点改沿 +X 原路退出重查（诊断）'),
          ('FF_REFINE', 'FF_REFINE', '12-11 一整面 · 加密点：每层最宽一段两端按 2.5 mm 二分'),
          ('FF_WALL_G', 'FF_WALL_gated', '12-11 一整面 · 程序顺序逐槽位（套姿态门）'),
          ('FF_WALL_U', 'FF_WALL_ungated', '12-11 一整面 · 程序顺序逐槽位（不套姿态门）'),
          ('FF_WALL_UB', 'FF_WALL_ungated_back', '12-11 一整面 · 不套门 · 直上撤不出时改沿 +X 原路退出（诊断）'),
          ('FF_WALL_U9', 'FF_WALL_ungated_gap9mm', '12-11 一整面 · 不套门 · 列间隙 9 mm（诊断）'),
          ('FF_WALL_UB9', 'FF_WALL_ungated_back_gap9mm', '12-11 一整面 · 不套门 · 沿 +X 退出 + 列间隙 9 mm（诊断）'),
          ('FF_WALL_O', 'FF_WALL_others', '12-11 一整面 · 各变体的较小方案（1×4、3×1、2×2、2×3）逐槽位')]
FF_BLOCKS = ('FF_SCAN', 'FF_SCAN_back', 'FF_REFINE', 'FF_WALL_gated', 'FF_WALL_ungated', 'FF_WALL_ungated_back',
             'FF_WALL_ungated_gap9mm', 'FF_WALL_ungated_back_gap9mm', 'FF_WALL_others')
FF_SCANS = ('FF_SCAN', 'FF_SCAN_back', 'FF_REFINE')
FF_VARIANT_TEXT = dict(gated='套门', ungated='不套门', ungated_back='不套门 + 沿 +X 退出', ungated_gap9mm='不套门 · 列间隙 9 mm',
                       ungated_back_gap9mm='不套门 + 沿 +X 退出 · 列间隙 9 mm')


def ff_run_name(block):
    """wall.json run of an FF wall block ('gated', 'ungated', 'ungated_back') and its gate mode."""
    name = block[len('FF_WALL_'):]
    return name, ('gated' if name.startswith('gated') else 'ungated')
ORIENTS = dict(PICK=[('A', '吸具 x 沿 base +X'), ('B', '吸具 x 沿 base −X（转 180°）')],
               SLOT=[('A', 'A：吸具 x 沿箱长边'), ('B', 'B：吸具转 180°')],
               REACH=[('ANY', '四个朝向任一'), ('X0', '吸具 x 沿 +X'), ('X180', '沿 −X'), ('Y90', '沿 +Y'), ('Y270', '沿 −Y')],
               FF=[('A', 'A 套姿态门'), ('B', 'B 套姿态门'), ('uA', 'A 不套门'), ('uB', 'B 不套门')])
POSES = dict(PICK=[('W', '等待位 W（箱顶上方 10 cm）'), ('precontact', '预接触（6 cm）'), ('contact', '接触'), ('lift', '上提 5 cm（携箱）'),
                   ('tight', '后箱只隔 2 mm 时的接触位（停位 1）')],
             SLOT=[('release', '放下位（箱底高 5 mm）'), ('vertical', '竖放起点 P0（从上方直下）'), ('push', '推放（从 +X 侧推进）'),
                   ('withdraw', '放完撤离（上提 5 cm）')],
             REACH=[])
POSES['FF'] = POSES['SLOT']
COL = dict(placed='#b98a52', belt='#ffd166', queue='#c9a227', zone='#5ad1ff', ok='#3ddc84', nogate='#4cc9f0', blocked='#ff9f1c',
           unreach='#8d99ae', tool='#e63946', hit='#ff2d2d', released='#7bd88f')
GATES = dict(upper_arm='大臂离竖直 > 45°', arm_facing='够到机械臂背面', wrist_cluster='腕部簇')
# MuJoCo free camera: it sits at lookat - distance * (cos el cos az, cos el sin az, sin el); azimuth 35 = from the
# -X / -Y side (outside the stack area, looking at the robot over the slots).
CAMERAS = dict(PICK=dict(lookat=(-.05, -.25, .10), distance=1.45, azimuth=40., elevation=-30.),
               SLOT=dict(lookat=(-.45, -.08, .02), distance=1.85, azimuth=35., elevation=-28.),
               REACH=dict(lookat=(-.45, -.12, .12), distance=2.0, azimuth=35., elevation=-38.),
               FF=dict(lookat=(-.50, -.10, .04), distance=1.85, azimuth=35., elevation=-26.))
ROLE_TEXT = dict(LIFT_TOP='升降顶板上', BELT_INCLINED='纵带', LIFT='升降机构')


def rgba(colour, alpha=1.):
    return [int(colour[i:i + 2], 16) / 255. for i in (1, 3, 5)] + [float(alpha)]


def box_obj(id_, pose, size, colour, alpha, label):
    return dict(id=id_, pose=np.asarray(pose, float), size=np.asarray(size, float), rgba=rgba(colour, alpha), label=label)


def aabb_obj(id_, lo, hi, colour, alpha, label):
    T = np.eye(4); T[:3, 3] = (np.asarray(lo) + np.asarray(hi)) / 2
    return box_obj(id_, T, np.asarray(hi) - np.asarray(lo), colour, alpha, label)


class Data:
    """phase-0 results (read only) and the text of every pose."""

    def __init__(self, phase0, names):
        self.native = json.loads((phase0 / 'native.json').read_text(encoding='utf-8'))
        self.static = json.loads((phase0 / 'static.json').read_text(encoding='utf-8'))
        self.names = names
        b = self.static['belt']
        self.belt_top, self.belt_x, self.belt_y = b['surface_z_m'], b['x_range_m'], b['y_range_m']
        ff = lambda n: json.loads((FULL_FACE / n).read_text(encoding='utf-8')) if (FULL_FACE / n).exists() else None
        self.ff_static, self.ff_scan, self.ff_wall = ff('static.json'), ff('scan.json'), ff('wall.json')
        self.ff_back, self.ff_refine, self.ff_refine_back = ff('back.json'), ff('refine.json'), ff('refine_back.json')
        self.ff_scan_back = self.ff_merged_scan()
        self.ff_refine_rows = sorted([dict(r, _source=src) for src, d in (('scan', self.ff_refine), ('back', self.ff_refine_back)) if d
                                      for r in d['rows']], key=lambda r: (r['_source'] == 'back', r['mode'] != 'gated', r['layer'], r['y_m']))
        runs = (self.ff_wall or {}).get('runs') or {}
        self.ff_other_rows = [dict(r, _run=n, _i=i) for n, run in runs.items() if not run.get('largest') for i, r in enumerate(run['rows'])]

    # -- labels --------------------------------------------------------------------------------------------------
    def part(self, name):
        n = str(name)
        if n.startswith('site_layout_'):
            name, role = self.names.get(n, ('', ''))
            name = name.lstrip('_')
            name = name if len(name) <= 26 else name[:25] + '…'
            return f"STEP {n.replace('site_layout_layout_', '')} {name}" + (f'（{ROLE_TEXT[role]}）' if role in ROLE_TEXT else '')
        if n == 'loading_upstream_queue': return '上游排队的箱'
        if n == 'belt_carton': return '停位上的箱'
        if n.startswith('carried_'): return '携带的箱'
        if n.startswith('placed_'): return f"已码的箱 #{int(n.rsplit('_', 1)[1]) + 1}"
        if n.endswith('_lip'): return f'吸盘唇 {n}'
        if n.endswith('_rigid'): return f'吸盘硬芯 {n}'
        if n.startswith('part_'): return f'吸具 {n}'
        if n.startswith('link_'): return f'机械臂 {n}'
        return n

    def status(self, r):
        if not r: return '没有算（前一位姿不行）'
        s = r.get('status')
        if s == 'OK': return '可行' + ('（不套姿态门）' if r.get('gate_removed') == 'GATES_NOT_APPLIED' else '')
        if s == 'NO_IK': return '无逆解（够不到）'
        if s == 'POSTURE_GATED_OUT':
            gone = '、'.join(f'{GATES.get(k, k)} {v}' for k, v in (r.get('gate_removed') or {}).items() if v)
            return f"有 {r.get('ik')} 个逆解，全被姿态门去掉（{gone}）"
        if s == 'COLLISION':
            f = r['failures'][0]
            d = f.get('distance_m')
            return f"碰撞：{' ↔ '.join(self.part(p) for p in f.get('pair') or ())}" + (f'（距离 {1000 * d:.1f} mm）' if d is not None else '')
        if s == 'BRANCH_JUMP':
            return f"关节解跳变 {r.get('jump_mod_360_deg')}°（同一直线上换了解）"
        if s == 'NOT_TRIED': return '没有算（前一位姿不行）'
        return str(s)

    @staticmethod
    def q_of(r):
        """(q_deg, colliding pair, kind) of a result: its solution, its first failing solution or the gated-out one."""
        if not r: return None, None, None
        if r.get('q_deg'): return r['q_deg'], None, 'OK'
        if r.get('failures'): return r['failures'][0].get('q_deg'), r['failures'][0].get('pair'), 'COLLISION'
        if r.get('ungated_q_deg'): return r['ungated_q_deg'], None, 'GATED'
        if r.get('q_after_deg'): return r['q_after_deg'], None, 'JUMP'
        return None, None, r.get('status')

    @staticmethod
    def verdict(row):
        """(text, colour) of one slot."""
        how = lambda v, p: '、'.join(x for x, ok in (('竖放', v), ('推放', p)) if ok)
        if row['placeable']:
            return f"可放（{how(row['vertical_ok'], row['push_ok'])}）", COL['ok']
        w = row.get('without_posture_gates') or {}
        if w.get('vertical_ok') or w.get('push_ok'):
            return f"套姿态门不行，不套可放（{how(w.get('vertical_ok'), w.get('push_ok'))}）", COL['nogate']
        st = {o.get('release', {}).get('status') for o in row['options']}
        reason = row['reason']
        if reason == 'SLOT_UNREACHABLE':
            text = '够不到：无逆解' if st == {'NO_IK'} else '够不到：放下位只有被姿态门去掉的解或碰撞'
            return text, COL['unreach']
        if reason == 'TOOL_OVERHANG_BLOCKED': return '吸具外伸被挡（TOOL_OVERHANG_BLOCKED）', COL['tool']
        text = {'NO_HEADROOM': '竖放不行（NO_HEADROOM）', 'PUSH_BLOCKED': '推放不行（PUSH_BLOCKED）',
                'NO_HEADROOM_AND_PUSH_BLOCKED': '竖放、推放都不行'}.get(reason, str(reason))
        return text, COL['blocked']

    # -- selectors -----------------------------------------------------------------------------------------------
    def rows(self, block):
        if block == 'PICK':
            out = []
            for k, r in enumerate(self.native['pick']['rows']):
                ok = all(o['W']['status'] == 'OK' and (o.get('contact') or {}).get('status') == 'OK' and (o.get('lift') or {}).get('status') == 'OK'
                         for o in r['options'])
                out.append(f"停位 {k + 1} · 箱前沿 x {r['x_lead_m']:+.3f} m · 箱顶中心离 J1 {r['r_from_j1_m']:.2f} m · "
                           + ('两种朝向 W/预接触/接触/上提 都可行' if ok else '有不可行的位姿'))
            return out
        if block == 'REACH':
            return [f'TCP 高 z = {z:+.2f} m（吸盘面）' for z in self.native['reach']['steps']['z_m']]
        if block in FF_BLOCKS:
            return [self.ff_label(block, r, i) for i, r in enumerate(self.ff_rows(block))]
        blk = self.native['slots'][block]
        many = len({r['wall_from_near'] for r in blk['rows']}) > 1
        return [f"#{r['index'] + 1} · " + (f"第 {r['wall_from_near'] + 1} 面墙（从近数）· " if many else '')
                + f"第 {r['layer'] + 1} 层 第 {r['column'] + 1} 列（从 +Y 数）· {self.verdict(r)[0]}" for r in blk['rows']]

    # -- scenes ---------------------------------------------------------------------------------------------------
    def queue(self, x_lead, gap):
        lo = [x_lead + CARTON[0] + gap, self.belt_y[0], self.belt_top + 1e-4]
        hi = [self.belt_x[1], self.belt_y[1], self.belt_top + H]
        return aabb_obj('loading_upstream_queue', lo, hi, COL['queue'], .35,
                        f'上游排队的箱（从停位箱后 {1000 * gap:.0f} mm 起，满带一箱高）')

    def compose(self, block, k, orient, pose, show_later=True):
        if block in FF_BLOCKS: return self.ff(block, k, orient, pose, show_later)
        if block == 'PICK': return self.pick(k, orient, pose)
        if block == 'REACH': return self.reach(k, orient)
        return self.slot(block, k, orient, pose, show_later)

    def pick(self, k, orient, pose):
        pick = self.native['pick']; row = pick['rows'][k]
        opt = row['options'][0 if orient == 'A' else 1]
        x_lead = row['x_lead_m']; centre = np.asarray(row['carton_centre_m'], float)
        tight = pose == 'tight'
        z = P.ZONE_MARGIN_M
        objs = [aabb_obj('pick_zone', [x_lead - z, self.belt_y[0] - z, self.belt_top], [x_lead + CARTON[0] + z, self.belt_y[1] + z, pick['zone_top_z_m']],
                         COL['zone'], .10, '取箱区（停位箱扫过的体积 + 3 cm）'),
                self.queue(x_lead, .002 if tight else P.QUEUE_GAP_M)]
        carried = None; extra = []
        if pose == 'lift':
            carried = P.carton_pose(centre + [0, 0, P.LIFT_M], (1, 0, 0))
        else:
            objs.append(box_obj('belt_carton', P.carton_pose(centre, (1, 0, 0)), CARTON, COL['belt'], .92, '停位上的箱 175×133×113 mm'))
        if tight:
            r = row.get('contact_with_queue_2mm_behind') if k == 0 else None
            if r is None:
                return dict(objects=objs, q=None, carried=None, extra=extra, hl=[],
                            lines=['● 后箱只隔 2 mm 的接触检查只在停位 1 算过（报告 1 节）'])
        else:
            r = opt.get(pose)
        q, pair, kind = self.q_of(r)
        zone = (opt.get('in_pick_zone') or {}).get(pose)
        lines = [f"● 取箱位 · 停位 {k + 1}（箱前沿 x {x_lead:+.3f} m，离纵带 −X 端 5 mm 起每 5 cm 一个）· "
                 f"{'A 吸具 x 沿 +X' if orient == 'A' else 'B 吸具 x 沿 −X'}",
                 f"{dict(POSES['PICK'])[pose]}：{self.status(r)}"
                 + ('' if r is None or tight else f" · 逆解 {r.get('ik')} 个，过姿态门 {r.get('gated')} 个"),
                 '各位姿：' + ' · '.join(f"{n} {'✓' if (opt.get(p) or {}).get('status') == 'OK' else '✗'}"
                                         for p, n in (('W', 'W'), ('precontact', '预接触'), ('contact', '接触'), ('lift', '上提')))
                 + (f" · 同一解内关节最大变化 {opt.get('same_branch_max_joint_jump_deg')}°" if opt.get('same_branch_max_joint_jump_deg') is not None else '')]
        if zone is not None:
            lines.append('伸进取箱区的部分：' + ('、'.join(zone) if zone else '无'))
        objs = [dict(o, rgba=rgba(COL['hit'], .95)) if o['id'] in (pair or ()) else o for o in objs]
        if tight:
            lines.append('来箱首尾贴着排时，吸盘唇沿 175 边超出箱边 0.6 mm，后箱 2 mm 内就碰（报告 1 节）；排队间隙要 ≥ 约 2.1 mm')
        return dict(objects=objs, q=q, carried=carried, extra=extra, hl=list(pair or ()), lines=lines,
                    focus=centre)

    def slot(self, block, k, orient, pose, show_later):
        blk = self.native['slots'][block]; rows = blk['rows']; row = rows[k]
        axis = (0, 1, 0) if blk['long_edge_along'] == 'Y' else (1, 0, 0)
        centre = np.asarray(row['centre_m'], float)
        x0 = self.belt_x[0] + P.STOP_MARGIN_M
        objs = [box_obj('belt_carton', P.carton_pose([x0 + CARTON[0] / 2, sum(self.belt_y) / 2, self.belt_top + H / 2], (1, 0, 0)),
                        CARTON, COL['belt'], .92, '停位 1 上的箱'),
                self.queue(x0, P.QUEUE_GAP_M)]
        for j, r in enumerate(rows):
            text, colour = self.verdict(r)
            T = P.carton_pose(r['centre_m'], axis)
            if j < k:
                objs.append(box_obj(f'placed_{block}_{j}', T, CARTON, COL['placed'], .97, f'已码的箱 #{j + 1}（查 #{k + 1} 时当作障碍）· {text}'))
            elif j == k:
                if pose == 'withdraw':
                    objs.append(box_obj(f'carried_{block}_{k}', T, CARTON, COL['released'], .95, f'刚放下的箱 #{k + 1}（落到槽位）'))
                else:
                    objs.append(box_obj(f'slot_{j}', T, CARTON * .998, colour, .30, f'本槽位 #{k + 1} · {text}'))
            elif show_later:
                objs.append(box_obj(f'slot_{j}', T, CARTON * .99, colour, .16, f'后面的槽位 #{j + 1} · {text}'))
        opt = row['options'][0 if orient == 'A' else 1]
        gated = opt.get('posture_gates_applied')
        release = centre + [0, 0, P.RELEASE_GAP_M]
        top_final = centre[2] + H / 2
        tcp = lambda c: np.asarray(c, float) + [0, 0, H / 2]
        rel = opt.get('release') if opt.get('release', {}).get('status') == 'OK' else (opt.get('release_without_posture_gates') or opt.get('release'))
        extra = []; carried = None; fail_point = None
        if pose == 'release':
            r = rel; carried = P.carton_pose(release, axis)
        elif pose == 'withdraw':
            r = opt.get('withdraw_up')
        else:
            r_line = opt.get(pose)
            if pose == 'vertical':
                p0 = release.copy(); p0[2] = top_final + P.ABOVE_SLOT_M + H / 2
                path = [release, p0]
            else:
                lifted = release + [0, 0, P.PUSH_LIFT_M]
                p0 = lifted + [row_depth(blk) + P.PUSH_EXTRA_M, 0, 0]
                path = [release, lifted, p0]
            for a, b in zip(path[:-1], path[1:]):
                extra.append(('line', tcp(a), tcp(b), .004, rgba('#ffbf69', 1.)))
            extra.append(('sphere', tcp(path[-1]), .01, rgba('#ffbf69', 1.)))
            if r_line is None:
                r = None
            elif r_line.get('ok'):
                r = dict(status='OK', q_deg=r_line.get('end_q_deg')); carried = P.carton_pose(path[-1], axis)
            else:
                r = r_line.get('result'); fail_point = np.asarray(r_line['point_m'], float)
                carried = P.carton_pose(fail_point, axis)
                extra.append(('sphere', tcp(fail_point), .014, rgba(COL['hit'], 1.)))
        q, pair, kind = self.q_of(r)
        hl = list(pair or ())
        if carried is not None and any(str(p).startswith('carried_') for p in hl):
            extra.append(('box', carried, CARTON / 2 + .0015, rgba(COL['hit'], .9))); carried = None
        objs = [dict(o, rgba=rgba(COL['hit'], .95)) if o['id'] in hl else o for o in objs]
        text, _ = self.verdict(row)
        many = len({x['wall_from_near'] for x in rows}) > 1
        title = dict((b[1], b[2]) for b in BLOCKS)[block]
        lines = [f"● {title}",
                 f"槽位 #{k + 1} · " + (f"第 {row['wall_from_near'] + 1} 面墙（从近数）· " if many else '')
                 + f"第 {row['layer'] + 1} 层 第 {row['column'] + 1} 列 · 箱中心 ({centre[0]:+.3f}, {centre[1]:+.3f}, {centre[2]:+.3f}) · 箱顶离 J1 {row['r_top_centre_m']:.2f} m",
                 f"结论：{text}" + (f"（按 +Y 起逐列码，程序停在这里）" if not row['placeable'] and all(x['placeable'] for x in rows[:k]) else ''),
                 f"{orient} · 放下位：{self.status(opt.get('release'))}"
                 + (f" · 不套姿态门：{self.status(opt.get('release_without_posture_gates'))}" if 'release_without_posture_gates' in opt else '')]
        if gated is not None:
            v, pu = opt.get('vertical') or {}, opt.get('push') or {}
            lines.append(line_text('竖放', v, self) + ' · ' + line_text('推放', pu, self))
            lines.append(f"撤离：{self.status(opt.get('withdraw_up'))}"
                         + (f" · 携箱离布局 {1000 * opt['payload_layout']['min_lower_bound_m']:.1f} mm（首选 20、最低 10）{opt['payload_layout']['status']}"
                            if (opt.get('payload_layout') or {}).get('min_lower_bound_m') is not None else '')
                         + ('' if gated else ' · 以上都是不套姿态门算的'))
        lines.append(f"当前显示：{dict(POSES['SLOT'])[pose]} · {self.status(r) if pose != 'release' or r is not rel else self.status(rel)}"
                     + (' · 机械臂画的是碰撞的那个解' if kind == 'COLLISION' else ' · 机械臂画的是被姿态门去掉的解' if kind == 'GATED'
                        else ' · 没有解，机械臂不画在这里' if q is None else ''))
        return dict(objects=objs, q=q, carried=carried, extra=extra, hl=hl, lines=lines, focus=centre)

    # -- 12-11 one full face -----------------------------------------------------------------------------------
    def ff_merged_scan(self):
        """scan rows with the back-withdraw re-checks (back.json) replacing their mode (as p0f.merged_scan, full records)."""
        if not self.ff_scan or not self.ff_back: return []
        rows = [dict(r, modes=dict(r['modes'])) for r in self.ff_scan['rows']]
        idx = {(r['layer'], round(r['y_m'], 3)): r for r in rows}
        for b in self.ff_back['rows']:
            r = idx[(b['layer'], round(b['y_m'], 3))]
            r['modes'][b['mode']] = dict(b['modes'][b['mode']], via='BACK_SCAN')
            r.setdefault('_back', []).append(b['mode'])
        return rows

    def ff_rows(self, block):
        if block == 'FF_SCAN':
            return (self.ff_scan or {}).get('rows', [])
        if block == 'FF_SCAN_back': return self.ff_scan_back
        if block == 'FF_REFINE': return self.ff_refine_rows
        if block == 'FF_WALL_others': return self.ff_other_rows
        return (((self.ff_wall or {}).get('runs') or {}).get(ff_run_name(block)[0]) or {}).get('rows', [])

    def ff_block_mode(self, block, row):
        """the gate mode a row of the block is judged in (None = scan: gated first, then ungated)."""
        if block in ('FF_SCAN', 'FF_SCAN_back'): return None
        if block == 'FF_REFINE': return row['mode']
        if block == 'FF_WALL_others': return self.ff_wall['runs'][row['_run']]['mode']
        return ff_run_name(block)[1]

    def ff_run_text(self, name):
        run = self.ff_wall['runs'][name]; c = run['choice']
        variant = name if run.get('largest') else name.rsplit('_', 1)[0]
        return f"{FF_VARIANT_TEXT.get(variant, variant)} · {c['layers']} 层 × {c['columns']} 列 = {c['cartons']} 箱"

    def ff_edges(self, block, row):
        """refined (2.5 mm) edges in force for the block: refine.json, the back variant with refine_back.json over it."""
        e = dict((self.ff_refine or {}).get('edges') or {})
        if block == 'FF_SCAN_back' or (block == 'FF_REFINE' and row.get('_source') == 'back'):
            e.update((self.ff_refine_back or {}).get('edges') or {})
        return e

    def ff_edge_text(self, block, row):
        L = row['layer'] + 1; parts = []
        for mode in ('gated', 'ungated'):
            e = self.ff_edges(block, row).get(f'{mode}_L{L}')
            if not e: continue
            lo, hi = e['minus_y'], e['plus_y']
            parts.append(f"{FF_VARIANT_TEXT[mode]} y {lo['last_placeable_y_m']:+.4f}…{hi['last_placeable_y_m']:+.4f}"
                         f"（再往外 {lo['first_not_placeable_y_m']:+.4f} / {hi['first_not_placeable_y_m']:+.4f} 不行）")
        return (f"第 {L} 层 2.5 mm 加密后的可放段：" + ' · '.join(parts)) if parts else f"第 {L} 层没有加密（这一层没有可放的一段）"

    def ff_edge_bars(self, block, row):
        """a vertical bar on the wall's near face midway between the last placeable and the first failing y."""
        L = row['layer'] + 1; out = []
        x = self.ff_static['wall']['near_face_x_m'] + .006
        z0, z1 = row['centre_m'][2] - H / 2, row['centre_m'][2] + H / 2 + .04
        for mode, colour, dx in (('gated', COL['ok'], 0.), ('ungated', COL['nogate'], .008)):
            e = self.ff_edges(block, row).get(f'{mode}_L{L}')
            if not e: continue
            for side in ('minus_y', 'plus_y'):
                y = (e[side]['last_placeable_y_m'] + e[side]['first_not_placeable_y_m']) / 2
                out.append(('line', np.array([x + dx, y, z0]), np.array([x + dx, y, z1]), .003, rgba(colour, 1.)))
        return out

    @staticmethod
    def ff_mode(row, mode):
        m = row['modes'].get(mode) or {}
        if m.get('same_as'):
            return dict(row['modes'][m['same_as']], same_as=m['same_as'])
        return m

    def ff_verdict(self, row, mode=None):
        """(text, colour) of a 12-11 scan point / wall slot; mode None = gated first, then ungated."""
        def how(m):
            ways = sorted({dict(VERTICAL='竖放', PUSH='推放').get(o.get('method'), '')
                           + ('、沿 +X 原路退出' if o.get('withdraw') == 'BACK_ALONG_PLUS_X' else '')
                           for o in m.get('options', []) if o.get('placeable')})
            return '；'.join(w for w in ways if w)
        modes = [mode] if mode else ['gated', 'ungated']
        for md in modes:
            m = self.ff_mode(row, md)
            if m.get('placeable'):
                if md == 'gated' or mode:
                    return f"可放（{how(m)}）", COL['ok'] if md == 'gated' else COL['nogate']
                return f"套姿态门不行，不套可放（{how(m)}）", COL['nogate']
        m = self.ff_mode(row, modes[-1])
        rel = [o for o in m.get('options', []) if o.get('release', {}).get('status') == 'OK']
        if not rel:
            st = {o.get('release', {}).get('status') for o in m.get('options', [])}
            return ('够不到：无逆解' if st == {'NO_IK'} else '够不到：放下位被姿态门去掉或碰撞'), COL['unreach']
        if not any((o.get('vertical') or {}).get('ok') or (o.get('push') or {}).get('ok') for o in rel):
            return '放下位行，竖放、推放都不行', COL['blocked']
        return '放得下，但放完上提撤不出来', COL['blocked']

    def ff_label(self, block, r, i):
        if block in ('FF_SCAN', 'FF_SCAN_back'):
            back = r.get('_back')
            return (f"第 {r['layer'] + 1} 层 · 箱中心 y {r['y_m']:+.2f} · 套门：{self.ff_verdict(r, 'gated')[0]}"
                    f" · 不套门：{self.ff_verdict(r, 'ungated')[0]}"
                    + (f"（{'、'.join(FF_VARIANT_TEXT[m] for m in sorted(back, key=lambda m: m != 'gated'))} 按沿 +X 退出重查）" if back else ''))
        if block == 'FF_REFINE':
            return (f"{FF_VARIANT_TEXT[r['mode']]}{' · 沿 +X 退出' if r['_source'] == 'back' else ''} · 第 {r['layer'] + 1} 层"
                    f" · y {r['y_m']:+.4f} · {self.ff_verdict(r, r['mode'])[0]}")
        mode = self.ff_block_mode(block, r)
        head = f"[{self.ff_run_text(r['_run'])}] #{r['_i'] + 1}" if block == 'FF_WALL_others' else f"#{i + 1}"
        return f"{head} · 第 {r['layer'] + 1} 层 第 {r['column']} 列（从 +Y 数）· y {r['y_m']:+.4f} · {self.ff_verdict(r, mode)[0]}"

    def ff_runs(self):
        """Per mode the y run placeable on every layer up to k (scan) and the chosen face."""
        out = []
        for mode, name in (('gated', '套门'), ('ungated', '不套门'), ('ungated_back', '不套门 + 沿 +X 退出'),
                           ('ungated_gap9mm', '不套门 · 列间隙 9 mm'), ('ungated_back_gap9mm', '不套门 + 沿 +X 退出 · 列间隙 9 mm')):
            opts = ((self.ff_wall or {}).get('options') or {}).get(mode)
            if mode in ((self.ff_wall or {}).get('options') or {}) and not opts:
                out.append(f"{name}：第 1 层没有能放的位置，一整面码不起来"); continue
            if not opts: continue
            best = max(opts, key=lambda o: (o['cartons'], o['layers']))
            out.append(f"{name}：" + ' · '.join(f"{o['layers']} 层 y {o['y_run_m'][0]:+.4f}…{o['y_run_m'][1]:+.4f} → {o['columns']} 列"
                                               for o in opts)
                       + f" ⇒ 最多 {best['layers']} 层 × {best['columns']} 列 = {best['cartons']} 箱")
        return out

    def ff(self, block, k, orient, pose, show_later):
        rows = self.ff_rows(block); row = rows[k]
        axis = (1, 0, 0)
        centre = np.asarray(row['centre_m'], float)
        wall = self.ff_static['wall']
        x0 = self.belt_x[0] + P.STOP_MARGIN_M
        objs = [box_obj('belt_carton', P.carton_pose([x0 + CARTON[0] / 2, sum(self.belt_y) / 2, self.belt_top + H / 2], (1, 0, 0)),
                        CARTON, COL['belt'], .92, '停位 1 上的箱'),
                self.queue(x0, P.QUEUE_GAP_M)]
        extra = []
        mode_of_block = self.ff_block_mode(block, row)
        if block in FF_SCANS:
            for j in range(row['layer']):
                c = centre.copy(); c[2] = centre[2] - H * (row['layer'] - j)
                objs.append(box_obj(f"placed_{row['key']}_below{j}", P.carton_pose(c, axis), CARTON, COL['placed'], .97,
                                    f'下面第 {j + 1} 层的箱（查这一点时当作已码）'))
            text, colour = self.ff_verdict(row, mode_of_block)
            objs.append(box_obj('slot_now', P.carton_pose(centre, axis), CARTON * .998, colour, .30,
                                f"本{'加密' if block == 'FF_REFINE' else '扫描'}点 · {text}"))
            if block == 'FF_REFINE':    # the scan points of this layer (small) and the bisection points of this end series (large)
                scan = self.ff_scan_back if row['_source'] == 'back' else self.ff_scan['rows']
                for r in scan:
                    if r['layer'] == row['layer']:
                        extra.append(('sphere', np.asarray(r['centre_m'], float) + [0, 0, H / 2], .005,
                                      rgba(self.ff_verdict(r, mode_of_block)[1], 1.)))
                for r in rows:
                    if (r['layer'], r['mode'], r['_source']) == (row['layer'], row['mode'], row['_source']):
                        extra.append(('sphere', np.asarray(r['centre_m'], float) + [0, 0, H / 2], .004 if r is not row else .007,
                                      rgba(self.ff_verdict(r, mode_of_block)[1], 1.)))
            else:
                for r in rows:          # every scan point: a sphere at the carton top centre (the TCP), coloured by its verdict
                    rad = .011 if r['layer'] == row['layer'] else .006
                    extra.append(('sphere', np.asarray(r['centre_m'], float) + [0, 0, H / 2], rad, rgba(self.ff_verdict(r)[1], 1.)))
            extra += self.ff_edge_bars(block, row)
        else:
            if block == 'FF_WALL_others':
                rows = [r for r in rows if r['_run'] == row['_run']]; k = row['_i']
            for j, r in enumerate(rows):
                text, colour = self.ff_verdict(r, mode_of_block)
                T = P.carton_pose(r['centre_m'], axis)
                if j < k:
                    objs.append(box_obj(f"placed_{r['key']}", T, CARTON, COL['placed'], .97, f'已码的箱 #{j + 1}（查 #{k + 1} 时当作障碍）· {text}'))
                elif j == k:
                    objs.append(box_obj('slot_now', T, CARTON * .998, colour, .30, f'本槽位 #{k + 1} · {text}'))
                elif show_later:
                    objs.append(box_obj(f'slot_{j}', T, CARTON * .99, colour, .16, f'后面的槽位 #{j + 1} · {text}'))
        # wall line and the lift edge it keeps clear of
        extra.append(('line', np.array([wall['near_face_x_m'], -.50, wall['floor_z_m']]), np.array([wall['near_face_x_m'], .21, wall['floor_z_m']]),
                      .003, rgba('#5ad1ff', 1.)))
        mode = 'gated' if orient in ('A', 'B') else 'ungated'
        if block == 'FF_REFINE': mode = row['mode']        # a bisection point was checked in one gate mode only
        letter = orient[-1]
        orient_text = dict(ORIENTS['FF'])[('' if mode == 'gated' else 'u') + letter]
        m = self.ff_mode(row, mode) if mode in row['modes'] else {}
        opt = next((o for o in m.get('options', []) if o.get('orientation') == letter), None)
        release = centre + [0, 0, P.RELEASE_GAP_M]
        top_final = centre[2] + H / 2
        tcp = lambda c: np.asarray(c, float) + [0, 0, H / 2]
        carried = None; r = None
        if opt is not None:
            if pose == 'release':
                r = opt.get('release'); carried = P.carton_pose(release, axis)
            elif pose == 'withdraw':
                r = opt.get('withdraw_up')
                wb = opt.get('withdraw_back')
                if wb is not None and (r or {}).get('status') != 'OK':      # back along +X (diagnostic)
                    lifted = release + [0, 0, P.PUSH_LIFT_M]; p_end = lifted + [CARTON[0] + P.PUSH_EXTRA_M, 0, 0]
                    for a, b in ((release, lifted), (lifted, p_end)):
                        extra.append(('line', tcp(a), tcp(b), .004, rgba('#ffbf69', 1.)))
                    if wb.get('ok'):
                        r = dict(status='OK', q_deg=wb.get('end_q_deg'))
                    else:
                        r = wb.get('result')
                        if wb.get('point_m') is not None:
                            extra.append(('sphere', tcp(np.asarray(wb['point_m'], float)), .014, rgba(COL['hit'], 1.)))
            else:
                r_line = opt.get(pose) or {}
                if pose == 'vertical':
                    p0 = release.copy(); p0[2] = top_final + P.ABOVE_SLOT_M + H / 2; path = [release, p0]
                else:
                    lifted = release + [0, 0, P.PUSH_LIFT_M]; p0 = lifted + [CARTON[0] + P.PUSH_EXTRA_M, 0, 0]; path = [release, lifted, p0]
                for a, b in zip(path[:-1], path[1:]):
                    extra.append(('line', tcp(a), tcp(b), .004, rgba('#ffbf69', 1.)))
                extra.append(('sphere', tcp(path[-1]), .01, rgba('#ffbf69', 1.)))
                if r_line.get('ok'):
                    r = dict(status='OK', q_deg=r_line.get('end_q_deg')); carried = P.carton_pose(path[-1], axis)
                elif r_line.get('ok') is False:
                    r = r_line.get('result')
                    if r_line.get('point_m') is not None:
                        fp = np.asarray(r_line['point_m'], float); carried = P.carton_pose(fp, axis)
                        extra.append(('sphere', tcp(fp), .014, rgba(COL['hit'], 1.)))
        q, pair, kind = self.q_of(r)
        hl = list(pair or ())
        if carried is not None and any(str(p).startswith('carried_') for p in hl):
            extra.append(('box', carried, CARTON / 2 + .0015, rgba(COL['hit'], .9))); carried = None
        objs = [dict(o, rgba=rgba(COL['hit'], .95)) if o['id'] in hl else o for o in objs]
        title = dict((b[1], b[2]) for b in BLOCKS)[block]
        text, _ = self.ff_verdict(row, mode_of_block)
        lines = [f"● {title} · 墙前面 x {wall['near_face_x_m']:+.4f}（升降最近处 {wall['lift_edge_x_m']:+.4f} 再留 {1000 * wall['gap_m']:.0f} mm）· 地面 z {wall['floor_z_m']:+.2f}（假设）",
                 (f"第 {row['layer'] + 1} 层 · " + (f"第 {row['column']} 列 · " if 'column' in row else '')
                  + f"箱中心 ({centre[0]:+.3f}, {centre[1]:+.3f}, {centre[2]:+.3f}) · 箱顶离 J1 {row['r_top_centre_m']:.3f} m · 结论：{text}"
                  + ('' if block not in ('FF_SCAN', 'FF_SCAN_back') else f" · 不套门：{self.ff_verdict(row, 'ungated')[0]}"))]
        if block == 'FF_WALL_others':
            c = self.ff_wall['runs'][row['_run']]['choice']
            lines.append(f"方案：{self.ff_run_text(row['_run'])} · 可放段 y {c['y_run_m'][0]:+.4f}…{c['y_run_m'][1]:+.4f} · 列中心 y "
                         + ' / '.join(f'{y:+.4f}' for y in c['column_centres_y_m']) + ' · 不是这个变体最大的一面')
        if block in FF_SCANS:
            lines.append(self.ff_edge_text(block, row) + ' · 墙前面的竖条 = 加密后的边界（绿 套门、青 不套门）')
        if block == 'FF_REFINE':
            lines.append(f"本点只按{FF_VARIANT_TEXT[row['mode']]}算（朝向单选里的套门 / 不套门这里不起作用，只取 A / B）"
                         + ('；撤离允许沿 +X 原路退出' if row['_source'] == 'back' else ''))
        if block in ('FF_SCAN', 'FF_SCAN_back'):
            lines += self.ff_runs()
        if opt is None:
            same = (row['modes'].get('ungated') or {}).get('same_as')
            lines.append(f"{orient_text}：没有算" + ('（套门已经可放，不套门不再单算）' if mode == 'ungated' and same else
                                                                   '（前一个朝向已经可放）' if m.get('placeable') else ''))
        else:
            v, pu = opt.get('vertical') or {}, opt.get('push') or {}
            lines.append(f"{orient_text} · 放下位：{self.status(opt.get('release'))}")
            if 'vertical' in opt:
                lines.append(line_text('竖放', v, self) + ' · ' + (line_text('推放', pu, self) if pu.get('ok') is not None else '推放：没有算（第 1 层竖放可行）'))
                lines.append(f"撤离（上提 5 cm）：{self.status(opt.get('withdraw_up'))}"
                             + (f" · 沿 +X 原路退出：{'可行' if opt['withdraw_back'].get('ok') else self.status(opt['withdraw_back'].get('result'))}"
                                if opt.get('withdraw_back') else '')
                             + (f" · 携箱离布局 {1000 * opt['payload_layout']['min_lower_bound_m']:.1f} mm（首选 20、最低 10）{opt['payload_layout']['status']}"
                                if (opt.get('payload_layout') or {}).get('min_lower_bound_m') is not None else ''))
            lines.append(f"当前显示：{dict(POSES['SLOT'])[pose]} · {self.status(r)}"
                         + (' · 机械臂画的是碰撞的那个解' if kind == 'COLLISION' else ' · 机械臂画的是被姿态门去掉的解' if kind == 'GATED'
                            else ' · 没有解，机械臂不画在这里' if q is None else ''))
        lines.append('去掉了横带（BAS01-B200-L300：皮带、框架和 16 个螺母，共 18 个零件），场景里不画；转向带和顶板还在')
        return dict(objects=objs, q=q, carried=carried, extra=extra, hl=hl, lines=lines, focus=centre)

    def reach(self, k, yaw):
        reach = self.native['reach']; z = reach['steps']['z_m'][k]
        rank = dict(OK=3, COLLISION=2, POSTURE_GATED_OUT=1, NO_IK=0)
        cells = {}
        for g in reach['grid']:
            if abs(g['z_m'] - z) > 1e-6 or (yaw != 'ANY' and g['yaw'] != yaw): continue
            for e in g['xs']:
                if e['s'] == 'BEYOND_KINEMATIC': continue
                key = (round(e['x'], 3), round(g['y_m'], 3))
                if key not in cells or rank.get(e['s'], -1) > rank.get(cells[key][0], -1):
                    cells[key] = (e['s'], e.get('pair'))
        style = dict(OK=(COL['ok'], .009), POSTURE_GATED_OUT=('#4c7bf0', .007), COLLISION=(COL['hit'], .007), NO_IK=('#66707a', .004))
        extra = [('sphere', np.array([x, y, z]), style[s][1], rgba(style[s][0], 1.)) for (x, y), (s, _) in cells.items() if s in style]
        counts = {s: sum(1 for v in cells.values() if v[0] == s) for s in style}
        pairs = {}
        for s, pair in cells.values():
            if s == 'COLLISION' and pair:
                pairs[tuple(pair)] = pairs.get(tuple(pair), 0) + 1
        ray = next((r for r in reach['ray'] if abs(r['z_m'] - z) < 1e-6), {})
        for key, colour, rad in (('ik_r_max_m', '#ffffff', .016), ('gated_r_max_m', '#4c7bf0', .018), ('clear_r_max_m', COL['ok'], .02)):
            if ray.get(key): extra.append(('sphere', np.array([-ray[key], 0., z]), rad, rgba(colour, 1.)))
        oy = self.native['slots']['BEYOND_LIFT_TOP_ONE_WALL_long_edge_along_Y']['rows']
        objs = [box_obj(f'slot_{j}', P.carton_pose(r['centre_m'], (0, 1, 0)), CARTON * .99, self.verdict(r)[1], .14,
                        f'一面墙沿 Y 槽位 #{j + 1} · {self.verdict(r)[0]}') for j, r in enumerate(oy)]
        fmt = lambda v: '—' if v is None else f'{v:.2f}'
        top = sorted(pairs.items(), key=lambda kv: -kv[1])[:3]
        lines = [f"● 可达范围 · TCP（吸盘面）高 z = {z:+.2f} m · {dict(ORIENTS['REACH'])[yaw]} · x 步长 2 cm、y 步长 3 cm",
                 f"绿 = 可行 {counts['OK']} · 蓝 = 有逆解但被姿态门去掉 {counts['POSTURE_GATED_OUT']} · 红 = 碰撞 {counts['COLLISION']} · 灰 = 无逆解 {counts['NO_IK']}",
                 f"沿 −X 射线（y = 0）最远：只看逆解 {fmt(ray.get('ik_r_max_m'))} m（白）· 加姿态门 {fmt(ray.get('gated_r_max_m'))} m（蓝）· 再加碰撞 {fmt(ray.get('clear_r_max_m'))} m（绿）",
                 '碰撞多的一对：' + ('；'.join(f"{' ↔ '.join(self.part(p) for p in pr)} {n} 点" for pr, n in top) if top else '无'),
                 '半透明箱 = 一面墙沿 Y 的 15 个槽位（按结论着色）· 机械臂画在配置的观测起点']
        return dict(objects=objs, q=None, carried=None, extra=extra, hl=[], lines=lines, focus=None)


def row_depth(blk):
    return float(CARTON[1] if blk['long_edge_along'] == 'Y' else CARTON[0])


def line_text(name, v, data):
    if not v: return f'{name}：没有算'
    if v.get('ok'): return f"{name} ✓（{v.get('of')} 个 1 cm 采样点）"
    return f"{name} ✗ 第 {v.get('failed_at', 0) + 1}/{v.get('of')} 点：{data.status(v.get('result'))}"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--phase0', type=Path, default=PHASE0)
    parser.add_argument('--block', default='OW_Y', choices=[b[0] for b in BLOCKS])
    parser.add_argument('--row', type=int, default=2, help='1-based slot / stop / height row')
    parser.add_argument('--orient', default=None)
    parser.add_argument('--pose', default=None)
    parser.add_argument('--screenshot', type=Path, help='write <prefix>-<block>-<row>-<orient>-<pose>.png for --shots, then exit')
    parser.add_argument('--shots', nargs='*', default=None, help='BLOCK:ROW:ORIENT:POSE (e.g. OW_Y:2:A:release, PICK:1:A:contact, REACH:5:ANY:)')
    parser.add_argument('--size', default='1600x1000')
    args = parser.parse_args()

    import tkinter as tk
    from tkinter import ttk
    from unloading_sim.workbench.single_carton import scene_gpu
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel

    static = json.loads((args.phase0 / 'static.json').read_text(encoding='utf-8'))
    lib.patch_roles()                    # the phase-0 lift state (BEZ01 horizontal) lies above the roles file's range: in memory only
    config = load(lib.make_config(static['lift']['h_horizontal_m'], 'viewer'))
    _, layout = lib.layout_world(config)
    data = Data(args.phase0, {o['id']: (o.get('name', ''), o.get('role', '')) for o in layout['world']})
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    q_obs = np.radians(config['observation_start']['q_deg'])

    # Display-only hooks of this viewer (this process only): task boxes keep their own colours, extra lines / spheres.
    def task_objects(manager, hide=None):
        return [(o['id'], o['label'], o['pose'], o['size'] / 2, o['rgba']) for o in (manager.scene or {}).get('objects', [])][:scene_gpu.TASK_POOL]
    base_decor = scene_gpu.motion_decor
    scene_gpu.task_objects = task_objects
    scene_gpu.motion_decor = lambda frame, show_path=True: base_decor(frame, show_path) + list(frame.get('extra_decor', ()))

    root = tk.Tk(); root.geometry(args.size)
    root.title('三维仿真环境 · 装箱阶段 0（只读，离线计算的位姿，不连接设备）')
    kinds = {b[0]: ('PICK' if b[0] == 'PICK' else 'REACH' if b[0] == 'REACH' else 'FF' if b[1] in FF_BLOCKS else 'SLOT') for b in BLOCKS}
    blocks = [b for b in BLOCKS if b[1] not in FF_BLOCKS or data.ff_rows(b[1])]     # 12-11 blocks once their results exist
    hidden = ['site_layout_' + i for i in ((data.ff_static or {}).get('removed') or {}).get('part_ids', [])]
    keys = {b[0]: b[1] for b in BLOCKS}
    state = dict(block=args.block, row=0, frame=None, view=None, hl_ids=[], cam_kind=None)

    bar1 = ttk.Frame(root); bar1.pack(side='top', fill='x', padx=6, pady=(6, 0))
    ttk.Label(bar1, text='内容').pack(side='left', padx=(0, 4))
    block_var = tk.StringVar()
    block_box = ttk.Combobox(bar1, textvariable=block_var, values=[b[2] for b in blocks], state='readonly', width=54); block_box.pack(side='left')
    ttk.Label(bar1, text='条目').pack(side='left', padx=(12, 4))
    row_var = tk.StringVar()
    row_box = ttk.Combobox(bar1, textvariable=row_var, state='readonly', width=78); row_box.pack(side='left')
    later = tk.BooleanVar(value=True)
    ttk.Checkbutton(bar1, text='显示后面的槽位', variable=later, command=lambda: show()).pack(side='left', padx=(12, 0))
    ttk.Button(bar1, text='对准', command=lambda: aim(True)).pack(side='left', padx=(8, 0))
    bar2 = ttk.Frame(root); bar2.pack(side='top', fill='x', padx=6, pady=(4, 0))
    orient_var, pose_var = tk.StringVar(), tk.StringVar()
    radios = ttk.Frame(bar2); radios.pack(side='left')
    legend = ttk.Label(root, foreground='#556', wraplength=1550, justify='left',
                       text='槽位颜色：绿 = 可放 · 青 = 套姿态门不行、不套可放 · 橙 = 放下位行但竖放 / 推放不行 · 灰 = 够不到 · 红 = 吸具外伸被挡 · '
                            '棕 = 已码的箱（查本槽位时当作障碍）· 黄 = 带上停位的箱 · 半透明土黄 = 上游排队的箱 · 浅蓝 = 取箱区 · 橙色箱 = 携带的箱 · '
                            '亮红 = 本位姿碰撞的那一对（零件或箱）· 橙线 = 竖放 / 推放的 TCP 直线，红点 = 第一个不行的采样点。'
                            '机械臂位姿都是阶段 0 离线逆解 + 状态检查的结果（端点和 1 cm 采样，没有路径规划和发送路径审计），不是机器人反馈。'
                            '键：← → 条目，↑ ↓ 位姿，o 朝向')
    legend.pack(side='top', fill='x', padx=8, pady=(2, 0))

    def build_radios():
        for w in radios.winfo_children(): w.destroy()
        kind = kinds[state['block']]
        orients, poses = ORIENTS[kind], POSES[kind]
        if orient_var.get() not in [o[0] for o in orients]: orient_var.set(orients[0][0])
        if poses and pose_var.get() not in [p[0] for p in poses]: pose_var.set(poses[0][0])
        ttk.Label(radios, text='朝向').pack(side='left', padx=(0, 4))
        for v, t in orients:
            ttk.Radiobutton(radios, text=t, value=v, variable=orient_var, command=lambda: show()).pack(side='left', padx=(0, 8))
        if poses:
            ttk.Label(radios, text='   位姿').pack(side='left', padx=(0, 4))
            for v, t in poses:
                ttk.Radiobutton(radios, text=t, value=v, variable=pose_var, command=lambda: show()).pack(side='left', padx=(0, 8))

    def select_block(code, row=0):
        state['block'] = code; state['row'] = row
        block_var.set(dict((b[0], b[2]) for b in BLOCKS)[code])
        labels = data.rows(keys[code]); row_box.configure(values=labels)
        rows = data.ff_rows(keys[code]) if keys[code] in FF_BLOCKS else []
        if rows and data.ff_block_mode(keys[code], rows[0]) == 'ungated' and orient_var.get() in ('A', 'B'):
            orient_var.set('u' + orient_var.get())          # blocks checked without the posture gates only
        state['row'] = max(0, min(row, len(labels) - 1)); row_var.set(labels[state['row']])
        build_radios(); show(); aim(False)

    def frame_of(f):
        q = q_obs if f['q'] is None else np.radians(f['q'])
        source = '配置的观测起点（这个位姿没有解）' if f['q'] is None and kinds[state['block']] != 'REACH' else (
            '配置的观测起点' if f['q'] is None else '阶段 0 离线计算的位姿（不是机器人反馈）')
        return dict(robot_q=q, source=source, ghost_q=None, live_source=source,
                    carton=None if f['carried'] is None else ('carried', f['carried'], CARTON), hide_box=None, traces=[], current=None,
                    trail=[], marker=None, lines=f['lines'], playback=False, extra_decor=f['extra'])

    def show():
        code = state['block']
        f = data.compose(keys[code], state['row'], orient_var.get(), pose_var.get(), later.get())
        state['frame'] = f
        manager = SimpleNamespace(plan=None, reset=None, scene=dict(objects=f['objects']), boxes=[], cycle=None, phase='NO_PLAN',
                                  observation=SimpleNamespace(q_start=None), vacuum=SimpleNamespace(holding=False))
        view = state['view']
        if view is None:
            view = scene_gpu.make_scene_view(root, config=config, planner=planner, model=model, manager=manager, backend=SimpleNamespace(joint=None),
                                             standalone=True)
            view.pack(fill='both', expand=True, padx=6, pady=6); view.load(); state['view'] = view
            frame = {}
            view.motion_frame = lambda: frame_of(state['frame'])
            base_update = view._update_model

            def update_model():
                out = base_update(); d = view.display
                for g in state['hl_ids']: d.model.geom_rgba[g] = d.base_rgba[g]
                # 12-11 blocks: the transverse belt is removed (user "装箱时去掉横带"); other blocks keep it
                gone = keys[state['block']] in FF_BLOCKS
                for g in [g for key in hidden for g in d.ids(key)]:
                    d.model.geom_rgba[g] = d.base_rgba[g] * ([1, 1, 1, 0] if gone else 1)
                ids = [g for p in state['frame']['hl'] for key in ('robot:' + str(p), str(p)) for g in d.ids(key)]
                for g in ids: d.model.geom_rgba[g] = rgba(COL['hit'], 1.)
                state['hl_ids'] = ids
                return out
            view._update_model = update_model
        else:
            view.manager = manager
            if hasattr(view, '_args'): view._args['manager'] = manager
        # force a full redraw: a fresh scene dict may reuse a freed one's id(), and a press without release (window
        # opened under the mouse) would keep refresh() waiting for the drag to end
        view._sig = None; view._task_sig = None; view._drag = None
        view.refresh(); view.draw()

    def aim(force):
        view = state['view']; kind = kinds[state['block']]
        if view is None or not hasattr(view, 'camera'): return
        if not force and state['cam_kind'] == kind: return
        state['cam_kind'] = kind
        cam = dict(CAMERAS[kind]); c = view.camera; c.type = view.mj.mjtCamera.mjCAMERA_FREE
        f = state['frame'] or {}
        if force and f.get('focus') is not None: cam['lookat'] = tuple(f['focus'])
        c.lookat[:] = cam['lookat']; c.distance = cam['distance']; c.azimuth = cam['azimuth']; c.elevation = cam['elevation']
        view.draw()

    def step_row(d):
        labels = row_box.cget('values')
        state['row'] = (state['row'] + d) % len(labels); row_var.set(labels[state['row']]); show()

    def step_pose(d):
        poses = [p[0] for p in POSES[kinds[state['block']]]]
        if not poses: return
        pose_var.set(poses[(poses.index(pose_var.get()) + d) % len(poses)]); show()

    def toggle_orient():
        orients = [o[0] for o in ORIENTS[kinds[state['block']]]]
        orient_var.set(orients[(orients.index(orient_var.get()) + 1) % len(orients)]); show()

    block_box.bind('<<ComboboxSelected>>', lambda _: select_block(next(b[0] for b in blocks if b[2] == block_var.get())))
    row_box.bind('<<ComboboxSelected>>', lambda _: (state.update(row=list(row_box.cget('values')).index(row_var.get())), show()))
    root.bind('<Right>', lambda _: step_row(1)); root.bind('<Left>', lambda _: step_row(-1))
    root.bind('<Down>', lambda _: step_pose(1)); root.bind('<Up>', lambda _: step_pose(-1))
    root.bind('<KeyPress-o>', lambda _: toggle_orient())

    if args.orient: orient_var.set(args.orient)
    if args.pose: pose_var.set(args.pose)
    select_block(args.block, args.row - 1)

    def tick():
        try:
            if not root.winfo_exists(): return
            if state['view'] is not None: state['view'].refresh()
            root.after(200, tick)
        except tk.TclError: pass
    tick()

    def camera_once():
        view = state['view']
        if view is not None and getattr(view, 'display', None) is not None:
            state['cam_kind'] = None; aim(False)
        else:
            root.after(300, camera_once)
    camera_once()
    if args.screenshot is None:
        root.mainloop(); return

    # -- screenshot mode -------------------------------------------------------------------------------------------
    import time
    from PIL import ImageTk
    view = state['view']; deadline = time.monotonic() + 300
    while getattr(view, 'display', None) is None and time.monotonic() < deadline:
        root.update(); time.sleep(.05)
    if getattr(view, 'display', None) is None:
        raise SystemExit('三维模型没有加载出来（无 GPU 渲染时请直接开窗口查看）')
    for spec in args.shots or [f'{args.block}:{args.row}:{orient_var.get()}:{pose_var.get()}']:
        code, row, orient, pose = (spec.split(':') + ['', '', ''])[:4]
        select_block(code, int(row) - 1)
        if orient: orient_var.set(orient)
        if pose: pose_var.set(pose)
        show(); state['cam_kind'] = None; aim(False); view.hovered = None
        for _ in range(12): root.update(); time.sleep(.04)
        view.hovered = None; view._sig = None; view.refresh()
        for _ in range(4): root.update(); time.sleep(.04)
        target = args.screenshot.with_name(f'{args.screenshot.stem}-{code}-{row}-{orient}-{pose or "none"}.png')
        ImageTk.getimage(view.photo).convert('RGB').save(target)
        print(target)
    root.destroy()


if __name__ == '__main__':
    main()
