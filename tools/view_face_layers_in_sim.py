"""3D view of the full-face release-layer simulation of 2026-12-09 (tools/simulate_eco65_face_release_layers.py).

    python tools/view_face_layers_in_sim.py [--run layers20|full20|layers120] [--carton sim_L06_C3] [--view K]

User request 2026-12-09 "一是加入顶吸，二是按'改正后的分层大致是这样'，看能否把一面箱子都卸完", then "先在三维里看".

Left: the face as a clickable map, one cell per carton (green = released onto the transverse belt, blue = onto the
longitudinal belt, red = no plan, grey = a carton still on top so not tried, dark red = overlaps fixed structure),
with the short reason. Right: the same 3D view as the workbench (STEP static layer of the simulation's own
configuration, robot with tool and mast) showing

- "整面总览": every carton coloured as in the map, robot at the observation start;
- a carton's successful plan: its exact sent points played back, the carton riding the tool from the contact to the
  release (plan A: the lift at the plan's H_sync, the carton landing on the transverse belt);
- a carton's failed attempts (plan A / plan B x front / top grip), one view per failure state from the attempt's own
  records (``view_plan_in_sim.candidate_failure_states``): the robot at the gate-rejected joints, the colliding part
  red, the carried carton where its direct transfer first lost the clearance, the straight pull as far as continuous
  IK follows it, the needed belt height of a lift beyond its range; for a pose without IK, "最近的姿态" computes on
  selection the nearest numeric IK without the 45 deg upper-arm gate (display only, cached).

Display only: reads saved simulation folders, never plans, never connects a device; every plan shown is an offline
simulation result (OFFLINE_SIMULATION_NOT_EXECUTABLE). ``--screenshot STEM --shots run:carton:view ...`` writes PNGs.
"""
import argparse
import glob
import json
from pathlib import Path
import re
import sys
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src')); sys.path.insert(0, str(ROOT/'tools'))
import view_plan_in_sim as vp  # noqa: E402
import face_chain_playback as fcp  # noqa: E402

BASE = ROOT/'outputs/sim-face-layers-20261209'
BASE_20261210 = ROOT/'outputs/sim-face-layers-20261210'
BASE_20261210B = ROOT/'outputs/sim-face-layers-20261210b'
BASE_20261210B_PRE = ROOT/'outputs/sim-face-layers-20261210b-before-seal-order'
BASE_20261212 = ROOT/'outputs/sim-face-chain-20261212'
GATES_20261210B = (50, 60, 70, 80, 90)
FULL_GATES_20261210B = (50, 60)   # top-down runs that finished before the user stopped the sweep
# key: (title, base folder, [(folder relative to base, only this layer or None)]); the 2026-12-10 groups (the user's ten
# items: layers from L4, free release on both transverse belts, two-leg detach, side grips, longer pulls, larger
# longitudinal region, no upper-arm gate on L4 / L5) first.
RUNS = {
    # 2026-12-12 (user "从上箱的释放点直接去下一箱的抓取点 ... 所有箱子尽量放横带，落箱高度是箱底-5cm ... 把横带升降加入抓放环节 ...
    # 横带达不到落箱高度要求的，才放纵带"): one chained run from the top; the overview has a second view that plays the whole chain.
    # 2026-12-13 (user "适当放开上臂门，再试试L5和L4未卸下的箱子"): the chain-g60 run continued by a second pass over the cartons
    # it left, the upper-arm gate opened 65 / 70 / 75 / 80 / 90 deg per carton (the first step with a plan kept).
    'chain-g60-pass2': ('12-13 · 12-12 连续卸 + 第二遍：L4/L5 剩下的箱子上臂门逐档放开（65–90°）', BASE_20261212, [('pass2-gates', None)]),
    'chain-g60': ('12-12 · 相邻两箱衔接 + 升降随动 · 从顶往下连续卸（L4–L6 大臂门 60°，预算 180 s）', BASE_20261212, [('full-gate60', None)]),
    # Second round of 2026-12-10 (most-seal array orientation, partial top grips, release edges, J1 window; the upper-arm
    # gate of L4-L6 relaxed step by step, user "你先逐渐放开、依次测试，最后我再来定"). The complete sweep is the one before the
    # most-seals-first candidate order (180 s per attempt); the rerun with that order and 600 s per attempt was stopped by
    # the user at 17:32 ("先停下来，把现有结果在三维查看器里给我看") after gate 50 L6.
    **{f'r2-g{g}': (f'12-10 第二轮 · 逐层 · L4–L6 大臂门 {g}°（吸盘数排序修正前，预算 180 s）', BASE_20261210B_PRE,
                    [(f'layers/L{n:02d}', None) for n in range(7, 12)] + [(f'gate{g}/L{n:02d}', None) for n in range(4, 7)])
       for g in GATES_20261210B},
    **{f'r2full-g{g}': (f'12-10 第二轮 · 从顶往下连续卸 · L4–L6 大臂门 {g}°（排序修正前，预算 180 s）', BASE_20261210B_PRE,
                        [(f'full-gate{g}', None)]) for g in FULL_GATES_20261210B},
    'r2fix-g50': ('12-10 第二轮 · 吸盘数排序修正后（预算 600 s）· 只跑完门 50° 的 L6', BASE_20261210B, [('gate50/L06', None)]),
    'new20': ('12-10 十条意见 · 20 mm · 逐层（L4–L11，每层单独试）', BASE_20261210, [(f'layers-gap20/L{n:02d}', None) for n in range(4, 12)]),
    'newfull20': ('12-10 十条意见 · 20 mm · 从顶往下连续卸（L4 起）', BASE_20261210, [('full-gap20', None)]),
    'layers20': ('12-09 · 20 mm · 逐层（每层单独试，上面各层当作已卸）', BASE,
                 [(f'layer-probe/L{n:02d}', None) for n in range(1, 11)] + [('full-gap20', 11)]),
    'full20': ('12-09 · 20 mm · 从顶往下连续卸（现场顺序）', BASE, [('full-gap20', None)]),
    'layers120': ('12-09 · 120 mm · 逐层（每层单独试）', BASE, [(f'layer-probe-gap120/L{n:02d}', None) for n in range(1, 12)]),
}
COLOURS = dict(TRANSVERSE='#3ddc84', LONGITUDINAL='#4aa3ff', NOT_UNLOADED='#ff5a5a', ON_TOP='#7d8590', BLOCKED='#7a2734',
               SKIPPED='#4b5563', NOT_IN_RUN='#3a4450')
STATUS_CN = dict(TRANSVERSE='横带卸下', LONGITUDINAL='纵带卸下', NOT_UNLOADED='规划不出', ON_TOP='上面还有箱·没试',
                 BLOCKED='与固定结构重叠', SKIPPED='按意见不试', NOT_IN_RUN='这组没有')
GRIP_CN = dict(FRONT='正吸', TOP='顶吸', SIDE='侧吸')
CHAIN_START_CN = dict(CHAINED='从上一箱的结束位姿直接来', OBSERVATION_START_FALLBACK='直接来规划不出，上一箱先空载回观测起点再来',
                      OBSERVATION_START='从观测起点来')
PLAN_CN = dict(A='方案 A（横带）', B='方案 B（纵带）')
OVERVIEW_CAMERA = dict(lookat=(-.56, -.5, .12), distance=3.3, azimuth=180., elevation=-6.)
CHAIN_CAMERA = dict(lookat=(-.35, -.15, .15), distance=2.4, azimuth=215., elevation=-22.)


def carton_camera(spec):
    """From the front, a little to the -Y side and above: steeper for low cartons so the lift in front does not hide them."""
    x, y, z = spec['centre']
    elevation = -18. if z > .25 else -32. if z > -.25 else -48.
    return dict(lookat=(x * .55, y * .6 - .1, z * .6 + .12), distance=2.3 if z > -.25 else 2.6, azimuth=155., elevation=elevation)
REACH_CACHE = BASE/'reach-cache.json'
PANELS = ('site_layout_layout_part_072', 'site_layout_layout_part_341', 'site_layout_layout_part_125')   # side panels, top cover


def see_through(world, spec):
    """STEP part ids drawn see-through in a carton's view: the two side panels and the top cover, and for a carton
    below the lift top the lift parts in front of the stack (they hide its lower layers from every front view)."""
    ids = set(PANELS)
    if spec['centre'][2] > -.15: return ids
    front = spec['centre'][0] + spec['extent_m'][0] / 2
    for o in world or ():
        if o.get('category') != 'site_layout_cad': continue
        P = np.asarray(o['pose'], float)
        if 'size' in o:
            local = np.array([[sx, sy, sz] for sx in (-.5, .5) for sy in (-.5, .5) for sz in (-.5, .5)]) * np.asarray(o['size'], float)
        elif 'convex_mesh' in o:
            local = np.asarray(o['convex_mesh']['vertices'], float)
        else:
            continue
        v = local @ P[:3, :3].T + P[:3, 3]; lo, hi = v.min(0), v.max(0)
        if lo[0] > front - .03 and lo[2] < spec['centre'][2] + .45 and hi[1] > -.6 and lo[1] < .35 and lo[0] < .6:
            ids.add(o['id'])
    return ids


def rgba(hex_colour, alpha=.92):
    return [int(hex_colour[i:i + 2], 16) / 255 for i in (1, 3, 5)] + [alpha]


def load_run(key):
    """dict(title, stack, blocked, rows {id: (row, folder)}, gap_m, front_x)."""
    title, base, sources = RUNS[key]
    rows, stack, blocked, meta = {}, None, {}, {}
    for rel, layer in sources:
        folder = base/rel; f = folder/'simulation-report.json'
        if not f.is_file(): continue
        rep = json.loads(f.read_text(encoding='utf-8'))
        stack = stack or rep['stack']; blocked.update(rep.get('blocked_by_fixed_structure') or {})
        meta = dict(gap_m=rep.get('gap_m'), front_x=rep.get('stack_front_x_m'), floor_z=rep.get('floor_z_m'))
        if (folder/'chain-timeline.json').is_file() and len(sources) == 1:
            meta['chain'] = folder
        for row in rep['results']:
            if layer is None or row['layer'] == layer: rows[row['id']] = (row, folder)
    if stack is None: raise SystemExit(f'{base} 里没有 {key} 的仿真结果')
    return dict(key=key, title=title, stack=stack, blocked=blocked, rows=rows, **meta)


def attempt_folder(folder, cid, attempt):
    if attempt.get('folder') and (folder/attempt['folder']).is_dir():      # 2026-12-12 runs name it (two starts per plan)
        return folder/attempt['folder']
    hits = sorted(glob.glob(str(folder/f"*-{cid}-{attempt['plan'].lower()}-{attempt['grip'].lower()}")))
    return Path(hits[0]) if hits else None


def _failures(adir):
    f = adir/'planning-failures.json'
    out = []
    for r in json.loads(f.read_text()) if f.is_file() else []:
        reason = str(r.get('reason') or ''); parts = reason.split(':')
        out.append(dict(stage=parts[0] if len(parts) > 1 else None, code=parts[1] if len(parts) > 2 else parts[0],
                        candidate=r.get('candidate'), reason=reason))
    return out


def _no_ik(adir, cid, k, stage='approach'):
    f = adir/f'{cid}-{k}'/'endpoint-precheck.json'
    if not f.is_file(): return False
    return any(r.get('stage') == stage and str(r.get('conclusion', '')).startswith('IK_NOT_FOUND') for r in json.loads(f.read_text()))


def _short_name(key):
    """072 for a STEP part, L10C3 for a simulated carton, the id else."""
    k = vp.short_id(key)
    return k.replace('part_', '') if str(key).startswith('site_layout') else k.replace('sim_', '').replace('_', '')


def _approach_graze(dirs, cid, k):
    """The approach sent-path audit's first shortfall of candidate k in any of the attempt's folders, or None."""
    for d in dirs:
        got = vp.approach_graze(d/f'{cid}-{k}')
        if got is not None: return got
    return None


def _min_gate_angle(dirs, cid):
    """Smallest upper-arm angle among the IK branches the gate removed (endpoint prechecks of every candidate)."""
    angles = []
    for d in dirs:
        for f in glob.glob(str(d/f'{cid}-*'/'endpoint-precheck.json')):
            for r in json.loads(Path(f).read_text()):
                angles += [x['upper_from_up_deg'] for x in r.get('removed') or [] if x.get('upper_from_up_deg') is not None]
    return min(angles) if angles else None


def attempt_short(adir, cid, attempt):
    """How far one attempt got and why it stopped (records only, no geometry): dict(rank, kind, line, token).
    ``token`` is a piece of the title of the 3D state that shows it."""
    g = GRIP_CN[attempt['grip']]
    if attempt.get('success'): return dict(rank=(9, 0), line='✓', token=None)
    if adir is None: return dict(rank=(0, 0), line='无记录', token=None)
    if attempt['plan'] == 'A':
        st = json.loads((adir/f'{cid}-release-strategy.json').read_text()) if (adir/f'{cid}-release-strategy.json').is_file() else {}
        a = st.get('plan_a') or {}
        for r in a.get('reasons') or []:
            if r.get('code') == 'LIFT_OUT_OF_RANGE': return dict(rank=(1, 0), line='升降超程', token='升降超出行程')
            if r.get('code') == 'RECEIVER_FIT_FAILED': return dict(rank=(1, 0), line='横带放不下', token='横带')
        fails = [dict(f, reason=f.get('reason') or '') for grp in a.get('groups') or [] for f in grp.get('failures') or []]
        dirs = [adir/grp['folder'] for grp in a.get('groups') or []]
    else:
        fails = _failures(adir); dirs = [adir]
    best = dict(rank=(0, 0), line='规划不出', token=None)
    for f in fails:
        reason = f['reason']; k = f.get('candidate')
        if 'PLAN_A_FREE_RELEASE_NO_RECEIVER_PASSED' in reason and 'ALL_PROFILES_REJECTED' not in reason:
            got = dict(rank=(7, 0), line=f'放横带不过\n{g}', token='放到')
        elif 'POSTURE_GATE_REJECTED' in reason:
            angle = _min_gate_angle(dirs, cid)
            m = re.search(r'"upper_from_up_deg":\s*([-\d.eE]+)', reason)
            angle = angle if angle is not None else (float(m.group(1)) if m else None)
            got = dict(rank=(2, -(angle or 180)), line=f'上臂门\n{g} {angle:.0f}°' if angle is not None else f'上臂门\n{g}',
                       token=f'{angle:.0f}°' if angle is not None else '姿态门')
        elif 'ARM_FACING_REACH_OVER_STATE' in reason:
            got = dict(rank=(3, 0), line=f'朝向门\n{g}', token='背后')
        elif 'ALL_PROFILES_REJECTED' in reason:
            got = dict(rank=(5, 0), line=f'脱离不出\n{g}', token=None)
            for _, text in vp.detach_profiles(reason):
                t = vp._plain(text); pair = vp._pair(t)
                others, other = vp.pair_others(pair, cid)
                if t.startswith('PLAN_A_FREE_RELEASE_NO_RECEIVER_PASSED'):
                    # transverse.free_release (2026-12-10): the transfer onto every belt failed; name what it hit.
                    cand = dict(rank=(7, 0), line=(f'放横带碰\n{_short_name(other)}' if other else f'放横带不过\n{g}'),
                                token=vp.short_id(other) if other else '放到')
                    if cand['rank'] >= got['rank']: got = cand
                    continue
                if ('TRANSFER_LINE' in t or 'SENT_PATH_REJECTED' in t) and other:
                    if all(vp.robot_part(p) for p in pair):
                        got = dict(rank=(7, 0), line=f'转运自碰\n{g}', token='间隙不足' if 'TRANSFER' in t else '审计撞')
                    else:
                        got = dict(rank=(7, 0), line=f'转运碰\n{_short_name(other)}', token=vp.short_id(other))
                    break
                if 'NATIVE_PLANNING_FAILED' in t:
                    seg = t.split(':')[0]
                    cand = dict(rank=(6, 0), line={'detach': '直拉不出', 'transfer': '转运直线不出', 'withdraw': '退离不出'}.get(seg, '规划不出') + f'\n{g}',
                                token=f"{vp.STAGES.get(seg, seg)}直线")
                    if cand['rank'] > got['rank']: got = cand
        elif f.get('stage') == 'approach' and k is not None and any(_no_ik(d, cid, k) for d in dirs):
            got = dict(rank=(1, 0), line=f'无逆解\n{g}', token='没有逆解')
        elif f.get('stage') == 'approach' and k is not None and _approach_graze(dirs, cid, k) is not None:
            # the approach from the observation start was planned and its sent path lost the clearance (then OMPL ran out)
            _, other = vp.pair_others(_approach_graze(dirs, cid, k)['pair'], cid)
            got = dict(rank=(4, 1), line=f'接近碰\n{_short_name(other)}' if other else f'接近不出\n{g}', token='接近路径')
        elif f.get('stage') in ('approach', 'contact', 'detach'):
            got = dict(rank=(4, 0), line=f"{vp.STAGES.get(f['stage'], f['stage'])}不出\n{g}", token=None)
        else:
            got = dict(rank=(4, 0), line=f"{f.get('code') or '规划不出'}", token=None)
        if got['rank'] > best['rank']: best = got
    return best


def carton_status(run, spec):
    """(status, map label, detail line, (plan, grip, token) of the attempt the label names) of one carton in a run."""
    cid = spec['id']
    if cid in run['blocked']:
        return 'BLOCKED', '固定结构', '与固定结构重叠，摆不进去：' + '、'.join(vp.short_id(x) for x in run['blocked'][cid]), None
    got = run['rows'].get(cid)
    if got is None: return 'NOT_IN_RUN', '—', '这组没有试这个箱', None
    row, folder = got
    if row.get('result') == 'NOT_ATTEMPTED_CARTON_ON_TOP': return 'ON_TOP', '上有箱\n没试', '上面还有没卸下的箱，没试', None
    if row.get('result') == 'NOT_ATTEMPTED_USER_SKIPPED_LOW_LAYER':
        return 'SKIPPED', '按意见\n不试', '用户 12-10 第一条"L1–L5够不着就算了，从够得着的地方开始搞"：L1–L3 不试（留作障碍物）', None
    parts = []
    for a in row.get('attempts') or []:
        parts.append((attempt_short(attempt_folder(folder, cid, a), cid, a), a))
    detail = ' / '.join(f"{a['plan']}{GRIP_CN[a['grip']]} {x['line'].replace(chr(10), ' ')}" for x, a in parts)
    if row.get('result') == 'UNLOADED':
        a = next(x for x in row['attempts'] if x.get('success'))
        status = 'TRANSVERSE' if row['plan'] == 'A' else 'LONGITUDINAL'
        how = success_how(folder, cid, a)
        return (status, f"✓{'横带' if row['plan'] == 'A' else '纵带'}\n{GRIP_CN[row['grip']]}{('·' + how['short']) if how['short'] else ''}",
                f"{detail} · 运动 {a.get('motion_s', 0):.0f} s" + (f" · {how['line']}" if how['line'] else ''), (row['plan'], row['grip'], None))
    b = [x for x in parts if x[1]['plan'] == 'B'] or parts
    x, a = max(b, key=lambda t: t[0]['rank']) if b else (dict(line='规划不出', token=None), dict(plan=None, grip=None))
    return 'NOT_UNLOADED', '✗' + x['line'], detail, (a['plan'], a['grip'], x['token'])


_HOW = {}


def success_how(folder, cid, attempt):
    """dict(short, line) of a successful plan: its detach profile (not the first straight pull) and, for plan A, the lift
    height and the belt; read from plan.json by text search (the files are large)."""
    adir = attempt_folder(folder, cid, attempt)
    key = str(adir)
    if key in _HOW: return _HOW[key]
    out = dict(short='', line='')
    f = None if adir is None else adir/'plan.json'
    if f is not None and f.is_file():
        text = f.read_text(encoding='utf-8')
        m = re.search(r'"detach_profile":\s*"([A-Z0-9_]+)"', text)
        profile = m.group(1) if m else 'OUTWARD'
        parts = []
        if profile != 'OUTWARD':
            name = vp.profile_name(profile)
            out['short'] = name.replace('先侧移 ', '侧移').replace(' 再外拉', '').replace('先抬 ', '抬').replace('外拉（余量 ', '拉+').replace(' cm）', '').replace(' cm', '')
            parts.append('脱垛：' + name)
        try:
            plan = json.loads(text)
        except ValueError:
            plan = {}
        seals = len((plan.get('candidate') or {}).get('active_ids') or [])
        if seals:
            out['seals'] = seals; parts.append(f'吸住 {seals}/12 个吸盘')
        if attempt['plan'] == 'A':
            pa = plan.get('plan_a') or {}
            rel = pa.get('release') or {}
            parts.append(f"升降 h {pa.get('h_m', 0):.3f} m，放到 {vp.short_id(rel.get('support_id') or '')}")
        if out.get('seals') and out['seals'] < 12:
            out['short'] = '·'.join(x for x in (out['short'], f"吸{out['seals']}") if x)
        out['line'] = '；'.join(parts)
    _HOW[key] = out
    return out


def target_box(world, cid):
    o = next((o for o in world or () if o.get('id') == cid), None)
    return None if o is None else dict(id=cid, pose=o['pose'], size_m=o['size'])


def display_plan(plan, world, cid):
    """The simulation's plan.json as the 3D view's plan (segments with their sent points, target, attachment)."""
    from unloading_sim.workbench.single_carton import transverse_view as tv
    box = target_box(world, cid)
    p = dict(segments=[dict(stage=s['stage'], package=dict(prepared=s['prepared'])) for s in plan['segments']],
             target=dict(id=cid, pose=box['pose'], size_m=box['size_m']) if box else {},
             binding=dict(physical_cycle=dict(attachment=plan['attachment'], candidate=plan.get('candidate'))),
             candidate=plan.get('candidate'), q_start=plan['segments'][0]['prepared']['points'][0]['q'])
    rs = dict(plan.get('release_strategy') or {})
    if rs.get('plan') == tv.PLAN_A and plan.get('plan_a'): rs['plan_a_plan'] = plan['plan_a']
    p['release_strategy'] = rs
    return p


def attempt_states(adir, cid, attempt, world, config, model):
    """Failure states of one failed attempt (titles prefixed by the attempt)."""
    box = target_box(world, cid); boxes = [box] if box else []
    if attempt['plan'] == 'A':
        st = json.loads((adir/f'{cid}-release-strategy.json').read_text()) if (adir/f'{cid}-release-strategy.json').is_file() else None
        states = vp.plan_a_failure_states(adir, [st] if st else [], boxes, config, model)
    else:
        cands = json.loads((adir/f'{cid}-candidates.json').read_text()) if (adir/f'{cid}-candidates.json').is_file() else []
        head = f"◎ 方案 B · {GRIP_CN[attempt['grip']]} · 放纵带、升降在 home · 场景 = 这次尝试规划用的场景（native-scene.json）"
        states, _ = vp.candidate_failure_states(adir, cid, [c['index'] for c in cands], _failures(adir), None, {}, head, None,
                                                {cid: box} if box else {}, model, config, plan='方案 B')
        for s in states: s['lines'].append('◎ 只显示规划记录里的失败状态：离线仿真，不可执行，不连接设备')
    if not states:
        reasons = [f['reason'][:160] for f in _failures(adir)] or [str(attempt.get('error') or '没有失败记录')]
        states = [dict(kind='INFO', title='（没有可画的状态）', final=True, target=cid, layout={}, world=None, q=None, hits=[], decor=[],
                       labels=[], lines=['★ 记录：' + r for r in reasons[:3]], hide_target=False, q_source='观测起点 q_start',
                       camera=None, h_m=None, key=None)]
    return states


def reach_pose(model, policy, F_goal, seeds=32, rng_seed=0):
    """Nearest numeric IK of flange pose ``F_goal`` inside the official joint limits, without the posture gates:
    dict(q, exact, position_error_m, upper_from_up_deg, solutions). Display only."""
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
    from unloading_sim.workbench.single_carton import posture
    lim = np.asarray(model.robot.joint_limits, float); W = np.asarray(model.world_from_base, float); T = np.asarray(F_goal, float)
    rng = np.random.default_rng(rng_seed)

    def res(q):
        F = W @ model.frames(q)['link_6']
        return np.r_[F[:3, 3] - T[:3, 3], .1 * Rotation.from_matrix(F[:3, :3].T @ T[:3, :3]).as_rotvec()]
    exact, near = [], None
    for _ in range(seeds):
        r = least_squares(res, rng.uniform(lim[:, 0], lim[:, 1]), bounds=(lim[:, 0], lim[:, 1]), xtol=1e-12, ftol=1e-12, max_nfev=300)
        err = float(np.linalg.norm(r.fun[:3])); rot = float(np.linalg.norm(r.fun[3:]))
        if err < 1e-4 and rot < 1e-4: exact.append(r.x)
        elif near is None or err + rot < near[1]: near = (r.x, err + rot, err)
    def upper(q): return float(posture.metrics(policy, q, q)['upper_from_up_deg'])
    if exact:
        q = min(exact, key=upper)
        return dict(q=q.tolist(), exact=True, position_error_m=0., upper_from_up_deg=upper(q), solutions=len(exact))
    return dict(q=near[0].tolist(), exact=False, position_error_m=near[2], upper_from_up_deg=upper(near[0]), solutions=0)


def reach_state(state, model, policy, cache):
    """The nearest pose without the upper-arm gate of a NO_IK state (computed once, kept in reach-cache.json)."""
    key = ','.join(f'{x:.5f}' for x in np.asarray(state['reach_goal'], float)[:3].ravel())
    if key not in cache:
        cache[key] = reach_pose(model, policy, state['reach_goal'])
        try: REACH_CACHE.write_text(json.dumps(cache, indent=1), encoding='utf-8')
        except OSError: pass
    r = cache[key]
    lines = [state['lines'][0]]
    if r['exact']:
        lines.append(f"◎ 不受姿态门限制时，{32} 个随机种子里找到 {r['solutions']} 个精确逆解；上臂离竖直最小 {r['upper_from_up_deg']:.0f}°（门限 45°，"
                     '11-28 定"仰泳不再规划"）——机器人画在这个姿态')
    else:
        lines.append(f"◎ 32 个随机种子都没有精确逆解（关节限位内）：最接近的姿态（按位置 + 姿态误差选）法兰位置还差 {1000 * r['position_error_m']:.0f} mm，"
                     f"上臂离竖直 {r['upper_from_up_deg']:.0f}°——机器人画在这个最接近的姿态（够不着）")
    lines += ['◎ 显示用的数值逆解（scipy，按选择现算并缓存），不是规划结果；不查碰撞', '◎ 只显示：离线仿真，不可执行，不连接设备']
    return dict(state, kind='REACH', title=('不受门限时最近的逆解（上臂 %.0f°）' if r['exact'] else '最接近的姿态（差 %.0f mm）')
                % (r['upper_from_up_deg'] if r['exact'] else 1000 * r['position_error_m']),
                q=r['q'], lines=lines, final=False, q_source='显示用数值逆解（不是规划数据）', hits=[])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--run', choices=sorted(RUNS), help='group shown first (default: the first one with results)')
    parser.add_argument('--carton', help='carton shown first (default: the face overview)')
    parser.add_argument('--view', type=int, help='view of that carton (0 = first)')
    parser.add_argument('--screenshot', type=Path, help='write <stem>-<run>-<carton>-v<k>.png for every --shots entry, then exit')
    parser.add_argument('--shots', nargs='*', default=[], help='run:carton:view entries (carton "overview" = the face overview)')
    parser.add_argument('--size', default='1650x980')
    args = parser.parse_args()
    import tkinter as tk
    from tkinter import ttk
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.single_carton.scene_gpu import make_scene_view, GROUP_ROBOT, GROUP_STEP
    from unloading_sim.workbench.single_carton import posture
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.single_carton import transverse_view as tv
    runs = {k: load_run(k) for k in RUNS if any((RUNS[k][1]/rel/'simulation-report.json').is_file() for rel, _ in RUNS[k][2])}
    config_file = next(iter(sorted(BASE.glob('*/sim-config.json'))))
    config = load(config_file)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    policy = posture.bind(config, model)
    q_obs = np.deg2rad(np.asarray(config['observation_start']['q_deg'], float))
    try: reach_cache = json.loads(REACH_CACHE.read_text()) if REACH_CACHE.is_file() else {}
    except ValueError: reach_cache = {}
    root = tk.Tk(); root.geometry(args.size)
    state = dict(run=args.run if args.run in (runs if args.run else ()) else next(iter(runs)), carton=None, view=None, viewer=None, key=None, kind=None)
    cache = {}

    def views_of(run, cid):
        """[(title, kind, payload)] of one carton: playback of a successful plan, the states of each failed attempt."""
        ck = (run['key'], cid)
        if ck in cache: return cache[ck]
        row, folder = run['rows'][cid]
        out = []
        for a in row.get('attempts') or []:
            adir = attempt_folder(folder, cid, a)
            tag = f"{a['plan']} {GRIP_CN[a['grip']]}" + (f" · 门 {a['gate_deg']:g}°" if a.get('gate_deg') else '')
            if adir is None:
                continue
            world = json.loads((adir/'native-scene.json').read_text())['world'] if (adir/'native-scene.json').is_file() else []
            if a.get('success') and (adir/'plan.json').is_file():
                plan = display_plan(json.loads((adir/'plan.json').read_text()), world, cid)
                out.append((f"✓ 方案 {tag} · 计划回放（运动 {a.get('motion_s', 0):.0f} s）", 'plan', dict(plan=plan, world=world, adir=adir, attempt=a)))
                continue
            states = attempt_states(adir, cid, a, world, config, model)
            first = vp.default_state(states)
            for i, s in enumerate(states):
                mark = '★ ' if s['final'] else ''
                out.append((f"✗ 方案 {tag} · {i + 1}/{len(states)} {mark}{s['title']}" + (' ←' if i == first else ''), 'state',
                            dict(state=s, world=world, adir=adir, attempt=a)))
                if s.get('reach_goal') is not None:
                    out.append((f"✗ 方案 {tag} · {i + 1}/{len(states)} 　↳ 不受上臂门限制时最近的姿态（选中时现算）", 'reach',
                                dict(state=s, world=world, adir=adir, attempt=a)))
        cache[ck] = out
        return out

    def default_view(run, cid):
        """The successful plan, else the state the map label names (that attempt, its title token), else its decisive state."""
        views = views_of(run, cid)
        k = next((i for i, v in enumerate(views) if v[1] == 'plan'), None)
        if k is not None: return k
        spec = next(s for s in run['stack'] if s['id'] == cid)
        named = carton_status(run, spec)[3] or (None, None, None)
        mine = [i for i, v in enumerate(views) if v[1] == 'state' and (v[2]['attempt']['plan'], v[2]['attempt']['grip']) == named[:2]]
        for test in ((lambda i: named[2] is not None and named[2] in views[i][0] and '★' in views[i][0]),
                     (lambda i: named[2] is not None and named[2] in views[i][0]), (lambda i: views[i][0].endswith('←'))):
            k = next((i for i in mine if test(i)), None)
            if k is not None: return k
        return mine[0] if mine else 0

    def carton_lines(run, cid):
        row, _ = run['rows'][cid]; spec = next(s for s in run['stack'] if s['id'] == cid)
        status, _, detail, _ = carton_status(run, spec)
        out = [f"● {run['title']}",
               f"● L{spec['layer']} C{spec['column']}（{cid}）· 箱底离地 {row.get('bottom_above_ground_mm', 0):.0f} mm · {STATUS_CN[status]}",
               f"● 尝试：{detail}"]
        ch = row.get('chain')
        if ch:
            lift = ch.get('lift')
            out.append(f"● 衔接：{CHAIN_START_CN.get(ch['start'], ch['start'])} · 本箱 {ch['t_start_s']:.1f}–{ch['t_end_s']:.1f} s（{ch['cycle_s']:.1f} s）"
                       + (f" · 等带空 {ch['waited_clear_s']:.1f} s" if ch.get('waited_clear_s') else '')
                       + (f" · 等转运门 {ch['transfer_gate_wait_s']:.1f} s" if ch.get('transfer_gate_wait_s') else '')
                       + (f" · 升降 {1000 * lift['h_from_m']:.0f}→{1000 * lift['h_to_m']:.0f} mm {lift['seconds']:.1f} s" if lift else ' · 升降不动'))
        ov = str(row.get('posture_override') or '')
        steps = row.get('gate_steps_deg')
        if steps:
            tried = sorted({t['gate_deg'] for t in row.get('chain_tries') or [] if t.get('gate_deg') is not None})
            out.append(f"● 第二遍（12-13 '适当放开上臂门'）：上臂门逐档 {'/'.join(f'{g:g}' for g in steps)}°，"
                       + (f"放到 {row['gate_deg']:g}° 规划成功" if row.get('gate_deg') else '各档都没规划出')
                       + f"（试过 {'/'.join(f'{g:g}' for g in tried)}°；横带各档先试，再纵带；软偏好、朝向门、J1 窗口和其余检查不变）")
        elif ov.startswith('UPPER_ARM_GATE_RELAXED_TO_'):
            out.append(f"● 这层大臂门放宽到 {ov.split('_TO_')[1].split('_DEG')[0]}°（12-10 第二轮，逐步放开、由用户定；软偏好、朝向门和其余检查不变），顶吸优先")
        elif ov:
            out.append('● 这层按 12-10 第九条去掉了 45° 大臂门（软偏好、朝向门和其余检查不变），顶吸优先')
        return out

    def overview_manager(run):
        decor, labels, counts = [], [], {}
        for spec in run['stack']:
            status, short, _, _ = carton_status(run, spec); counts[status] = counts.get(status, 0) + 1
            P = np.eye(4); P[:3, 3] = spec['centre']
            decor.append(('box', P, np.asarray(spec['extent_m'], float) / 2 - .002, rgba(COLOURS[status], .9)))
        m = vp.record_manager(None, dict(world=[]), [], [
            f"● {run['title']} · 整面总览（{len(run['stack'])} 箱，前面 x = {run['front_x']:.3f} m）",
            '● ' + ' · '.join(f"{STATUS_CN[k]} {counts[k]}" for k in COLOURS if counts.get(k)),
            '● 颜色：绿 = 横带卸下 · 蓝 = 纵带卸下 · 红 = 规划不出 · 灰 = 上面还有箱、没试 · 暗红 = 与固定结构重叠 · 深灰 = 按 12-10 意见不试（L1–L3）',
            '● 左边的箱位图可点选单个箱子；总览默认隐藏机器人和 STEP 零件（升降机构挡住下面几层；上方勾选框可打开）',
            '◎ 离线仿真结果（OFFLINE_SIMULATION_NOT_EXECUTABLE），不连接设备'])
        m.observation.q_start = q_obs; m.phase = 'FACE_OVERVIEW'; m.display_decor = decor; m.display_labels = labels
        m.display_q_source = '配置的观测起点'
        return m

    def chain_mechanism():
        from unloading_sim.workbench.single_carton.transverse_plan import mechanism
        mech, T, _, _ = mechanism(SimpleNamespace(site=config))
        return mech, T

    def chain_view(run):
        folder = run['chain']; record = json.loads((folder/'chain-timeline.json').read_text())
        rows = {cid: r for cid, (r, _) in run['rows'].items()}
        unloaded = sum(1 for r in rows.values() if r.get('result') == 'UNLOADED')
        notes = [f"● {run['title']}",
                 f"● 连续抓放回放：{unloaded} 箱，时间线 {record['total_s']:.0f} s（运动按计划的发送点；吸附 / 释放各停 {record['dwell_s']:g} s 示意；"
                 f"升降 {record['lift_speed_m_s']:g} m/s 为实现者取值，待标定）",
                 '● 下一箱从上一箱的结束位姿直接接近；换层或换带时先等带上的箱走空，再在机器人静止时升降（扫掠包络已检查）',
                 '● 带上的箱按横带 0.2 m/s、出口 y −0.1605 的清空模型移动（示意，不是仿真）',
                 '◎ 离线仿真结果（OFFLINE_SIMULATION_NOT_EXECUTABLE），不连接设备；底部播放条可暂停 / 拖动 / 调速']
        return fcp.chain_manager(folder, record, run['stack'], rows, model, config, notes)

    def carton_manager(run, cid, k):
        title, kind, d = views_of(run, cid)[k]
        head = carton_lines(run, cid)
        if kind == 'plan':
            plan = d['plan']; world = d['world']
            a = tv.plan_a(plan)
            if a is not None:
                own = vp.plan_a_scene(d['adir'], a['h_m'])
                if own is not None: world = own['world']
            notes = head + [f"◎ 计划回放：{d['adir'].name}/plan.json（离线仿真，NOT EXECUTABLE），自动播放；底部播放条可暂停 / 拖动"]
            seg = ' · '.join(f"{vp.STAGES.get(s['stage'], s['stage'])} {s['seconds']:.1f}s" for s in d['attempt'].get('segments') or [])
            if seg: notes.append('◎ 各段：' + seg)
            return vp.record_manager(plan, dict(world=world), [], notes), 'plan'
        s = d['state']
        if kind == 'reach':
            root.configure(cursor='watch'); root.update_idletasks()
            try: s = reach_state(s, model, policy, reach_cache)
            finally: root.configure(cursor='')
        world = s['world'] if s['world'] is not None else d['world']
        if s['hide_target']: world = [o for o in world if o.get('id') != cid]
        s = dict(s, world=world)
        m = vp.state_manager(dict(q_start=run['rows'][cid][0]['q_start']), dict(world=world), [], [head[0]], s)
        m.display_notes = head + s['lines'] + ['◎ 两侧挡板、顶盖（低层箱还有它前面的升降零件）画成半透明；Ctrl+点击零件可切换']
        m.display_camera = s.get('camera')
        return m, 'state'

    # --- window ------------------------------------------------------------------------------------------------
    bar = ttk.Frame(root); bar.pack(side='top', fill='x', padx=6, pady=(6, 0))
    ttk.Label(bar, text='组').pack(side='left', padx=(0, 4))
    run_titles = {k: runs[k]['title'] for k in runs}
    run_var = tk.StringVar(value=run_titles[state['run']])
    rbox = ttk.Combobox(bar, textvariable=run_var, values=list(run_titles.values()), state='readonly', width=46); rbox.pack(side='left')
    ttk.Label(bar, text='视图').pack(side='left', padx=(12, 4))
    view_var = tk.StringVar()
    vbox = ttk.Combobox(bar, textvariable=view_var, values=[], state='readonly', width=92); vbox.pack(side='left')
    body = ttk.Frame(root); body.pack(fill='both', expand=True)
    face = tk.Canvas(body, width=300, bg='#101a25', highlightthickness=0); face.pack(side='left', fill='y', padx=(6, 0), pady=6)
    holder = ttk.Frame(body); holder.pack(side='left', fill='both', expand=True)

    def draw_face():
        run = runs[state['run']]; face.delete('all')
        h = max(face.winfo_height(), 600); w = 300
        layers = max(s['layer'] for s in run['stack']); cols = max(s['column'] for s in run['stack'])
        top, bottom, left = 72, 70, 58; cell_h = (h - top - bottom) / layers; cell_w = (w - left - 8) / cols
        face.create_text(8, 8, anchor='nw', fill='#e2ecf4', text='整面箱位图（面向箱堆看）', font=('Noto Sans CJK SC', 11, 'bold'))
        face.create_text(8, 28, anchor='nw', fill='#9fb2c4', text='点箱子看三维；点这里看总览', font=('Noto Sans CJK SC', 9))
        face.tag_bind(face.create_rectangle(0, 0, w, 46, outline='', fill=''), '<Button-1>', lambda e: select(None))
        for spec in run['stack']:
            status, short, detail, _ = carton_status(run, spec)
            # Seen from the robot facing the stack (base -X): base -Y (C1, panel 072) on the left, +Y (C3, panel 341) on the right.
            c = spec['column'] - 1
            x0 = left + c * cell_w + 2; y0 = top + (layers - spec['layer']) * cell_h + 2
            sel = state['carton'] == spec['id']
            r = face.create_rectangle(x0, y0, x0 + cell_w - 4, y0 + cell_h - 4, fill=COLOURS[status],
                                      outline='#ffffff' if sel else '#0b1219', width=3 if sel else 1)
            t = face.create_text(x0 + (cell_w - 4) / 2, y0 + (cell_h - 4) / 2, text=f"C{spec['column']}\n{short}", fill='#0b1219' if status in ('TRANSVERSE', 'LONGITUDINAL', 'ON_TOP') else '#ffffff',
                                 font=('Noto Sans CJK SC', 8), justify='center', width=cell_w - 8)
            if spec['id'] in run['rows'] and status not in ('BLOCKED',):
                for item in (r, t): face.tag_bind(item, '<Button-1>', lambda e, cid=spec['id']: select(cid))
        for layer in range(1, layers + 1):
            spec = next(s for s in run['stack'] if s['layer'] == layer)
            above = (spec['centre'][2] - spec['extent_m'][2] / 2 - (run.get('floor_z') or -0.789)) * 1000
            y = top + (layers - layer + .5) * cell_h
            face.create_text(left - 4, y, anchor='e', fill='#c8d6e2', text=f"L{layer}\n{above:.0f}mm", font=('Noto Sans CJK SC', 8), justify='right')
        y = h - bottom + 8
        for i, k in enumerate(('TRANSVERSE', 'LONGITUDINAL', 'NOT_UNLOADED', 'ON_TOP', 'BLOCKED', 'SKIPPED')):
            x = 8 + (i % 2) * 145; yy = y + (i // 2) * 18
            face.create_rectangle(x, yy, x + 12, yy + 12, fill=COLOURS[k], outline='')
            face.create_text(x + 17, yy + 6, anchor='w', fill='#c8d6e2', text=STATUS_CN[k], font=('Noto Sans CJK SC', 8))
        face.create_text(left, top - 4, anchor='sw', fill='#9fb2c4', text='← −Y（侧板 072）   +Y（侧板 341）→', font=('Noto Sans CJK SC', 8))

    face.bind('<Configure>', lambda e: draw_face())

    def select(cid, k=None):
        state['carton'] = cid; draw_face(); show(k)

    def show(k=None):
        run = runs[state['run']]; cid = state['carton']
        chain_tl = None
        if cid is None:
            titles = ['整面总览'] + (['▶ 连续抓放回放（相邻两箱衔接 · 升降随动 · 时间线）'] if run.get('chain') else [])
            k = 0 if k is None else max(0, min(int(k), len(titles) - 1))
            if k == 0:
                manager, kind = overview_manager(run), 'overview'
            else:
                manager, chain_tl = chain_view(run); kind = 'chain'
        else:
            views = views_of(run, cid); titles = [v[0] for v in views]
            k = default_view(run, cid) if k is None else max(0, min(int(k), len(views) - 1))
            manager, kind = carton_manager(run, cid, k)
        vbox.configure(values=titles); view_var.set(titles[k]); state['view'] = k
        key = vp.layout_key(manager)
        viewer = state['viewer']

        def camera_for():
            if kind == 'overview': return OVERVIEW_CAMERA
            if kind == 'chain': return CHAIN_CAMERA
            if kind == 'plan' and tv.plan_a(manager.plan) is not None: return vp.PLAN_A_CAMERA
            spec = next(s for s in run['stack'] if s['id'] == cid)
            return getattr(manager, 'display_camera', None) or carton_camera(spec)
        def wire_for():
            if kind in ('overview', 'chain'): return set()
            spec = next(s for s in run['stack'] if s['id'] == cid)
            return see_through(getattr(manager, 'scene', {}).get('world') if isinstance(getattr(manager, 'scene', None), dict) else None, spec)
        if viewer is not None and kind not in ('plan', 'chain') and state['kind'] not in ('plan', 'chain') and state['key'] == key:
            # Same lift: swap the shown content in place (no STEP reload); a new carton or the overview moves the camera.
            state['manager'].__dict__.clear(); state['manager'].__dict__.update(manager.__dict__)
            viewer._task_sig = None; viewer._sig = None
            if hasattr(viewer, 'vis'):
                for g in (GROUP_ROBOT, GROUP_STEP): viewer.vis[g].set(kind != 'overview')
            if hasattr(viewer, 'wire'): viewer.wire.clear(); viewer.wire.update(wire_for())
            if hasattr(viewer, 'reset_view') and (state.get('shown') != cid or getattr(manager, 'display_camera', None)):
                viewer.default_camera = camera_for(); viewer.reset_view(draw=False)
            viewer.refresh(); viewer.draw()
            state.update(kind=kind, shown=cid)
            return
        if viewer is not None:
            viewer.destroy(); state['viewer'] = None
        root.title(f"三维仿真环境 · 整面分层卸箱仿真 2026-12-09 · {run['title']}" + (f" · {cid}" if cid else ' · 总览') + '（只读，不连接设备）')
        viewer = make_scene_view(holder, config=config, planner=planner, model=model, manager=manager, backend=SimpleNamespace(joint=None), standalone=True)
        if hasattr(viewer, 'reset_view'):
            viewer.default_camera = camera_for(); viewer.reset_view(draw=False)
        if hasattr(viewer, 'wire'): viewer.wire.update(wire_for())
        viewer.pack(fill='both', expand=True, padx=6, pady=6)
        if kind == 'chain':
            fcp.install(viewer, manager, chain_tl, *chain_mechanism())
        viewer.load()
        if kind == 'overview' and hasattr(viewer, 'vis'):
            for g in (GROUP_ROBOT, GROUP_STEP): viewer.vis[g].set(False)
        state.update(viewer=viewer, manager=manager, key=key, kind=kind, shown=cid)
        if args.screenshot is None and kind in ('plan', 'chain'):
            def autoplay(tries=0):
                v = state['viewer']
                if v is not viewer: return
                if getattr(v, 'display', None) is not None: v.play_plan()
                elif tries < 600: root.after(200, lambda: autoplay(tries + 1))
            root.after(1500, autoplay)

    def run_changed(_):
        state['run'] = next(k for k, t in run_titles.items() if t == run_var.get())
        if state['carton'] not in runs[state['run']]['rows']: state['carton'] = None
        draw_face(); show()
    rbox.bind('<<ComboboxSelected>>', run_changed)
    vbox.bind('<<ComboboxSelected>>', lambda _: show(list(vbox['values']).index(view_var.get())))

    def tick():
        try:
            if not root.winfo_exists(): return
            if state['viewer'] is not None: state['viewer'].refresh()
            root.after(200, tick)
        except tk.TclError: pass
    if args.carton and args.carton in runs[state['run']]['rows']: state['carton'] = args.carton
    root.update_idletasks(); draw_face(); show(args.view); tick()
    if args.screenshot is None:
        root.mainloop(); return
    import time

    def settle():
        viewer = state['viewer']; deadline = time.monotonic() + 180
        while getattr(viewer, 'display', None) is None and getattr(viewer, '_loading', True) is not False and time.monotonic() < deadline:
            root.update(); time.sleep(.05)
        while getattr(viewer, '_loading', False) and time.monotonic() < deadline:
            root.update(); time.sleep(.05)
        for _ in range(20): root.update(); time.sleep(.05)

    from PIL import ImageGrab, ImageTk
    for shot in args.shots:
        run_key, cid, k, at = (shot.split(':') + ['', '', ''])[:4]
        state['run'] = run_key; run_var.set(run_titles[run_key])
        state['carton'] = None if cid in ('', 'overview') else cid
        draw_face(); show(int(k) if k else None); settle()
        if state['kind'] in ('plan', 'chain'):
            viewer = state['viewer']; viewer.motion.sync(state['manager']); total = viewer.motion.timeline.total
            viewer.motion.mode = 'PLAYBACK'
            viewer.motion.seek(float(at) if at else total * .5); viewer.motion.playing = False; viewer._motion_changed()
            for _ in range(8): root.update(); time.sleep(.03)
        target = args.screenshot.with_name(f"{args.screenshot.stem}-{run_key}-{cid or 'overview'}-v{state['view']}" + (f"-t{at}" if at else '') + '.png')
        image = getattr(state['viewer'], 'photo', None)
        if image is not None:
            ImageTk.getimage(image).convert('RGB').save(target)
            x, y = face.winfo_rootx(), face.winfo_rooty()
            try:
                ImageGrab.grab((x, y, x + face.winfo_width(), y + face.winfo_height())).save(target.with_name(target.stem + '-map.png'))
            except Exception as e:
                print('map grab failed', e)
            print(target, '|', view_var.get())
    root.destroy()


if __name__ == '__main__':
    main()
