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
pose on the belt; a plan B result names why plan A failed, and its plan A failure
states can be shown one by one (selector "视图"): the world at that group's H_sync
(plan A's own registered scene), the robot at the recorded failing joints (endpoint
precheck, posture gate, segment start, straight line that could not be planned) with
the colliding robot link and part drawn red, or, for a receiver-fit failure, a sketch
of the carton in plan A's attitude over the usable belt rectangle. Given a folder of
record folders, a selector switches between them.

Display only: no device import or connection, no permit, no motion or valve
command exists in this path. A plan shown here is the record's planning result,
not robot feedback and not physical acceptance. ``--screenshot`` writes PNG
frames at the given playback times and exits (needs a display or xvfb-run); with
``--view`` it writes the given views instead (0 = plan playback, 1.. = plan A failure
states) and ``--all-failures`` writes every failure state of every record.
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
# A plan A failure state: the arm, the raised lift parts and the belt seen past the camera mast (compared 2026-12-08:
# from azimuth 250 the mast hides the scissor-end parts link_2 hits; 200 shows them).
FAILURE_CAMERA = dict(lookat=(-.2, -.1, .35), distance=1.8, azimuth=200., elevation=-30.)
STAGES = {'approach': '接近', 'contact': '接触', 'detach': '脱离', 'transfer': '转运', 'withdraw': '退离', 'return_empty': '空载返回',
          'release': '释放位', 'candidates': '候选', 'approach_line': '接近直线', 'search': '候选搜索'}
LINK_NAMES = {'base_link': '底座 base_link', 'link_1': '转台 link_1', 'link_2': '大臂 link_2', 'link_3': '小臂 link_3',
              'link_4': '腕 link_4', 'link_5': '腕 link_5', 'link_6': '法兰 link_6'}
ROLE_NAMES = {'LIFT_TOP': '随升降升起', 'BELT_INCLINED': '斜带·随升降', 'BELT_SLIDER': '滑台·随升降', 'LIFT_INTERIOR': '升降内部', 'FIXED': '固定'}
GATE_NAMES = {'approach_upper_arm_gate': '上臂门', 'approach_arm_facing_gate': '朝向门', 'UPPER_ARM_GATE': '上臂门', 'ARM_FACING_GATE': '朝向门'}
SEGMENTS = ('approach', 'contact', 'detach', 'transfer', 'withdraw', 'return_empty')
Q_RE = re.compile(r'"q":\s*\[([^\]]+)\]')
GHOST_RGBA = [1., .23, .19, .42]; GOAL_RGBA = [1., .84, .4, 1.]; USABLE_RGBA = [.35, .9, .5, 1.]; BELT_RGBA = [.78, .49, 1., 1.]
RELEASED_RGBA = [.48, .85, .56, .92]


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


def strategy_records(folder):
    """Every ``*-release-strategy.json`` of a record (one per searched target)."""
    return [json.loads(Path(f).read_text()) for f in sorted(glob.glob(str(folder/'*-release-strategy.json')))]


def short_id(key):
    return str(key).replace('site_layout_layout_', '')


def part_label(key, index):
    """Readable name of a robot link, tool part, STEP part or task-scene object of a failure pair."""
    if key in LINK_NAMES: return LINK_NAMES[key]
    o = index.get(key)
    if o is not None and o.get('category') == 'site_layout_cad':
        name = (o.get('name') or '').lstrip('_').split('^')[0]
        return f"{short_id(key)} {name[:30]} · {ROLE_NAMES.get(o.get('role'), o.get('role') or '固定')}"
    if o is not None: return f"{o.get('category', '')} {key}"
    if str(key).endswith('_lip'): return '吸盘唇 ' + str(key)
    if str(key).startswith('part_'): return '吸具 ' + str(key)
    return str(key)


def _q(text):
    m = Q_RE.search(text or '')
    return [float(x) for x in m.group(1).split(',')] if m else None


def _same_q(a, b):
    return a is not None and b is not None and np.allclose(np.asarray(a, float), np.asarray(b, float), atol=1e-6)


def _flange(model, q):
    return np.asarray(getattr(model, 'world_from_base', np.eye(4)), float) @ model.frames(np.asarray(q, float))['link_6']


def _native(cdir, segment):
    f = cdir/f'{segment}-native.json'
    return json.loads(f.read_text()) if f.is_file() else None


def _flange_from_tcp(request):
    M = request.get('flange_from_task_tcp') or (request.get('identity') or {}).get('flange_from_task_tcp')
    return np.asarray(M, float) if M is not None else np.eye(4)


CARRIED_RGBA = [1., .35, .3, .55]; LINE_RGBA = [1., .84, .4, 1.]; NEED_RGBA = [1., .55, .2, 1.]


def _plain(text):
    """A failure reason with the escapes of its nested JSON removed (pairs, joints and numbers of inner reasons readable)."""
    return str(text or '').replace('\\', '')


def _pair(text):
    m = PAIR.search(_plain(text))
    return list(m.groups()) if m else None


Q_ANY = re.compile(r"""["'](?:q|q_rad)["']:\s*\[([^\]]+)\]""")


def _q_any(text):
    m = Q_ANY.search(_plain(text))
    return [float(x) for x in m.group(1).split(',')] if m else None


def _number(text, key):
    m = re.search(r"""["']""" + key + r"""["']:\s*([-\d.eE]+)""", _plain(text))
    return float(m.group(1)) if m else None


def robot_part(key):
    """A robot link or a tool part (not a STEP part, not a carton)."""
    key = str(key)
    return key in LINK_NAMES or (key.startswith('part_') and not key.startswith('site_layout'))


def pair_others(pair, target):
    """(members of a pair other than the target, the one named in a title: the environment object first)."""
    others = [p for p in pair or () if p != target]
    return others, next((p for p in others if not robot_part(p)), others[0] if others else None)


def detach_profiles(reason):
    """[(profile, reason)] of a ``detach:ALL_PROFILES_REJECTED:[...]`` reason (the list may be cut short)."""
    text = str(reason or '').split('ALL_PROFILES_REJECTED:', 1)
    if len(text) < 2: return []
    try:
        return [(x.get('profile'), str(x.get('reason'))) for x in json.loads(text[1])]
    except ValueError:
        return [(m.group(1), m.group(2)) for m in re.finditer(r'"profile":\s*"(\w+)",\s*"reason":\s*"((?:[^"\\]|\\.)*)', text[1])]


def _profile_file(cdir, profile, stem, suffix):
    """The record of a detach profile: ``detach-native.json`` for OUTWARD, ``detach-<profile>-native.json`` else."""
    tag = '' if profile in (None, 'OUTWARD') else '-' + str(profile).lower()
    return cdir/f'{stem}{tag}{suffix}'


def carried_pose(cdir, model, q, box):
    """Pose of the target carton carried rigidly from the planned contact to joints ``q`` (contact native goal), or None."""
    c = _native(cdir, 'contact')
    if c is None or box is None or (c.get('request') or {}).get('goal_pose') is None: return None
    F_contact = np.asarray(c['request']['goal_pose'], float) @ np.linalg.inv(_flange_from_tcp(c['request']))
    return _flange(model, q) @ np.linalg.inv(F_contact) @ np.asarray(box['pose'], float)


def line_reach(model, q0, F0, F1, steps=120):
    """How far a straight flange line from ``F0`` to ``F1`` (fixed orientation of ``F1``) can be followed by a continuous
    numeric IK from ``q0`` inside the official joint limits: dict(fraction, q, joint (index at a limit or None),
    limit_deg, why: LIMIT | JUMP (the next point needs another IK branch) | OUT_OF_REACH | None = the whole line).
    Display only (the planner's own Pilz LIN result decides)."""
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
    lim = np.asarray(model.robot.joint_limits, float); W = np.asarray(getattr(model, 'world_from_base', np.eye(4)), float)
    R1 = np.asarray(F1, float)[:3, :3]; p0, p1 = np.asarray(F0, float)[:3, 3], np.asarray(F1, float)[:3, 3]
    q = np.clip(np.asarray(q0, float), lim[:, 0], lim[:, 1]); last = dict(fraction=0., q=q.copy(), joint=None, limit_deg=None, why=None)
    for k in range(1, steps + 1):
        f = k / steps; target = p0 + f * (p1 - p0)

        def res(x):
            F = W @ model.frames(x)['link_6']
            return np.r_[F[:3, 3] - target, .1 * Rotation.from_matrix(F[:3, :3].T @ R1).as_rotvec()]
        r = least_squares(res, q, bounds=(lim[:, 0], lim[:, 1]), xtol=1e-12, ftol=1e-12, max_nfev=200)
        jump = np.max(np.abs(r.x - q)) > .35
        if np.linalg.norm(r.fun[:3]) > 2e-4 or np.linalg.norm(r.fun[3:]) > 2e-4 or jump:
            at = np.flatnonzero((r.x - lim[:, 0] < 2e-3) | (lim[:, 1] - r.x < 2e-3))
            if len(at) == 0:
                at = np.flatnonzero((q - lim[:, 0] < 5e-3) | (lim[:, 1] - q < 5e-3))
            if len(at):
                j = int(at[0]); last.update(joint=j, limit_deg=float(np.rad2deg(lim[j, 0] if q[j] - lim[j, 0] < lim[j, 1] - q[j] else lim[j, 1])), why='LIMIT')
            else:
                last.update(why='JUMP' if jump else 'OUT_OF_REACH')
            return last
        q = r.x; last = dict(fraction=f, q=q.copy(), joint=None, limit_deg=None, why=None)
    return last


def candidate_failure_states(gdir, target, candidates, failures, world, layout, head, h_m, box_of=None, model=None, config=None, plan='方案 A'):
    """The failure states of one searched candidate set (a plan A H_sync group, or a plan B search): (states, reasons).

    ``failures`` are dict(stage, code, candidate, reason); candidate folders are ``<gdir>/<target>-<k>``. Sources: each
    candidate's endpoint-precheck.json, the failure reasons, the failed segment's native request/result, the release
    region screens and line checks of a rejected detach profile (all the record's own); joints of a reached straight
    pull are a display-only continuation (``line_reach``)."""
    box_of = box_of or {}
    tname = '-'.join(str(target).split('-')[-2:]) if target else '?'
    index = {o['id']: o for o in world or ()}
    group_states, group_reasons = [], []
    clearance = ((((config or {}).get('pair_clearance') or {}).get('clearance_m')),
                 (((config or {}).get('tool_robot_clearance') or {}).get('clearance_m')))   # every pair / tool vs robot

    def add(kind, title, q=None, hits=(), lines=(), decor=(), labels=(), final=False, hide_target=False, q_source=None, key=None):
        st = dict(kind=kind, title=title, final=final, target=target, layout=layout, world=world, q=q, hits=list(hits),
                  decor=list(decor), labels=list(labels), lines=[head] + list(lines), hide_target=hide_target,
                  q_source=q_source or '记录里的关节角（规划数据，不是实测）', camera=None, h_m=h_m, key=key)
        group_states.append(st); return st

    for k in candidates or []:
        cdir = gdir/f'{target}-{k}'
        pre = json.loads((cdir/'endpoint-precheck.json').read_text()) if (cdir/'endpoint-precheck.json').is_file() else []
        for r in pre:
            pair = (r.get('failure') or {}).get('pair')
            if r.get('q') is not None and pair:
                stage = STAGES.get(r.get('stage'), r.get('stage'))
                add('COLLISION', f"{stage}位（终态预检）撞 {short_id(pair[0])} ↔ {short_id(pair[1])}", q=r['q'],
                    hits=[(p, part_label(p, index)) for p in pair],
                    lines=[f"◎ 碰撞：{part_label(pair[0], index)} ↔ {part_label(pair[1], index)}"
                           f"（{(r.get('failure') or {}).get('reason', '')}，要求间隙 {1000 * float((r.get('failure') or {}).get('required_pair_clearance_m', 0)):.1f} mm）",
                           f"◎ 来源：候选 {k} 的终态预检 endpoint-precheck.json，{stage}位的一个 IK 分支（结论 {r.get('conclusion')}）"],
                    key=('pre', k, r.get('stage'), tuple(np.round(r['q'], 6))))
        for r in pre:
            gate = GATE_NAMES.get(r.get('stage'), r.get('stage'))
            for x in r.get('removed') or []:
                angle = x.get('upper_from_up_deg')
                add('GATE', f"{gate}去掉的 IK 分支（上臂离竖直 {angle:.0f}°）" if angle is not None else f"{gate}去掉的 IK 分支",
                    q=x['q'], lines=[f"◎ 姿态门：{gate}去掉这个 IK 分支" + (f"：上臂离竖直 {angle:.1f}°，门限 {r.get('max_from_vertical_deg', 45)}°" if angle is not None else ''),
                                     f"◎ 来源：候选 {k} 的终态预检 endpoint-precheck.json（{r.get('stage')}）"],
                    key=('gate', k, tuple(np.round(x['q'], 6))))
    for f in failures or []:
        group_reasons.append(f)
        reason = f.get('reason') or ''; stage = f.get('stage'); k = f.get('candidate')
        gate = re.search(r'"gate":\s*"(\w+)"', reason)
        code_line = (f"★ 最终原因：{STAGES.get(stage, stage)} {f.get('code')} · "
                     + re.sub(r'[\[{].*', '', reason).rstrip(':')[:110] + (f'（{gate.group(1)}）' if gate else ''))
        if 'POSTURE_GATE_REJECTED' in reason:
            q = _q(reason)
            same = next((s for s in group_states if s['kind'] == 'GATE' and _same_q(s['q'], q)), None)
            if same is None:
                m = re.search(r'"upper_from_up_deg":\s*([-\d.eE]+)', reason)
                same = add('GATE', f"接近位姿目标被姿态门拒绝（上臂离竖直 {float(m.group(1)):.0f}°）" if m else '接近位姿目标被姿态门拒绝', q=q)
            same.update(final=True); same['lines'].append(code_line)
            continue
        if 'ARM_FACING_REACH_OVER_STATE' in reason:
            facing, limit = _number(reason, 'arm_facing_deg'), _number(reason, 'max_arm_facing_deg')
            add('GATE', f"{STAGES.get(stage, stage)}路径上手腕绕到机械臂背后（朝向 {facing:.0f}°）" if facing is not None else '朝向门拒绝',
                q=_q_any(reason), final=True,
                lines=[f"◎ 朝向门：{STAGES.get(stage, stage)}路径上的一个状态，手腕中心离机械臂正前方 {facing:.1f}°（超过 90° = 从机械臂背后够）"
                       + (f"，这条路径最大 {limit:.0f}°" if limit is not None else '') + '；机器人画在该状态', code_line])
            continue
        if k is None or stage in ('search', 'candidates'):
            other = re.search(r'与 (\S+?) 的模型包络重叠 ([\d.]+) mm', reason)
            hits = [(target, '目标箱 ' + tname)] + ([(other.group(1), f"重叠的箱 {'-'.join(other.group(1).split('-')[-2:])} · {other.group(2)} mm")] if other else [])
            add('NO_SEARCH', '没搜索候选：' + reason.split(':')[0][:40], hits=hits, final=True,
                q_source='观测起点 q_start（这一步没有机器人状态）',
                lines=[code_line, f'◎ 目标的保守包络和别的箱子重叠，{plan} 没搜索候选和路径；机器人画在 q_start'])
            continue
        if stage == 'release':
            add('RELEASE', '释放位不合：' + reason.split(':')[1][:40] if ':' in reason else reason[:40], final=True,
                q_source='观测起点 q_start（释放位检查没有机器人状态）', lines=[code_line])
            continue
        cdir = gdir/f'{target}-{k}'
        if 'ALL_PROFILES_REJECTED' in reason and model is not None:
            made = detach_profile_states(add, cdir, target, tname, k, reason, code_line, index, box_of, model, clearance)
            if made: continue
        if stage == 'approach' and approach_graze_state(add, cdir, k, index, model, code_line):
            continue
        segment = 'withdraw' if 'withdraw:' in reason else stage
        d = _native(cdir, segment)
        if d is None:
            add('INFO', f"{STAGES.get(stage, stage)} {f.get('code')}", final=True, lines=[code_line, f'◎ 没找到 {segment}-native.json，机器人画在 q_start'],
                q_source='观测起点 q_start（没有该段的记录）')
            continue
        req, res = d.get('request') or {}, d.get('result') or {}
        q = req.get('q_start'); status = str(res.get('status'))
        pair = (res.get('failure') or {}).get('pair')
        if pair is None:
            m = PAIR.search(reason); pair = list(m.groups()) if m else None
        seg = STAGES.get(segment, segment)
        if pair:
            same = next((s for s in group_states if s['kind'] == 'COLLISION' and _same_q(s['q'], q)), None)
            where = '该段起点（上一段的终点）' if 'START' in status else '该段'
            text = f"◎ {seg}段 {status}：{where}撞 {part_label(pair[0], index)} ↔ {part_label(pair[1], index)}（来源 {segment}-native.json）"
            if same is not None:
                same.update(final=True); same['lines'] += [text, code_line]
            else:
                add('COLLISION', f"{seg}段起点撞 {short_id(pair[0])} ↔ {short_id(pair[1])}", q=q,
                    hits=[(p, part_label(p, index)) for p in pair], final=True, lines=[text, code_line])
            continue
        decor, labels, extra, hide = [], [], [], False
        goal = np.asarray(req['goal_pose'], float) if req.get('goal_pose') is not None else None
        if goal is not None:
            decor.append(('sphere', goal[:3, 3], .012, GOAL_RGBA)); labels.append((goal[:3, 3] + [0, 0, .04], f'{seg}直线的目标 TCP'))
            if model is not None and q is not None:
                try:
                    tcp = _flange(model, q) @ _flange_from_tcp(req)
                    decor.append(('line', tcp[:3, 3], goal[:3, 3], .003, GOAL_RGBA))
                    extra.append(f"◎ 黄线 = 规划不出的直线：TCP 从当前位置到目标 {1000 * np.linalg.norm(goal[:3, 3] - tcp[:3, 3]):.0f} mm")
                except Exception as e:
                    extra.append(f'◎ 当前 TCP 算不出：{type(e).__name__}: {e}')
        if segment in ('withdraw', 'return_empty') and model is not None and q is not None and target in box_of:
            c = _native(cdir, 'contact')
            if c is not None and (c.get('request') or {}).get('goal_pose') is not None:
                F_contact = np.asarray(c['request']['goal_pose'], float) @ np.linalg.inv(_flange_from_tcp(c['request']))
                G = _flange(model, q) @ np.linalg.inv(F_contact)
                b = box_of[target]; pose = G @ np.asarray(b['pose'], float)
                decor.append(('box', pose, np.asarray(b['size_m'], float) / 2, RELEASED_RGBA)); hide = True
                labels.append((pose[:3, 3] - [0, 0, .09], '已释放的箱（画在释放位、落带前）'))
                extra.append('◎ 绿色箱 = 释放时的箱位（吸具接触时的相对位姿搬到释放位；落到横带后的位置没有记录）')
        pre = json.loads((cdir/'endpoint-precheck.json').read_text()) if (cdir/'endpoint-precheck.json').is_file() else []
        no_ik = next((r for r in pre if r.get('stage') == segment and str(r.get('conclusion', '')).startswith('IK_NOT_FOUND')), None)
        if no_ik is not None:
            seeds = (no_ik.get('ik') or {}).get('seeds')
            st = add('NO_IK', f"{seg}位没有逆解（{seeds} 个种子）", q=q, decor=decor, labels=labels, final=True,
                     lines=[f"◎ 终态预检：{seg}位 {seeds} 个种子都没有逆解（{no_ik.get('conclusion')}），"
                            f"{seg}段的 Pilz/OMPL 在预算内也没找到路径（{status}）；机器人画在该段起点，黄球 = {seg}位的 TCP 目标",
                            *extra, code_line])
            if goal is not None: st['reach_goal'] = goal @ np.linalg.inv(_flange_from_tcp(req))
            continue
        attempts = len(((res.get('lin_retry') or {}).get('attempts')) or ())
        add('NO_PATH', f"{seg}直线规划不出（{status}）", q=q, decor=decor, labels=labels, final=True, hide_target=hide,
            lines=[f"◎ {seg}段：{'Pilz LIN ' + str(attempts) + ' 档速度都' if attempts else ''} {status}，原生没给碰撞对；机器人画在该段起点",
                   *extra, code_line])
    return group_states, group_reasons


def approach_graze(cdir):
    """The approach sent-path audit's first shortfall of one candidate (approach-sent-check.json), or None."""
    f = cdir/'approach-sent-check.json'
    if not f.is_file(): return None
    sc = json.loads(f.read_text())
    pf = sc.get('path_failure') or sc.get('failure')
    return pf if pf and pf.get('pair') and pf.get('q_rad') is not None else None


def approach_graze_state(add, cdir, k, index, model, code_line):
    """The state where the planned approach (Pilz direct from the observation start) first lost the clearance in the
    sent-path audit, with the TCP trace of that path; the OMPL retry of the same goal then ran out of budget. Returns
    True when drawn. Display only (the record's own joints and probe path)."""
    pf = approach_graze(cdir)
    if pf is None: return False
    pair = pf['pair']; d = pf.get('surface_distance_m'); need = pf.get('required_pair_clearance_m')
    decor, labels, extra = [], [], []
    probe = cdir/'approach-probe-path.npy'; nat = _native(cdir, 'approach')
    if model is not None and probe.is_file() and nat is not None:
        try:
            P = np.load(probe); ftcp = _flange_from_tcp(nat.get('request') or {})
            idx = np.unique(np.linspace(0, len(P) - 1, min(len(P), 80)).astype(int))
            pts = [(_flange(model, P[i]) @ ftcp)[:3, 3] for i in idx]
            for a, b in zip(pts[:-1], pts[1:]): decor.append(('line', a, b, .003, LINE_RGBA))
            labels.append((pts[0] + [0, 0, .04], '接近起点（观测起点）')); labels.append((pts[-1] + [0, 0, .04], '预接触位'))
            extra.append(f'◎ 黄线 = 接近段发送路径上 TCP 走过的轨迹（{len(P)} 个审核状态取 {len(idx)} 个），从观测起点到预接触位')
        except Exception as e:
            extra.append(f'◎ 轨迹画不出：{type(e).__name__}: {e}')
    j = np.degrees(np.asarray(pf['q_rad'], float))
    add('COLLISION', f"接近路径擦 {short_id(pair[1])}（{1000 * d:.4f} mm）" if d is not None else f"接近路径撞 {short_id(pair[1])}",
        q=pf['q_rad'], hits=[(p, part_label(p, index)) for p in pair], decor=decor, labels=labels, final=True,
        q_source='记录里的关节角：接近段发送路径审核停下的状态（规划数据，不是实测）',
        lines=[f"◎ 接近段（从观测起点直连）规划出来了，发送路径审核在这个状态：{part_label(pair[0], index)} ↔ {part_label(pair[1], index)} "
               f"间隙 {1000 * d:.4f} mm < 要求 {1000 * float(need or 0):.4f} mm（审核在第一次不够的状态停下，往前更近）；J1 {j[0]:.0f}°",
               '◎ 同一目标改用 OMPL 避让搜索，5 s 预算内没找到（NATIVE_SOLVER_BUDGET_EXHAUSTED）',
               f'◎ 来源：候选 {k} 的 approach-sent-check.json、approach-probe-path.npy', *extra, code_line],
        key=('approach_graze', k, tuple(np.round(pf['q_rad'], 6))))
    return True


def detach_profile_states(add, cdir, target, tname, k, reason, code_line, index, box_of, model, clearance):
    """One state per rejected detach profile: the carried carton where its transfer line first lost the clearance,
    the audited loaded state that collided, or the straight pull as far as continuous IK follows it. Returns the
    number of states made (0 = none could be drawn)."""
    box = box_of.get(target); made = 0
    tool_robot_clearance = clearance[1] if isinstance(clearance, tuple) else None
    clearance = clearance[0] if isinstance(clearance, tuple) else clearance
    profiles = detach_profiles(reason)

    def lin_reach_state(native, seg_key, pname, head, extra=''):
        """The straight segment of ``native`` as far as continuous IK follows it (display only); False when not drawable."""
        seg = STAGES.get(seg_key, seg_key)
        req = json.loads(native.read_text()).get('request') or {}
        if req.get('q_start') is None or req.get('goal_pose') is None: return False
        q0 = np.asarray(req['q_start'], float); ftcp = _flange_from_tcp(req)
        F0 = _flange(model, q0); F1 = np.asarray(req['goal_pose'], float) @ np.linalg.inv(ftcp)
        reach = line_reach(model, q0, F0, F1)
        length = float(np.linalg.norm(F1[:3, 3] - F0[:3, 3]))
        tcp0, goal = (F0 @ ftcp)[:3, 3], np.asarray(req['goal_pose'], float)[:3, 3]
        decor = [('line', tcp0, goal, .003, LINE_RGBA), ('sphere', goal, .012, GOAL_RGBA)]
        labels = [(goal + [0, 0, .04], f'{seg}直线的目标 TCP')]
        pose = carried_pose(cdir, model, reach['q'], box) if seg_key != 'withdraw' else None; hide = False
        if pose is not None:
            decor.append(('box', pose, np.asarray(box['size_m'], float) / 2, CARRIED_RGBA)); hide = True
        released = carried_pose(cdir, model, q0, box) if seg_key == 'withdraw' else None
        if released is not None:     # the withdraw starts after the release: the carton where it was let go
            decor.append(('box', released, np.asarray(box['size_m'], float) / 2, RELEASED_RGBA)); hide = True
            labels.append((released[:3, 3] - [0, 0, .09], '已释放的箱（画在释放位、落带前）'))
        joint = {'LIMIT': f"，J{(reach['joint'] or 0) + 1} 到 {reach['limit_deg'] or 0:.0f}° 限位", 'JUMP': '，再往前要换逆解分支（关节突变）',
                 'OUT_OF_REACH': '，再往前没有连续逆解（伸到头或奇异）'}.get(reach.get('why'), '')
        attempts = len((((json.loads(native.read_text()).get('result') or {}).get('lin_retry') or {}).get('attempts')) or ())
        whole = reach['fraction'] >= 1. - 1e-9
        add('LIN_REACH', f"{pname}：{seg}{extra}直线" + ('数值逆解能走完（规划仍失败）' if whole else f"只能走到 {100 * reach['fraction']:.0f}%{joint}"),
            q=reach['q'].tolist(), decor=decor, labels=labels,
            final=True, hide_target=hide, q_source=f'沿{seg}直线的连续数值逆解（显示用，不是规划结果）',
            lines=[head, f"◎ {seg}{extra}直线 {1000 * length:.0f} mm（姿态不变）：Pilz LIN {attempts} 档速度都规划不出（NATIVE_PLANNING_FAILED，来源 {native.name}）",
                   (f"◎ 显示用的连续数值逆解能沿直线走完（不查碰撞），失败原因不在关节限位；机器人画在直线终点" if whole else
                    f"◎ 显示用的连续数值逆解从该段起点沿直线走，只能走到 {100 * reach['fraction']:.0f}%（约 {1000 * length * reach['fraction']:.0f} mm）{joint}；"
                    f"机器人{'和带着的箱' if pose is not None else ''}画在走到的最远处，黄线 = 整条直线"), code_line])
        return True

    for n, (profile, text) in enumerate(profiles):
        plain = _plain(text); pname = profile_name(profile)
        head = f"◎ 候选 {k} · 脱离方案 {n + 1}/{len(profiles)}「{pname}」（{profile}）"
        leg = re.search(r':LEG_(\d+)_OF_(\d+)', plain)
        if leg and 'NATIVE_PLANNING_FAILED' in plain:
            # detach_two_leg_profiles (2026-12-10): the leg whose LIN was not planned.
            native = cdir/f"detach-{str(profile).lower()}-leg{leg.group(1)}-native.json"
            if native.is_file() and lin_reach_state(native, 'detach', pname, head, f"第 {leg.group(1)}/{leg.group(2)} 段"):
                made += 1
            continue
        if plain.startswith('PLAN_A_FREE_RELEASE_NO_RECEIVER_PASSED'):
            # transverse.free_release (2026-12-10): one state per receiver tried.
            try:
                rows = json.loads(plain.split(':', 1)[1])
            except ValueError:
                rows = []
            for row in rows:
                why = _plain(str(row.get('reason') or '')); rec = row.get('record') or ''
                where = f"放到 {short_id(row.get('receiver'))}"
                if 'NATIVE_PLANNING_FAILED' in why and (cdir/f'{rec}-native.json').is_file():
                    made += bool(lin_reach_state(cdir/f'{rec}-native.json', 'transfer', f'{pname} {where}', head))
                elif _pair(why) and _q_any(why):
                    pair = _pair(why); q = _q_any(why); others, other = pair_others(pair, target)
                    pose = carried_pose(cdir, model, q, box) if target in pair else None
                    decor = [('box', pose, np.asarray(box['size_m'], float) / 2, CARRIED_RGBA)] if pose is not None else []
                    add('COLLISION', f"{pname} {where}：撞 {short_id(pair[0])} ↔ {short_id(pair[1])}", q=q,
                        hits=[(p, part_label(p, index)) for p in others], decor=decor, final=True, hide_target=pose is not None,
                        lines=[head, f"◎ {where}：{why[:200]}", code_line]); made += 1
                else:
                    add('INFO', f"{pname} {where}：{why.split(':')[0]}:{(why.split(':') + [''])[1]}", q=None, final=True,
                        lines=[head, f"◎ {where}：{why[:300]}", code_line]); made += 1
            continue
        if 'TRANSFER_LINE' in plain:
            region = _profile_file(cdir, profile, 'release-region', '.json')
            region = cdir/f"release-region-{str(profile).lower()}.json" if not region.is_file() else region
            if not region.is_file(): continue
            rec = json.loads(region.read_text())
            row = next((x for x in rec.get('screened') or () if (x.get('screen') or {}).get('transfer_line')), None)
            if row is None or row.get('q_release') is None: continue
            line = row['screen']['transfer_line']; frac = float(line.get('fraction', 0.)); pair = line.get('pair') or []
            others, other = pair_others(pair, target)
            start = None
            for f in sorted(cdir.glob(f"release-region-transfer-line-{str(profile).lower()}-*-native.json")):
                path = (json.loads(f.read_text()).get('request') or {}).get('probe_path')
                if path and np.allclose(path[-1], row['q_release'], atol=1e-9): start = path[0]; break
            if start is None:
                probe = _profile_file(cdir, profile, 'detach', '-probe-path.npy')
                if probe.is_file(): start = np.load(probe)[-1]
            if start is None: continue
            q0, q1 = np.asarray(start, float), np.asarray(row['q_release'], float); q = q0 + frac * (q1 - q0)
            d = line.get('surface_distance_m')
            tool_robot = any(p in LINK_NAMES for p in pair) and any(robot_part(p) and p not in LINK_NAMES for p in pair)
            need = tool_robot_clearance if tool_robot else clearance
            decor, labels, hide = [], [], False
            pose = carried_pose(cdir, model, q, box)
            if pose is not None:
                decor.append(('box', pose, np.asarray(box['size_m'], float) / 2, CARRIED_RGBA)); hide = True
                labels.append((pose[:3, 3] + [0, 0, .1], f"带着的箱（转运直线 {100 * frac:.1f}% 处）"))
            try:
                ftcp = _flange_from_tcp((_native(cdir, 'contact') or {}).get('request') or {})
                xyz = [(_flange(model, q0 + s * (q1 - q0)) @ ftcp)[:3, 3] for s in np.linspace(0, 1, 25)]
                decor += [('line', xyz[i], xyz[i + 1], .0025, LINE_RGBA) for i in range(len(xyz) - 1)]
            except Exception:
                pass
            who = '带着的箱' if target in pair else ' ↔ '.join(short_id(p) for p in pair)
            add('TRANSFER', f"{pname}：转运直线 {100 * frac:.0f}% 处{who}贴近 {short_id(other)}" if target in pair else
                f"{pname}：转运直线 {100 * frac:.0f}% 处 {who} 间隙不足", q=q.tolist(),
                hits=[(p, part_label(p, index)) for p in others], decor=decor, labels=labels, final=True, hide_target=hide,
                q_source='转运关节直线上按记录比例插值的关节角（规划数据，不是实测）',
                lines=[head,
                       f"◎ 脱离后直接走关节直线到纵带释放点 {row.get('point')}（12-02 规则，不加过渡点）；黄线 = 这条直线的 TCP 轨迹",
                       f"◎ 直线检查在 {100 * frac:.1f}% 处停下：{part_label(pair[0], index) if pair[0] != target else '带着的箱'} ↔ {part_label(pair[1], index) if pair[1] != target else '带着的箱'} 间隙 {1000 * float(d):.2f} mm"
                       + (f"（要求 ≥ {1000 * need:.1f} mm）" if need else '') + '，检查到第一个不够的状态就停，之后可能更近',
                       f"◎ 释放区 {rec.get('points')} 个点都没过（{rec.get('result')}，来源 {region.name}）", code_line])
            made += 1
        elif 'SENT_PATH_REJECTED' in plain and _pair(plain) and _q_any(plain):
            pair = _pair(plain); q = _q_any(plain); others, other = pair_others(pair, target)
            seg = re.search(r'AUDIT:(\w+):SENT_PATH_REJECTED', plain); seg = STAGES.get(seg.group(1), seg.group(1)) if seg else '路径'
            decor, labels, hide = [], [], False
            pose = carried_pose(cdir, model, q, box) if target in pair else None
            if pose is not None:
                decor.append(('box', pose, np.asarray(box['size_m'], float) / 2, CARRIED_RGBA)); hide = True
                labels.append((pose[:3, 3] + [0, 0, .1], '带着的箱'))
            add('COLLISION', f"{pname}：{seg}发送路径审计撞 {short_id(pair[0])} ↔ {short_id(pair[1])}", q=q,
                hits=[(p, part_label(p, index)) for p in others], decor=decor, labels=labels, final=True, hide_target=hide,
                lines=[head, f"◎ {seg}的发送路径审计在这个状态拒绝：{part_label(pair[0], index)} ↔ {part_label(pair[1], index)}"
                       + (f"（位置 {100 * _number(plain, 'fraction'):.0f}% ）" if _number(plain, 'fraction') is not None else ''), code_line])
            made += 1
        elif 'NATIVE_PLANNING_FAILED' in plain and plain.split(':')[0] in ('detach', 'transfer', 'withdraw'):
            seg_key = plain.split(':')[0]
            native = next((f for f in (_profile_file(cdir, profile, seg_key, '-native.json'), _profile_file(cdir, profile, seg_key + '-plan-a', '-native.json'))
                           if f.is_file()), None)       # plan A's loaded transfer LIN: transfer-plan-a-native.json
            if native is not None and lin_reach_state(native, seg_key, pname, head):
                made += 1
    return made


def profile_name(profile):
    """Chinese name of a detach profile (OUTWARD_160MM = the straight pull 10 cm longer than the first 6 cm; the two-leg
    profiles of 2026-12-10)."""
    fixed = {'OUTWARD': '外拉', 'DIAGONAL_45': '斜 45°', 'LIFT_FIRST': '先抬', 'VERTICAL_CLEARANCE': '竖直让位', 'VERTICAL_FULL_HEIGHT': '竖直全高'}
    if profile in fixed: return fixed[profile]
    m = re.fullmatch(r'OUTWARD_(\d+)MM', str(profile))
    if m: return f'外拉（余量 {int(m.group(1)) / 10:g} cm）'
    m = re.fullmatch(r'LATERAL_(\d+)MM_THEN_OUT', str(profile))
    if m: return f'先侧移 {int(m.group(1)) / 10:g} cm 再外拉'
    m = re.fullmatch(r'LIFT_(\d+)MM_THEN_OUT', str(profile))
    if m: return f'先抬 {int(m.group(1)) / 10:g} cm 再外拉'
    return str(profile)


def plan_a_failure_states(folder, strategies, boxes=(), config=None, model=None):
    """The plan A failure states of a record, each drawable in the 3D view: dict(title, kind, final, target,
    layout (load_display_layout kwargs), world (plan A scene or None = the record's scene), q (None = q_start),
    q_source, hits [(key, label)], decor, labels [(point, text)], lines, hide_target, camera).

    Sources (all the record's own): the group's registered plan A scene (lift at H_sync), endpoint-precheck.json
    (a branch whose endpoint collides; branches removed by a posture gate), the failure reasons of
    release-strategy.json, and the failed segment's native request/result (its start state, its goal)."""
    states = []
    box_of = {b.get('id'): b for b in boxes or ()}
    for strategy in strategies or ():
        a = (strategy or {}).get('plan_a') or {}
        if a.get('status') in (None, 'PLANNED', 'NOT_SEARCHED'): continue
        target = strategy.get('target'); tshort = str(target).split('-')[-2:] if target else ['?']
        tname = '-'.join(tshort)
        home_h = ((strategy.get('plan_b') or {}).get('home_lift') or {}).get('h_m')
        group_reasons = []
        for g in a.get('groups') or []:
            gdir = folder/g['folder']; h = float(g['h_m'])
            scene_file = next(iter(sorted(glob.glob(str(gdir/'native-scene-*-plan-a.json')))), None)
            world = json.loads(Path(scene_file).read_text())['world'] if scene_file else None
            layout = dict(lift_h_m=h, receiver_ids=(a.get('receiver_id'),) if a.get('receiver_id') else ())
            grasp = '顶吸 · ' if g.get('grasp') == 'TOP_FACE' else ''
            clamp = ((g.get('lift') or {}).get('clamped'))
            head = (f"◎ 方案 A · {grasp}{tname} · 升降 h = {1000 * h:.0f} mm"
                    + (f"（夹到行程{'下' if clamp == 'LOWER_LIMIT' else '上'}限）" if clamp else '')
                    + f"（剪叉顶板离地 {g.get('top_plate_above_ground_mm', float('nan')):.0f} mm，"
                    f"横带面 z = {g.get('belt_top_z_m', float('nan')):.3f} m）· 场景 = 方案 A 实际规划用的场景"
                    + (f"（{Path(scene_file).name}）" if scene_file else '（没找到场景文件，按观测场景画）'))
            failures = [dict(r, reason=r.get('reason') or '') for r in g.get('failures') or []]
            got, used = candidate_failure_states(gdir, target, g.get('candidates'), failures, world, layout, head, h, box_of, model, config)
            for st in got:      # the record's own reason lines keep naming their file
                st['lines'] = [x.replace('★ 最终原因：', '★ 最终原因（release-strategy.json）：') for x in st['lines']]
            states += got; group_reasons += [r for r in g.get('failures') or []]
        for r in a.get('reasons') or []:
            if r in group_reasons: continue
            if r.get('code') == 'LIFT_OUT_OF_RANGE':
                states.append(lift_range_state(r, target, tname, a, box_of.get(target), config))
                continue
            if r.get('code') != 'RECEIVER_FIT_FAILED': continue
            reason = r.get('reason') or ''
            m = re.search(r'\{.*', reason); detail = {}
            try: detail = json.loads(m.group(0)) if m else {}
            except ValueError: detail = {}
            lines = [f"★ 最终原因（release-strategy.json）：{r.get('code')} · {reason.split('{')[0].rstrip(':')}"]
            st = dict(kind='RECEIVER_FIT', title='箱子比横带可用宽度宽（没搜索）', final=True, target=target, world=None, q=None,
                      q_source='观测起点 q_start（方案 A 没走到机器人规划）', hits=[], decor=[], labels=[], hide_target=False, camera=None,
                      h_m=home_h, key=None, layout=dict(receiver_ids=(a.get('receiver_id'),)) if a.get('receiver_id') else {})
            ext, use = detail.get('extent_m') or {}, detail.get('usable_m') or {}
            if ext and use:
                lines.append(f"◎ 规划记录：箱子在方案 A 的姿态下俯视投影 横跨带宽 {1000 * ext['x']:.1f} mm × 沿带 {1000 * ext['y']:.1f} mm；"
                             f"横带可用 {1000 * use['x']:.1f} × {1000 * use['y']:.1f} mm → 横跨方向超出 {1000 * (ext['x'] - use['x']):.1f} mm")
            box = box_of.get(target)
            if config is not None and box is not None and home_h is not None:
                try:
                    from unloading_sim.workbench.single_carton.transverse_view import receiver_fit_sketch
                    sk = receiver_fit_sketch(config, box, home_h)
                    st['decor'] = [('box', sk['pose'], sk['size'] / 2, GHOST_RGBA)]
                    for ring, rgba in ((sk['usable'], USABLE_RGBA), (sk['belt'], BELT_RGBA)):
                        st['decor'] += [('line', ring[i], ring[(i + 1) % 4], .0025, rgba) for i in range(4)]
                    st['labels'] = [(sk['pose'][:3, 3] + [0, 0, .1], f"方案 A 姿态的箱（示意位置）横跨 {1000 * sk['extent_m']['x']:.0f} mm"),
                                    ((sk['usable'][0] + sk['usable'][3]) / 2, f"绿框 = 横带可用 {1000 * sk['usable_m']['x']:.0f} mm（每边留 {1000 * sk['reserve_m']:.0f} mm）")]
                    c = sk['usable'].mean(0)
                    st['camera'] = dict(lookat=tuple(c), distance=.9, azimuth=90., elevation=-80.)     # from above: the overhang
                    agree = ext and abs(sk['extent_m']['x'] - ext['x']) < 1e-6 and abs(sk['usable_m']['x'] - use['x']) < 1e-6
                    lines.append('◎ 红色半透明箱 = 目标箱保持抓取姿态（= 静止时的姿态）平移到横带中间、离带面 5 cm，只是示意位置；'
                                 + ('投影尺寸与规划记录一致' if agree else '注意：画出的投影与规划记录不一致'))
                    lines.append(f"◎ 升降没升：方案 A 在算 H_sync 之前就停了，横带按 home（h = {1000 * home_h:.0f} mm，工作空间外）画")
                except Exception as e:
                    lines.append(f'◎ 示意图画不出：{type(e).__name__}: {e}')
            st['lines'] = lines
            states.append(st)
    for st in states:
        st['lines'].append('◎ 只显示规划记录里的失败状态：不可执行，不连接设备')
    return states


def lift_range_state(r, target, tname, a, box, config):
    """A plan A LIFT_OUT_OF_RANGE reason: the lift at the range limit nearest the needed h, the needed belt surface
    drawn as an orange rectangle over the belt (the belt's own outline at that limit, raised or lowered)."""
    reason = r.get('reason') or ''; m = re.search(r'\{.*', reason); d = {}
    try: d = json.loads(m.group(0)) if m else {}
    except ValueError: d = {}
    h, lo_hi = d.get('h_m'), d.get('range_m') or [None, None]
    rid = a.get('receiver_id')
    st = dict(kind='LIFT_RANGE', title='升降超出行程（没搜索）', final=True, target=target, world=None, q=None,
              q_source='观测起点 q_start（方案 A 没走到机器人规划）', hits=[], decor=[], labels=[], hide_target=False, camera=None,
              h_m=None, key=None, layout=dict(receiver_ids=(rid,)) if rid else {})
    lines = [f"★ 最终原因（release-strategy.json）：LIFT_OUT_OF_RANGE · 方案 A · {tname}"]
    if h is None or lo_hi[0] is None:
        st['lines'] = lines + [reason[:160]]; return st
    edge = min(max(float(h), lo_hi[0]), lo_hi[1]); side = '上' if h > lo_hi[1] else '下'
    st['layout'] = dict(st['layout'], lift_h_m=edge); st['h_m'] = edge
    lines.append(f"◎ 箱底（正吸保持姿态）z = {d.get('z_b_m', float('nan')):.3f} m，横带要在它下面 5 cm：需要横带面 z = {d.get('belt_top_z_m', float('nan')):.3f} m，"
                 f"即 h = {1000 * float(h):.0f} mm；行程 {1000 * lo_hi[0]:.0f} … {1000 * lo_hi[1]:.0f} mm，超出{side}限 {1000 * abs(float(h) - edge):.0f} mm")
    lines.append(f"◎ 画法：升降停在行程{side}限（h = {1000 * edge:.0f} mm），橙框 = 需要的横带面高度；正吸不夹到行程内（只有顶吸夹，12-09 决定）")
    if config is not None and box is not None:
        try:
            from unloading_sim.workbench.single_carton.transverse_view import receiver_fit_sketch
            sk = receiver_fit_sketch(config, box, edge)
            ring = np.asarray(sk['belt'], float).copy(); ring[:, 2] = float(d['belt_top_z_m'])
            st['decor'] = [('line', ring[i], ring[(i + 1) % 4], .004, NEED_RGBA) for i in range(4)]
            st['decor'] += [('line', sk['belt'][i], ring[i], .002, NEED_RGBA) for i in range(4)]
            st['labels'] = [(ring.mean(0) + [0, 0, .05], f"需要的横带面 z = {float(d['belt_top_z_m']):.3f} m（差 {1000 * abs(float(h) - edge):.0f} mm）")]
        except Exception as e:
            lines.append(f'◎ 示意图画不出：{type(e).__name__}: {e}')
    st['lines'] = lines
    return st


def default_state(states):
    """The decisive state shown first: the final reason, except a posture-gate rejection, which is explained by the
    branch that passed the gate and collided (first collision); else the first state."""
    for test in (lambda s: s['final'] and s['kind'] != 'GATE', lambda s: s['kind'] == 'COLLISION', lambda s: s['final']):
        k = next((i for i, s in enumerate(states) if test(s)), None)
        if k is not None: return k
    return 0 if states else None


def state_title(k, states):
    s = states[k]
    h = '' if s.get('h_m') is None or s['kind'] == 'RECEIVER_FIT' else f"h {1000 * s['h_m']:.0f} mm · "
    return f"方案 A 失败 {k + 1}/{len(states)} {'★ ' if s['final'] else ''}{h}{s['title']}"


def failure_summary(strategies):
    """A few words for the record selector: how plan A failed (from the release-strategy records only)."""
    for strategy in strategies or ():
        a = (strategy or {}).get('plan_a') or {}
        for r in a.get('reasons') or []:
            reason = r.get('reason') or ''
            if r.get('code') == 'RECEIVER_FIT_FAILED': return 'A 败：箱比横带宽'
            stage = STAGES.get(r.get('stage'), r.get('stage'))
            m = PAIR.search(reason)
            if m: return f"A 败：{stage}撞 {short_id(m.group(1))}↔{short_id(m.group(2))}"
            if 'POSTURE_GATE' in reason: return f'A 败：{stage}姿态门'
            if 'withdraw:' in reason: return 'A 败：退离规划不出'
            if 'NATIVE_PLANNING_FAILED' in reason: return f'A 败：{stage}规划不出'
            if 'OVERLAP_AT_REST' in reason: return 'A 败：包络重叠未搜索'
            return f"A 败：{stage} {r.get('code')}"
    return ''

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
    strategies = strategy_records(folder)
    own = (tv.strategy(plan) or {}).get('target')
    strategy = next((x for x in strategies if x.get('target') == own), strategies[0] if strategies else None)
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
    strategies = strategy_records(folder)
    strategy = next((x for x in strategies if (x.get('plan_a') or {}).get('status') == 'PLANNED'), strategies[0] if strategies else {})
    name = {'TRANSVERSE_SYNC_KEEP_GRASP': '方案 A 横带', 'LONGITUDINAL_TOOL_DOWN_AT_HOME_LIFT': '方案 B 纵带'}.get(plan, plan or '')
    if plan == 'LONGITUDINAL_TOOL_DOWN_AT_HOME_LIFT' and failure_summary(strategies):
        name += ' · ' + failure_summary(strategies)
    if plan == 'TRANSVERSE_SYNC_KEEP_GRASP':
        g = next((g for g in (strategy.get('plan_a') or {}).get('groups') or [] if g.get('h_m') is not None), None)
        a = (strategy.get('plan_a') or {})
        k = a.get('accepted_group')
        if k is not None and k < len(a.get('groups') or []): g = a['groups'][k]
        if g: name += f" · h {1000 * g['h_m']:.0f} mm"
    if plan_file(folder) is None: name = (name + ' · ' if name else '') + '无完整计划'
    return f"{folder.name} · {name}" if name else folder.name


def state_manager(plan, scene, boxes, notes, state):
    """The read-only manager of one plan A failure state: no plan (nothing to play back), the robot at the state's
    joints, the lift at that group's H_sync, its parts and markers; display fields only."""
    shown = [b for b in boxes if not (state['hide_target'] and b.get('id') == state['target'])]
    m = record_manager(None, dict(world=state['world']) if state['world'] is not None else scene, shown, [notes[0]] + state['lines'])
    q = state['q'] if state['q'] is not None else (plan or {}).get('q_start')
    m.observation.q_start = None if q is None else np.asarray(q, float)
    m.phase = 'PLAN_A_FAILURE_STATE'
    m.display_layout = dict(state['layout']); m.display_highlight = list(state['hits']); m.display_decor = list(state['decor'])
    m.display_labels = list(state['labels']); m.display_q_source = state['q_source']
    return m


def layout_key(manager):
    from unloading_sim.workbench.single_carton import transverse_view as tv
    args = tv.layout_args(manager)
    return (args.get('lift_h_m'), tuple(args.get('receiver_ids') or ()))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('record', help='task id under outputs/single_carton, a record folder, or a folder of record folders')
    parser.add_argument('--config', type=Path, default=ROOT/'configs/workbench/single_carton.example.json')
    parser.add_argument('--first', help='record shown first when a folder of records is given (name prefix)')
    parser.add_argument('--view', type=int, nargs='*', default=None,
                        help='view of the first record: 0 = plan playback, 1.. = plan A failure states (default: the decisive failure state)')
    parser.add_argument('--screenshot', type=Path, help='write <stem>-<seconds>.png for every --at time (or <stem>-view<k>.png for --view), then exit')
    parser.add_argument('--at', type=float, nargs='*', default=None, help='playback times in seconds for --screenshot (default: 6 evenly spaced)')
    parser.add_argument('--all-failures', action='store_true', help='with --screenshot: every plan A failure state of every record')
    parser.add_argument('--camera', type=float, nargs=3, metavar=('AZIMUTH', 'ELEVATION', 'DISTANCE'),
                        help='default camera direction and distance (degrees, metres); the look-at point stays the view\'s')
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
    from unloading_sim.workbench.single_carton import transverse_view as tv
    config = load(args.config)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    root = tk.Tk(); root.geometry(args.size)
    state = dict(view=None, folder=None, manager=None, key=None, kind=None)
    cache = {}

    def record_views(folder):
        """(plan, scene, boxes, notes, view titles, failure states) of a record, read once."""
        if folder not in cache:
            plan, scene, boxes, notes = load_record(folder)
            states = []
            if plan is None or tv.plan_a(plan) is None:
                states = plan_a_failure_states(folder, strategy_records(folder), boxes, config, model)
            first = {tv.PLAN_B: '方案 B 计划回放（实际选用）', tv.PLAN_A: '方案 A 计划回放'}.get((tv.strategy(plan) or {}).get('plan'), '计划回放')
            titles = [first if plan is not None else '（没有完整计划）'] + [state_title(k, states) for k in range(len(states))]
            cache[folder] = (plan, scene, boxes, notes, titles, states)
        return cache[folder]

    def default_view(folder):
        states = record_views(folder)[5]
        return 1 + default_state(states) if states else 0

    bar = ttk.Frame(root); bar.pack(side='top', fill='x', padx=6, pady=(6, 0))
    if len(records) > 1:
        ttk.Label(bar, text='记录').pack(side='left', padx=(0, 6))
        labels = [record_label(r) for r in records]
        choice = tk.StringVar(value=labels[records.index(start)])
        rbox = ttk.Combobox(bar, textvariable=choice, values=labels, state='readonly', width=62); rbox.pack(side='left')
        rbox.bind('<<ComboboxSelected>>', lambda _: show(records[labels.index(choice.get())]))
    ttk.Label(bar, text='视图').pack(side='left', padx=(12, 6))
    view_choice = tk.StringVar()
    vbox = ttk.Combobox(bar, textvariable=view_choice, values=[], state='readonly', width=64); vbox.pack(side='left')
    vbox.bind('<<ComboboxSelected>>', lambda _: show(state['folder'], list(vbox['values']).index(view_choice.get())))
    if len(records) > 1:
        ttk.Label(bar, text=f'{given.name}（{len(records)} 条）', foreground='#667').pack(side='left', padx=10)

    def show(folder, k=None):
        plan, scene, boxes, notes, titles, states = record_views(folder)
        k = default_view(folder) if k is None else max(0, min(int(k), len(titles) - 1))
        vbox.configure(values=titles); view_choice.set(titles[k])
        if k == 0:
            manager, kind = record_manager(plan, scene, boxes, notes), 'plan'
        else:
            manager, kind = state_manager(plan, scene, boxes, notes, states[k - 1]), 'state'
        key = layout_key(manager)
        view = state['view']
        if view is not None and kind == 'state' and state['kind'] == 'state' and state['folder'] == folder and state['key'] == key:
            # Same record and lift: swap the failure state in place (keeps the camera, no STEP reload).
            state['manager'].__dict__.update(manager.__dict__)
            view._task_sig = None; view._sig = None; view.refresh()
            camera = states[k - 1].get('camera')
            if camera and hasattr(view, 'reset_view'): view.default_camera = camera
            state.update(index=k)
            return
        if view is not None:
            view.destroy(); state['view'] = None
        root.title(f'三维仿真环境 · 记录 {folder.name[:8]} 的' + ('计划回放' if kind == 'plan' else '方案 A 失败状态') + '（只读，不连接设备）')
        view = make_scene_view(root, config=config, planner=planner, model=model, manager=manager, backend=SimpleNamespace(joint=None), standalone=True)
        camera = PLAN_A_CAMERA if (kind == 'plan' and tv.plan_a(plan) is not None) else (
            (states[k - 1].get('camera') or FAILURE_CAMERA) if kind == 'state' else None)
        if args.camera and hasattr(view, 'reset_view'):
            camera = dict(camera or PLAN_A_CAMERA, azimuth=args.camera[0], elevation=args.camera[1], distance=args.camera[2])
        if camera and hasattr(view, 'reset_view'):
            # The arm, the raised belt and the stack seen from the robot's side.
            view.default_camera = camera; view.reset_view(draw=False)
        view.pack(fill='both', expand=True, padx=6, pady=6); view.load()
        state.update(view=view, folder=folder, manager=manager, key=key, kind=kind, index=k)
        if args.screenshot is None and kind == 'plan' and plan is not None:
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
    first_views = args.view if args.view else [None]
    show(start, first_views[0]); tick()
    if args.screenshot is None:
        root.mainloop(); return
    import time

    def settle():
        view = state['view']; deadline = time.monotonic() + 180
        while getattr(view, 'display', None) is None and getattr(view, '_loading', True) is not False and time.monotonic() < deadline:
            root.update(); time.sleep(.05)
        while getattr(view, '_loading', False) and time.monotonic() < deadline:
            root.update(); time.sleep(.05)
        for _ in range(20): root.update(); time.sleep(.05)

    def save(target):
        image = getattr(state['view'], 'photo', None)
        if image is not None:
            from PIL import ImageTk
            ImageTk.getimage(image).convert('RGB').save(target); print(target)
        else:
            print('no rendered image (Tk canvas fallback view); use a screen capture instead')

    if args.all_failures or args.view:
        jobs = [(r, k) for r in records for k in range(1, len(record_views(r)[4]))] if args.all_failures else [(start, k) for k in args.view]
        for folder, k in jobs:
            show(folder, k); settle()
            save(args.screenshot.with_name(f'{args.screenshot.stem}-{folder.name[:8]}-view{k}.png'))
        root.destroy(); return
    settle()
    view, manager = state['view'], state['manager']
    view.motion.sync(manager); total = view.motion.timeline.total
    times = args.at if args.at else list(np.linspace(0, total, 6))
    for t in times:
        view.motion.seek(min(t, total)); view.motion.playing = False; view._motion_changed()
        for _ in range(6): root.update(); time.sleep(.03)
        save(args.screenshot.with_name(f'{args.screenshot.stem}-{t:06.1f}s.png'))
    root.destroy()


if __name__ == '__main__':
    main()
