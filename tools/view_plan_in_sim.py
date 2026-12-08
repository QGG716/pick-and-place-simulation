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
            index = {o['id']: o for o in world or ()}
            layout = dict(lift_h_m=h, receiver_ids=(a.get('receiver_id'),) if a.get('receiver_id') else ())
            head = (f"◎ 方案 A · {tname} · 升降 h = {1000 * h:.0f} mm（剪叉顶板离地 {g.get('top_plate_above_ground_mm', float('nan')):.0f} mm，"
                    f"横带面 z = {g.get('belt_top_z_m', float('nan')):.3f} m）· 场景 = 方案 A 实际规划用的场景"
                    + (f"（{Path(scene_file).name}）" if scene_file else '（没找到场景文件，按观测场景画）'))
            group_states = []

            def add(kind, title, q=None, hits=(), lines=(), decor=(), labels=(), final=False, hide_target=False, q_source=None, key=None):
                st = dict(kind=kind, title=title, final=final, target=target, layout=layout, world=world, q=q, hits=list(hits),
                          decor=list(decor), labels=list(labels), lines=[head] + list(lines), hide_target=hide_target,
                          q_source=q_source or '记录里的关节角（规划数据，不是实测）', camera=None, h_m=h, key=key)
                group_states.append(st); return st

            for k in g.get('candidates') or []:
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
            for f in g.get('failures') or []:
                group_reasons.append(f)
                reason = f.get('reason') or ''; stage = f.get('stage'); k = f.get('candidate')
                gate = re.search(r'"gate":\s*"(\w+)"', reason)
                code_line = (f"★ 最终原因（release-strategy.json）：{STAGES.get(stage, stage)} {f.get('code')} · "
                             + re.sub(r'[\[{].*', '', reason).rstrip(':')[:110] + (f'（{gate.group(1)}）' if gate else ''))
                if 'POSTURE_GATE_REJECTED' in reason:
                    q = _q(reason)
                    same = next((s for s in group_states if s['kind'] == 'GATE' and _same_q(s['q'], q)), None)
                    if same is None:
                        m = re.search(r'"upper_from_up_deg":\s*([-\d.eE]+)', reason)
                        same = add('GATE', f"接近位姿目标被姿态门拒绝（上臂离竖直 {float(m.group(1)):.0f}°）" if m else '接近位姿目标被姿态门拒绝', q=q)
                    same.update(final=True); same['lines'].append(code_line)
                    continue
                if k is None or stage in ('search', 'candidates'):
                    other = re.search(r'与 (\S+?) 的模型包络重叠 ([\d.]+) mm', reason)
                    hits = [(target, '目标箱 ' + tname)] + ([(other.group(1), f"重叠的箱 {'-'.join(other.group(1).split('-')[-2:])} · {other.group(2)} mm")] if other else [])
                    add('NO_SEARCH', '没搜索候选：' + reason.split(':')[0][:40], hits=hits, final=True,
                        q_source='观测起点 q_start（这一步没有机器人状态）',
                        lines=[code_line, '◎ 目标的保守包络和别的箱子重叠，方案 A 没搜索候选和路径；机器人画在 q_start'])
                    continue
                if stage == 'release':
                    add('RELEASE', '释放位不合：' + reason.split(':')[1][:40] if ':' in reason else reason[:40], final=True,
                        q_source='观测起点 q_start（释放位检查没有机器人状态）', lines=[code_line])
                    continue
                cdir = gdir/f'{target}-{k}'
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
                attempts = len(((res.get('lin_retry') or {}).get('attempts')) or ())
                add('NO_PATH', f"{seg}直线规划不出（{status}）", q=q, decor=decor, labels=labels, final=True, hide_target=hide,
                    lines=[f"◎ {seg}段：{'Pilz LIN ' + str(attempts) + ' 档速度都' if attempts else ''} {status}，原生没给碰撞对；机器人画在该段起点",
                           *extra, code_line])
            states += group_states
        for r in a.get('reasons') or []:
            if r in group_reasons or r.get('code') != 'RECEIVER_FIT_FAILED': continue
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
