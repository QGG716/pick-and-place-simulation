"""Failed lines of one searched carton, read from its search records, for the 3D viewer (user 2026-12-10 "把现在成功和失败的，
都做到三维查看器里"). Display only: nothing here plans, checks or decides; every line shown is one the planner already
checked and rejected (its own request, its own failure state), replayed up to the state where it failed.

``failure_views(carton_dir, target, world)`` -> [view]; a view is one kind of failure of that target (stage + object hit),
with the number of records of that kind, the closest distance, the joint path up to the failing state, the carried
carton (loaded stages) and the ids to highlight. ``failure_plan(view, model)`` turns a view into a plan-shaped dict the
3D view can replay (marked ``display_only_failure``). ``neighbour_info(carton_dir, target)`` lists, for a planned target,
the neighbours its carried carton was allowed to touch in the detach and the at-rest overlaps recorded only.
"""
import collections
import json
import re
from pathlib import Path

import numpy as np

STAGE_ORDER = ('approach', 'contact', 'detach', 'transfer', 'release', 'return')
DISPLAY_JOINT_SPEED = .35          # rad/s of the fastest joint in a failure replay (display pacing only)
DISPLAY_STEP = np.deg2rad(1.)      # joint step of the densified display path


def _json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def object_name(oid, world_by_id=None):
    """An object id in words (Chinese)."""
    s = str(oid)
    o = (world_by_id or {}).get(s) or {}
    if o.get('category') == 'site_layout_cad' or s.startswith('site_layout_'):
        part = s.replace('site_layout_layout_', '')
        name = str(o.get('name') or '')
        if '整体模型' in name and 'BEZ' in name:
            name = '输送带'
        if name.startswith('_BAS01-B200') and '整体模型' in name:
            name = '横向输送带'
        if '挡板' in name and o.get('pose') is not None:
            return f"{'左' if np.asarray(o['pose'], float)[1, 3] < 0 else '右'}侧挡板（{part}）"
        return f"{name or '布局件'}（{part}）"
    m = re.search(r'carton-(\d+)$', s)
    if m and '_for_' not in s:      # "<support>_for_<carton>" is a support, not that carton
        return f'{m.group(1)} 号箱'
    if s.startswith('part_') and s.endswith('_rigid'):
        return f'吸盘杆 {s}'
    if s.startswith('part_') and s.endswith('_lip'):
        return f'吸盘唇边 {s}'
    if re.fullmatch(r'link_\d', s):
        return {'link_1': '肩部', 'link_2': '大臂', 'link_3': '小臂'}.get(s, '机械臂') + f' {s}'
    if re.fullmatch(r'part_\d+', s):
        return f'吸具件 {s}'
    cat = o.get('category') or ('adjacent_contact' if '_adj' in s else 'neighbor_shadow' if 'neighbor_shadow' in s else 'observed' if 'observed' in s else '')
    if cat == 'adjacent_contact':      # a touching neighbour's piece at a contact plane: say what it was cut from
        return ('邻箱阴影体' if 'neighbor_shadow' in s else '观测点云' if 'observed' in s else '下层支撑体' if 'support' in s else '') + '贴邻块'
    return {'neighbor_shadow': '邻箱阴影体', 'observed': '观测点云块', 'unresolved_carton_volume': '未定箱体体积',
            'confirmed_stack_support': '下层支撑体', 'observed_support': '观测支撑面'}.get(cat, s[-24:])


def _kind(name):
    """(stage, words, group key) of a record file name."""
    n = name.replace('-native.json', '')
    if n.startswith(('release-region-transfer-line-', 'release-region-transfer-coarse-')):
        profile = n.split('-')[4]
        words = {'outward': '外拉', 'vertical': '竖直', 'top_grip_front_pull': '顶吸外拉'}.get(profile, profile)
        return 'transfer', f"转运直线（{words}方案，各释放点）", 'transfer-line-' + profile
    branch = '（另一关节分支）' if re.search(r'-(b\d|alt\d)(-|$)', n) else ''
    table = [('release-region-return-line', 'return', '释放后的空载返回直线'), ('approach-observation-via', 'approach', '接近段经观测位中转'), ('approach-line', 'approach', '接近段直连线'),
             ('approach-sent-p', 'approach', '接近段 Pilz 计划的下发路径'), ('approach-after-pilz-audit', 'approach', '接近段避让搜索（OMPL）'),
             ('contact-pilz-ladder', 'contact', '压入直线（Pilz LIN）'), ('contact-sent-p', 'contact', '压入段下发路径'),
             ('detach-end-precheck', 'detach', '脱垛终点预查'), ('detach-sent-p', 'detach', '脱垛下发路径'),
             ('detach-transfer', 'transfer', '脱垛转运合段'), ('loaded-release', 'release', '带箱释放位'),
             ('return', 'return', '空载回程')]
    for prefix, stage, words in table:
        if n.startswith(prefix):
            key = prefix + ('-other-branch' if branch else '')
            return stage, words + branch, key
    stage = n.split('-')[0]
    return stage, n, n


PROFILE_WORDS = {'outward': '直接拉出', 'top_grip_front_pull': '顶吸外拉（余量 120 mm）', 'top_grip_front_pull_060mm': '顶吸外拉（余量 60 mm）',
                 'diagonal_45': '斜向 45° 拉出', 'lift_first': '先抬升', 'vertical_clearance': '竖直抬离', 'vertical_full_height': '竖直抬满箱高',
                 'zx': '先抬升再外拉', 'base_z_then_base_x': '先抬升再外拉', 'side': '横移后外拉'}


def _layered_kind(name):
    """(stage, words, group key, detach profile | None) of a record of the layered search (2026-12-21): its detach names
    carry the profile, and the chunks of one sent path (-p0 ... -p9) are one line."""
    n = re.sub(r'-p\d+$', '', name.replace('-native.json', ''))
    m = re.match(r'release-region-(transfer-line|transfer-coarse|return-line|loaded|withdraw-ik|ik)-(.+?)-\d+(?:-.*)?$', n)
    if m:
        kind, profile = m.groups()
        stage = {'return-line': 'return', 'loaded': 'release', 'withdraw-ik': 'return', 'ik': 'release'}.get(kind, 'transfer')
        text = {'return-line': '放箱后空手退回', 'loaded': '放箱位', 'withdraw-ik': '放箱后退离', 'ik': '放箱位逆解'}.get(kind, '带箱转运直线')
        return stage, f"{text}（{PROFILE_WORDS.get(profile, profile)}）", f"{'transfer-line' if stage == 'transfer' else kind}-{profile}", profile
    if n.startswith('detach'):
        base = re.sub(r'-(end-precheck-sent|end-precheck|pilz-ladder|sent|step|lift|outward)$', '', n[len('detach'):].lstrip('-'))
        if n in ('detach-end-precheck-sent', 'detach-end-precheck', 'detach-pilz-ladder', 'detach-sent'): base = ''
        if base.startswith(('endpoint', 'transfer')):
            return None
        part = re.fullmatch(r'zx-(lift|outward)', base) or (re.match(r'detach-zx-(lift|outward)', n) if base == 'zx' else None)
        profile = 'zx' if part else base or 'outward'
        end = 'end-precheck' in n; leg = {'lift': ' · 抬升段', 'outward': ' · 外拉段'}.get(part.group(1), '') if part else ''
        return ('detach', f"脱垛 · {PROFILE_WORDS.get(profile, profile)}{leg}" + (' · 终点' if end else ''),
                f"detach-{profile}" + (f'-{part.group(1)}' if part else '') + ('-end' if end else ''), profile)
    m = re.match(r'approach-(?:via|blend|sent|ompl|pilz|endpoint)', n)
    if m or n == 'approach':
        text = {'approach-via': '接近段 · 绕行点', 'approach-blend': '接近段 · 圆弧过渡', 'approach-sent': '接近段 · 下发路径',
                'approach-endpoint': '接近段 · 终点'}.get(m.group(0) if m else '', '接近段 · 自动找路（OMPL / Pilz）')
        return 'approach', text, 'approach-' + text, None
    return None


def _probe_states(folder, request):
    """The joint states a validate request checked, up to its whole probe path (list of arrays)."""
    if request.get('probe_path'):
        return [np.asarray(q, float) for q in request['probe_path']]
    ref = request.get('probe_path_ref')
    if ref and (folder/ref['file']).exists():
        states = np.load(folder/ref['file'], allow_pickle=False)
        return list(states[: int(ref['end_state']) + 1])
    return None


def _progress(folder, request, failure):
    """Where along the whole checked path the failing state lies (0..1)."""
    edge, frac = int(failure.get('edge') or 0), float(failure.get('fraction') or 0.)
    ref = request.get('probe_path_ref')
    if ref and not request.get('probe_path'):
        try:
            n = len(np.load(folder/ref['file'], mmap_mode='r'))
        except OSError:
            return 0.
        return float(np.clip((int(ref['start_state']) + edge + frac) / max(n - 1, 1), 0, 1))
    n = len(request.get('probe_path') or [])
    return float(np.clip((edge + frac) / max(n - 1, 1), 0, 1))


def _until_failure(folder, request, failure):
    """Joint path from the request's first checked state to the failing state."""
    hit = np.asarray(failure['q_rad'], float)
    ref = request.get('probe_path_ref')
    if ref and not request.get('probe_path'):
        states = np.load(folder/ref['file'], allow_pickle=False)
        end = int(ref['start_state']) + int(failure.get('edge') or 0)
        path = list(states[: end + 1])
    else:
        probe = _probe_states(folder, request) or [np.asarray(request['q_start'], float)]
        path = probe[: int(failure.get('edge') or 0) + 1]
    if not path:
        path = [np.asarray(request['q_start'], float)]
    if len(path) > 400:          # keep the display path small; the failing state is appended exactly
        path = [path[i] for i in np.unique(np.linspace(0, len(path) - 1, 400).round().astype(int))]
    return path + [hit]


def _coarse_failure(d):
    """A failed coarse check of a transfer line (transfer_line_coarse_check, 2026-12-16) as the full line check records
    it: (request with the line as its probe path, result with path_failure); None when every sample passed."""
    request, states = d['request'], d['result'].get('states') or []
    probes = request.get('probe_states') or []
    bad = next((i for i, s in enumerate(states) if not s.get('valid')), None)
    if bad is None or len(probes) != len(states) or not isinstance(states[bad].get('failure'), dict):
        return None
    a, b, q = (np.asarray(x, float) for x in (request['q_start'], probes[-1], probes[bad]))
    span = float(np.abs(b - a).sum())
    failure = dict(states[bad]['failure'], edge=0, fraction=float(np.abs(q - a).sum()) / span if span else 0., q_rad=q.tolist())
    return dict(request, probe_path=[a.tolist(), b.tolist()]), dict(d['result'], path_failure=failure)


PROFILE_ALIAS = {'base_z_then_base_x': 'zx'}      # the name in the failure text -> the name in the record files
CODE_WORDS = {'NATIVE_SOLVER_BUDGET_EXHAUSTED': '限定时间内没找到路', 'NATIVE_PLANNING_FAILED': '规划失败', 'IK_NOT_FOUND': '手臂摆不到那个姿态',
              'NO_RELEASE_REGION_POINT_PASSED': '拉得出来，但没有一个放箱点走得通', 'WRIST_BRANCH_REJECTED': '腕部姿态不允许',
              'GOAL_BEYOND_ARM_EXTENSION': '终点比手臂伸直还远，够不着', 'CLEARANCE_INSUFFICIENT': '间距不够', 'INTERSECTION_OR_CONTACT': '碰到了',
              'SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION': '被抓箱越过了与临箱贴着的那个面'}


def candidate_folders(carton_dir, target):
    """[(folder, candidate index, 'top' | 'front' | None, cups and tool direction (words) | None)]: the search folders of a target, including the
    ones of the layered search's other face (``other-face-front/``), in the order they were searched."""
    carton_dir = Path(carton_dir)
    layered = _json(carton_dir/f'{target}-layered-search.json') or {}
    info = {c.get('index'): c for c in layered.get('candidates') or []}
    order = layered.get('planning_order') or []
    others = {p.parent: {c.get('index'): c for c in (_json(p) or {}).get('candidates') or []}
              for p in carton_dir.glob(f'other-face-*/{target}-layered-search.json')}
    out = []
    for folder in list(carton_dir.glob(f'{target}-*')) + list(carton_dir.glob(f'other-face-*/{target}-*')):
        m = re.fullmatch(re.escape(str(target)) + r'-(\d+)', folder.name)
        if not folder.is_dir() or not m:
            continue
        k = int(m.group(1)); other = folder.parent != carton_dir
        row = (others.get(folder.parent, {}) if other else info).get(k) or {}
        face = folder.parent.name[len('other-face-'):] if other else row.get('face')
        if other and row.get('face') != face: row = {}      # its cups are not known for sure: say nothing
        out.append(((other, order.index(k) if k in order else len(order) + k), (folder, k, face, _grip_words(row))))
    return [x[1] for x in sorted(out, key=lambda x: x[0])]


def _grip_words(row):
    return ' '.join(x for x in (f"{row['seals']} 杯" if row.get('seals') else '', f"长边沿 {row['axis']}" if row.get('axis') else '') if x) or None


def candidate_words(k, face=None, grip=None):
    return f"候选 {k}" + ({'top': ' 顶吸', 'front': ' 正吸'}.get(face, '')) + (f" {grip}" if grip else '')


def deciding_reasons(carton_dir, target):
    """{candidate index: [dict(profile, pair, code, text)]}: why the planner gave each candidate up, from planning-failures.json (its
    reason text is cut at a length limit, so it is read by pattern, not as JSON)."""
    d = _json(Path(carton_dir)/'planning-failures.json') or _json(Path(carton_dir)/'skipped-target-failures.json') or {}
    out = {}
    for f in (d if isinstance(d, list) else d.get('failures') or []):
        if f.get('target') != target or f.get('candidate') is None:
            continue
        r = str(f.get('reason') or ''); parts = re.split(r'"profile": "', r)
        rows = []
        for part in (parts[1:] or [r]):
            profile = part.split('"', 1)[0].lower() if len(parts) > 1 else None
            clean = part.replace('\\', '')
            pairs = [tuple(m) for m in re.findall(r"""['"]pair['"]: \[['"]([^'"]+)['"], ['"]([^'"]+)['"]\]""", clean)]
            codes = [c for c in ('NATIVE_SOLVER_BUDGET_EXHAUSTED', 'NATIVE_PLANNING_FAILED', 'IK_NOT_FOUND', 'NO_RELEASE_REGION_POINT_PASSED',
                                 'GOAL_BEYOND_ARM_EXTENSION', 'FOOTPRINT_NOT_INSIDE_THE_TRANSVERSE_BELT', 'WRIST_BRANCH_REJECTED', 'REACH_OVER', 'CLEARANCE_INSUFFICIENT',
                                 'INTERSECTION_OR_CONTACT', 'SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION') if c in clean]
            profile = PROFILE_ALIAS.get(profile, profile)
            rows.append(dict(profile=profile, pairs=list(dict.fromkeys(pairs)), codes=codes, stage=r.split(':', 1)[0], text=clean[:300]))
        out[int(f['candidate'])] = rows
    return out


def urdf_limits(urdf):
    """(lower, upper) of the six revolute joints of the official URDF, in joint order (display only)."""
    import xml.etree.ElementTree as ET
    rows = [j.find('limit').attrib for j in ET.parse(urdf).getroot().findall('joint') if j.get('type') == 'revolute'][:6]
    return [float(r['lower']) for r in rows], [float(r['upper']) for r in rows]


def line_reach(model, limits, q_start, goal_pose, *, step_m=.002):
    """Display-only kinematics of a tool line the native planner gave no reason for: follow the line from ``q_start`` with
    the tool attitude kept, and say where it stops. (path, dict(done_m, total_m, joint, side, why)). ``why``: LIMIT (a joint
    reaches its limit), LOST (no nearby joint solution: out of reach / singular) or OK (the line exists; the native
    refusal has another cause). It checks no collision and is not a planning result."""
    q = np.asarray(q_start, float).copy(); lower, upper = (np.asarray(x, float) for x in limits)
    A, B = np.asarray(model.tcp(q), float), np.asarray(goal_pose, float)
    total = float(np.linalg.norm(B[:3, 3] - A[:3, 3])); n = max(1, int(np.ceil(total / step_m)))

    def rotvec(R):
        c = np.clip((np.trace(R) - 1) / 2, -1, 1); a = np.arccos(c)
        v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
        return v / 2 if a < 1e-6 else v * a / (2 * np.sin(a))

    def tcp(x):
        # A trial step may pass a joint limit, which ``CoordinateModel.tcp`` refuses; the limit is judged below on the solution.
        if hasattr(model, 'robot'):
            return model.world_from_base @ model.robot.named_link_frames(x)['link_6'] @ model.tool.matrix
        return model.tcp(x)

    def error(x, T):
        P = np.asarray(tcp(x), float)
        return np.r_[T[:3, 3] - P[:3, 3], .2 * rotvec(T[:3, :3] @ P[:3, :3].T)]
    turn = rotvec(B[:3, :3] @ A[:3, :3].T); path = [q.copy()]
    for k in range(1, n + 1):
        u = k / n; T = np.eye(4); T[:3, 3] = A[:3, 3] + u * (B[:3, 3] - A[:3, 3]); a = np.linalg.norm(turn) * u
        if a > 1e-9:
            w = turn / np.linalg.norm(turn); K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
            T[:3, :3] = (np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K) @ A[:3, :3]
        else:
            T[:3, :3] = A[:3, :3]
        x = q.copy()
        for _ in range(40):
            e = error(x, T)
            if np.linalg.norm(e) < 1e-6: break
            J = np.array([(error(x, T) - error(x + d, T)) / 1e-6 for d in 1e-6 * np.eye(6)]).T
            x = x + np.clip(J.T @ np.linalg.solve(J @ J.T + 1e-8 * np.eye(6), e), -.1, .1)
        done = total * (k - 1) / n
        if np.linalg.norm(error(x, T)) > 1e-5 or np.max(np.abs(x - q)) > .35:
            return path, dict(done_m=done, total_m=total, joint=None, side=None, why='LOST', elbow_deg=float(np.degrees(q[2])))
        bad = np.flatnonzero((x < lower - 1e-9) | (x > upper + 1e-9))
        if len(bad):
            j = int(bad[0]); return path, dict(done_m=done, total_m=total, joint=j + 1, side='上' if x[j] > upper[j] else '下',
                                               limit_deg=float(np.degrees(upper[j] if x[j] > upper[j] else lower[j])), why='LIMIT')
        q = x; path.append(q.copy())
    return path, dict(done_m=total, total_m=total, joint=None, side=None, why='OK')


def reach_words(r):
    head = f"（按运动学推算，只供显示）沿直线 {1000*r['total_m']:.0f} mm"
    if r['why'] == 'LIMIT':
        return head + f"里走到 {1000*r['done_m']:.0f} mm 时 J{r['joint']} 到{r['side']}限位（{r['limit_deg']:.0f}°）"
    if r['why'] == 'LOST':
        return head + f"里走到 {1000*r['done_m']:.0f} mm 后" + (
            f"手臂已接近伸直（J3 {r['elbow_deg']:.0f}°），够不到了" if abs(r['elbow_deg']) < 12 else f"没有连续的关节解（J3 {r['elbow_deg']:.0f}°，够不到或在奇异位附近）")
    return head + '都够得到，也没到关节限位；原生规划拒绝的原因没有记录，不能确定'


def failure_views(carton_dir, target, world=None, *, search_dir=None, model=None, limits=None):
    """[view] for one searched target in one carton folder (batch_feasibility carton-k or a task record).

    With the layered search's records (2026-12-21) every view belongs to one candidate, the planner's own reason for
    giving that candidate up is marked (``deciding``) and comes first, and with ``model`` and ``limits`` (lower, upper joint
    limits) a tool line without a native reason gets a display-only kinematic one (``line_reach``)."""
    carton_dir = Path(carton_dir)
    layered = (carton_dir/f'{target}-layered-search.json').exists() or any(carton_dir.glob(f'other-face-*/{target}-layered-search.json'))
    if layered:
        return _layered_views(carton_dir, target, world, model=model, limits=limits)
    world_by_id = {o['id']: o for o in world or []}
    groups = collections.OrderedDict(); totals = collections.Counter()
    for folder in sorted(p for p in carton_dir.glob(f'{target}-*') if p.is_dir()):
        if search_dir is not None and folder != search_dir:
            continue
        for f in sorted(folder.glob('*-native.json'), key=lambda p: [int(x) if x.isdigit() else x for x in re.split(r'(\d+)', p.name)]):
            d = _json(f)
            if not isinstance(d, dict) or not isinstance(d.get('result'), dict) or not isinstance(d.get('request'), dict):
                continue
            request, result = d['request'], d['result']
            if f.name.startswith('release-region-transfer-coarse-'):
                coarse = _coarse_failure(d)
                if coarse is None:
                    continue                    # passed: the full check of the same line has its own record
                request, result = coarse
            stage, words, key = _kind(f.name)
            failure = result.get('path_failure') or (result.get('failure') if isinstance(result.get('failure'), dict) else None)
            status = result.get('status')
            totals[key] += 1
            if failure and failure.get('pair') and failure.get('q_rad') is not None:
                pair = [str(x) for x in failure['pair']]
                other = pair[1]
                g = groups.setdefault((key, other), dict(stage=stage, words=words, kind='COLLISION', pair=pair, files=[], distances=[],
                                                         fractions=[], first=None, target=target, search=folder.name, states=[]))
                q_hit = tuple(np.round(failure['q_rad'], 9))
                if q_hit in g['states']:
                    continue                    # the same state again (a chunk starts where the previous one ended)
                g['states'].append(q_hit)
                g['files'].append(f.name); g['fractions'].append(_progress(folder, request, failure))
                if failure.get('surface_distance_m') is not None:
                    g['distances'].append(float(failure['surface_distance_m']))
                if g['first'] is None:
                    g['first'] = dict(file=f.name, failure=failure, request=request, folder=folder)
                g['required_m'] = failure.get('required_pair_clearance_m')
            elif status and status not in ('SUCCESS',) and request.get('op') == 'plan':
                if f.name.startswith('contact-native') and (folder/'contact-pilz-ladder-native.json').exists():
                    continue                    # the same contact request, recorded again by its ladder
                if f.name.startswith('approach-after-pilz-audit-native') and (folder/'approach-after-pilz-audit-ompl-native.json').exists():
                    continue
                g = groups.setdefault((key, status), dict(stage=stage, words=words, kind='NO_PATH', status=status, files=[], target=target,
                                                          search=folder.name, first=dict(file=f.name, result=result, request=request, folder=folder)))
                g['files'].append(f.name)
    views = []
    for (key, other), g in groups.items():
        first = g['first']; request = first['request']
        attachment = request.get('attachment') if g['stage'] in ('detach', 'transfer', 'release', 'return') else None
        view = dict(stage=g['stage'], target=target, search=g['search'], files=g['files'], attachment=attachment)
        if g['kind'] == 'COLLISION':
            a, b = g['pair']
            near = min(g['distances']) if g['distances'] else None
            req = g.get('required_m')
            subject = '被抓箱' if a == target else object_name(a, world_by_id)
            hit = object_name(b, world_by_id)
            many = len(g['files']); total = totals[key]
            lo, hi = 100*min(g['fractions']), 100*max(g['fractions'])
            where = f"在线路 {lo:.0f}% 处" if round(lo) == round(hi) else f"在线路 {lo:.0f}–{hi:.0f}% 处"
            amount = ('相交' if near <= 0 else f"只有 {1000*near:.4f} mm") if near is not None else '间距不足'
            if key.startswith('transfer-line'):
                count = f"{total} 个释放点里 {many} 个，"
            elif many > 1:
                count = f"{many} 处，"
            else:
                count = ''
            text = (f"{g['words']}：{count}{subject}与{hit}{amount}"
                    + (f"（要求 ≥ {1000*req:.1f} mm）" if req is not None and near is not None and near > 0 else '') + f"，{where}")
            path = _until_failure(first['folder'], request, first['failure'])
            view.update(label=f"{g['words']} · {hit}" + (f" · {many}/{total} 个点" if key.startswith('transfer-line') else ''), text=text, path=path, hit_ids=[x for x in (a, b) if x != target],
                        kind='COLLISION', count=many, distance_m=near)
        else:
            status = g['status']; result = first['result']
            q0 = np.asarray(request['q_start'], float)
            goal = request.get('q_goal')
            if goal is None and g['stage'] == 'contact':
                goal = _contact_end(first['folder'], q0)
            path = [q0] + ([np.asarray(goal, float)] if goal is not None else [])
            if status == 'NATIVE_SOLVER_BUDGET_EXHAUSTED':
                why = f"{request.get('allowed_planning_time_s', '?')} s 预算内没找到路线（原生规划超时）"
            else:
                ladder = (result.get('lin_retry') or {}).get('final_velocity_scale')
                comments = '；'.join(result.get('failure_comments') or [])
                why = ('原生规划失败' + (f"，速度降到 {100*ladder:.0f}% 仍不行" if ladder else '')
                       + (f"：{comments}" if comments else '（原生进程没写原因）'))
            text = (f"{g['words']}：{why}。显示的是起点到终点"
                    + ('（中间按关节直线插值示意，不是规划出的路线）' if goal is not None else '（没有终点记录，只显示起点）'))
            view.update(label=f"{g['words']} · {'超时' if status == 'NATIVE_SOLVER_BUDGET_EXHAUSTED' else '失败'}", text=text, path=path,
                        hit_ids=[], kind='NO_PATH', count=len(g['files']), distance_m=None)
        views.append(view)
    views.sort(key=lambda v: (STAGE_ORDER.index(v['stage']) if v['stage'] in STAGE_ORDER else 9, v['kind'] != 'COLLISION', -v['count']))
    return views


def _plane_owner(request, support, names):
    """The neighbour carton a contact plane was measured against: several bodies (the carton, the support under it) share one
    plane and the planner names only the first; None when no carton is among them."""
    rows = (request.get('single_carton_contact') or {}).get('supports') or []
    plane = next((r.get('plane') for r in rows if r.get('id') == support), None)
    for r in rows if plane else []:
        m = re.fullmatch(r'[0-9a-f-]+carton-(\d+)_adj_for_.+', str(r.get('id')))
        if m and r.get('plane') == plane: return f'{m.group(1)} 号箱'
    return None


def _release_point_views(folder, names):
    """[dict(profile, words, short, path, hit_ids, request)] of the release points refused by a rule that leaves no failing native
    state: the carried carton's distance to the layout along the transfer line, and a release pose without a joint solution."""
    out = []
    for f in sorted(folder.glob('release-region-*.json')):
        d = _json(f)
        if f.name.endswith('-native.json') or not isinstance(d, dict): continue
        for row in d.get('screened') or []:
            reason = str(row.get('reason') or ''); tag = f"{f.name[len('release-region-'):-len('.json')]}-{row.get('order')}"
            if row.get('result') != 'REJECTED' or reason not in ('TRANSFER_LINE_LAYOUT_CLEARANCE_BELOW_MINIMUM', 'NO_RELEASE_IK_INCONCLUSIVE'): continue
            belt = 'site_layout_' + str(row.get('receiver')); where = f"放到{object_name(belt, names)}"
            line = (_json(folder/f'release-region-transfer-line-{tag}-native.json') or {}).get('request')
            if reason.startswith('TRANSFER_LINE'):
                if not line: continue
                c = (row.get('screen') or {}).get('layout_clearance') or {}; near = str((c.get('nearest') or {}).get('id')); low = c.get('min_lower_bound_m')
                out.append(dict(tag=tag, where=where, path=_probe_states(folder, line), hit_ids=[near], request=line, profile=d.get('profile', '').lower(),
                                short=f"被抓箱沿途离{object_name(near, names)}太近" + (f"（间距下限只有 {1000*low:.1f} mm）" if low is not None else '')))
            else:
                end = next((x for x in (_json(g) for g in sorted(folder.glob('release-region-transfer-line-*-native.json'))) if x), None)
                states = _probe_states(folder, end['request']) if end else None
                if not states and (folder/'detach-probe-path.npy').exists():
                    states = [np.load(folder/'detach-probe-path.npy', allow_pickle=False)[-1]]
                    end = _json(folder/'detach-sent-p0-native.json')
                if not states or not end: continue
                out.append(dict(tag=tag, where=where, path=[states[0]], hit_ids=[belt], request=end['request'], profile=d.get('profile', '').lower(),
                                short='没找到能放下去的手臂姿态（画面停在刚拉出来的位置，红色是要放的那条带）'))
    return out


def _beyond_reach_views(folder, starts, model=None, limits=None):
    """The lines left out because their goal is farther than the stretched arm (planning_early_stop, 2026-12-22). Nothing was
    planned for them; the line shown is the display-only one from the contact state toward that goal."""
    out = []
    for f in sorted(folder.glob('*beyond-reach.json')):
        d = _json(f) or {}
        kind = _layered_kind(str(d.get('record')))
        if d.get('status') != 'GOAL_BEYOND_ARM_EXTENSION' or kind is None: continue
        stage, words, _, profile = kind; path = []
        q0 = starts.get(profile) or next((q for q in starts.values() if q is not None), None) or _contact_state(folder)
        if q0 is not None:
            path = [np.asarray(q0, float)]
            if model is not None and limits is not None and d.get('goal_pose') is not None:
                path = line_reach(model, limits, q0, d['goal_pose'])[0]
        out.append(dict(stage=stage, words=words, profile=profile, files=[f.name], path=path,
                        short=f"终点比手臂伸直还远 {1000*float(d.get('excess_m') or 0):.0f} mm，够不着，没有规划"))
    return out


def _contact_state(folder):
    """The joint state at the end of the contact line, from the search's own records."""
    try:
        return np.load(folder/'contact-probe-path.npy', allow_pickle=False)[-1]
    except (OSError, ValueError, IndexError):
        return None


def _layered_views(carton_dir, target, world, *, model=None, limits=None):
    names = {o['id']: o for o in world or []}
    decisions = deciding_reasons(carton_dir, target); out = []
    for order, (folder, k, face, seals) in enumerate(candidate_folders(carton_dir, target)):
        head = candidate_words(k, face, seals); rows = decisions.get(k, []); groups = collections.OrderedDict(); totals = collections.Counter()
        natural = lambda p: [int(x) if x.isdigit() else x for x in re.split(r'(\d+)', p.name)]
        for f in sorted(folder.glob('*-native.json'), key=natural):
            d = _json(f)
            if not isinstance(d, dict) or not isinstance(d.get('result'), dict) or not isinstance(d.get('request'), dict):
                continue
            request, result = d['request'], d['result']
            if f.name.startswith('release-region-transfer-coarse-'):
                coarse = _coarse_failure(d)
                if coarse is None: continue
                request, result = coarse
            kind = _layered_kind(f.name)
            if kind is None:
                stage, words, key = _kind(f.name); profile = None
            else:
                stage, words, key, profile = kind
            totals[key] += 1
            failure = result.get('path_failure') or (result.get('failure') if isinstance(result.get('failure'), dict) else None)
            if failure and not failure.get('pair') and failure.get('support'):      # a contact plane, not a pair of bodies
                failure = dict(failure, pair=[target, failure['support']])
            timed_out = bool(failure and 'DEADLINE_EXPIRED' in str(failure.get('reason')))      # an empty pair: nothing was hit
            hit = bool(not timed_out and failure and failure.get('pair') and failure.get('q_rad') is not None)
            status = result.get('status')
            if hit:
                g = groups.setdefault((key, 'HIT', failure['pair'][1]), dict(stage=stage, words=words, profile=profile, n=0, first=None, near=None))
                g['n'] += 1; near = failure.get('surface_distance_m')
                # The state shown is the first one along the line.
                if g['first'] is None: g['first'] = (f, request, failure)
                if near is not None: g['near'] = near if g['near'] is None else min(g['near'], near)
            elif timed_out:
                g = groups.setdefault((key, 'TIMEOUT', ''), dict(stage=stage, words=words, profile=profile, n=0, first=None))
                g['n'] += 1
                if g['first'] is None: g['first'] = (f, request, failure)
            elif status not in (None, 'SUCCESS') and request.get('op') == 'plan':
                g = groups.setdefault((key, 'NO_PATH', status), dict(stage=stage, words=words, profile=profile, n=0, first=None))
                g['n'] += 1
                if g['first'] is None: g['first'] = (f, request, result)
        starts = {g['profile']: g['first'][1].get('q_start') for g in groups.values() if g['stage'] == 'detach' and g['first'][1].get('op') == 'plan'}
        for v in _beyond_reach_views(folder, starts, model, limits):
            deciding = any('GOAL_BEYOND_ARM_EXTENSION' in r['codes'] and r['profile'] in (None, v['profile']) for r in rows)
            view = dict(v, target=target, search=folder.name, count=1, candidate=k, candidate_label=head, attachment=None, order=order,
                        kind='NO_PATH', distance_m=None, hit_ids=[], deciding=deciding)
            view['text'] = f"{head} · {v['words']}：{v['short']}"
            view['label'] = f"{'★ ' if deciding else ''}{head} · {v['words']} · {v['short']}"
            out.append(view)
        for v in _release_point_views(folder, names):
            text = f"转运放箱（{PROFILE_WORDS.get(v['profile'], v['profile'])}后）· {v['where']}"; code = 'NO_RELEASE_REGION_POINT_PASSED'
            view = dict(stage='transfer', target=target, search=folder.name, files=[f"release-region-{v['tag']}"], count=1, candidate=k, candidate_label=head,
                        profile=v['profile'], attachment=v['request'].get('attachment'), order=order, kind='RELEASE_POINT', distance_m=None, path=v['path'],
                        hit_ids=v['hit_ids'], short=f"{v['where']}：{v['short']}",
                        deciding=any(code in r['codes'] and r['profile'] in (None, v['profile']) for r in rows))
            view['text'] = f"{head} · {text}：{v['short']}"
            view['label'] = f"{'★ ' if view['deciding'] else ''}{head} · {text} · " + v['short'].split('（')[0]
            out.append(view)
        for (key, what, other), g in groups.items():
            f, request, detail = g['first']; loaded = g['stage'] in ('detach', 'transfer', 'release', 'return')
            view = dict(stage=g['stage'], target=target, search=folder.name, files=[f.name], count=g['n'], candidate=k, candidate_label=head,
                        profile=g['profile'], attachment=request.get('attachment') if loaded else None, order=order)
            mine = [r for r in rows if r['stage'] == g['stage'] or (r['profile'] is not None and r['profile'] == g['profile'])]
            if what == 'HIT':
                a, b = map(str, detail['pair']); near, req = g['near'], detail.get('required_pair_clearance_m')
                subject = '被抓箱' if a == target else object_name(a, names); hit = '被抓箱' if b == target else object_name(b, names)
                close = f"碰到{hit}" if near is not None and near <= 0 else f"离{hit}只有 {1000*near:.2f} mm" if near is not None else f"离{hit}太近"
                if req is not None and (near is None or near > 0): close += f"（要求 ≥ {1000*req:.1f} mm）"
                if detail.get('support'):
                    close = f"越过了与{_plane_owner(request, b, names) or hit}贴着的那个面"
                path = _until_failure(folder, request, detail)
                whole = folder/f.name.replace('-end-precheck-sent-native.json', '-probe-path.npy')
                if whole != f and whole.suffix == '.npy' and whole.exists():      # the end was judged alone: play the line to it
                    states = np.load(whole, allow_pickle=False)
                    path = [states[i] for i in np.unique(np.linspace(0, len(states) - 1, 200).round().astype(int))] + [path[-1]]
                view.update(kind='COLLISION', distance_m=near, path=path, hit_ids=[x for x in (a, b) if x != target],
                            deciding=any((a, b) in r['pairs'] for r in mine), short=f"{subject}{close}")
            elif what == 'TIMEOUT':
                view.update(kind='TIMEOUT', distance_m=None, path=_until_failure(folder, request, detail), hit_ids=[], deciding=False,
                            short='检查到一半，总时间用完了（不是碰撞，也不说明走不通）')
            else:
                short, path = f"规划失败，速度降到最低仍不行" if (detail.get('lin_retry') or {}).get('final_velocity_scale') else '规划失败', None
                if other == 'NATIVE_SOLVER_BUDGET_EXHAUSTED': short = f"{request.get('allowed_planning_time_s', '?')} s 内没找到路"
                q0 = np.asarray(request['q_start'], float)
                if request.get('planner_id') == 'LIN' and request.get('goal_pose') is not None and model is not None and limits is not None:
                    try:
                        path, reach = line_reach(model, limits, q0, request['goal_pose']); short += '。' + reach_words(reach)
                    except Exception as e:      # display only
                        short += f'（推算出错 {type(e).__name__}）'
                if path is None:
                    goal = request.get('q_goal'); path = [q0] + ([np.asarray(goal, float)] if goal is not None else [])
                view.update(kind='NO_PATH', distance_m=None, path=path, hit_ids=[], short=short,
                            deciding=any(other in r['codes'] and not r['pairs'] for r in mine))
            view['text'] = f"{head} · {g['words']}：{view['short']}"
            view['label'] = f"{'★ ' if view['deciding'] else ''}{head} · {g['words']} · " + view['short'].split('。')[0].split('（要求')[0]
            out.append(view)
    # Per candidate the planner's own reasons first, then the lines in motion order.
    out.sort(key=lambda v: (v['order'], not v['deciding'], STAGE_ORDER.index(v['stage']) if v['stage'] in STAGE_ORDER else 9, v['kind'] != 'COLLISION'))
    return out


def candidate_summary(carton_dir, target, views):
    """Lines (Chinese): per candidate how far it got and what the planner gave it up for."""
    decisions = deciding_reasons(carton_dir, target); lines = []
    for folder, k, face, seals in candidate_folders(carton_dir, target):
        mine = [v for v in views if v.get('candidate') == k and v['search'] == folder.name]
        main = [v for v in mine if v['deciding']]; rows = decisions.get(k)
        if rows is None:
            late = any(v['kind'] == 'TIMEOUT' for v in mine)
            lines.append(f"{candidate_words(k, face, seals)}：" + ('时间用完，没搜完' if late else '没有写放弃原因（可能是时间用完，没搜完）')); continue
        stage = {'approach': '卡在接近段（还没碰到箱子）', 'contact': '接近能走，卡在压入', 'detach': '接近和压入能走，卡在把箱子拉出来或拉出以后'}.get(rows[0]['stage'], rows[0]['stage'])
        parts = []
        for r in rows:
            name = PROFILE_WORDS.get(r['profile'], r['profile'])
            seen = [v for v in main if r['profile'] is None or v['profile'] == r['profile']]
            text = '、'.join(dict.fromkeys(v['short'] for v in seen))
            if 'FOOTPRINT_NOT_INSIDE_THE_TRANSVERSE_BELT' in r['codes']: text += ('；' if text else '') + '另一条横带放不下这一箱'
            text = text or '、'.join(object_name(a) + ' 与 ' + object_name(b) + ' 太近' for a, b in r['pairs']) or '、'.join(CODE_WORDS.get(c, c) for c in r['codes']) or '原因没写'
            parts.append((name, text))
        # Several profiles with one and the same reason are one line.
        grouped = collections.OrderedDict()
        for name, text in parts: grouped.setdefault(text, []).append(name)
        lines.append(f"{candidate_words(k, face, seals)}：{stage}")
        lines += [f"    {'、'.join(n for n in names if n) + '：' if any(names) else ''}{text}" for text, names in grouped.items()]
    return lines


def _contact_end(folder, q_start):
    """The contact end state of the branch that starts at ``q_start`` (the endpoint validate requests hold it as q_start)."""
    best = None
    for f in folder.glob('contact-endpoint*-native.json'):
        if '-ik' in f.name:
            continue
        d = _json(f) or {}
        q = (d.get('request') or {}).get('q_start')
        if q is None:
            continue
        q = np.asarray(q, float); dist = float(np.max(np.abs(q[3:] - q_start[3:])))
        if best is None or dist < best[0]:
            best = (dist, q)
    return None if best is None else best[1]


def _dense(path):
    out = [np.asarray(path[0], float)]
    for a, b in zip(path[:-1], path[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(1, int(np.ceil(np.max(np.abs(b - a)) / DISPLAY_STEP)))
        out += [a + (b - a) * k / n for k in range(1, n + 1)]
    return out


def failure_plan(view, model):
    """A plan-shaped dict the 3D view replays: the failed line up to its failing state (display only, never sent)."""
    from unloading_sim.workbench.single_carton.scene_motion import _flange
    q = _dense(view['path'])
    t = [0.]
    for a, b in zip(q[:-1], q[1:]):
        t.append(t[-1] + max(float(np.max(np.abs(b - a))) / DISPLAY_JOINT_SPEED, 1e-3))
    points = [dict(t=float(ti), q=[float(x) for x in qi]) for ti, qi in zip(t, q)]
    segment = dict(stage='failed_' + view['stage'], package=dict(prepared=dict(points=points, send_duration_s=t[-1] if t[-1] > 0 else 1.)))
    plan = dict(segments=[segment], q_start=points[0]['q'], display_only_failure=True, failure_label=view['label'])
    a = view.get('attachment')
    if a and a.get('pose') is not None:
        A = np.asarray(a['pose'], float)
        rest = _flange(model, q[0]) @ A
        plan.update(target=dict(id=view['target'], pose=rest.tolist(), size_m=list(a['size'])),
                    binding=dict(physical_cycle=dict(attachment=A.tolist())))
    return plan


def neighbour_info(carton_dir, target, recheck_dir=None):
    """dict(ids=[allowed neighbour ids], rest=[(id, overlap m)], recheck=None | dict(file, any_contact, states,
    firsts=[(id, surface distance m, first state, chunk end state)])) for a planned target; ``recheck_dir`` is a folder holding the same carton's
    record-only re-check files (detach sent path checked again without the permission), if any."""
    carton_dir = Path(carton_dir)
    ids = []
    for f in sorted(carton_dir.glob(f'{target}-*/detach*-native.json')):
        rec = ((_json(f) or {}).get('request') or {}).get('payload_neighbour_record_only') or {}
        for i in rec.get('object_ids') or []:
            if i not in ids:
                ids.append(i)
    rest = []
    r = _json(carton_dir/f'{target}-payload-rest-check.json') or {}
    for o in (r.get('payload_neighbour_contact') or {}).get('overlaps') or []:
        rest.append((o['id'], float(o['overlap_depth_m'])))
    recheck = None
    for base in [carton_dir] + ([Path(recheck_dir)] if recheck_dir else []):
        if not (base/f'{target}-candidates.json').exists():
            continue                     # this folder belongs to another target
        for f in sorted(base.glob('*-payload-neighbour-contact.json')):
            d = _json(f) or {}
            chunks = d.get('chunks') or []
            total = max((int(c['states'][1]) for c in chunks if c.get('states')), default=0)
            firsts = [(c['first']['pair'][1], c['first'].get('surface_distance_m'), int(c['first'].get('state') or 0), int(c['states'][1]))
                      for c in chunks if c.get('first') and c['first'].get('pair')]
            recheck = dict(file=f.name, any_contact=d.get('any_contact'), states=total, firsts=firsts, neighbour_ids=d.get('neighbour_ids') or [])
            break
        if recheck:
            break
    return dict(ids=ids, rest=rest, recheck=recheck)


def neighbour_words(info, world_by_id=None):
    """Lines (Chinese) about a planned target's neighbour permission."""
    if not info or not (info['ids'] or info['rest'] or info['recheck']):
        return ['脱垛段没有点名临箱（2 cm 内没有别的箱、贴邻块、未定箱体或邻箱阴影体）']
    names = collections.Counter(object_name(i, world_by_id) for i in info['ids'])
    lines = ['脱垛段允许被抓箱接触的临箱（橙色）：' + '、'.join(n if k == 1 else f'{n} ×{k}' for n, k in names.items())]
    if info['rest']:
        lines.append('静止时与临箱的重叠（只记录，不否决）：' + '、'.join(f"{object_name(i, world_by_id)} {1000*d:.1f} mm" for i, d in info['rest']))
    r = info['recheck']
    if r is None:
        lines.append('去掉许可的脱垛复查：这次重放没写（离线工具不跑规划后的异步审计；看 records 重放）')
    elif not r['firsts']:
        lines.append('去掉许可的脱垛复查：全程通过（不靠这条许可也过）')
    else:
        objs = collections.OrderedDict()
        for i, d, s0, end in r['firsts']:
            o = objs.setdefault(i, dict(d=[], s=[], end=0)); o['s'].append(s0); o['end'] = max(o['end'], end)
            if d is not None: o['d'].append(d)
        parts = []
        for i, o in objs.items():
            dmin = min(o['d']) if o['d'] else None
            how = '相交' if dmin is not None and dmin <= 0 else f'只有 {1000*dmin:.2f} mm' if dmin is not None else '间距不足'
            span = '只在脱垛起点' if max(o['s']) == 0 else f"从路线 {100*min(o['s'])/max(r['states'], 1):.0f}% 起"
            parts.append(f"{object_name(i, world_by_id)} {how}（{span}，不过的分块止于路线 {100*o['end']/max(r['states'], 1):.0f}%）")
        lines.append('去掉许可的脱垛复查（只记录）：' + '；'.join(parts) + '，之后的分块全部通过')
    return lines
