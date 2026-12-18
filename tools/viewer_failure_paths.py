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
        if '挡板' in name and o.get('pose') is not None:
            return f"{'左' if np.asarray(o['pose'], float)[1, 3] < 0 else '右'}侧挡板（{part}）"
        return f"{name or '布局件'}（{part}）"
    m = re.search(r'carton-(\d+)$', s)
    if m:
        return f'{m.group(1)} 号箱'
    if s.startswith('part_') and s.endswith('_lip'):
        return f'吸盘唇边 {s}'
    if re.fullmatch(r'link_\d', s):
        return f'机械臂 {s}'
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
    if n.startswith('detach') and '-end-precheck-' in n:
        return 'detach', '脱垛尾边预检', n.split('-end-precheck-')[0] + '-tail'
    if n.startswith('detach-') and not n.startswith('detach-transfer') and '-sent' in n:
        return 'detach', '脱垛路径审计', n.split('-sent')[0] + '-audit'
    branch = '（另一关节分支）' if re.search(r'-(b\d|alt\d)(-|$)', n) else ''
    table = [('approach-observation-via', 'approach', '接近段经观测位中转'), ('approach-line', 'approach', '接近段直连线'),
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


def _probe_states(folder, request):
    """The joint states a validate request checked, up to its whole probe path (list of arrays)."""
    if request.get('probe_path'):
        return [np.asarray(q, float) for q in request['probe_path']]
    ref = request.get('probe_path_ref')
    if ref and (folder/ref['file']).exists():
        states = np.load(folder/ref['file'], allow_pickle=False)
        return list(states[: int(ref['end_state']) + 1])
    return None


def _parent_path(folder, request, name):
    """Older compact tail records refer to a standalone two-state array."""
    if '-end-precheck-' not in name:
        return request
    parent = name.split('-end-precheck-')[0] + '-probe-path.npy'
    try:
        path = np.load(folder/parent, mmap_mode='r', allow_pickle=False)
        tail = np.asarray(_probe_states(folder, request), dtype=path.dtype)
        if len(path) >= 2 and path[-2:].shape == tail.shape and path[-2:].tobytes() == tail.tobytes():
            return dict(request, probe_path=None, probe_path_ref=dict(file=parent, start_state=len(path)-2, end_state=len(path)-1))
    except (OSError, ValueError, TypeError):
        pass
    return dict(request, tail_only=True)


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


def failure_views(carton_dir, target, world=None):
    """[view] for one searched target in one carton folder (batch_feasibility carton-k or a task record)."""
    carton_dir = Path(carton_dir)
    world_by_id = {o['id']: o for o in world or []}
    groups = collections.OrderedDict(); totals = collections.Counter()
    for folder in sorted(p for p in carton_dir.glob(f'{target}-*') if p.is_dir()):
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
            request = _parent_path(folder, request, f.name)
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
            if request.get('tail_only'):
                where = '仅有尾边局部记录，全局位置未知'
            elif key.endswith(('-tail', '-audit')):
                edge = int((request.get('probe_path_ref') or {}).get('start_state', 0)) + int(first['failure'].get('edge', 0))
                where += f'（首条记录的全局边 {edge}，边内比例 {first["failure"].get("fraction")}）'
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
