"""Why a carton was not planned, in the 3D view (user 2026-12-09 "把规划不出来的原因做到三维查看器里").

    M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev21 ROS_DOMAIN_ID=44 .venv/bin/python tools/view_field_failures_in_sim.py [--tree DIR] [--job ID]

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

Since 2026-12-10 (user "把现在成功和失败的，都做到三维查看器里"):

- a failed carton has a third list, 失败线路: every kind of line its search checked and rejected (stage + object hit, e.g.
  "转运直线 · 上盖板 · 19/21 个点"), from its own search records (``tools/viewer_failure_paths.py``). Choosing one replays
  that line in the 3D view up to the state where it failed (the carton on the tool for a loaded line), the object hit
  red (layout parts and robot / tool parts too). A line that never got a path (an OMPL timeout, a Pilz contact line
  that could not be generated) shows its start and end joined by a joint-space line, labelled as such;
- a planned carton shows, besides its plan, the neighbours its carried carton was allowed to touch in the detach
  (payload_neighbour_contact, orange), the at-rest overlaps recorded only and, with ``--records`` (a replay run with
  the record-only audits inline), the detach re-check without that permission;
- each carton is shown in the world its own search used (``native-scene-<target>.json`` when the record has it);
- ``--replay DIR=标签`` names a replay; ``只看失败`` keeps only the batch entries with a failed carton.

Display only: reads records, no device import or connection, no permit, no motion or valve command; every plan shown
is the record's (or an offline replay's) planning result, not robot feedback and not physical acceptance; a failed line
is a line the planner rejected, never sent.
Since 2026-12-11 (user "把作业停下的原因，做到三维查看器里", ``tools/viewer_job_stop.py``):

- a job list (every job of the tree: time, cartons taken, why it stopped); the viewer opens at the newest job's stop;
- the stop round is an entry of its own ("■ 第 N 轮 · 作业在这里停下"): the job's end in words (each batch's end, a
  failed recheck with how far the next carton moved, the grip-failed rounds, the pressed / unseen cartons of the stop
  frame), its frame from its own task record, from the frame the job writes when it ends at an observation
  (``stop_frame``, since 2026-12-11), or - older jobs - the previous batch head frame without that batch's taken
  cartons, said so;
- detections that are not measured boxes are drawn: a lower carton by its demoted envelope (light purple), an unseen
  one (HIDDEN_EXTENT_...) by the box around its visible depth returns (amber, only the part it shows); choosing a
  pressed carton marks it magenta and the cartons on top of it red.

Since 2026-12-22 (user "把失败原因做到三维查看器里"), for records of the layered search:

- every candidate (which face, how many cups) has its own lines; the reason the planner itself gave it up for is marked ★
  and listed first, the text panel says per candidate how far it got and why it ended;
- the reason and the two things that touch are written into the 3D picture; "看碰撞处" puts the camera at them;
- a tool line the native planner refused without a reason gets a kinematic one (how far the arm can follow the line with
  the tool attitude kept), labelled as computed for display; the text panel scrolls and no longer covers the 3D view.

``--screenshot PREFIX`` writes the window for each round and target (a failed one at its first failed line's failing
state; every row of a stop entry) and exits; ``--all-jobs`` does that for every job of the tree.

Since 2026-12-23 (user "第 1、2 轮之间为什么没有连续抓取，这条做到三维查看器里", ``tools/viewer_continuity.py``): a round after which
the arm went back instead of going straight to the next carton has an entry 没接上 in the carton list: the next carton
magenta in that round's own frame, the carton on top of it, the reason and the time it cost.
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
import viewer_failure_paths as FP  # noqa: E402
import viewer_job_stop as JS  # noqa: E402
import viewer_continuity as VC  # noqa: E402

OVERLAP, TARGET_CAT, CLOSE, NEIGHBOUR = '静止重叠的对象', '没规划出来的这一箱', '碰到 / 间距不足的对象', '脱垛段允许接触的临箱'
PRESSED, UNSEEN, ON_TOP = '下层·被压（这轮不抓）', '看不全（只画看得到的部分）', '压在选中箱上面的箱'
EXTRA_COLOURS = {OVERLAP: '#ff2e2e', TARGET_CAT: '#ff4fd8', CLOSE: '#ff2e2e', NEIGHBOUR: '#ff9f1c', PRESSED: '#b39ddb', UNSEEN: '#ffb347',
                 ON_TOP: '#ff2e2e'}
UNSEEN_REASON = 'HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD'
BELT_CHOSEN, BELT_OTHER = '横带（这一箱放在这条带上）', '横带'
BELT_COLOURS = {BELT_CHOSEN: '#00e5ff', BELT_OTHER: '#4dd0e1'}


def belt_release(task_dir, target):
    """The chosen release of ``target`` in a task folder when it is over a transverse belt (release_pose transverse_belts,
    2026-12-11): the chosen row of release-region-<profile>.json, or None."""
    for path in sorted(Path(task_dir).glob(f'{target}-*/release-region-*.json')):
        d = M.read_json(path, {}) or {}
        chosen = d.get('chosen') or {}
        if str(d.get('result', '')).startswith('CHOSEN') and chosen.get('receiver'):
            belts = {b['id']: b for b in (d.get('transverse_belts') or {}).get('belts') or []}
            return dict(chosen, belt=belts.get(chosen['receiver']), belt_summary=d.get('belt_summary'), screened=len(d.get('screened') or []))
    return None


def belt_words(info):
    """Text lines of a release over a transverse belt."""
    x, y, z = info['release_point_m']
    footprints = info.get('belt_footprint') or []
    if isinstance(footprints,dict):
        return [f"分层放箱 · 横带 {info['receiver']}，释放点 TCP ({x:+.3f}, {y:+.3f}, {z:+.3f}) m"]
    fit = next((f for f in footprints if f.get('inside')), None)
    edge = (info.get('check') or {}).get('edge_alignment') or {}
    out = [f"释放：横带 {info['receiver']}（青色薄板），释放点 TCP ({x:+.3f}, {y:+.3f}, {z:.2f}) m，筛到第 {info['order'] + 1} 个点"
           f"（纵带 21 个点都不行以后）" + (f"，箱子绕竖直轴转 {edge['turn_deg']:.0f}° 让箱边平行于 X/Y" if edge.get('turn_deg') is not None else '')]
    if fit is not None:
        out.append(f"  测得箱投影 X {fit['footprint_x_m'][0]:+.3f}…{fit['footprint_x_m'][1]:+.3f}、Y {fit['footprint_y_m'][0]:+.3f}…"
                   f"{fit['footprint_y_m'][1]:+.3f} m，在带面内（四边各留 1 cm）；箱底 z {fit['carton_bottom_z_m']:+.3f} m，"
                   f"离带面 {fit['drop_to_belt_m']:.2f} m 落下")
    out.append('  规划世界里两条横带在工作空间地面（z −0.15 m）以下、没有进规划；落下的箱子按落在地面上建模（比真实带面高约 0.12 m）')
    return out
PAYLOAD_REST_DEPTH_M = .001
MORE_REASONS = {'NO_TRUSTWORTHY_DOMINANT_VISIBLE_PLANE': '找不到可靠的主可见平面', 'DUPLICATE_OF_NESTED_INSTANCE_SAME_MEASURED_BOX': '与另一检测是同一箱',
                'OUTSIDE_WORKSPACE_IGNORED': '在工作空间外（忽略）'}
STAGE = dict(approach='接近段', contact='接触段', detach='脱垛', transfer='转运', detach_transfer='脱垛转运', release='释放',
             return_empty='空载回程', withdraw='退离', loaded_return='带载返回')
CODE = {'NATIVE_SOLVER_BUDGET_EXHAUSTED': '原生规划超时', 'ALL_PROFILES_REJECTED': '所有外拉方案都被否',
        'IK_NOT_FOUND': '找不到逆解', 'NATIVE_IK_FAILED': '找不到逆解', 'CLEARANCE_INSUFFICIENT': '间隙不足',
        'HOLDING_CAPACITY_INSUFFICIENT': '吸附力余量不足', 'FAST_TIER_TIME_BOX': '快速档超时（未搜完）',
        'NO_CONTACT_CANDIDATE': '没有可用的吸附位置', 'SENT_PATH': '下发路径审核没过', 'J1_DIRECTION_REJECTED': 'J1 方向不符',
        'NATIVE_PLANNING_FAILED': '原生规划失败', 'NO_RELEASE_REGION_POINT_PASSED': '没有一个释放点通过'}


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


def preparation_refusals(task_dir):
    """{target id: words} of the cartons the layer preparation left out before any search (task events, 2026-12-23)."""
    path = task_dir/'events.jsonl'; out = {}
    boxes = {b['detection_index']: b['id'] for b in (M.read_json(task_dir/'geometry.json', {}) or {}).get('boxes') or []}
    if not path.exists(): return out
    for line in path.read_text().splitlines():
        if 'field_layer_preparation' not in line: continue
        try: e = json.loads(line)
        except ValueError: continue
        if e.get('kind') != 'field_layer_preparation': continue
        for r in e.get('targets') or []:
            code = r.get('rejected')
            if not code or r.get('index') not in boxes: continue
            text = MORE_REASONS.get(code, code)
            if code == 'REOBSERVE_BOTTOM_ENVELOPE_CONSUMES_RELEASE_GAP' and r.get('margins'):
                m = max(r['margins'], key=lambda x: x['remaining_m'])
                text = (f"箱底看不准：规划用的箱子模型底面比实测箱底低 {1000*m['bottom_extension_m']:.1f} mm，"
                        f"按这个底面放箱还差 {-1000*m['remaining_m']:.1f} mm 间隙")
            out[boxes[r['index']]] = '没有搜索，准备阶段就排除了：' + text
    return out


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
    prepared = preparation_refusals(task_dir)
    for t in target_ids:
        if reasons.get(t):
            continue
        if t in prepared:
            reasons[t].append(prepared[t]); continue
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
        outcome = 'LOWER' if reason == M.LOWER_REASON else 'UNSEEN' if reason == UNSEEN_REASON else 'REFUSED'
        text = M.REASON_TEXT.get(reason, MORE_REASONS.get(reason, reason))
        if outcome == 'LOWER':
            under = ((r.get('evidence') or {}).get('resting_under'))
            text += f"（压在它上面的：{short_id(under)}）" if under else ''
        rows.append((i, None, outcome, text))
    return rows, marks


def job_items(records, entry):
    """The entries of one job: every round with a task record, and the round it stopped at (``stop``)."""
    out = []; rounds = entry['job'].get('rounds') or []
    gaps = VC.gaps(records, entry)
    stop_no = entry['summary']['stop_round'] if entry['job'].get('state') == 'ENDED' else None
    for rnd in rounds:
        task = rnd.get('task_id'); stop = rnd.get('round') == stop_no
        time_text = (f"■ 第 {rnd['round']} 轮 · 作业在这里停下：{entry['summary']['label']}" if stop else f"第 {rnd['round']} 轮")
        if task and (records/task).is_dir():
            rows, marks = round_rows(records, rnd, records/task)
            if rnd.get('grip_failed'):
                rows = [r if r[2] != 'PLANNED' else (r[0], r[1], r[2], '规划成功并执行了，但吸盘没吸住（真空没建立，箱子留在原处）') for r in rows]
            gap = gaps.get(rnd['round'])
            if gap is not None:      # its own entry in the carton list: the next carton, and why the arm went back first
                at = next((k + 1 for k, r in enumerate(rows) if r[2] == 'PLANNED'), 0)
                title = f"第 {rnd['round']}、{gap['after']} 轮之间没有连续抓取：" if gap['after'] else '抓完这一箱没有接着抓：'
                rows.insert(at, (gap['next'], None, 'GAP', title + '；'.join(gap['lines'])))
            out.append(dict(rnd=rnd, gap=gap, task=task, dir=records/task, geo=records/task, rows=rows, marks=marks, taken=[],
                            time=time_text, kind=rnd.get('plan_source', ''), stop=stop, job=entry))
        elif stop:
            frame = JS.stop_frame_task(records, rnd)
            if frame:
                rows, marks = round_rows(records, rnd, records/frame)
                out.append(dict(rnd=rnd, task=frame, dir=records/frame, geo=records/frame, rows=rows, marks=marks, taken=[],
                                time=time_text, kind='作业停下时写盘的帧', stop=True, job=entry))
                continue
            head, taken = JS.fallback_frame(rounds, rnd)
            if head and (records/head).is_dir():
                out.append(dict(rnd=rnd, task=head, dir=records/head, geo=records/head, rows=JS.rows_without_frame(rnd), marks={},
                                taken=taken, time=time_text, kind='这一轮的帧没写盘，显示上一批批首帧去掉已取箱', stop=True,
                                noframe=True, job=entry))
    stops = [i for i in out if i.get('stop')]
    return stops + [i for i in out if not i.get('stop')]


def attempt_items(roots, entry):
    """Offline replays of single cartons of this job, each an entry of its own after the field rounds. A folder below ``roots``
    with ``attempts.json`` (dict(job, round, attempts=[dict(dir, detection_index, label)])) belongs to the job it names."""
    out = []
    for index in sorted(p for root in roots for p in ([root] if root.is_file() else [root/'attempts.json', *root.glob('*/attempts.json')])):
        d = M.read_json(index, {}) or {}
        if not d.get('job') or d['job'] != entry['id']: continue
        source = next((r for r in entry['job'].get('rounds') or [] if r.get('round') == d.get('round')), None)
        if source is None: raise SystemExit(f"{index}：作业里没有第 {d.get('round')} 轮")
        for a in d['attempts']:
            folder = index.parent/a['dir']; k = int(a['detection_index'])
            observation = M.read_json(folder/'observation.json')
            if observation is None: raise SystemExit(f'{folder} 没有 observation.json')
            if observation.get('observation_id') != source.get('observation_id'):
                raise SystemExit(f'{folder} 不是第 {d.get("round")} 轮那一帧的重放')
            report = (M.read_json(folder/'replay-report.json', {}) or {}).get('plan_cycle_entry') or {}
            ready = report.get('outcome') == 'PLAN_READY'
            rnd = dict(round=source['round'], task_id=a['dir'], plan_source='离线补测（不是真机）', observation_id=observation['observation_id'],
                       target_order=dict(order=[k]), batch_queue=[k], planning='PLAN_READY' if ready else 'FAILED', target_detection_index=k if ready else None)
            rows, marks = round_rows(folder, rnd, folder)
            out.append(dict(rnd=rnd, task=a['dir'], dir=folder, geo=folder, rows=rows, marks=marks, taken=[], attempt=True,
                            time=f"离线补测 · {k} 号箱 · {a['label']}", kind='', stop=False, job=entry))
    return out


def review_items(records, selection, alternate, replays=None):
    """Pin a field review to the job, frame and detection, including unsolved targets."""
    spec = json.loads(selection.read_text())
    job = json.loads((records/'jobs'/spec['job']/'job.json').read_text())
    rows = {r['round']: r for r in job['rounds']}
    items = []
    for spec_row in spec['entries']:
        rnd = rows[spec_row['round']]
        geo = records/rnd['task_id']
        offline = bool(spec_row.get('alternate'))
        replay = spec_row.get('replay')
        folder = alternate if offline else geo
        if replay:
            if replays is None or replay not in ('head','partial','successor') or len(spec_row['targets']) != 1:
                raise ValueError('REVIEW_REPLAY_SOURCE_REQUIRED')
            folder = replays/replay
            offline = True
        obs = json.loads((geo/'observation.json').read_text())
        if (not rnd['observation_id'].startswith(spec_row['frame']) or
                obs['observation_id'] != rnd['observation_id'] or
                json.loads((folder/'observation.json').read_text())['observation_id'] != rnd['observation_id']):
            raise ValueError('REVIEW_FRAME_MISMATCH')
        boxes = {b['detection_index']: b['id'] for b in json.loads((geo/'geometry.json').read_text())['boxes']}
        selected = [(n, boxes[n], 'PLANNED' if not offline and not spec_row.get('failed_trial') and rnd.get('target_detection_index') == n
                     and rnd.get('planning') == 'PLAN_READY' else 'FAILED', desc) for n, desc in spec_row['targets']]
        if replay:
            n, ident, _, desc = selected[0]
            selected = [(n, ident, 'PARTIAL' if replay == 'partial' else 'PLANNED', desc)]
        key = replay+'-' if replay else 'alt-' if offline else 'trial-' if spec_row.get('failed_trial') else ''
        items.append(dict(task=key+rnd['task_id'], dir=folder, geo=geo, replay=replay,
                          rnd=rnd, rows=selected, marks={}, taken=[boxes[n] for n in spec_row.get('taken', [])], time=spec_row['label'],
                          kind='离线' if offline else '现场', lift=obs.get('lift_state'), start=obs['q_start'], info=spec_row.get('info', [])))
    return items, job


def review_paths(paths):
    """Prefer the first audited collision on the pull to a failed IK attempt."""
    def rank(v):
        return (not (v['stage']=='detach' and v['kind']=='COLLISION' and len(v.get('path') or [])>2),
                v['kind']!='COLLISION', not bool(v.get('path')))
    def readable(text):
        return re.sub(r'_BAS[^（）]*?整体模型（(part_\d+)）', r'输送带组件（\1）', text)
    result = []
    seen = set()
    for v in sorted(paths,key=rank):
        # Adjacent audit chunks may report the same obstruction. Keep the first witness.
        label = re.sub(r'-sent-p[0-9]+', '-sent', v['label'])
        if label in seen:
            continue
        seen.add(label)
        for src,dst in [('detach-top_grip_front_pull_060mm','顶吸外拉（余量 60 mm）'),
                         ('detach-top_grip_front_pull','顶吸外拉'),('-end-precheck-sent','终点检查'),
                         ('-sent','路径检查')]:
            label=label.replace(src,dst)
        result.append(dict(v,label=readable(label),text=readable(v['text'])))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--tree', type=Path, default=None)
    parser.add_argument('--job', default=None, help='job id (prefix); default the newest job with rounds')
    parser.add_argument('--config', type=Path, default=None, help='configuration for the 3D model (default: the tree\'s start.sh variant)')
    parser.add_argument('--replay', action='append', default=[],
                        help='offline batch replays (tools/batch_feasibility.py outputs: <dir>/<frame>/batch-feasibility.json), '
                             'DIR or DIR=标签; may be given several times (e.g. 改前 / 改后) - each carton k of each frame is one entry')
    parser.add_argument('--records', type=Path, default=None,
                        help='a replay of the same frames run with the record-only audits inline (<dir>/<frame>/carton-k/...): '
                             'its detach re-check without the neighbour permission is shown for planned cartons')
    parser.add_argument('--size', default='1600x1000')
    parser.add_argument('--screenshot', type=Path)
    parser.add_argument('--all-jobs', action='store_true', help='with --screenshot: every job of the tree, not only the chosen one')
    parser.add_argument('--cam', default=None, help='camera "back_m,az_offset_deg,elevation_deg" (default .35,0,-28)')
    parser.add_argument('--notes', type=Path, default=None,
                        help='a text file (e.g. the list of merged changes) shown by the "改动说明" button; display only')
    parser.add_argument('--at-release', action='store_true',
                        help='with --screenshot: a planned carton is shown at its release (the end of the loaded motion)')
    parser.add_argument('--review-replays', type=Path, help='Saved full and partial paths tied to the reviewed frame')
    parser.add_argument('--review-set', type=Path, help='Curated rounds and detection ids from one field job')
    parser.add_argument('--attempts', type=Path, action='append', default=None,
                        help='folder (or attempts.json) with offline replays of cartons of a job; default outputs/field-candidate')
    parser.add_argument('--only-attempts', action='store_true', help='with --screenshot: only the offline replays')
    parser.add_argument('--alternate-record', type=Path, help='Read-only alternate replay of the same observation')
    args = parser.parse_args()
    tree = args.tree or tree_of_start()
    records = tree/'outputs/single_carton'
    items = []; totals = []; group_totals = {}
    if args.review_set:
        items, document = review_items(records, args.review_set, args.alternate_record, args.review_replays)
        job = dict(id=document['job_id'], job=document)
        args.config = args.config or Path(document['config_path'])
    elif args.replay:
        for spec in args.replay:
            root_dir, _, name = str(spec).partition('=')
            root_dir = Path(root_dir); name = name or root_dir.name
            planned = queued = 0
            for summary_path in sorted(root_dir.glob('*/batch-feasibility.json')):
                d = M.read_json(summary_path, {}) or {}
                geo = Path(d['record'])
                planned += int(d.get('batch_size') or 0); queued += len(d.get('queue') or [])
                for c in d.get('cartons') or []:
                    k = int(c['carton'])
                    rnd = dict(round=k, task_id=f"{summary_path.parent.name}/carton-{k}", plan_source=f"离线 {name} · {summary_path.parent.name}",
                               target_order=d.get('order'), batch_queue=c.get('remaining'), planning=c.get('outcome'),
                               target_detection_index=c.get('detection_index'), reason=c.get('error'),
                               observation_id=d.get('observation_id'))
                    folder = summary_path.parent/f'carton-{k}'
                    rows, marks = round_rows(records, rnd, folder, geo)
                    taken = [x.get('target') for x in d['cartons'] if int(x['carton']) < k and x.get('target')]
                    recheck = args.records/summary_path.parent.name/f'carton-{k}' if args.records else None
                    items.append(dict(rnd=rnd, task=rnd['task_id'], dir=folder, geo=geo, rows=rows, marks=marks, taken=taken, recheck=recheck,
                                      time=f"{name} {summary_path.parent.name} 批内第 {k} 箱", kind=rnd['plan_source'], group=name))
            totals.append(f"{name}：本帧最上一层同帧规划出 {planned}/{queued} 箱")
            group_totals[name] = totals[-1]
        job = dict(id='离线重放', job={})
    else:
        all_jobs = JS.job_entries(records)
        if not all_jobs:
            raise SystemExit(f'{records}/jobs 下没有带轮次的作业')
        job = next((j for j in reversed(all_jobs) if args.job and j['id'].startswith(args.job)), all_jobs[-1])
        attempt_roots = args.attempts or [ROOT/'outputs/field-candidate']
        items.extend(job_items(records, job) + attempt_items(attempt_roots, job))
    if not items:
        raise SystemExit('没有可显示的轮次')
    config_path = args.config
    if config_path is None and not args.replay:      # the configuration the shown job itself ran with
        used = (job.get('job') or {}).get('config_path')
        config_path = Path(used) if used and Path(used).exists() else None
    if config_path is None:
        for line in (tree/'start-field.sh').read_text().splitlines():
            if line.startswith('CFG=') and '$(' not in line:
                config_path = Path(line.split('=', 1)[1].strip().strip('"').replace('$T', str(tree)))

    if config_path is None:
        raise SystemExit('找不到这次作业用的配置，请用 --config 指定')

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
    from unloading_sim.workbench.single_carton import scene_motion
    SCENE_COLOURS.update(EXTRA_COLOURS)
    state = dict(item=items[0], row=0, line=0, view=None, painted=[], cache={},
                 highlight=dict(target=None, overlap=set(), close=set(), neighbour=set(), pressed=set(), on_top=set()))
    typed = M.typed_task_objects(scene_gpu.task_objects)
    SHIFT_COLOUR = '#ff9f1c'

    def base_shift(item):
        """(x, y) m of an offline replay's base shift (replay_single_carton_record --stack-closer-m / --stack-shift-y-m,
        observation.json offline_stack_shift): the measured scene moved by +(x, y) towards the robot, i.e. the base (and the
        machine with it) moved by -(x, y) relative to the stack. (0, 0) for a field record."""
        key = ('shift', str(item['geo']))
        if key not in state['cache']:
            s = (M.read_json(item['geo']/'observation.json', {}) or {}).get('offline_stack_shift') or {}
            state['cache'][key] = (float(s.get('base_x_m') or 0.), float(s.get('base_y_m') or 0.))
        return state['cache'][key]

    def base_box(d):
        """Axis-aligned box (lo, hi) of the robot's base_link meshes in base_link (the display's mocap body at identity)."""
        if 'base_box' not in state['cache']:
            import mujoco
            pts = []
            for g in d.ids('robot:base_link'):
                R = np.zeros(9); mujoco.mju_quat2Mat(R, d.model.geom_quat[g]); R = R.reshape(3, 3)
                c, half = d.model.geom_aabb[g][:3], d.model.geom_aabb[g][3:]
                for sx in (-1, 1):
                    for sy in (-1, 1):
                        for sz in (-1, 1):
                            pts.append(d.model.geom_pos[g] + R @ (c + half * np.array([sx, sy, sz])))
            state['cache']['base_box'] = (np.min(pts, 0), np.max(pts, 0)) if pts else (np.array([-.1, -.1, 0.]), np.array([.1, .1, .2]))
        return state['cache']['base_box']

    def shift_geometry(shift):
        """Display boxes of the base before the shift (base_link box and the STEP base plate, both moved back by the shift)
        and a dimension arrow from there to the base now, plus the label anchors; ([], {}) without a shift or a 3D view."""
        view = state['view']; d = getattr(view, 'display', None)
        bx, by = shift
        if not (bx or by) or d is None:
            return [], {}
        lo, hi = base_box(d); back = np.array([bx, by, 0.])
        out = []
        def box(key, label, centre, half, rgba, R=None):
            P = np.eye(4); P[:3, 3] = centre
            if R is not None: P[:3, :3] = R
            out.append((key, label, P, np.asarray(half, float), rgba))
        box('base-shift-before-base', f'移动前的底座（base_link 外接盒，往 +X 退回 {bx:.2f} m）', (lo + hi) / 2 + back, (hi - lo) / 2,
            _rgba(SHIFT_COLOUR, .5))
        for o in (getattr(view, 'layout', None) or {}).get('kept') or []:
            if str(o['id']).endswith('part_006'):
                P = np.asarray(o['pose'], float).copy(); P[:3, 3] += back
                out.append(('base-shift-before-plate', '移动前的底座底板 STEP part_006', P, np.asarray(o['size'], float) / 2, _rgba(SHIFT_COLOUR, .5)))
        # A pole at the base before (orange) and now (white), the arrow between their tops, above the machine's moving
        # parts so that it is seen from any side; the labels at different heights (they would overlap from the side).
        u = -back / np.linalg.norm(back); yaw = np.arctan2(u[1], u[0])
        Rz = lambda t: np.array([[np.cos(t), -np.sin(t), 0], [np.sin(t), np.cos(t), 0], [0, 0, 1]])
        centre = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, 0.]); top = .62
        rgba = _rgba(SHIFT_COLOUR, .95)
        for k, c, colour in (('before', centre + back, rgba), ('now', centre, _rgba('#f1f5f9', .9))):
            box(f'base-shift-pole-{k}', '移动前的底座位置' if k == 'before' else '现在的底座位置', c + [0, 0, (lo[2] + top) / 2],
                (.004, .004, (top - lo[2]) / 2), colour)
        a, b = centre + back + [0, 0, top - .03], centre + [0, 0, top - .03]
        box('base-shift-arrow', f'底座移动 {np.linalg.norm(back):.2f} m', (a + b) / 2, (np.linalg.norm(back) / 2, .005, .005), rgba, Rz(yaw))
        for t in (yaw + np.pi - np.radians(28), yaw + np.pi + np.radians(28)):    # arrow head at the base now
            box(f'base-shift-head{t:.2f}', '', b + Rz(t) @ np.array([.025, 0, 0]), (.025, .005, .005), rgba, Rz(t))
        anchors = dict(before=centre + back + [0, 0, top + .11], now=centre + [0, 0, top + .04], arrow=(a + b) / 2 + [0, 0, -.07])
        return out, anchors

    def shift_words(shift):
        bx, by = shift
        move = ' '.join(x for x in ((f'沿 −X 移 {bx:.2f} m' if bx > 0 else f'沿 +X 移 {-bx:.2f} m' if bx < 0 else ''),
                                    (f'沿 −Y 移 {by:.2f} m' if by > 0 else f'沿 +Y 移 {-by:.2f} m' if by < 0 else '')) if x)
        return move

    def stack_words(shift):
        """The same shift said as the stack moving (offline attempts)."""
        return '、'.join(x for x in ((f"{'挪近' if shift[0] > 0 else '退远'} {1000*abs(shift[0]):.0f} mm" if shift[0] else ''),
                                    (f"横移 {1000*shift[1]:+.0f} mm" if shift[1] else '')) if x)

    def highlighted(manager, hide=None):
        out = []
        h = state['highlight']
        shift_boxes = shift_geometry(getattr(manager, 'base_shift', (0., 0.)))[0]
        for item in list(typed(manager, hide)) + list(getattr(manager, 'extra_objects', None) or []) + shift_boxes:
            oid = item[0]
            if oid in h['on_top'] and oid != h['target']:
                item = (oid, item[1] + ' · ' + ON_TOP, item[2], item[3], _rgba(EXTRA_COLOURS[ON_TOP], .95))
            elif oid in h['pressed'] and oid != h['target']:
                item = (oid, item[1] + ' · ' + PRESSED, item[2], item[3], _rgba(EXTRA_COLOURS[PRESSED], .6))
            if oid == h['target']:
                item = (oid, item[1] + ' · ' + TARGET_CAT, item[2], item[3], _rgba(EXTRA_COLOURS[TARGET_CAT], .75))
            elif oid in h['overlap'] or oid in h['close']:
                cat = OVERLAP if oid in h['overlap'] else CLOSE
                item = (oid, item[1] + ' · ' + cat, item[2], item[3], _rgba(EXTRA_COLOURS[cat], .95))
            elif oid in h['neighbour']:
                item = (oid, item[1] + ' · ' + NEIGHBOUR, item[2], item[3], _rgba(EXTRA_COLOURS[NEIGHBOUR], .9))
            out.append(item)
        return out
    scene_gpu.task_objects = highlighted

    class FailureTimeline(scene_motion.PlanTimeline):
        """A failed line (``display_only_failure``): the carton on the tool from its first state, no vacuum / release pause."""
        def carton_state(self, t):
            if self.carton is not None and self.plan.get('display_only_failure'):
                return 'carried'
            return super().carton_state(t)

        def label(self, t):
            if self.plan.get('display_only_partial'):
                return '离线脱垛检查 · 无转运、放箱或空返'
            if self.plan.get('display_only_failure'):
                return f"失败线路 · {self.plan.get('failure_label', '')}（播到失败的那一刻为止）"
            return super().label(t)
    scene_motion.PlanTimeline = FailureTimeline

    def paint(view):
        """Layout parts and robot / tool parts named by the highlight (task objects are coloured by ``highlighted``)."""
        d = getattr(view, 'display', None)
        if d is None:
            return
        for g in state['painted']:
            d.model.geom_rgba[g] = d.base_rgba[g]
        state['painted'] = []
        h = state['highlight']
        for colour, ids in ((EXTRA_COLOURS[CLOSE], h['close'] | h['overlap']), (EXTRA_COLOURS[NEIGHBOUR], h['neighbour'])):
            for oid in ids:
                for g in d.ids(oid) + d.ids('robot:' + str(oid)):
                    d.model.geom_rgba[g] = _rgba(colour, .95); state['painted'].append(g)

    def hit_points(view):
        """[(id, xyz)]: where the highlighted robot / tool / layout parts of the chosen failed line are now."""
        d = getattr(view, 'display', None); current = state.get('current')
        if d is None or not current: return []
        out = []
        for oid in current.get('hit_ids') or []:
            geoms = d.ids(oid) + d.ids('robot:' + str(oid))
            if geoms: out.append((oid, np.mean([d.data.geom_xpos[g] for g in geoms], 0)))
        return out

    def decorate(view):
        """Once per 3D view: the failed-line wording of the playback line, the highlight painter."""
        motion = getattr(view, 'motion', None)
        if motion is not None:
            original = motion.frame

            def frame(manager, fallback):
                f = original(manager, fallback)
                tl = motion.timeline
                if tl is not None and tl.plan.get('display_only_failure'):
                    f['lines'] = [x.replace('▶ 规划回放（规划结果，不是机器人反馈）', '▶ 失败线路回放（规划器检查过并否掉的线路，不是计划，不会下发）')
                                   .replace('计划路径已显示', '失败线路已显示').replace('点“▶ 回放计划”查看', '点“▶ 回放计划”重播')
                                  for x in f['lines']]
                return f
            motion.frame = frame
        update = getattr(view, '_update_model', None)
        if update is not None:
            def update_model():
                out = update(); paint(view); return out
            view._update_model = update_model
        overlay = getattr(view, '_overlay', None)
        if overlay is not None:
            def overlay_with_shift(image, q, source):
                overlay(image, q, source)
                shift = getattr(view.manager, 'base_shift', (0., 0.))
                anchors = shift_geometry(shift)[1]
                if not anchors or view.renderer is None: return
                w, h = image.size; colour = (255, 186, 90)
                for key, text in (('before', '橙杆：移动前的底座（原位）'), ('now', '白杆：现在的底座'),
                                  ('arrow', f'箱堆{stack_words(shift)}（离线假设）' if state['item'].get('attempt') else f'底座{shift_words(shift)}（整机：机械臂、皮带、侧板、顶盖一起移）')):
                    xy = view.project(np.asarray(anchors[key], float), w, h)[0]
                    if xy is None: continue
                    sp = scene_gpu._sprite(text, 15, colour)
                    view._panel(image, (xy[0] - sp.width / 2 - 7, xy[1] - 13, xy[0] + sp.width / 2 + 7, xy[1] + 13), .6)
                    scene_gpu._put(image, text, 15, colour, xy, 'mm')
            view._overlay = overlay_with_shift
            shifted = view._overlay

            def overlay_with_reason(image, q, source):
                """The chosen failed line's reason and the names of the two things that touch, in the 3D picture."""
                shifted(image, q, source)
                current = state.get('current')
                if state.get('gap') and view.renderer is not None:
                    w, h = image.size; sp = scene_gpu._sprite(state['gap'], 18, (255, 214, 140))
                    view._panel(image, (w/2 - sp.width/2 - 8, h - 78, w/2 + sp.width/2 + 8, h - 42), .75)
                    scene_gpu._put(image, state['gap'], 18, (255, 214, 140), (w/2, h - 60), 'mm')
                    return
                if not current or view.renderer is None or current.get('short') is None: return
                w, h = image.size
                def put(words, size, colour, xy):
                    sp = scene_gpu._sprite(words, size, colour)
                    x = float(np.clip(xy[0], sp.width / 2 + 10, max(w - sp.width / 2 - 10, sp.width / 2 + 10)))
                    view._panel(image, (x - sp.width / 2 - 8, xy[1] - size, x + sp.width / 2 + 8, xy[1] + size), .75)
                    scene_gpu._put(image, words, size, colour, (x, xy[1]), 'mm')
                put(f"{current['candidate_label']} · {current['short'].split('。')[0]}", 18, (255, 150, 150), (w / 2, h - 60))
                if '。' in current['short']:
                    put(current['short'].split('。', 1)[1], 15, (255, 214, 140), (w / 2, h - 26))
                used = []
                for oid, xyz in hit_points(view):
                    xy = view.project(xyz, w, h)[0]
                    if xy is None: continue
                    x, y = xy[0], float(np.clip(xy[1] - 34, 60, h - 100))
                    while any(abs(y - u[1]) < 30 and abs(x - u[0]) < 260 for u in used): y += 32
                    used.append((x, y)); put(FP.object_name(oid, state.get('names')), 15, (255, 120, 120), (x, y))
            view._overlay = overlay_with_reason

    config = load_config(config_path)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)

    def frame_world(item):
        scene = M.read_json(item['geo']/'site-scene.json', {}) or {}
        taken = set(item.get('taken') or [])
        return scene, [o for o in scene.get('world', []) if o.get('id') not in taken]

    def target_world(item, target):
        """The world the target's own search used, when the record has it (else None)."""
        if item.get('review_world') is not None:
            return item['review_world']
        f = item['dir']/f'native-scene-{target}.json' if target else None
        return (M.read_json(f, {}) or {}).get('world') if f is not None and f.exists() else None

    def views_of(item, target, world):
        key = (str(item['dir']), target)
        if key not in state['cache']:
            try:
                state['cache'][key] = FP.failure_views(item['dir'], target, world, model=model, limits=FP.urdf_limits(URDF))
            except Exception as e:      # display only: a record this reader does not understand is shown, not hidden
                state['cache'][key] = [dict(label='读失败记录出错', text=f'读失败记录出错 {type(e).__name__}: {e}', path=None, hit_ids=[],
                                            stage='?', attachment=None, kind='ERROR', target=target)]
        return state['cache'][key]

    def failed(item):
        return any(r[2] == 'FAILED' for r in item['rows'])

    def item_label(i):
        if args.review_set or i.get('attempt'):
            return i['time']
        return (f"{i['time']} · {i['task'][:8] if not args.replay else ''} · {i['kind'] if not args.replay else ''} · {i['rnd'].get('planning', '')}"
                + (f" → {i['rnd'].get('target_detection_index')} 号" if i['rnd'].get('planning') == 'PLAN_READY' else '')
                + (' · 有失败' if failed(i) else ''))
    by_label = {item_label(i): i for i in items}

    root = tk.Tk(); root.geometry(args.size)
    top = ttk.Frame(root); top.pack(side='top', fill='x', padx=6, pady=(6, 0))
    jvar = tk.StringVar()
    if args.review_set:
        ttk.Label(top, text='现场抓放复盘  ·  只读', padding=(4,0,12,0)).pack(side='left')
    elif args.replay:
        ttk.Label(top, text='离线批量重放').pack(side='left', padx=(0, 6))
    else:
        ttk.Label(top, text=f"{tree.name} 作业").pack(side='left', padx=(0, 4))
        jobs_by_title = {j['title']: j for j in all_jobs}
        jvar.set(job['title'])
        jbox = ttk.Combobox(top, textvariable=jvar, values=list(reversed(list(jobs_by_title))), state='readonly', width=62)
        jbox.pack(side='left', padx=(0, 6))

        def choose_job(_=None):
            entry = jobs_by_title[jvar.get()]
            items[:] = job_items(records, entry) + attempt_items(attempt_roots, entry); by_label.clear(); by_label.update({item_label(i): i for i in items})
            rbox.configure(values=list(by_label))
            if items:
                show(items[0], 0, new_job=True)
        jbox.bind('<<ComboboxSelected>>', choose_job)
    rvar = tk.StringVar(value=item_label(items[0]))
    rbox = ttk.Combobox(top, textvariable=rvar, values=list(by_label), state='readonly', width=58); rbox.pack(side='left')
    ttk.Label(top, text='箱').pack(side='left', padx=(10, 2))
    tvar = tk.StringVar()
    tbox = ttk.Combobox(top, textvariable=tvar, values=[], state='readonly', width=56); tbox.pack(side='left')
    def camera():
        state['cam_mode'] = 'camera'
        M.FIELD = state['item']['geo'].parent
        return state['view'] is not None and M.camera_view(state['view'], state['item']['geo'].name, state['view'].manager.boxes) and state['view'].draw()
    ttk.Button(top, text='相机视角', command=camera).pack(side='left', padx=(10, 0))

    def hit_view():
        """The camera at the place the chosen failed line touches."""
        view = state['view']; points = [x[1] for x in hit_points(view)] if view is not None else []
        robot = [x for x in points if np.linalg.norm(x[:2]) < 1.2]
        if not robot or not hasattr(view, 'camera'): return False
        cam = view.camera; cam.type = view.mj.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = np.mean(robot, 0); cam.distance = .95; cam.azimuth = 60.; cam.elevation = -12.
        return view.draw()
    ttk.Button(top, text='看碰撞处', command=hit_view).pack(side='left', padx=(6, 0))

    def base_view(draw=True):
        """From the side (the -Y side, looking along +Y): the base before and after the shift and the stack in one view."""
        state['cam_mode'] = 'base'
        view = state['view']
        if view is None or not hasattr(view, 'camera'): return False
        boxes = [np.asarray(b['pose'], float)[:3, 3] for b in view.manager.boxes or [] if 'pose' in b]
        stack = np.mean(boxes, 0) if boxes else np.array([-.6, 0., .25])
        bx, by = base_shift(state['item'])
        cam = view.camera; cam.type = view.mj.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [(stack[0] + bx) / 2, 0., .3]; cam.distance = 1.5 + abs(stack[0] - bx) / 2
        cam.azimuth = 90.; cam.elevation = -10.
        if draw: view.draw()
        return True
    ttk.Button(top, text='底座移动视角', command=base_view).pack(side='left', padx=(6, 0))

    def show_notes():
        """The --notes text in its own window (user 2026-12-18 "把所有改动都做到三维查看器里给我看"); display only."""
        win = tk.Toplevel(root); win.title(f'改动说明 · {args.notes.name}'); win.geometry('980x760')
        text = tk.Text(win, wrap='word', font=('Noto Sans CJK SC', 11)); bar = ttk.Scrollbar(win, command=text.yview)
        text.configure(yscrollcommand=bar.set); bar.pack(side='right', fill='y'); text.pack(fill='both', expand=True)
        text.insert('1.0', args.notes.read_text(encoding='utf-8')); text.configure(state='disabled')
    if args.notes is not None:
        ttk.Button(top, text='改动说明', command=show_notes).pack(side='left', padx=(6, 0))
        if not args.screenshot: root.after(1500, show_notes)
    top2 = ttk.Frame(root); top2.pack(side='top', fill='x', padx=6, pady=(4, 0))
    ttk.Label(top2, text='失败线路').pack(side='left', padx=(0, 2))
    pvar = tk.StringVar()
    pbox = ttk.Combobox(top2, textvariable=pvar, values=[], state='readonly', width=100); pbox.pack(side='left')
    only_failed = tk.BooleanVar(value=False)

    def refilter():
        values = [k for k, i in by_label.items() if not only_failed.get() or failed(i)]
        rbox.configure(values=values)
        if values and rvar.get() not in values:
            show(by_label[values[0]], first_row(by_label[values[0]]))
    ttk.Checkbutton(top2, text='只看有失败的', variable=only_failed, command=refilter).pack(side='left', padx=(12, 0))
    # Several replays (e.g. one per distance): one line cannot hold every total, so the chosen item's group is shown.
    total_var = tk.StringVar(value='  ·  '.join(totals) if len(totals) <= 3 else '')
    if totals:
        ttk.Label(top2, textvariable=total_var, foreground='#2a6').pack(side='left', padx=(16, 0))
    panel = ttk.Frame(root); panel.pack(side='top', fill='x', padx=6, pady=(4, 0))
    class TextPanel(ttk.Frame):
        """Read-only text of a fixed height with a scrollbar: a long failure list must not push the 3D view out."""
        def __init__(self, parent):
            super().__init__(parent)
            self.words = ''; self.box = tk.Text(self, height=13, wrap='word', font=('Noto Sans CJK SC', 10), bd=2, relief='groove', padx=6, pady=4)
            bar = ttk.Scrollbar(self, command=self.box.yview); self.box.configure(yscrollcommand=bar.set, state='disabled')
            bar.pack(side='right', fill='y'); self.box.pack(side='left', fill='both', expand=True)
            self.box.tag_configure('now', foreground='#c01818', font=('Noto Sans CJK SC', 10, 'bold'))

        def configure(self, text=None, **kw):
            if text is None: return super().configure(**kw)
            self.words = text; self.box.configure(state='normal'); self.box.delete('1.0', 'end')
            for line in text.split('\n'): self.box.insert('end', line + '\n', ('now',) if line.startswith('▶') else ())
            self.box.configure(state='disabled')

        def cget(self, key):
            return self.words if key == 'text' else super().cget(key)
    text = TextPanel(panel)
    text.grid(row=0, column=0, sticky='nsew'); panel.columnconfigure(0, weight=1)
    rgb_label = tk.Label(panel, cursor='hand2', bd=2, relief='groove'); rgb_label.grid(row=0, column=1, sticky='ne', padx=(6, 0))
    ttk.Label(root, foreground='#556', text='品红 = 选中的失败 / 被压箱 · 红 = 它碰到 / 间距不足的对象（挡板、上盖板、临箱、点云块、吸盘唇边）、静止重叠的对象或压在它上面的箱 · '
              '橙 = 成功箱脱垛段允许接触的临箱 · 浅紫 = 下层被压 · 琥珀 = 看不全（只画看得到的部分） · 黄 原箱 / 蓝 大箱 · '
              'RGB：绿 成功 · 红 失败 · 灰蓝 没搜 · 浅紫 被压 · 琥珀 看不全 · 灰 被拒 · 只读：成功箱回放记录里的计划，失败箱回放被否掉的线路').pack(fill='x', padx=8)

    OUT_RGB = dict(PARTIAL=(250, 170, 64), PLANNED=(61, 220, 132), FAILED=(255, 70, 70), NOT_SEARCHED=(120, 160, 220), OTHER_LAYER=(120, 160, 220),
                   SKIPPED=M.LOWER_RGB, LOWER=M.LOWER_RGB, REFUSED=(170, 170, 170), UNSEEN=(255, 179, 71), GAP=(232, 121, 249))
    OUT_TEXT = dict(PARTIAL='仅脱垛', PLANNED='成功', FAILED='失败', NOT_SEARCHED='未搜', OTHER_LAYER='本批外', SKIPPED='被压', LOWER='被压', REFUSED='拒',
                    UNSEEN='看不全', GAP='没接上')

    def first_row(item):
        """The first failed row of an entry (else its first row)."""
        return next((k for k, r in enumerate(item['rows']) if r[2] == 'FAILED'), 0) if only_failed.get() else 0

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
        if state['item'].get('noframe'):
            note = '停下这一轮的图没存盘：这是上一批批首帧（取箱前），编号不同，未标'
            draw.rectangle((0, 0, draw.textlength(note, font=font)+8, font.size+6), fill=(20, 24, 32))
            draw.text((4, 2), note, fill=(255, 179, 71), font=font)
            return pil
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
        pil = rgb(.5)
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

    def belt_boxes(chosen):
        """Display plates of release_pose.transverse_belts (2026-12-11), the chosen belt brighter."""
        out = []
        for b in ((config.get('release_pose') or {}).get('transverse_belts') or {}).get('belts') or []:
            P = np.eye(4); P[:3, 3] = [(b['x_m'][0] + b['x_m'][1]) / 2, (b['y_m'][0] + b['y_m'][1]) / 2, b['top_z_m'] - .005]
            half = np.array([(b['x_m'][1] - b['x_m'][0]) / 2, (b['y_m'][1] - b['y_m'][0]) / 2, .005])
            cat = BELT_CHOSEN if b['id'] == chosen else BELT_OTHER
            out.append((f"belt-{b['id']}", f"{b['id']} · {cat}", P, half, _rgba(BELT_COLOURS[cat], .9 if b['id'] == chosen else .45)))
        return out

    def extras_of(item):
        """Display boxes (id det-<i>) of the frame's detections that are not measured boxes (cached per entry)."""
        key = ('extra', str(item['geo']), item['task'])
        if key not in state['cache']:
            objs = []
            if not item.get('noframe'):
                try:
                    found = JS.detection_objects(item['geo'], item['rows'])
                except Exception as e:      # display only
                    found = {}; print('detection_objects:', type(e).__name__, e)
                for i, (P, half, kind) in found.items():
                    cat = PRESSED if kind == 'LOWER' else UNSEEN
                    objs.append((f'det-{i}', f"检测 {i} 号 · {cat}", P, half, _rgba(EXTRA_COLOURS[cat], .55 if kind == 'LOWER' else .7)))
            state['cache'][key] = objs
        return state['cache'][key]

    def show(item, row, line=0, new_job=False):
        new = state['item'] is not item or state['view'] is None or new_job
        state.update(item=item, row=row, line=line)
        rows = item['rows']
        tlabels = [f"{'—' if r[0] is None else r[0]} 号 · {OUT_TEXT[r[2]]} · {r[3][:60]}" for r in rows]
        tbox.configure(values=tlabels); tvar.set(tlabels[row] if tlabels else '')
        rvar.set(item_label(item))
        if len(totals) > 3 and item.get('group') in group_totals:total_var.set(group_totals[item['group']])
        sel = rows[row] if rows else None
        target = sel[1] if sel else None
        frame_scene, frame_objects = frame_world(item)
        world = target_world(item, target)
        names = {o['id']: o for o in frame_scene.get('world', [])}
        boxes = [b for b in (M.read_json(item['geo']/'geometry.json', {}) or {}).get('boxes') or [] if b.get('id') not in set(item.get('taken') or [])]
        box_ids = {b.get('id') for b in boxes}
        if item.get('noframe'):
            world_note = '显示的是上一批批首帧去掉那一批已取的箱（停下这一轮的帧没写盘）'
            world = frame_objects
        elif world is None:
            world_note = '显示的是这一帧的场景（去掉本批已取的箱）'
            world = frame_objects
        else:
            world_note = '显示的是这一箱搜索时用的场景（native-scene）'
            names.update({o['id']: o for o in world})
            world = [o for o in world if not (o.get('category') == 'carton' and o.get('id') in box_ids)]
        marks = item['marks'].get(target, dict(overlap=[], close=[])) if target else dict(overlap=[], close=[])
        lines = views_of(item, target, list(names.values())) if sel and sel[2] == 'FAILED' and target else []
        if args.review_set:
            lines = review_paths(lines)
        line = min(line, max(len(lines) - 1, 0)); state['line'] = line
        current = lines[line] if lines else None
        state['current'] = current; state['names'] = names
        state['gap'] = (item.get('gap') or {}).get('short') if sel and sel[2] == 'GAP' else None
        if current and current.get('landed'):
            # The empty-return request contains the settled envelope. Showing
            # this carton back on the stack would hide a time-zero collision.
            from unloading_sim.workbench.single_carton.geometry import corners
            landed = current['landed']
            vertices = corners(landed['pose'], landed['size_m']).tolist()
            boxes = [dict(b, **landed, corners_m=vertices) if b['id']==target else b for b in boxes]
        pbox.configure(values=[v['label'] for v in lines])
        pvar.set('离线检查 · 仅播放脱垛' if sel and sel[2]=='PARTIAL' else current['label'] if current else ('（成功箱：看上面的计划回放）' if sel and sel[2] == 'PLANNED' else '（这一箱没有失败线路记录）'))
        neighbour = FP.neighbour_info(item['dir'], target, item.get('recheck')) if sel and sel[2] == 'PLANNED' and target else None
        belt = belt_release(item['dir'], target) if sel and sel[2] == 'PLANNED' and target else None
        close = {c if str(c).startswith('site_layout') else 'site_layout_' + str(c) for c in marks['close']} | set(marks['close'])
        if current:
            close |= set(current.get('hit_ids') or [])
        # Pressed / unseen detections (stop rounds; every frame): the selected one magenta, the cartons on top of it red.
        by_det = {b.get('detection_index'): b.get('id') for b in boxes}
        det_id = lambda i: by_det.get(i) or f'det-{i}'
        pressed, on_top = set(), set()
        highlight_target = target if sel and sel[2] != 'PLANNED' else None
        if not item.get('noframe'):
            skipped = {x['detection_index']: x for x in (item['rnd'].get('target_order') or {}).get('skipped') or []}
            rejected = {x['detection_index']: x for x in (M.read_json(item['geo']/'geometry.json', {}) or {}).get('rejected') or []}
            pressed = {det_id(r[0]) for r in rows if r[2] in ('SKIPPED', 'LOWER')}
            if sel and sel[2] in ('SKIPPED', 'LOWER', 'UNSEEN', 'REFUSED'):
                highlight_target = det_id(sel[0])
                on_top = {det_id(a) for a in (skipped.get(sel[0]) or {}).get('above') or []}
                under = ((rejected.get(sel[0]) or {}).get('evidence') or {}).get('resting_under')
                if under:
                    on_top.add(under)
            if sel and sel[2] == 'GAP' and sel[0] is not None:
                highlight_target = det_id(sel[0])
                if (item.get('gap') or {}).get('under'): on_top.add(item['gap']['under'])
        state['highlight'] = dict(target=highlight_target, overlap=set(marks['overlap']), close=close,
                                  neighbour=set(neighbour['ids']) if neighbour else set(), pressed=pressed, on_top=on_top)
        plan = None
        if sel and sel[2] == 'PLANNED':
            path = M.plan_file(item['dir'])
            plan = plan_record.load(path) if path is not None else None
            if item.get('replay') and (not plan or plan['target']['id'] != target):
                raise ValueError('REVIEW_PLAN_TARGET_MISMATCH')
        elif sel and sel[2] == 'PARTIAL':
            part = item['dir']/(target+'-0')
            result = M.read_json(part/'partial-only.json', {})
            if result.get('result') != 'APPROACH_CONTACT_ZX_DETACH_ONLY':
                raise ValueError('PARTIAL_DETACH_NOT_VERIFIED')
            attachment = M.read_json(part/'diagnostic-detach-zx-sent-native.json', {})['request']['attachment']
            if attachment['id'] != target:
                raise ValueError('PARTIAL_TARGET_MISMATCH')
            q = np.load(part/'diagnostic-detach-zx-probe-path.npy', allow_pickle=False)
            plan = FP.failure_plan(dict(stage='detach', label='仅脱垛', target=target, attachment=attachment,
                                         path=q[np.unique(np.r_[np.arange(0,len(q),20),len(q)-1])].tolist()), model)
            plan['display_only_partial'] = True
        elif current is not None and current.get('path'):
            try:
                plan = FP.failure_plan(current, model)
            except Exception as e:
                current = dict(current, text=current['text'] + f'（回放构造失败 {type(e).__name__}: {e}）')
        scene = dict(frame_scene, world=world)
        shift = base_shift(item)
        manager = SimpleNamespace(plan=plan, reset=None, scene=scene, boxes=boxes, cycle=None, phase='PLAN_READY' if plan else 'NO_PLAN',
                                  extra_objects=extras_of(item) + belt_boxes(belt['receiver'] if belt else None), base_shift=shift,
                                  observation=SimpleNamespace(q_start=np.asarray(plan['q_start'], float) if plan else None),
                                  vacuum=SimpleNamespace(holding=False))
        lift = item.get('lift') or (M.read_json(item['geo']/'observation.json', {}) or {}).get('lift_state')
        if lift and lift.get('overall_height_m') and not args.review_set:
            manager.lift_display_state = lambda: lift      # the measured height the round was planned at
        if args.review_set:
            manager.lift_display_state = lambda: item['lift']
            manager.extra_objects = extras_of(item)
            if plan is None:
                manager.observation.q_start = np.asarray(item['start'], float)
        view = state['view']
        if view is None:
            view = make_scene_view(root, config=config, planner=planner, model=model, manager=manager, backend=SimpleNamespace(joint=None), standalone=True)
            view.pack(fill='both', expand=True, padx=6, pady=6); view.load(); state['view'] = view; decorate(view)
        else:
            view.manager = manager
            if hasattr(view, '_args'): view._args['manager'] = manager
        if new:
            M.FIELD = item['geo'].parent
            back, az, elev = (float(v) for v in args.cam.split(',')) if args.cam else (.35, 0., -28.)
            if state.get('cam_mode') == 'base' or (state.get('cam_mode') is None and any(shift)):
                base_view(draw=False)
            else:
                M.camera_view(view, item['geo'].name, boxes, back_m=back, az_offset=az, elevation=elev)
        if hasattr(manager, 'lift_display_state') and hasattr(view, 'follow_lift') and not args.review_set:
            view.follow_lift()
        state['aim'] = current if current and current.get('candidate') is not None and current.get('hit_ids') else None
        rnd = item['rnd']
        head = [f"{item['time']} · {rnd.get('plan_source', '')} · 观测 {str(rnd.get('observation_id', ''))[:8]} · {world_note}",
                f"顺序 {(rnd.get('target_order') or {}).get('order')} · 本批 {rnd.get('batch_queue')} · 结果 {rnd.get('planning') or '没进规划'}"
                + (f" → {rnd.get('target_detection_index')} 号" if rnd.get('planning') == 'PLAN_READY' else '')]
        if item.get('job') is not None:
            summary = item['job']['summary']
            head = (summary['lines'] if item.get('stop') else [item['job']['title']]) + head
        body = [f"{'▶ ' if k == row else '  '}{'—' if r[0] is None else r[0]} 号 {OUT_TEXT[r[2]]}：{r[3] if r[2] == 'GAP' else r[3][:200]}" for k, r in enumerate(rows)]
        extra = []
        layered = bool(lines and lines[0].get('candidate') is not None)
        if layered:
            # What is shown now and why the planner gave up come first; the detailed list is the 失败线路 box.
            state_words = {'PLANNED': '规划成功', 'FAILED': '失败'}
            body = [f"▶ 正在看：{sel[0]} 号箱 · {current['text']}", '', f"{sel[0]} 号箱为什么没规划出来："]
            body += ['  ' + x for x in FP.candidate_summary(item['dir'], target, lines)]
            body += ['', '这一帧的其它箱：' + '；'.join(f"{r[0]} 号 {state_words.get(r[2], OUT_TEXT[r[2]])}" for k, r in enumerate(rows) if k != row),
                     f"“失败线路”里共 {len(lines)} 条：★ 是规划器放弃的直接原因，其余是途中也没通过的检查", '']
        elif lines:
            extra.append(f"{sel[0]} 号的失败线路（{len(lines)} 类，在“失败线路”里选一类回放）：")
            extra += [f"{'▶ ' if k == line else '  '}{v['text']}" for k, v in enumerate(lines)]
        if neighbour is not None:
            extra += FP.neighbour_words(neighbour, names)
        if belt is not None:
            extra += belt_words(belt)
        if item.get('attempt'):
            head = head[:1] + ['这是用真机那一帧离线重算的尝试，机械臂没有动'] + head[1:]
        if any(shift) and item.get('attempt'):
            extra.append(f"这次假设箱堆{stack_words(shift)}，其余不变。橙色半透明 = 按箱堆看，底座原来的位置。相机画面仍是原位置拍的")
        elif any(shift):
            extra.append(f"底座{shift_words(shift)}（离线建模：整机——机械臂、两条皮带、侧板、顶盖——一起移，相对箱堆近了；图以现在的底座为原点，"
                         f"所以皮带、侧板与机械臂的相对位置不变，箱堆看上去近了。橙色半透明 = 移动前的底座，橙色箭头 = 移动方向和距离；"
                         f"“底座移动视角”从侧面看，“相机视角”从相机看）")
        if args.review_set:
            height = item['lift']['overall_height_m'] * 1000
            head = [f"{item['time']}    ·    {rnd['observation_id'][:8]}    ·    实测整体高度 {height:.0f} mm"]
            body = [f"{sel[0]} 号  {sel[3]}"]
            extra = [current['text'].split('：',1)[-1]] if current else []
            info = item['info']
            extra += ['', *info, '', '用上方下拉框切换箱层、箱号和失败线路。拖动时间轴查看局部，点击“回放计划”播放。']
            view.follow_lift()
            view.camera.lookat[:] = [-.39,-.12,.12]
            view.camera.distance=1.84
            view.camera.azimuth=125.
            view.camera.elevation=-24.
            view.motion.sync(manager)
            if current and view.motion.timeline is not None:
                view.motion.seek(view.motion.timeline.total)
        text.configure(text='\n'.join(body + head + extra if layered else head + body + extra))
        view._sig = None; view.refresh(); view.draw(); show_rgb()
        root.title(f"三维仿真 · 规划成功与失败 · 作业停下的原因 · {item['time']} · {sel[0] if sel else ''} 号（只读）")
        if plan is not None and args.screenshot is None and not args.review_set:
            def autoplay(tries=0):
                cur = state['view']
                if cur is not view or cur.manager.plan is not plan: return
                if getattr(cur, 'display', None) is not None: cur.play_plan()
                elif tries < 600: root.after(200, lambda: autoplay(tries + 1))
            root.after(800, autoplay)

    rbox.bind('<<ComboboxSelected>>', lambda _: show(by_label[rvar.get()], first_row(by_label[rvar.get()])))
    tbox.bind('<<ComboboxSelected>>', lambda _: show(state['item'], list(tbox.cget('values')).index(tvar.get())))
    pbox.bind('<<ComboboxSelected>>', lambda _: show(state['item'], state['row'], list(pbox.cget('values')).index(pvar.get())))

    def aim():
        """Once per chosen failed line, when it has played to its failing state: look at the place that touches."""
        tl = getattr(getattr(state['view'], 'motion', None), 'timeline', None)
        if state.get('aim') is None or tl is None or getattr(state['view'], 'display', None) is None: return
        if state['aim'] is state.get('current') and hit_view(): state['aim'] = None

    def tick():
        try:
            if not root.winfo_exists(): return
            if state['view'] is not None: state['view'].refresh(); aim()
            root.after(200, tick)
        except tk.TclError: pass
    show(items[0], 0); tick()
    if args.screenshot is None:
        root.mainloop(); return
    import time
    view = state['view']; deadline = time.monotonic() + 300
    while getattr(view, 'display', None) is None and time.monotonic() < deadline:
        root.update(); time.sleep(.05)
    shots = [(None, list(items))]
    if args.all_jobs and not args.replay:
        shots = [(entry, job_items(records, entry)) for entry in all_jobs]
    for entry, entry_items in shots:
        for item in entry_items:
            if args.only_attempts and not item.get('attempt'): continue
            for k, r in enumerate(item['rows']):
                if r[2] not in ('PLANNED', 'PARTIAL', 'FAILED', 'GAP') and not item.get('stop'):
                    continue
                if item.get('stop') and k > 0 and r[2] not in ('PLANNED', 'FAILED', 'GAP', 'SKIPPED', 'LOWER', 'UNSEEN'):
                    continue
                if entry is not None:
                    jvar.set(entry['title']); by_label.clear(); by_label.update({item_label(i): i for i in entry_items})
                show(item, k, new_job=True)
                if args.review_set or getattr(view.manager, 'lift_display_state', None):
                    # Switching measured heights rebuilds the STEP model
                    # asynchronously. Never capture its empty loading frame.
                    deadline = time.monotonic() + 300
                    while (getattr(view, '_loading', False) or
                           (getattr(view, '_built', None) is not None and view.display is None)):
                        if time.monotonic() > deadline:
                            raise TimeoutError('REVIEW_SCENE_LOAD_TIMEOUT')
                        root.update()
                        time.sleep(.05)
                    root.update()
                    if hasattr(view, 'renderer') and view.display is None:
                        raise RuntimeError('REVIEW_SCENE_NOT_LOADED')
                    view._sig = None
                    view.refresh()
                tl = getattr(getattr(view, 'motion', None), 'timeline', None)
                if r[2] == 'FAILED' and tl is not None and tl.plan.get('display_only_failure'):
                    view.motion.seek(tl.total); view._sig = None; view.refresh()    # the failing state
                elif r[2] == 'PLANNED' and args.at_release and tl is not None and tl.release_t is not None:
                    view.motion.seek(tl.release_t - .05); view._sig = None; view.refresh()    # at the release
                hit_view()
                for _ in range(15): root.update(); time.sleep(.03)
                prefix = f"{(entry or job)['id'][:8]}-" if not args.replay else ''
                out = args.screenshot.with_name(f"{args.screenshot.stem}-{prefix}{'stop-' if item.get('stop') else ''}{item['task'].replace('/', '-')[:20]}-{r[0]}{'-gap' if r[2] == 'GAP' else ''}.png")
                try:
                    from PIL import ImageGrab
                    root.update(); x, y = root.winfo_rootx(), root.winfo_rooty()
                    ImageGrab.grab(bbox=(x, y, x + root.winfo_width(), y + root.winfo_height())).save(out)
                except Exception:
                    from PIL import ImageTk
                    if getattr(view, 'photo', None) is not None: ImageTk.getimage(view.photo).convert('RGB').save(out)
                out.with_suffix('.txt').write_text(text.cget('text'), encoding='utf-8')    # the text panel
                overlay = rgb(1.)
                if overlay is not None:
                    overlay.save(out.with_name(out.stem + '-rgb.png'))
                print(out)
    root.destroy()


if __name__ == '__main__':
    main()
