"""Candidate search strategy switches (user decisions 2026-11-25), PYTHON flow only.

Every switch is optional; absent keeps the previous behaviour exactly. None of
them changes a check, a threshold or a collision rule: they change which
candidate / IK branch is tried first, add IK seeds, and add one extra
collision check of the approach joint line during screening. Every accepted
plan still passes every planning check and the mandatory final audit.

1. ``candidate_family_order``: candidates derived from the same reference
   contact pose that differ only by the lift offset along the face (1 cm
   steps) are near duplicates. The first of each family (in the unchanged
   priority order) is tried before any second member, and so on. Nothing is
   removed.
3. ``screen_approach_path``: the Pilz PTP approach is a straight line in joint
   space from q_start to the approach configuration. Screening checks that
   line with the approach-stage scene and the same native path checker
   (same edge resolution, same audit method) before a branch is chosen; a
   branch whose line is clear is preferred, a candidate with a clear line is
   ranked before one without. A failed line never rejects a candidate.
4. ``cross_cycle_inheritance``: the approach/contact configurations of the
   latest PLAN_READY plans with the same frozen q_start are stored next to the
   task records. A new task uses them as extra IK seeds and (optionally) tries
   IK branches of the same configuration family first. Paths, scenes and
   observations are never reused; every check runs on the current task.
   ``match: GRIP_POSE`` (user decision 2026-12-16 "一是"跨轮继承"要生效"; absent =
   Q_START, unchanged): in the field every round starts somewhere else (a rough
   manual start, or the previous carton's release pose), so the frozen q_start
   never matched and nothing was inherited. An entry is used when one of this
   target's contact candidates lies near the entry's contact TCP pose
   (``match_position_m``, ``match_angle_deg``), the nearest entries first.
   ``release_point: INHERITED_FIRST``: the release points those plans used are
   screened before the others. Order and seeds only: no check, threshold or
   candidate is removed, and the full search follows when they do not pass.
"""
import json
import math
import os
import time
from pathlib import Path

import numpy as np

FAMILY_MODES = ('KEEP_ORDER', 'INTERLEAVE_LIFT_SIBLINGS')
SCREEN_MODES = ('ENDPOINTS_ONLY', 'APPROACH_JOINT_LINE')
INHERITANCE_MODES = ('IK_SEEDS', 'IK_SEEDS_AND_FAMILY_FIRST')
INHERITANCE_DEFAULTS = dict(max_entries=3, family_tolerance_rad=.5, max_q_start_deviation_deg=1.,
                            store='cross-cycle-inheritance.json')
INHERITANCE_MATCHES = ('Q_START', 'GRIP_POSE')
INHERITANCE_RELEASE_POINTS = ('CONFIGURED_ORDER', 'INHERITED_FIRST')
# match GRIP_POSE: implementer's values. They only decide whose seeds and release points are tried first.
GRIP_MATCH_DEFAULTS = dict(match_position_m=.10, match_angle_deg=20., keep_entries=60)
STORE_SCHEMA = 'eco65_cross_cycle_inheritance_v1'


def _policy(config, key, modes, default):
    value = config.get(key)
    if value is None:
        return None
    if not isinstance(value, dict) or value.get('mode') not in modes or not str(value.get('basis', '')).strip():
        raise ValueError(f'{key.upper()}_INVALID')
    return None if value['mode'] == default else dict(value)


def family_policy(config):
    return _policy(config, 'candidate_family_order', FAMILY_MODES, 'KEEP_ORDER')


def screen_policy(config):
    return _policy(config, 'screen_approach_path', SCREEN_MODES, 'ENDPOINTS_ONLY')


def inheritance_policy(config):
    value = config.get('cross_cycle_inheritance')
    if value is None:
        return None
    if not isinstance(value, dict) or value.get('mode') not in INHERITANCE_MODES or not str(value.get('basis', '')).strip():
        raise ValueError('CROSS_CYCLE_INHERITANCE_INVALID')
    out = dict(INHERITANCE_DEFAULTS, **value)
    if type(out['max_entries']) is not int or not 1 <= out['max_entries'] <= 10:
        raise ValueError('CROSS_CYCLE_INHERITANCE_MAX_ENTRIES_INVALID')
    for key, low, high in (('family_tolerance_rad', .05, 1.5), ('max_q_start_deviation_deg', 0., 5.)):
        if type(out[key]) not in (int, float) or not math.isfinite(out[key]) or not low <= out[key] <= high:
            raise ValueError(f'CROSS_CYCLE_INHERITANCE_{key.upper()}_INVALID')
    store = out['store']
    if not isinstance(store, str) or not store.endswith('.json') or '/' in store or '\\' in store or store.startswith('.'):
        raise ValueError('CROSS_CYCLE_INHERITANCE_STORE_INVALID')
    if out.get('match', 'Q_START') not in INHERITANCE_MATCHES:
        raise ValueError('CROSS_CYCLE_INHERITANCE_MATCH_INVALID')
    if out.get('release_point', 'CONFIGURED_ORDER') not in INHERITANCE_RELEASE_POINTS:
        raise ValueError('CROSS_CYCLE_INHERITANCE_RELEASE_POINT_INVALID')
    if by_grip_pose(out):
        for key, low, high in (('match_position_m', .02, .2), ('match_angle_deg', 5., 45.)):
            out.setdefault(key, GRIP_MATCH_DEFAULTS[key])
            if type(out[key]) not in (int, float) or not math.isfinite(out[key]) or not low <= out[key] <= high:
                raise ValueError(f'CROSS_CYCLE_INHERITANCE_{key.upper()}_INVALID')
        out.setdefault('keep_entries', GRIP_MATCH_DEFAULTS['keep_entries'])
        if type(out['keep_entries']) is not int or not 20 <= out['keep_entries'] <= 200:
            raise ValueError('CROSS_CYCLE_INHERITANCE_KEEP_ENTRIES_INVALID')
    elif out.get('release_point') == 'INHERITED_FIRST' or set(out) & set(GRIP_MATCH_DEFAULTS):
        raise ValueError('CROSS_CYCLE_INHERITANCE_NEEDS_MATCH_GRIP_POSE')
    return out


def by_grip_pose(policy):
    return bool(policy) and policy.get('match') == 'GRIP_POSE'


def release_point_first(policy):
    return by_grip_pose(policy) and policy.get('release_point') == 'INHERITED_FIRST'


def config_issues(config):
    """Configuration errors of the three switches (empty when valid)."""
    errors = []
    for key, check, text in (
            ('candidate_family_order', family_policy,
             '{mode: KEEP_ORDER（缺省行为）或 INTERLEAVE_LIFT_SIBLINGS（同一基准吸取位姿只差上移量的近重复候选交错排序，不删除）, basis: 依据}'),
            ('screen_approach_path', screen_policy,
             '{mode: ENDPOINTS_ONLY（缺省行为）或 APPROACH_JOINT_LINE（预检时检查 q_start 到接近构型的关节直线，通过的分支和候选优先）, basis: 依据}'),
            ('cross_cycle_inheritance', inheritance_policy,
             '{mode: IK_SEEDS 或 IK_SEEDS_AND_FAMILY_FIRST, basis: 依据, max_entries: 1-10（缺省 3）, '
             'family_tolerance_rad: 0.05-1.5（缺省 0.5）, max_q_start_deviation_deg: 0-5（缺省 1）, store: 文件名（缺省 cross-cycle-inheritance.json）, '
             'match: Q_START（缺省）或 GRIP_POSE（按抓取位姿匹配：match_position_m 0.02-0.2、match_angle_deg 5-45、keep_entries 20-200）, '
             'release_point: CONFIGURED_ORDER（缺省）或 INHERITED_FIRST（需 match GRIP_POSE）}')):
        try:
            check(config)
        except ValueError:
            errors.append(f'{key}：{text}')
        if config.get(key) is not None and config.get('planning_module') == 'NATIVE':
            errors.append(f'{key}：仅 PYTHON 规划流程支持')
    return errors


def family_key(index, candidate):
    """Near-duplicate family: the reference contact pose a lifted candidate was derived from."""
    search = candidate.get('contact_search') or {}
    reference = search.get('reference_tcp_pose')
    if reference is None:
        return ('INDEX', index)
    return ('REFERENCE', tuple(np.round(np.asarray(reference, float).ravel(), 6)))


def family_label(index, candidate):
    """Short stable label of family_key for the evidence records."""
    import hashlib
    kind, value = family_key(index, candidate)
    return f'INDEX:{value}' if kind == 'INDEX' else 'REF:' + hashlib.sha256(repr(value).encode()).hexdigest()[:12]


def interleave_families(rows, group, family):
    """Stable reorder of an already prioritised list.

    ``group(row)`` is the coarse class kept in order (e.g. CLEAR before
    NOT_CONCLUSIVE); inside it, members are ordered by their rank inside their
    family (first members of every family, then second members, ...), ties by
    the original position. Returns (rows, [(family rank) per returned row]).
    """
    seen = {}
    keyed = []
    for position, row in enumerate(rows):
        f = family(row)
        rank = seen.get(f, 0)
        seen[f] = rank + 1
        keyed.append(((group(row), rank, position), row, rank))
    keyed.sort(key=lambda item: item[0])
    return [row for _, row, _ in keyed], [rank for _, _, rank in keyed]


def wrapped_distance(a, b):
    d = np.asarray(a, float) - np.asarray(b, float)
    return np.abs((d + np.pi) % (2 * np.pi) - np.pi)


def same_family(q, reference, tolerance):
    return bool(np.max(wrapped_distance(q, reference)) <= tolerance)


def store_path(folder, policy):
    return Path(folder).parent / policy['store']


def load(policy, folder, q_start, cycle_mode):
    """Entries usable for this task (most recent first) and the evidence of the selection."""
    path = store_path(folder, policy)
    evidence = dict(policy={k: policy[k] for k in sorted(policy)}, store=str(path), entries=[], rejected=[])
    if not path.is_file():
        evidence['status'] = 'NO_STORE'
        return [], evidence
    try:
        data = json.loads(path.read_text())
        if data.get('schema') != STORE_SCHEMA or not isinstance(data.get('entries'), list):
            raise ValueError('schema')
    except (OSError, ValueError) as error:
        evidence['status'] = 'STORE_UNREADABLE_IGNORED'
        evidence['error'] = str(error)[:200]
        return [], evidence
    limit = np.deg2rad(policy['max_q_start_deviation_deg'])
    usable = []
    for entry in reversed(data['entries']):
        try:
            q0 = np.asarray(entry['q_start'], float)
            qa = np.asarray(entry['approach_q'], float)
            qc = np.asarray(entry['contact_q'], float)
            ok_shape = q0.shape == qa.shape == qc.shape == (6,) and np.all(np.isfinite(np.r_[q0, qa, qc]))
        except (KeyError, TypeError, ValueError):
            ok_shape = False
        if not ok_shape:
            evidence['rejected'].append(dict(task_id=entry.get('task_id'), reason='MALFORMED'))
            continue
        if entry.get('cycle_mode') != cycle_mode:
            evidence['rejected'].append(dict(task_id=entry.get('task_id'), reason='CYCLE_STRUCTURE_DIFFERS'))
            continue
        if by_grip_pose(policy):
            # Matched per target against its contact candidates (match_grip_pose), not here.
            if not _pose_ok(entry.get('contact_tcp')):
                evidence['rejected'].append(dict(task_id=entry.get('task_id'), reason='NO_GRIP_POSE_RECORDED'))
            else:
                usable.append(entry)
            continue
        deviation = float(np.max(np.abs(q0 - np.asarray(q_start, float))))
        if deviation > limit:
            evidence['rejected'].append(dict(task_id=entry.get('task_id'), reason='Q_START_DIFFERS',
                                             max_deviation_deg=float(np.rad2deg(deviation))))
            continue
        usable.append(entry)
        if len(usable) >= policy['max_entries']:
            break
    if by_grip_pose(policy):
        evidence['status'] = 'AVAILABLE_MATCHED_PER_TARGET' if usable else 'NO_MATCHING_ENTRY'
        evidence['available'] = len(usable)
        return usable, evidence
    evidence['entries'] = [dict(task_id=e.get('task_id'), approach_q=e['approach_q'], contact_q=e['contact_q'],
                                candidate_index=e.get('candidate_index')) for e in usable]
    evidence['status'] = 'USED' if usable else 'NO_MATCHING_ENTRY'
    return usable, evidence


def _pose_ok(value):
    try:
        T = np.asarray(value, float)
    except (TypeError, ValueError):
        return False
    return T.shape == (4, 4) and bool(np.all(np.isfinite(T)))


def match_grip_pose(policy, entries, tcp_poses):
    """match GRIP_POSE: the entries whose contact TCP pose lies near one of this target's contact candidates.

    ``entries`` newest first (load). Distance = the nearest candidate's TCP position within match_position_m whose
    orientation lies within match_angle_deg; nearest entry first, the newer one of equals. One entry per contact
    configuration and release point is kept (repeated jobs on one stack store the same plan many times). Returns
    (entries, evidence rows); an empty list leaves the search exactly as without inheritance."""
    poses = np.asarray([np.asarray(T, float) for T in tcp_poses], float).reshape(-1, 4, 4)
    if not len(poses) or not entries:
        return [], []
    limit = math.cos(math.radians(policy['match_angle_deg']))
    rows = []
    for age, entry in enumerate(entries):
        T = np.asarray(entry['contact_tcp'], float)
        distance = np.linalg.norm(poses[:, :3, 3] - T[:3, 3], axis=1)
        cosine = (np.einsum('nij,ij->n', poses[:, :3, :3], T[:3, :3]) - 1.) / 2.
        ok = np.flatnonzero((distance <= policy['match_position_m']) & (cosine >= limit))
        if not len(ok):
            continue
        k = int(ok[np.argmin(distance[ok])])
        rows.append((round(float(distance[k]), 4), age, k, float(np.degrees(np.arccos(np.clip(cosine[k], -1., 1.)))), entry))
    rows.sort(key=lambda r: r[:2])
    kept, evidence = [], []
    for distance, age, k, angle, entry in rows:
        point = (entry.get('release') or {}).get('point')
        if any((e.get('release') or {}).get('point') == point and same_family(entry['contact_q'], e['contact_q'], .05) for e in kept):
            continue
        kept.append(entry)
        evidence.append(dict(task_id=entry.get('task_id'), distance_m=distance, angle_deg=angle, nearest_candidate=k,
                             approach_q=entry['approach_q'], contact_q=entry['contact_q'], release=entry.get('release'),
                             candidate_index=entry.get('candidate_index')))
        if len(kept) >= policy['max_entries']:
            break
    return kept, evidence


def inherited_release_points(policy, entries, points):
    """release_point INHERITED_FIRST: ``points`` with the matched plans' release points first (same points, no removal)."""
    if not release_point_first(policy) or not entries:
        return list(points), []
    known = {(round(float(p[0]), 6), round(float(p[1]), 6)): p for p in points}
    first = []
    for entry in entries:
        point = (entry.get('release') or {}).get('point')
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            continue
        key = (round(float(point[0]), 6), round(float(point[1]), 6))
        if key in known and key not in first:
            first.append(key)
    return ([known[k] for k in first] + [p for k, p in ((((round(float(p[0]), 6), round(float(p[1]), 6))), p) for p in points) if k not in first],
            [list(k) for k in first])


def record(policy, folder, entry, keep=20):
    """Append one PLAN_READY entry (atomic replace; the newest ``keep`` entries are retained)."""
    keep = policy.get('keep_entries', keep)
    path = store_path(folder, policy)
    entries = []
    if path.is_file():
        try:
            data = json.loads(path.read_text())
            if data.get('schema') == STORE_SCHEMA and isinstance(data.get('entries'), list):
                entries = data['entries']
        except (OSError, ValueError):
            entries = []
    entries = (entries + [dict(entry, recorded_utc_ns=time.time_ns())])[-keep:]
    tmp = path.with_name(path.name + f'.tmp{os.getpid()}')
    tmp.write_text(json.dumps(dict(schema=STORE_SCHEMA, entries=entries), ensure_ascii=False, indent=1))
    os.replace(tmp, path)
    return path


def family_first(solutions, inherited, tolerance, keep_wrist_side=False):
    """Stable partition: solutions in the configuration family of an inherited approach first.

    ``keep_wrist_side`` (match GRIP_POSE): only solutions with the J5 sign of the first-ranked solution are moved.
    An earlier plan may have been a wrist flip that was forced by that scene; it must not put the flip first again
    where the unchanged order starts with a branch that does not flip."""
    if not inherited or not solutions:
        return list(solutions), []
    first = [q for q in solutions if any(same_family(q, e['approach_q'], tolerance) for e in inherited)
             and (not keep_wrist_side or (q[4] >= 0) == (solutions[0][4] >= 0))]
    rest = [q for q in solutions if not any(q is f for f in first)]
    return first + rest, first
