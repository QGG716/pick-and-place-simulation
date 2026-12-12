"""Plan A / plan B search of one target (task 2026-12-07, ``release_strategy``; see transverse_sync.py).

``SinglePlanner.search_box`` hands over here when ``release_strategy`` is configured. Plan A runs the planner's own
unchanged search (payload rest check, candidate screening and ranking, segment planning, every sent-path audit) in
"plan A mode" on the world with the lift at the candidate's H_sync (``mechanism.boxes(h)``, h in every moved object
and so in the scene fingerprint). Plan A mode changes only:

- the cycle structure: approach, contact, detach, transfer, withdraw, return_empty (transverse_sync.plan_a_policy);
- the detach goal: the straight OUTWARD pull (thickness along the pull + clearance + rise, the configured rule),
  continued along the same normal until the carton enters across the belt (task 4.2.4); other profiles are not used;
- the release: no tool-down region point; the transfer is a straight line at the kept attitude along the belt
  (or the last TRANSFER_TAIL_M of the pull line), the release is its end, checked by transverse_sync.release_record
  (projection inside, landing support = the transverse belt part, attitude unchanged); then the withdraw LIN along
  the face normal (cycle_structure.withdraw_goal, the released carton at its release pose under the contact rules)
  and the empty return.

When plan A gives no plan, the same target is searched again by the unchanged search on the unchanged world (plan B:
the current release rule at the home lift height); nothing of plan A is reused. Plan A succeeding ends the target.
With ``lift_interface.status`` NOT_AVAILABLE plan A is not searched (LIFT_INTERFACE_NOT_AVAILABLE) and the result is
the unchanged search's. Pure orchestration; no device.
"""
from __future__ import annotations

import json
import re
import threading
import time
from pathlib import Path

import numpy as np

from . import cycle_structure
from . import transverse_sync as ts

_MECHANISM_CACHE = {}
_MECHANISM_LOCK = threading.Lock()


def mechanism(planner):
    """(LiftMechanism, T_base_layout, top plate upper CAD Y at h 0, layout record) of the configured site layout."""
    from ...eco65.site_mechanism import load_roles, LiftMechanism
    from .site_layout import load_layout
    c = planner.site.get('site_layout')
    if not isinstance(c, dict) or 'roles' not in c:
        raise ValueError('RELEASE_STRATEGY_NEEDS_SITE_LAYOUT_ROLES_AND_LIFT')
    root = Path(__file__).resolve().parents[4]
    key = json.dumps([c, str(root)], sort_keys=True, default=str)
    with _MECHANISM_LOCK:
        if key not in _MECHANISM_CACHE:
            layout = load_layout(planner.site, root)
            manifest = json.loads((root / c['manifest']).read_text(encoding='utf-8'))
            roles = load_roles(root / c['roles'])
            mech = LiftMechanism(manifest, roles)
            plate = [p for p in manifest['parts'] if re.search(roles['mechanism']['top_plate'], p.get('body_name') or '')]
            top = float(max(np.asarray(p['collision_bounds_m'], float)[1][1] for p in plate))
            _MECHANISM_CACHE[key] = (mech, np.asarray(layout['identity']['T_base_layout'], float), top,
                                     dict(source_sha256=layout['identity']['source_sha256'],
                                          excluded_part_ids=list(layout['identity']['excluded_part_ids']),
                                          home_h_m=float(layout['identity']['mechanism']['lift']['h_m'])))
        return _MECHANISM_CACHE[key]


def candidate_key(candidate):
    return json.dumps(np.round(np.asarray(candidate['tcp_pose'], float), 9).tolist())


class PlanAMode:
    """Planner state of plan A for one H_sync group (restored on exit, also on error)."""

    def __init__(self, planner, state):
        self.planner, self.state = planner, state

    def __enter__(self):
        p = self.planner
        self.saved = dict(cycle_policy=p.cycle_policy, q_release=p.q_release, release_evidence=p.release_evidence,
                          release_for=getattr(p, 'release_for', None))
        p.cycle_policy = self.state['policy']; p._plan_a = self.state; p._strategy_inner = True
        return self

    def __exit__(self, *exc):
        p = self.planner
        p.cycle_policy = self.saved['cycle_policy']; p._plan_a = None; p._strategy_inner = False
        if not self.state.get('accepted'):
            p.q_release, p.release_evidence = self.saved['q_release'], self.saved['release_evidence']
            p.release_for = self.saved['release_for']
        return False


def outward_goal(planner, actual, box, candidate):
    """The configured OUTWARD straight pull goal (allowed_detach_goals' rule, first clearance)."""
    for name, goal in planner.allowed_detach_goals(actual, box, candidate, _strategy_rule=True):
        if name == 'OUTWARD':
            return np.asarray(goal, float)
    raise ValueError(ts.PLAN_A_NO_SEGMENT + ':(detach,NO_OUTWARD_PROFILE)')


def receiver_frame_at(planner, h):
    """The transverse belt surface (receiver_frame) at lift height h, from the lift model."""
    mech, T, _, _ = mechanism(planner)
    return ts.mechanism_part_frame(mech, T, planner.release_strategy['transverse']['receiver_part_pattern'], h)


def fit_for(planner, policy, h, box, candidate, actual):
    """Release of plan A for one candidate at the TCP ``actual``: (fit, outward goal, release TCP, normal, frame).
    The belt rectangle in x / y does not depend on h (the plate moves along base z only)."""
    T0 = np.asarray(actual, float)
    goal = outward_goal(planner, T0, box, candidate)
    n = np.asarray(candidate['face']['normal'], float); n = n / np.linalg.norm(n)
    G = goal @ np.linalg.inv(T0)                   # rigid motion of the carried carton to the straight pull end
    pose = G @ np.asarray(box['pose'], float)
    frame = receiver_frame_at(planner, h)
    fit = ts.fit_release(pose, box['size_m'], n, frame, policy['transverse']['edge_reserve_m'])
    release = goal.copy(); release[:3, 3] += n * fit['extra_pull_m'] + frame['ay'] * fit['shift_y_m']
    return fit, goal, release, n, frame


def top_fit_for(planner, policy, h, box, candidate, actual):
    """Plan A release of a top-face grip at lift h (user decisions 2026-12-09, transverse.top_suction):
    (fit, detach goal, release TCP, normal, frame). The configured OUTWARD pull lifts the carton straight up along the
    face normal; when the release lies higher than the pull end the same straight line continues to the release height
    (extra_pull_m); the transfer LIN then carries the carton at the kept attitude straight onto the release, its lowest
    corner sync_drop above the belt (ts.fit_top_release)."""
    T0 = np.asarray(actual, float)
    goal = outward_goal(planner, T0, box, candidate)
    n = np.asarray(candidate['face']['normal'], float); n = n / np.linalg.norm(n)
    frame = receiver_frame_at(planner, h)
    P = np.asarray(box['pose'], float); size = box['size_m']
    bottom = frame['top_z'] + policy['transverse']['sync_drop_m']
    fit = ts.fit_top_release(P, size, frame, policy['transverse']['edge_reserve_m'], bottom)
    release = T0.copy(); release[:3, 3] += fit['pose'][:3, 3] - P[:3, 3]
    pulled = float(ts.corners(goal @ np.linalg.inv(T0) @ P, size)[:, 2].min())
    extra = (bottom - pulled) / float(n[2]) + ts.ENTER_SLACK_M if bottom > pulled + 1e-9 else 0.
    detach = goal.copy(); detach[:3, 3] += n * extra
    fit = dict(fit, extra_pull_m=float(extra), release_bottom_z_m=float(bottom), pull_end_bottom_z_m=pulled)
    return fit, detach, release, n, frame


def free_receivers(planner, h):
    """[(part id, frame)] of transverse.free_release's receiver patterns at lift h."""
    mech, T, _, _ = mechanism(planner)
    out = []
    for pattern in ts.free_release(planner.release_strategy)['receiver_part_patterns']:
        frame = ts.mechanism_part_frame(mech, T, pattern, h)
        out.append((frame['id'], frame))
    return out


def free_detach_goals(planner, goals, actual, box, candidate, two_leg):
    """transverse.free_release (2026-12-10): plan A's detach profiles - the configured straight pull (OUTWARD; not for a
    side-face grip) and the two-leg profiles (detach_two_leg_profiles) - each with its releases on every receiver
    (fit_top_release: kept attitude, lowest corner sync_drop above the belt, the least move inside), nearest first."""
    st = planner._plan_a; policy = st['strategy']
    from .planner import grip_kind
    T0 = np.asarray(actual, float); P = np.asarray(box['pose'], float); size = box['size_m']
    profiles = [] if grip_kind(candidate) == 'SIDE' else [('OUTWARD', outward_goal(planner, T0, box, candidate))]
    profiles += list(two_leg or [])
    out = []; failed = []
    for name, goal in profiles:
        end = np.asarray(goal['legs'][-1] if isinstance(goal, dict) else goal, float)
        fits = []
        for rid, frame in st['receivers']:
            try:
                fit = ts.fit_top_release(P, size, frame, policy['transverse']['edge_reserve_m'], frame['top_z'] + policy['transverse']['sync_drop_m'])
            except ValueError as e:
                failed.append(dict(profile=name, receiver=rid, reason=str(e)[:200])); continue
            release = T0.copy(); release[:3, 3] += fit['pose'][:3, 3] - P[:3, 3]
            fits.append(dict(receiver_id=rid, frame=frame, fit=dict(fit, kind='FREE_RELEASE_CARRIED_ONTO_BELT', extra_pull_m=0.),
                             release_tcp=release, distance_m=float(np.linalg.norm(release[:3, 3] - end[:3, 3]))))
        fits.sort(key=lambda f: f['distance_m'])
        if fits:
            st['fits'][(candidate_key(candidate), name)] = fits
            out.append((name, goal))
    st.setdefault('fit_failures', []).extend(failed)
    return out


def detach_goals(planner, goals, actual, box, candidate, two_leg=()):
    """Plan A's only detach goal: the straight pull continued to the release line (minus the transfer tail); for a
    top-face grip the straight lift (top_fit_for). Under transverse.free_release: free_detach_goals."""
    st = planner._plan_a
    if st.get('free'):
        return free_detach_goals(planner, goals, actual, box, candidate, two_leg)
    if ts.is_top_grip(candidate['face']['normal']):
        fit, detach, release, n, frame = top_fit_for(planner, st['strategy'], st['h_m'], box, candidate, actual)
        st['fits'][candidate_key(candidate)] = dict(fit=fit, release_tcp=release, transfer_delta=release[:3, 3] - detach[:3, 3],
                                                    frame=frame, normal=n)
        return [('OUTWARD', detach)]
    fit, goal, release, n, frame = fit_for(planner, st['strategy'], st['h_m'], box, candidate, actual)
    if fit['shift_y_m'] != 0.:
        detach = goal.copy(); detach[:3, 3] += n * fit['extra_pull_m']
        transfer = frame['ay'] * fit['shift_y_m']
    else:
        detach = release.copy(); detach[:3, 3] -= n * ts.TRANSFER_TAIL_M
        transfer = n * ts.TRANSFER_TAIL_M
    st['fits'][candidate_key(candidate)] = dict(fit=fit, release_tcp=release, transfer_delta=transfer, frame=frame, normal=n)
    return [('OUTWARD', detach)]


def transfer(planner, q, qe, r, name, world, box, candidate, sub, progress, cancelled, plan, scale, primary, release_supports,
             clients=None, extraction=None):
    """Plan A's region_transfer: transfer LIN onto the release at the kept attitude, the release check, the withdraw
    and the empty return. Returns the transfer segment (r updated as region_transfer does) or None (r['rejected'])."""
    st = planner._plan_a; policy = st['strategy']
    if any(t.get('profile') == name for t in r.get('region_tried') or []):
        # A rejected transfer / withdraw / return audit: plan A has no other release point.
        r['rejected'].append(dict(profile=name, reason='PLAN_A_RELEASE_REJECTED_BY_AUDIT:' + str(r['region_tried'][-1].get('reason'))[:300]))
        return None
    if st.get('free'):
        tried = []
        for k, f in enumerate(st['fits'].get((candidate_key(candidate), name)) or []):
            out = _transfer_to(planner, q, qe, r, name, world, box, candidate, sub, progress, cancelled, plan, scale, release_supports, f,
                               f'transfer-plan-a-r{k}', tried)
            if out is not None:
                return out
        r['rejected'].append(dict(profile=name, reason='PLAN_A_FREE_RELEASE_NO_RECEIVER_PASSED:' + json.dumps(tried, default=str)[:600]))
        return None
    f = st['fits'].get(candidate_key(candidate))
    if f is None:
        raise ValueError('PLAN_A_FIT_NOT_COMPUTED_FOR_CANDIDATE')
    Te = planner.coordinate_model.tcp(np.asarray(qe, float))
    goal = np.asarray(Te, float).copy(); goal[:3, 3] += f['transfer_delta']
    context = planner.context(qe, world, box, candidate, 'transfer', r['attachment'], release_supports)
    from .planner import SegmentRejected
    try:
        seg = plan(context, goal, 'transfer', scale, sub, progress, True, cancelled, 'transfer-plan-a')
    except SegmentRejected as e:
        r['rejected'].append(dict(profile=name, reason=str(e)[:400])); return None
    from . import posture
    states = np.asarray(seg['prepared']['collision_path'], float)
    if posture.front_only(planner.posture_policy):
        from .native_kernels import implementation as kernel_impl
        over = posture.reach_over_violation(planner.posture_policy, implementation=kernel_impl(planner.site, 'reach_over_implementation'),
                                            states=states)
        if over:
            r['rejected'].append(dict(profile=name, reason='transfer:PLAN_A_TRANSFER_REACH_OVER:' + json.dumps(over, default=float)[:300]))
            return None
    check_layout = getattr(planner, 'check_payload_layout_clearance', None)
    verdict = None if check_layout is None else check_layout(seg, world, box, r['attachment'])
    if verdict is not None and verdict['status'] not in ('PREFERRED', 'MINIMUM_ONLY'):
        r['rejected'].append(dict(profile=name, reason='transfer:PAYLOAD_LAYOUT_CLEARANCE:' + json.dumps(verdict, default=str)[:300]))
        return None
    if verdict is not None and verdict['status'] == 'MINIMUM_ONLY':
        seg.setdefault('planner', {}).setdefault('loaded_payload_layout_clearance', {})['used_as'] = 'MINIMUM_PLAN_A_HAS_ONE_RELEASE'
    qR = np.asarray(seg['prepared']['points'][-1]['q'], float)
    release = planner.release_check(qR, r['attachment'], box, world)
    pose = np.asarray(release['pose'], float)
    TR = planner.coordinate_model.tcp(qR)
    try:
        landing, drop = cycle_structure.landing_pose(pose, box['size_m'], world, exclude={box['id']})
        receiver_ids = [st['receiver_id']]
        measured = (box.get('measured_box') or {}).get('size_m')
        record = ts.release_record(pose, box['size_m'], receiver_frame_at(planner, st['h_m']),
                                   drop, receiver_ids, r['actual'], TR, policy, measured_size=measured)
    except ValueError as e:
        r['rejected'].append(dict(profile=name, reason='release:' + str(e)[:400])); return None
    fit_record = dict(kind=f['fit']['kind'], extra_pull_m=f['fit']['extra_pull_m'], shift_y_m=f['fit']['shift_y_m'], first=f['fit']['first'])
    fit_record.update({k: f['fit'][k] for k in ('shift_x_m', 'dz_m', 'release_bottom_z_m', 'pull_end_bottom_z_m') if k in f['fit']})
    record.update(h_m=st['h_m'], belt_top_z_m=st['H_m'], fit=fit_record,
                  release_tcp_position_error_m=float(np.linalg.norm(TR[:3, 3] - goal[:3, 3])), landing_pose=landing.tolist())
    if f['fit']['kind'] == 'TOP_GRIP_CARRIED_ONTO_BELT':
        record.update(rule='PLAN_A_TOP_GRIP_RELEASE_SYNC_DROP_ABOVE_BELT_KEEP_ATTITUDE', grasp='TOP_FACE', lift=st.get('lift'))
    r.update(q_release=qR.tolist(), release=release)
    check = dict(valid=True, rule='PLAN_A_TRANSVERSE_RELEASE_KEEP_GRASP_ATTITUDE', lowered_by_m=0.,
                 attitude_change_rad=record['attitude_change_rad'], position_error_m=record['release_tcp_position_error_m'])
    r['release_region'] = dict(chosen=dict(point=[float(pose[0, 3]), float(pose[1, 3])], q_release=qR.tolist(),
                                           release_point_m=TR[:3, 3].tolist(), goal_tcp=goal.tolist(), check=check),
                               plan_a_release=record, policy='TRANSVERSE_SYNC_KEEP_GRASP')
    try:
        r['empty'] = planner.plan_empty_return(q, world, box, candidate, r, sub, progress, cancelled, plan, scale)
    except SegmentRejected as e:
        for key in ('empty', 'release_region'):
            r.pop(key, None)
        r['rejected'].append(dict(profile=name, reason=str(e)[:400])); return None
    st['release_records'][candidate_key(candidate)] = record
    return seg


def _transfer_to(planner, q, qe, r, name, world, box, candidate, sub, progress, cancelled, plan, scale, release_supports, f, record, tried):
    """transverse.free_release: the transfer LIN from the detach end to one receiver's release (kept attitude), the
    release check on that receiver, the withdraw and the empty return; the segment or None (``tried`` gets the reason)."""
    st = planner._plan_a; policy = st['strategy']
    from .planner import SegmentRejected
    from . import posture
    Te = planner.coordinate_model.tcp(np.asarray(qe, float))
    goal = np.asarray(Te, float).copy(); goal[:3, 3] = np.asarray(f['release_tcp'], float)[:3, 3]
    context = planner.context(qe, world, box, candidate, 'transfer', r['attachment'], release_supports)
    row = dict(receiver=f['receiver_id'], record=record)
    try:
        seg = plan(context, goal, 'transfer', scale, sub, progress, True, cancelled, record)
    except SegmentRejected as e:
        tried.append(dict(row, reason=str(e)[:300])); return None
    states = np.asarray(seg['prepared']['collision_path'], float)
    if posture.front_only(planner.posture_policy):
        from .native_kernels import implementation as kernel_impl
        over = posture.reach_over_violation(planner.posture_policy, implementation=kernel_impl(planner.site, 'reach_over_implementation'),
                                            states=states)
        if over:
            tried.append(dict(row, reason='transfer:PLAN_A_TRANSFER_REACH_OVER:' + json.dumps(over, default=float)[:200])); return None
    check_layout = getattr(planner, 'check_payload_layout_clearance', None)
    verdict = None if check_layout is None else check_layout(seg, world, box, r['attachment'])
    if verdict is not None and verdict['status'] not in ('PREFERRED', 'MINIMUM_ONLY'):
        tried.append(dict(row, reason='transfer:PAYLOAD_LAYOUT_CLEARANCE:' + json.dumps(verdict, default=str)[:200])); return None
    qR = np.asarray(seg['prepared']['points'][-1]['q'], float)
    release = planner.release_check(qR, r['attachment'], box, world)
    pose = np.asarray(release['pose'], float)
    TR = planner.coordinate_model.tcp(qR)
    try:
        landing, drop = cycle_structure.landing_pose(pose, box['size_m'], world, exclude={box['id']})
        measured = (box.get('measured_box') or {}).get('size_m')
        record_ = ts.release_record(pose, box['size_m'], f['frame'], drop, [f['receiver_id']], r['actual'], TR, policy, measured_size=measured)
    except ValueError as e:
        tried.append(dict(row, reason='release:' + str(e)[:300])); return None
    fit = f['fit']
    record_.update(h_m=st['h_m'], belt_top_z_m=float(f['frame']['top_z']), receiver_id=f['receiver_id'], detach_profile=name,
                   fit=dict(kind=fit['kind'], extra_pull_m=0., shift_x_m=fit['shift_x_m'], shift_y_m=fit['shift_y_m'], dz_m=fit['dz_m'],
                            first=fit['first']),
                   release_tcp_position_error_m=float(np.linalg.norm(TR[:3, 3] - goal[:3, 3])), landing_pose=landing.tolist(),
                   rule='PLAN_A_FREE_RELEASE_SYNC_DROP_ABOVE_ANY_TRANSVERSE_BELT_KEEP_ATTITUDE', lift=st.get('lift'),
                   grasp=st.get('grasp'))
    # User 2026-12-10 "落箱的时候要保证箱子的边平行于横带和纵带的边": plan A keeps the grasp attitude, so the edges stay as they
    # were at rest; recorded (the belts run along base X / Y).
    from . import release_pose as rp
    off, tilt = rp.edge_angle(pose[:3, :3])
    record_['edge_alignment'] = dict(edge_from_base_xy_deg=float(np.degrees(off)), carton_vertical_axis_tilt_deg=tilt,
                                     rule='RECORDED_KEPT_GRASP_ATTITUDE')
    r.update(q_release=qR.tolist(), release=release)
    check = dict(valid=True, rule='PLAN_A_TRANSVERSE_RELEASE_KEEP_GRASP_ATTITUDE', lowered_by_m=0.,
                 attitude_change_rad=record_['attitude_change_rad'], position_error_m=record_['release_tcp_position_error_m'])
    r['release_region'] = dict(chosen=dict(point=[float(pose[0, 3]), float(pose[1, 3])], q_release=qR.tolist(),
                                           release_point_m=TR[:3, 3].tolist(), goal_tcp=goal.tolist(), check=check),
                               plan_a_release=record_, policy='TRANSVERSE_SYNC_KEEP_GRASP')
    try:
        r['empty'] = planner.plan_empty_return(q, world, box, candidate, r, sub, progress, cancelled, plan, scale)
    except SegmentRejected as e:
        for key in ('empty', 'release_region'):
            r.pop(key, None)
        tried.append(dict(row, reason=str(e)[:300])); return None
    st['release_records'][candidate_key(candidate)] = record_
    return seg


_PAIR = re.compile(r"""["']pair["']:\s*\[\s*["']([^"']+)["']\s*,\s*["']([^"']+)["']\s*\]""")
_STAGE = re.compile(r'\b(approach|contact|detach|transfer|withdraw|return_empty|release|holding_capacity)\b')


def classify(failures, raised_ids):
    """PLAN_A_NO_SEGMENT(stage, cause) per failure; cause RAISED_TRANSVERSE_BELT when its first failing pair names a
    part of the raised lift (counted separately, task 4.3), else the reason code it carries."""
    out = []
    for f in failures:
        reason = str(f.get('reason', ''))
        for code in (ts.LIFT_OUT_OF_RANGE, ts.RECEIVER_FIT_FAILED, ts.RECEIVER_SUPPORT_MISMATCH):
            if code in reason:
                out.append(dict(code=code, stage='release', cause=code, candidate=f.get('candidate'), reason=reason[:300])); break
        else:
            pair = _PAIR.search(reason); stage = _STAGE.search(reason)
            cause = ts.failure_cause(list(pair.groups()) if pair else [], raised_ids)
            if cause == 'OTHER' and 'ENDPOINT_TOOL_OR_PAYLOAD_BLOCKED' in reason and any(i in reason for i in raised_ids):
                cause = ts.RAISED_TRANSVERSE_BELT
            out.append(dict(code=ts.PLAN_A_NO_SEGMENT, stage=stage.group(1) if stage else 'search', cause=cause,
                            pair=list(pair.groups()) if pair else None, candidate=f.get('candidate'), reason=reason[:300]))
    return out


def search(planner, q, world, box, folder, progress, cancelled, failures, candidate_filter, plans=('A', 'B')):
    """Plan A first, then plan B (unchanged search) for one target; returns the found result or None.

    ``plans`` (offline drivers only, e.g. the full-face simulation trying plan A with both grip faces before plan B):
    ('A',) searches plan A only, ('B',) plan B only; the default is the configured order."""
    policy = planner.release_strategy
    failures = [] if failures is None else failures
    record = dict(order=[o['mode'] for o in policy['order']], target=box['id'], lift_interface=policy['lift_interface'],
                  plan_a=None, plan_b=None, basis=[o['basis'] for o in policy['order']])
    if tuple(plans) != ('A', 'B'):
        record['plans_searched'] = list(plans)
    started = time.monotonic()
    if 'A' not in plans:
        record['plan_a'] = dict(status='NOT_SEARCHED', reason='PLANS_SELECTED_BY_CALLER')
        if planner.enabled('scene_handles') and planner.scene_world is not world:
            # An earlier plan A call of the same driver left its lift-synchronised scene registered.
            planner.register_scene(world, folder, 'native-scene-' + box['id'] + '-plan-b.json')
    elif policy['lift_interface']['status'] == 'NOT_AVAILABLE':
        record['plan_a'] = dict(status='NOT_SEARCHED', reason=ts.LIFT_INTERFACE_NOT_AVAILABLE, basis=policy['lift_interface']['basis'])
        if 'B' not in plans:
            record['plan_b'] = dict(status='NOT_SEARCHED', reason='PLANS_SELECTED_BY_CALLER')
            planner.write_evidence(folder / (box['id'] + '-release-strategy.json'), record, 'release-strategy.json')
            return None
    else:
        try:
            found = _plan_a(planner, q, world, box, folder, progress, cancelled, candidate_filter, record)
        except ValueError as e:
            # A plan A setup failure (layout / lift model) is plan A's failure, recorded; plan B still runs.
            found = None
            record['plan_a'] = dict(record.get('plan_a') or {}, status='ERROR', error=str(e)[:600])
        record['plan_a']['search_s'] = time.monotonic() - started
        if found is not None:
            planner.write_evidence(folder / (box['id'] + '-release-strategy.json'), record, 'release-strategy.json')
            return found
        if 'B' not in plans:
            record['plan_b'] = dict(status='NOT_SEARCHED', reason='PLANS_SELECTED_BY_CALLER')
            planner.write_evidence(folder / (box['id'] + '-release-strategy.json'), record, 'release-strategy.json')
            return None
        if planner.enabled('scene_handles') and planner.scene_world is not world:
            planner.register_scene(world, folder, 'native-scene-' + box['id'] + '-plan-b.json')
        progress('方案 A（横带、升降同步）没有完整计划，同一目标按方案 B（升降回现有高度、放纵带）重新规划')
    b_started = time.monotonic()
    planner._strategy_inner = True
    try:
        found = planner.search_box(q, world, box, folder, progress, cancelled, failures, candidate_filter)
    finally:
        planner._strategy_inner = False
    record['plan_b'] = dict(status='PLANNED' if found is not None else 'NO_PLAN', search_s=time.monotonic() - b_started,
                            rule='CURRENT_RELEASE_RULE_UNCHANGED_AT_HOME_LIFT', home_lift=policy['home_lift'])
    planner.write_evidence(folder / (box['id'] + '-release-strategy.json'), record, 'release-strategy.json')
    if found is not None:
        found = dict(found, release_strategy=dict(record, plan=ts.PLAN_B))
    return found


def _plan_a(planner, q, world, box, folder, progress, cancelled, candidate_filter, record):
    policy = planner.release_strategy
    mech, T, top0, layout = mechanism(planner)
    ts.check_layout_consistency(policy, layout, layout['home_h_m'])
    lo_hi = ts.h_range(policy, top0)
    frame0 = receiver_frame_at(planner, 0.)
    belt_top0 = frame0['top_z']
    a = record['plan_a'] = dict(status='SEARCHING', h_range_m=lo_hi, belt_top_z_at_h0_m=belt_top0, receiver_id=frame0['id'],
                                groups=[], reasons=[])
    try:
        candidates = planner.contact_candidates(box)
    except ValueError as e:
        a.update(status='NO_PLAN', reasons=[dict(code=ts.PLAN_A_NO_SEGMENT, stage='candidates', cause=str(e)[:200])]); return None
    groups = {}
    free = ts.free_release(policy)
    for i, c in enumerate(candidates):
        if candidate_filter is not None and i not in candidate_filter:
            continue
        lift = None; top = ts.is_top_grip(c['face']['normal'])
        if free is not None:
            # transverse.free_release (2026-12-10): every grip face; the synchronised height plus the offsets, clamped.
            from .planner import grip_kind
            z_rest = float(ts.corners(np.asarray(box['pose'], float), box['size_m'])[:, 2].min())
            try:
                heights = ts.free_heights(z_rest, policy, belt_top0, lo_hi)
            except ValueError as e:      # FREE_RELEASE_SYNC_MODE: LIFT_OUT_OF_RANGE, plan B follows (user 2026-12-12)
                code = ts.LIFT_OUT_OF_RANGE if ts.LIFT_OUT_OF_RANGE in str(e) else ts.PLAN_A_NO_SEGMENT
                a['reasons'].append(dict(code=code, stage='release', cause=code, candidate=i, reason=str(e)[:300])); continue
            for h, H, lift in heights:
                g = groups.setdefault(round(h, 9), dict(h=h, H=H, z_b=z_rest, candidates=[], grasp=grip_kind(c) + '_FACE', lift=lift))
                g['candidates'].append(i)
            continue
        try:
            if top:
                # Top-face grip (user decisions 2026-12-09): belt at the rest bottom - sync_drop, clamped into the lift
                # range under top_suction CLAMP_TO_RANGE; the belt rectangle in x / y does not depend on h.
                P = np.asarray(box['pose'], float)
                z_b = float(ts.corners(P, box['size_m'])[:, 2].min())
                ts.fit_top_release(P, box['size_m'], frame0, policy['transverse']['edge_reserve_m'],
                                   belt_top0 + policy['transverse']['sync_drop_m'])
                h, H, lift = ts.top_sync_height(z_b, policy, belt_top0, lo_hi)
            else:
                fit, goal, release, n, frame = fit_for(planner, policy, 0., box, c, c['tcp_pose'])
                G = release @ np.linalg.inv(np.asarray(c['tcp_pose'], float))
                z_b = float(ts.corners(G @ np.asarray(box['pose'], float), box['size_m'])[:, 2].min())
                h, H = ts.sync_height(z_b, policy, belt_top0, lo_hi)
        except ValueError as e:
            code = next((x for x in (ts.LIFT_OUT_OF_RANGE, ts.RECEIVER_FIT_FAILED, ts.PLAN_A_TOP_SUCTION_NOT_CONFIGURED) if x in str(e)),
                        ts.PLAN_A_NO_SEGMENT)
            a['reasons'].append(dict(code=code, stage='release', cause=code, candidate=i, reason=str(e)[:300])); continue
        g = groups.setdefault(round(h, 9), dict(h=h, H=H, z_b=z_b, candidates=[], grasp='TOP_FACE' if top else 'FRONT_FACE', lift=lift))
        g['candidates'].append(i)
    if not groups:
        a['status'] = 'NO_PLAN'
        progress('方案 A：' + '；'.join(sorted({r['code'] for r in a['reasons']})) + '，转方案 B'); return None
    for k, (key, g) in enumerate(sorted(groups.items())):
        world_a = ts.world_at_lift(world, mech, T, g['h'], layout['excluded_part_ids'], layout['source_sha256'],
                                   (planner.site.get('site') or {}).get('workspace_bounds_m'))
        sub = folder / (box['id'] + f'-plan-a-{k}'); sub.mkdir(exist_ok=True)
        state = dict(strategy=policy, policy=ts.plan_a_policy(planner.cycle_policy), world=world_a, h_m=g['h'], H_m=g['H'],
                     receiver_id=frame0['id'], fits={}, release_records={}, accepted=False, lift=g['lift'])
        if free is not None:
            state.update(free=True, receivers=free_receivers(planner, g['h']), grasp=g['grasp'])
        if planner.enabled('scene_handles'):
            planner.register_scene(world_a, sub, 'native-scene-' + box['id'] + '-plan-a.json')
        raised = ts.lift_part_ids(world_a)
        group = dict(h_m=g['h'], belt_top_z_m=g['H'], z_b_release_m=g['z_b'], candidates=g['candidates'],
                     top_plate_above_ground_mm=(top0 - policy['transverse']['lift_range']['ground_cad_y_m'] + g['h']) * 1000,
                     folder=sub.name, scene_objects=len(world_a))
        if free is not None:
            group.update(grasp=g['grasp'], lift=g['lift'], free_release=dict(receivers=[rid for rid, _ in state['receivers']]))
        elif g['grasp'] == 'TOP_FACE':
            group.update(grasp=g['grasp'], lift=g['lift'])     # front-grip records unchanged
        a['groups'].append(group)
        progress(f"方案 A：升降到 h {g['h']:.3f} m（带面 z {g['H']:.3f} m），在该场景里规划")
        failures = []
        with PlanAMode(planner, state):
            found = planner.search_box(q, world_a, box, sub, progress, cancelled, failures, g['candidates'])
            if found is not None:
                state['accepted'] = True
        group['failures'] = classify(failures, raised)
        if state.get('fit_failures'):
            group['receiver_fit_failures'] = state['fit_failures'][:12]
        a['reasons'] += group['failures']
        if found is not None:
            rec = state['release_records'].get(candidate_key(found['candidate']))
            a.update(status='PLANNED', accepted_group=k, release=rec)
            plan_a = dict(plan=ts.PLAN_A, cycle_structure=state['policy'], world=world_a, h_m=g['h'], belt_top_z_m=g['H'],
                          release=rec, lift_interface=policy['lift_interface'],
                          execution='REFUSED_UNTIL_THE_LIFT_INTERFACE_EXISTS_' + ts.LIFT_INTERFACE_NOT_AVAILABLE)
            return dict(found, release_strategy=dict(record, plan=ts.PLAN_A), plan_a=plan_a)
    a['status'] = 'NO_PLAN'
    causes = sorted({f"{r['code']}({r.get('stage')},{r.get('cause')})" for r in a['reasons']})
    progress('方案 A 没有计划：' + '；'.join(causes)[:300])
    return None
