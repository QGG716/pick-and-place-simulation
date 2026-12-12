"""Release onto the transverse belt with the lift synchronised and the grasp attitude kept (plan A), the
longitudinal belt at the home lift height as fallback (plan B). Task 2026-12-07 "放箱改到横带（升降同步 +
保持抓取姿态），纵带作后备", user decisions 2026-12-07:

1. "剪叉机构的放置高度是400mm，升降范围是0-600mm"; 6. "400 mm是离地面，0–600 mm是在400mm的基础上再往上";
   10. "400 mm是剪叉顶板上表面" -> the top plate's upper surface 400-1000 mm above the ground.
2. "升降同步（带面 = 箱底 − 5 cm）".
3. "首选吸具水平（保持抓取姿态）放到横带，不行的话再把横带和纵带降到现有高度后，再放到纵带".
4. "横带运行方向是+Y到-Y". 5. "下层箱的接近被带上的箱子挡住时：等清空后再规划". 9. "横带速度是0.2m/s".

This module is pure geometry and configuration: no planning, no device. Every threshold comes from the
configuration with its basis; a missing value or basis is a configuration error (no default).

``release_strategy`` (absent = the current release rule, unchanged):

    {order: [{mode: TRANSVERSE_SYNC_KEEP_GRASP, basis}, {mode: LONGITUDINAL_TOOL_DOWN_AT_HOME_LIFT, basis}],
     transverse: {receiver_part_pattern, receiver_basis, direction_base: [0, -1, 0], direction_basis,
                  exit_y_m, exit_basis, edge_reserve_m, edge_reserve_basis, sync_drop_m, sync_drop_basis,
                  belt_speed_m_s, belt_speed_basis, turning_part_pattern, turning_speed_m_s, turning_speed_basis,
                  clearing_margin_s, clearing_margin_basis,
                  lift_range: {measure: TOP_PLATE_UPPER_SURFACE_ABOVE_GROUND_MM, top_plate_above_ground_mm: [lo, hi],
                               ground_cad_y_m, basis, ground_basis}},
     home_lift: {h_m, basis},
     lift_interface: {status: NOT_AVAILABLE | OFFLINE_PLAN_A_NOT_EXECUTABLE | AVAILABLE, basis},
     attitude_tolerance_rad, attitude_tolerance_basis,
     receiver_vision: {mode: RECEIVER_VOLUME_NOT_TARGET_KEEP_OBSTACLE, height_m, basis}  (optional, task 4.6)}

Plan B is the current release rule unchanged (tool down on the longitudinal belt region, the configured lift h).
"""
from __future__ import annotations

import json
import re

import numpy as np

PLAN_A = 'TRANSVERSE_SYNC_KEEP_GRASP'
PLAN_B = 'LONGITUDINAL_TOOL_DOWN_AT_HOME_LIFT'
MODES = (PLAN_A, PLAN_B)
LIFT_MEASURE = 'TOP_PLATE_UPPER_SURFACE_ABOVE_GROUND_MM'
# NOT_AVAILABLE: plan A is not searched (the field variant until the lift protocol and calibration are done, task
# section 1; reason LIFT_INTERFACE_NOT_AVAILABLE). OFFLINE_PLAN_A_NOT_EXECUTABLE: plan A is searched for offline replays
# and statistics; a plan A result is refused by the execution cycle (no lift command exists). AVAILABLE is reserved for
# the field lift adapter (task section 6) and refused by the configuration check until it exists.
LIFT_INTERFACE = ('NOT_AVAILABLE', 'OFFLINE_PLAN_A_NOT_EXECUTABLE', 'AVAILABLE')
RECEIVER_VISION_MODE = 'RECEIVER_VOLUME_NOT_TARGET_KEEP_OBSTACLE'
RECEIVER_OCCUPANT = 'RECEIVER_OCCUPANT'
# Plan A's transfer segment when the release lies on the straight pull line (no shift along the belt): the detach LIN
# stops this far before the release and the transfer LIN completes the same straight line (the geometric path is
# unchanged; implementer's value so the separated cycle keeps its transfer segment).
TRANSFER_TAIL_M = 0.02

# Reason codes (task section 4.3). PLAN_A_NO_SEGMENT carries (stage, cause); RAISED_TRANSVERSE_BELT is the cause
# when the failing pair names a part of the raised lift (counted separately, task 4.3).
LIFT_OUT_OF_RANGE = 'LIFT_OUT_OF_RANGE'
RECEIVER_FIT_FAILED = 'RECEIVER_FIT_FAILED'
PLAN_A_NO_SEGMENT = 'PLAN_A_NO_SEGMENT'
RECEIVER_SUPPORT_MISMATCH = 'RECEIVER_SUPPORT_MISMATCH'
LIFT_INTERFACE_NOT_AVAILABLE = 'LIFT_INTERFACE_NOT_AVAILABLE'
WAIT_CLEARING = 'WAIT_CLEARING'
PLAN_A_TOP_SUCTION_NOT_CONFIGURED = 'PLAN_A_TOP_SUCTION_NOT_CONFIGURED'
# transverse.top_suction.lift (user decision 2026-12-09 "夹到行程内"): a top-face grip is lifted straight up and carried
# over the belt, so it does not need the belt exactly at z_b - sync_drop; CLAMP_TO_RANGE takes the nearest lift limit
# when that height is outside the range (the carton is still released sync_drop above the belt). SYNC_NOT_CLAMPED keeps
# the front-grip rule (outside the range: LIFT_OUT_OF_RANGE).
TOP_SUCTION_LIFT = ('CLAMP_TO_RANGE', 'SYNC_NOT_CLAMPED')
# A grip is a top-face grip when its face normal is more than 45 deg from horizontal and points up: the same split
# detach_profile_policy uses between front-face and top-face grips (max_normal_from_horizontal_deg 45, 2026-11-28).
TOP_GRIP_MIN_NORMAL_Z = float(np.sin(np.deg2rad(45.)))
RAISED_TRANSVERSE_BELT = 'RAISED_TRANSVERSE_BELT'
# transverse.free_release (user 2026-12-10, on the full-face simulation: item 2 "L10、L11升降超程，放置位不必固定在纵带的固定位，
# 放到横带和纵带（x坐标小于机械臂基座的位置）上都行", item 5 "L9的C3 ... 若是放横带（优先），可以直线脱垛后放横带", item 10 "沿着y轴
# 方向的两段传送带都是横带"): plan A for every grip face. The lift goes to the synchronised height (belt = rest bottom -
# sync_drop) clamped into the lift range, then lowered by each lift offset (never LIFT_OUT_OF_RANGE); the carton, at its kept
# attitude, is carried from the end of its detach by one straight transfer LIN onto any listed belt (each receiver part
# pattern, a part on the top plate), its lowest corner sync_drop above the belt surface, moved across / along that belt
# by the least amount that puts it inside (fit_top_release, "就近内边界"); receivers in the order of the release's distance
# from the detach end. Offsets are the implementer's values pending user review. Absent: unchanged.
FREE_RELEASE_MODE = 'ANY_POINT_ON_THE_TRANSVERSE_BELTS_LIFT_CLAMPED'
# User 2026-12-12 on the full-face simulation: "二是所有箱子尽量放横带，落箱高度是箱底-5cm ... 四是横带达不到落箱高度要求的，才放纵带".
# The same release onto any listed belt (keys mode, receiver_part_patterns, basis), the lift only at the synchronised
# height (belt = rest bottom - sync_drop); outside the lift range LIFT_OUT_OF_RANGE (plan B follows), never clamped or
# lowered. Under this mode it supersedes the clamp and the lift offsets of FREE_RELEASE_MODE.
FREE_RELEASE_SYNC_MODE = 'ANY_POINT_ON_THE_TRANSVERSE_BELTS_LIFT_SYNCHRONISED'
OUTFEED_CORRIDOR = 'outfeed_corridor'
# Numerical slack of "pulled until it just enters": the extra pull / shift is rounded up by this much so the
# projected corners lie inside after floating-point composition (far below every physical tolerance).
ENTER_SLACK_M = 1e-6


def _basis(value, key):
    if not isinstance(value, str) or not value.strip():
        raise ValueError('RELEASE_STRATEGY_BASIS_REQUIRED:' + key)
    return value


def _number(value, key, lo=None, hi=None, positive=False):
    if type(value) not in (int, float) or not np.isfinite(value) or (positive and value <= 0):
        raise ValueError('RELEASE_STRATEGY_VALUE_INVALID:' + key)
    if (lo is not None and value < lo) or (hi is not None and value > hi):
        raise ValueError(f'RELEASE_STRATEGY_VALUE_OUT_OF_BOUNDS:{key}: {lo} .. {hi}')
    return float(value)


def settings(c):
    """Validated ``release_strategy`` or None (the current release rule)."""
    value = (c or {}).get('release_strategy') if isinstance(c, dict) else None
    if value is None:
        return None
    if not isinstance(value, dict):
        raise ValueError('RELEASE_STRATEGY_OBJECT_REQUIRED')
    extra = sorted(set(value) - {'order', 'transverse', 'home_lift', 'lift_interface', 'basis', 'attitude_tolerance_rad',
                                 'attitude_tolerance_basis', 'receiver_vision'})
    if extra:
        raise ValueError('RELEASE_STRATEGY_UNKNOWN_FIELDS:' + ','.join(extra))
    order = value.get('order')
    if (not isinstance(order, list) or [o.get('mode') if isinstance(o, dict) else None for o in order] != [PLAN_A, PLAN_B]):
        raise ValueError('RELEASE_STRATEGY_ORDER: [TRANSVERSE_SYNC_KEEP_GRASP, LONGITUDINAL_TOOL_DOWN_AT_HOME_LIFT]')
    for o in order:
        if set(o) != {'mode', 'basis'}:
            raise ValueError('RELEASE_STRATEGY_ORDER_ITEM_FIELDS: mode, basis')
        _basis(o['basis'], 'order.' + o['mode'])
    t = value.get('transverse')
    if not isinstance(t, dict):
        raise ValueError('RELEASE_STRATEGY_TRANSVERSE_REQUIRED')
    keys = {'receiver_part_pattern', 'receiver_basis', 'direction_base', 'direction_basis', 'exit_y_m', 'exit_basis',
            'edge_reserve_m', 'edge_reserve_basis', 'sync_drop_m', 'sync_drop_basis', 'belt_speed_m_s', 'belt_speed_basis',
            'turning_part_pattern', 'turning_speed_m_s', 'turning_speed_basis', 'clearing_margin_s', 'clearing_margin_basis',
            'lift_range'}
    missing = sorted(keys - set(t)); unknown = sorted(set(t) - keys - {'top_suction', 'free_release'})
    if missing:
        raise ValueError('RELEASE_STRATEGY_TRANSVERSE_MISSING:' + ','.join(missing))
    if unknown:
        raise ValueError('RELEASE_STRATEGY_TRANSVERSE_UNKNOWN_FIELDS:' + ','.join(unknown))
    for key in ('receiver_part_pattern', 'turning_part_pattern'):
        if not isinstance(t[key], str) or not t[key].strip():
            raise ValueError('RELEASE_STRATEGY_VALUE_INVALID:' + key)
        re.compile(t[key])
    for key in ('receiver', 'direction', 'exit', 'edge_reserve', 'sync_drop', 'belt_speed', 'turning_speed', 'clearing_margin'):
        _basis(t[key + '_basis'], 'transverse.' + key + '_basis')
    if t['direction_base'] != [0, -1, 0] and t['direction_base'] != [0.0, -1.0, 0.0]:
        raise ValueError('RELEASE_STRATEGY_DIRECTION: only base -Y (user decision 4 "横带运行方向是+Y到-Y")')
    out = dict(order=[dict(o) for o in order], transverse=dict(
        receiver_part_pattern=t['receiver_part_pattern'], turning_part_pattern=t['turning_part_pattern'],
        direction_base=[0., -1., 0.], exit_y_m=_number(t['exit_y_m'], 'exit_y_m'),
        edge_reserve_m=_number(t['edge_reserve_m'], 'edge_reserve_m', 0., 0.05),
        sync_drop_m=_number(t['sync_drop_m'], 'sync_drop_m', 0., 0.5, positive=True),
        belt_speed_m_s=_number(t['belt_speed_m_s'], 'belt_speed_m_s', 0., 5., positive=True),
        turning_speed_m_s=_number(t['turning_speed_m_s'], 'turning_speed_m_s', 0., 5., positive=True),
        clearing_margin_s=_number(t['clearing_margin_s'], 'clearing_margin_s', 0., 30.),
        bases={k: t[k + '_basis'] for k in ('receiver', 'direction', 'exit', 'edge_reserve', 'sync_drop', 'belt_speed',
                                             'turning_speed', 'clearing_margin')}))
    r = t['lift_range']
    if not isinstance(r, dict) or r.get('measure') != LIFT_MEASURE:
        raise ValueError('RELEASE_STRATEGY_LIFT_RANGE_MEASURE: ' + LIFT_MEASURE)
    mm = r.get('top_plate_above_ground_mm')
    if not isinstance(mm, list) or len(mm) != 2:
        raise ValueError('RELEASE_STRATEGY_LIFT_RANGE_INVALID')
    lo, hi = (_number(v, 'top_plate_above_ground_mm', 0., 3000.) for v in mm)
    if not lo < hi:
        raise ValueError('RELEASE_STRATEGY_LIFT_RANGE_INVALID')
    out['transverse']['lift_range'] = dict(measure=LIFT_MEASURE, top_plate_above_ground_mm=[lo, hi],
                                           ground_cad_y_m=_number(r.get('ground_cad_y_m'), 'ground_cad_y_m'),
                                           basis=_basis(r.get('basis'), 'lift_range.basis'),
                                           ground_basis=_basis(r.get('ground_basis'), 'lift_range.ground_basis'))
    top = t.get('top_suction')
    if top is not None:
        # Top-face grips onto the transverse belt (user decisions 2026-12-09, see top_sync_height); absent = a top
        # grip gets no plan A (PLAN_A_TOP_SUCTION_NOT_CONFIGURED) and goes to plan B.
        if not isinstance(top, dict) or set(top) != {'lift', 'basis'} or top.get('lift') not in TOP_SUCTION_LIFT:
            raise ValueError('RELEASE_STRATEGY_TOP_SUCTION: {lift: ' + '|'.join(TOP_SUCTION_LIFT) + ', basis}')
        out['transverse']['top_suction'] = dict(lift=top['lift'], basis=_basis(top['basis'], 'transverse.top_suction.basis'))
    free = t.get('free_release')
    if isinstance(free, dict) and free.get('mode') == FREE_RELEASE_SYNC_MODE:
        patterns = free.get('receiver_part_patterns')
        if (set(free) != {'mode', 'receiver_part_patterns', 'basis'} or not isinstance(patterns, list) or not patterns
                or len(patterns) > 4 or len(set(patterns)) != len(patterns) or any(not isinstance(x, str) or not x.strip() for x in patterns)):
            raise ValueError('RELEASE_STRATEGY_FREE_RELEASE: {mode: ' + FREE_RELEASE_SYNC_MODE + ', receiver_part_patterns, basis}')
        for x in patterns:
            re.compile(x)
        out['transverse']['free_release'] = dict(mode=FREE_RELEASE_SYNC_MODE, receiver_part_patterns=list(patterns),
                                                 basis=_basis(free['basis'], 'transverse.free_release.basis'))
        free = None
    if free is not None:
        offsets = free.get('lift_offsets_m') if isinstance(free, dict) else None
        patterns = free.get('receiver_part_patterns') if isinstance(free, dict) else None
        if (not isinstance(free, dict) or free.get('mode') != FREE_RELEASE_MODE
                or set(free) != {'mode', 'receiver_part_patterns', 'lift_offsets_m', 'basis'}
                or not isinstance(patterns, list) or not patterns or len(patterns) > 4 or len(set(patterns)) != len(patterns)
                or any(not isinstance(x, str) or not x.strip() for x in patterns)
                or not isinstance(offsets, list) or not offsets or len(offsets) > 5 or len(set(offsets)) != len(offsets)
                or any(type(x) not in (int, float) or not -1. <= x <= 1. for x in offsets)):
            raise ValueError('RELEASE_STRATEGY_FREE_RELEASE: {mode: ' + FREE_RELEASE_MODE + ', receiver_part_patterns, lift_offsets_m, basis}')
        for x in patterns:
            re.compile(x)
        out['transverse']['free_release'] = dict(mode=FREE_RELEASE_MODE, receiver_part_patterns=list(patterns),
                                                 lift_offsets_m=[float(x) for x in offsets],
                                                 basis=_basis(free['basis'], 'transverse.free_release.basis'))
    home = value.get('home_lift')
    if not isinstance(home, dict) or set(home) != {'h_m', 'basis'}:
        raise ValueError('RELEASE_STRATEGY_HOME_LIFT: {h_m, basis}')
    out['home_lift'] = dict(h_m=_number(home['h_m'], 'home_lift.h_m'), basis=_basis(home['basis'], 'home_lift.basis'))
    li = value.get('lift_interface')
    if not isinstance(li, dict) or li.get('status') not in LIFT_INTERFACE or set(li) != {'status', 'basis'}:
        raise ValueError('RELEASE_STRATEGY_LIFT_INTERFACE: {status: ' + '|'.join(LIFT_INTERFACE) + ', basis}')
    out['lift_interface'] = dict(status=li['status'], basis=_basis(li['basis'], 'lift_interface.basis'))
    out['attitude_tolerance_rad'] = _number(value.get('attitude_tolerance_rad'), 'attitude_tolerance_rad', 0., 0.01, positive=True)
    out['attitude_tolerance_basis'] = _basis(value.get('attitude_tolerance_basis'), 'attitude_tolerance_basis')
    rv = value.get('receiver_vision')
    if rv is not None:
        if not isinstance(rv, dict) or rv.get('mode') != RECEIVER_VISION_MODE or set(rv) != {'mode', 'height_m', 'basis'}:
            raise ValueError('RELEASE_STRATEGY_RECEIVER_VISION: {mode: ' + RECEIVER_VISION_MODE + ', height_m, basis}')
        out['receiver_vision'] = dict(mode=RECEIVER_VISION_MODE, height_m=_number(rv['height_m'], 'receiver_vision.height_m', 0., 1., positive=True),
                                      basis=_basis(rv['basis'], 'receiver_vision.basis'))
    if 'basis' in value:
        out['basis'] = _basis(value['basis'], 'basis')
    return out


def check_layout_consistency(policy, layout_identity_mechanism, site_layout_h_m):
    """The home lift must equal the site layout's configured h (plan B = the current scene, unchanged)."""
    if layout_identity_mechanism is None:
        raise ValueError('RELEASE_STRATEGY_NEEDS_SITE_LAYOUT_ROLES_AND_LIFT')
    if abs(policy['home_lift']['h_m'] - float(site_layout_h_m)) > 1e-12:
        raise ValueError('RELEASE_STRATEGY_HOME_LIFT_DIFFERS_FROM_SITE_LAYOUT_LIFT_H')


def h_range(policy, top_plate_upper_cad_y_at_h0_m):
    """Lift h range of plan A: top plate upper surface above the ground (ground at CAD Y ground_cad_y_m)."""
    r = policy['transverse']['lift_range']
    base = float(top_plate_upper_cad_y_at_h0_m) - r['ground_cad_y_m']
    return [r['top_plate_above_ground_mm'][0] / 1000. - base, r['top_plate_above_ground_mm'][1] / 1000. - base]


def corners(pose, size):
    T = np.asarray(pose, float); h = np.asarray(size, float) / 2
    s = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    return (T[:3, :3] @ (s * h).T).T + T[:3, 3]


def receiver_frame(obj):
    """Belt surface of a receiver part box (world object with pose/size): top z, in-plane axes and half extents.

    The box axis closest to world Z is the surface normal; the other two span the rectangle. The axis whose
    world direction is closest to base X is ``x`` (belt width), the other ``y`` (belt length, the run axis)."""
    T = np.asarray(obj['pose'], float); R = T[:3, :3]; half = np.asarray(obj['size'], float) / 2
    k = int(np.argmax(np.abs(R[2])))
    a, b = [i for i in range(3) if i != k]
    if abs(R[0, a]) < abs(R[0, b]):
        a, b = b, a
    top = float(corners(T, obj['size'])[:, 2].max())
    return dict(center=T[:3, 3], ax=R[:, a] * np.sign(R[0, a]), ay=R[:, b] * np.sign(R[1, b]),
                half_x=float(half[a]), half_y=float(half[b]), top_z=top, id=obj.get('id'))


def containment(points, frame, reserve_m):
    """Horizontal projection of ``points`` against the receiver rectangle shrunk by reserve_m on every side.
    Shortfalls are positive distances outside, per side (x_minus = towards -ax, ...), along the receiver axes."""
    P = np.asarray(points, float) - frame['center']
    u = P @ frame['ax']; v = P @ frame['ay']
    hx, hy = frame['half_x'] - reserve_m, frame['half_y'] - reserve_m
    short = dict(x_minus=max(0., -hx - float(u.min())), x_plus=max(0., float(u.max()) - hx),
                 y_minus=max(0., -hy - float(v.min())), y_plus=max(0., float(v.max()) - hy))
    return dict(inside=all(s == 0. for s in short.values()), shortfall_m=short,
                extent_m=dict(x=float(u.max() - u.min()), y=float(v.max() - v.min())),
                usable_m=dict(x=2 * hx, y=2 * hy))


def sync_height(z_b, policy, belt_top_z_at_h0, h_lo_hi):
    """(h, H) with the belt surface H = z_b - sync_drop; outside the range raises LIFT_OUT_OF_RANGE, never clamped."""
    H = float(z_b) - policy['transverse']['sync_drop_m']
    h = H - float(belt_top_z_at_h0)
    lo, hi = h_lo_hi
    if not lo - 1e-9 <= h <= hi + 1e-9:
        raise ValueError(LIFT_OUT_OF_RANGE + ':' + json.dumps(dict(h_m=h, range_m=[lo, hi], belt_top_z_m=H, z_b_m=float(z_b))))
    return h, H


def is_top_grip(normal):
    """True for a top-face grip (face normal more than 45 deg from horizontal, pointing up)."""
    n = np.asarray(normal, float); n = n / np.linalg.norm(n)
    return bool(n[2] > TOP_GRIP_MIN_NORMAL_Z)


def top_sync_height(z_b, policy, belt_top_z_at_h0, h_lo_hi):
    """(h, H, lift record) of a top-face grip: the belt surface H = z_b - sync_drop like a front grip; with
    top_suction.lift CLAMP_TO_RANGE (user decision 2026-12-09 "夹到行程内") a height outside the lift range takes the
    nearest limit, SYNC_NOT_CLAMPED raises LIFT_OUT_OF_RANGE as sync_height. Without top_suction raises
    PLAN_A_TOP_SUCTION_NOT_CONFIGURED. The carton is released sync_drop above the belt in every case (fit_top_release)."""
    top = policy['transverse'].get('top_suction')
    if top is None:
        raise ValueError(PLAN_A_TOP_SUCTION_NOT_CONFIGURED + ':release_strategy.transverse.top_suction absent')
    H = float(z_b) - policy['transverse']['sync_drop_m']
    target = H - float(belt_top_z_at_h0)
    lo, hi = h_lo_hi
    if lo - 1e-9 <= target <= hi + 1e-9:
        return target, H, dict(rule=top['lift'], target_h_m=target, clamped=None)
    if top['lift'] != 'CLAMP_TO_RANGE':
        raise ValueError(LIFT_OUT_OF_RANGE + ':' + json.dumps(dict(h_m=target, range_m=[lo, hi], belt_top_z_m=H, z_b_m=float(z_b))))
    h = float(min(max(target, lo), hi))
    return h, float(belt_top_z_at_h0) + h, dict(rule=top['lift'], target_h_m=target, clamped='LOWER_LIMIT' if h == lo else 'UPPER_LIMIT',
                                                 basis=top['basis'])


def fit_top_release(carton_pose, size, frame, reserve_m, bottom_z):
    """Where a top-face grip releases on the transverse belt: the carton at its rest attitude, its lowest corner at
    ``bottom_z`` (belt top + sync_drop), moved across (x) and along (y) the belt by the least amount that puts its
    projection inside the belt shrunk by the edge reserve (v0.5 "就近内边界优先", as fit_release; no other belt, junction
    or turning area is borrowed). Returns dict(shift_x_m, shift_y_m, dz_m, pose, first, containment, kind) or raises
    RECEIVER_FIT_FAILED."""
    P = np.asarray(carton_pose, float)
    first = containment(corners(P, size), frame, reserve_m)
    if first['extent_m']['x'] > first['usable_m']['x'] + 1e-12 or first['extent_m']['y'] > first['usable_m']['y'] + 1e-12:
        raise ValueError(RECEIVER_FIT_FAILED + ':FOOTPRINT_WIDER_THAN_USABLE_BELT:' + json.dumps(
            dict(extent_m=first['extent_m'], usable_m=first['usable_m'])))
    s = first['shortfall_m']
    dx = (s['x_minus'] + ENTER_SLACK_M) if s['x_minus'] > 0 else (-(s['x_plus'] + ENTER_SLACK_M) if s['x_plus'] > 0 else 0.)
    dy = (s['y_minus'] + ENTER_SLACK_M) if s['y_minus'] > 0 else (-(s['y_plus'] + ENTER_SLACK_M) if s['y_plus'] > 0 else 0.)
    dz = float(bottom_z) - float(corners(P, size)[:, 2].min())
    # One translation moving the projection by (dx, dy) along the belt axes and the lowest corner by dz along base Z
    # (the belt axes are not exactly level, so a separate vertical move would shift the projection again).
    d = np.linalg.solve(np.vstack([frame['ax'], frame['ay'], [0., 0., 1.]]), np.array([dx, dy, dz]))
    Q = P.copy(); Q[:3, 3] += d
    final = containment(corners(Q, size), frame, reserve_m)
    if not final['inside']:
        raise ValueError(RECEIVER_FIT_FAILED + ':NOT_INSIDE_AFTER_SHIFT:' + json.dumps(final['shortfall_m']))
    return dict(shift_x_m=float(dx), shift_y_m=float(dy), dz_m=dz, pose=Q, first=first, containment=final,
                kind='TOP_GRIP_CARRIED_ONTO_BELT')


def free_release(policy):
    """transverse.free_release or None."""
    return ((policy or {}).get('transverse') or {}).get('free_release')


FREE_HEIGHT_MIN_STEP_M = 0.02      # heights closer than this to an earlier one are not tried again (implementer's value)


def free_heights(z_rest_bottom, policy, belt_top_z_at_h0, h_lo_hi):
    """[(h, H, record)] of transverse.free_release: the synchronised height (belt = rest bottom - sync_drop) clamped into
    the lift range, plus each lift offset, clamped again; a height within FREE_HEIGHT_MIN_STEP_M of an earlier one once."""
    free = free_release(policy)
    target = float(z_rest_bottom) - policy['transverse']['sync_drop_m'] - float(belt_top_z_at_h0)
    lo, hi = h_lo_hi; out = []
    if free['mode'] == FREE_RELEASE_SYNC_MODE:
        # The synchronised height only; outside the range LIFT_OUT_OF_RANGE as sync_height (never clamped).
        h, H = sync_height(z_rest_bottom, policy, belt_top_z_at_h0, h_lo_hi)
        return [(h, H, dict(rule=FREE_RELEASE_SYNC_MODE, sync_h_m=target, clamped=None, basis=free['basis']))]
    sync = float(min(max(target, lo), hi))
    for offset in free['lift_offsets_m']:
        want = sync + offset; h = float(min(max(want, lo), hi))
        if any(abs(h - x[0]) < FREE_HEIGHT_MIN_STEP_M for x in out):
            continue
        clamped = None if h == target else ('LOWER_LIMIT' if h == lo else 'UPPER_LIMIT' if h == hi else None)
        out.append((h, float(belt_top_z_at_h0) + h, dict(rule=FREE_RELEASE_MODE, sync_h_m=target, sync_clamped_h_m=sync, offset_m=offset,
                                                         clamped=clamped, basis=free['basis'])))
    return out


def fit_release(carton_pose, size, normal, frame, reserve_m):
    """Where plan A releases: at the straight pull end, or further along the same normal until the carton just
    enters across the belt (x), then shifted along the belt (y) at the same height and attitude to the nearest
    position inside (task 4.2.4; v0.5 "就近内边界优先"). No other belt, junction or turning area is borrowed.

    Returns dict(extra_pull_m, shift_y_m, pose, containment) or raises RECEIVER_FIT_FAILED."""
    P = np.asarray(carton_pose, float); n = np.asarray(normal, float); n = n / np.linalg.norm(n)
    first = containment(corners(P, size), frame, reserve_m)
    if first['extent_m']['x'] > first['usable_m']['x'] + 1e-12 or first['extent_m']['y'] > first['usable_m']['y'] + 1e-12:
        raise ValueError(RECEIVER_FIT_FAILED + ':FOOTPRINT_WIDER_THAN_USABLE_BELT:' + json.dumps(
            dict(extent_m=first['extent_m'], usable_m=first['usable_m'])))
    extra = 0.
    s = first['shortfall_m']
    if s['x_minus'] > 0 or s['x_plus'] > 0:
        rate = float(n @ frame['ax'])
        need = s['x_minus'] if s['x_minus'] > 0 else -s['x_plus']
        if rate * need <= 0 or abs(rate) < 1e-6:
            raise ValueError(RECEIVER_FIT_FAILED + ':PULL_DIRECTION_DOES_NOT_ENTER_ACROSS_THE_BELT:' + json.dumps(
                dict(shortfall_m=s, normal_along_width=rate)))
        extra = need / rate + ENTER_SLACK_M
    Q = P.copy(); Q[:3, 3] += n * extra
    after = containment(corners(Q, size), frame, reserve_m); s2 = after['shortfall_m']
    if s2['x_minus'] > 1e-9 or s2['x_plus'] > 1e-9:
        raise ValueError(RECEIVER_FIT_FAILED + ':X_NOT_INSIDE_AFTER_THE_EXTRA_PULL:' + json.dumps(s2))
    shift = 0.
    if s2['y_minus'] > 0 or s2['y_plus'] > 0:
        shift = (s2['y_minus'] + ENTER_SLACK_M) if s2['y_minus'] > 0 else -(s2['y_plus'] + ENTER_SLACK_M)
    R = Q.copy(); R[:3, 3] += frame['ay'] * shift
    final = containment(corners(R, size), frame, reserve_m)
    if not final['inside']:
        raise ValueError(RECEIVER_FIT_FAILED + ':NOT_INSIDE_AFTER_SHIFT:' + json.dumps(final['shortfall_m']))
    return dict(extra_pull_m=float(extra), shift_y_m=float(shift), pose=R, first=first, containment=final,
                kind='AT_PULL_END' if extra == 0 and shift == 0 else ('EXTRA_PULL' if shift == 0 else
                                                                     ('SHIFT_ALONG_BELT' if extra == 0 else 'EXTRA_PULL_THEN_SHIFT')))


def release_record(release_pose, size, frame, landing_evidence, receiver_ids, attitude_before, attitude_after,
                   policy, measured_size=None):
    """Release check for the evidence (task 4.2.6). Raises RECEIVER_SUPPORT_MISMATCH when the landing support is
    not the receiver; the attitude must be unchanged within the configured tolerance (the native FK verification
    tolerance; the straight segments keep the TCP orientation up to it)."""
    if landing_evidence.get('support_id') not in set(receiver_ids):
        raise ValueError(RECEIVER_SUPPORT_MISMATCH + ':' + json.dumps(dict(support_id=landing_evidence.get('support_id'),
                                                                          receiver_ids=sorted(receiver_ids))))
    dR = np.asarray(attitude_before, float)[:3, :3].T @ np.asarray(attitude_after, float)[:3, :3]
    angle = float(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))
    if angle > policy['attitude_tolerance_rad']:
        raise ValueError(PLAN_A_NO_SEGMENT + ':(release,ATTITUDE_CHANGED):' + str(angle))
    inside = containment(corners(release_pose, size), frame, policy['transverse']['edge_reserve_m'])
    if not inside['inside']:
        raise ValueError(RECEIVER_FIT_FAILED + ':RELEASE_NOT_INSIDE:' + json.dumps(inside['shortfall_m']))
    out = dict(projection_inside=True, containment=inside, drop_envelope_m=float(landing_evidence['drop_m']),
               sync_drop_m=policy['transverse']['sync_drop_m'], attitude_change_rad=angle,
               support_id=landing_evidence['support_id'], rule='PLAN_A_RELEASE_AT_SYNC_HEIGHT_KEEP_ATTITUDE')
    if measured_size is not None:
        # The real carton (measured box) inside the envelope sits higher: its own drop.
        T = np.asarray(release_pose, float)
        out['drop_measured_m'] = float(corners(T, measured_size)[:, 2].min() - landing_evidence['landing_top_z_m'])
    return out


def clearing_time(landing_pose, size, policy, turning_frame):
    """Seconds after the release until the carton has left the transverse belt and the turning belt (task 4.5):
    (landing +Y edge - exit y) / belt speed, then across the junction gap and the turning belt's width at the
    turning speed and along its length at the turning speed (assumed equal to the belt speed, recorded), plus the
    configured margin. Per carton, never a fixed value."""
    t = policy['transverse']; C = corners(landing_pose, size)
    to_exit = max(0., float(C[:, 1].max()) - t['exit_y_m']) / t['belt_speed_m_s']
    gap = max(0., t['exit_y_m'] - (float(turning_frame['center'][1]) + turning_frame['half_y'] * abs(turning_frame['ay'][1])
                                   + turning_frame['half_x'] * abs(turning_frame['ax'][1])))
    turning_width = 2 * turning_frame['half_y'] * abs(turning_frame['ay'][1]) + 2 * turning_frame['half_x'] * abs(turning_frame['ax'][1])
    turning_length = 2 * turning_frame['half_x'] * abs(turning_frame['ax'][0]) + 2 * turning_frame['half_y'] * abs(turning_frame['ay'][0])
    through = (gap + turning_width + turning_length) / t['turning_speed_m_s']
    total = to_exit + through + t['clearing_margin_s']
    return dict(clearing_time_s=float(total), to_exit_s=float(to_exit), turning_s=float(through), margin_s=t['clearing_margin_s'],
                exit_y_m=t['exit_y_m'], belt_speed_m_s=t['belt_speed_m_s'], turning_speed_m_s=t['turning_speed_m_s'],
                turning_speed_basis=t['bases']['turning_speed'], rule='PER_CARTON_LANDING_PLUS_Y_EDGE_TO_EXIT_THEN_TURNING_BELT')


def outfeed_corridor(landing_pose, size, policy, receiver_frame_, turning_frame, released_at_s, clearing):
    """Obstacles of the previous carton's outfeed (task 4.5): its landing envelope swept along -Y to the transverse
    exit, and the whole turning belt up to the carton's height. Axis-aligned in base (the receiver is aligned with
    base to 1.6e-4 rad; the boxes are grown to contain the rotated corners)."""
    C = corners(landing_pose, size); lo, hi = C.min(0), C.max(0)
    t = policy['transverse']; height = float(hi[2] - lo[2])
    y_end = t['exit_y_m'] - float(hi[1] - lo[1])          # the +Y edge has passed the exit
    a_lo = np.array([lo[0], min(lo[1], y_end), lo[2]]); a_hi = hi.copy()
    T1 = np.eye(4); T1[:3, 3] = (a_lo + a_hi) / 2
    tc = corners(dict_pose(turning_frame), [2 * turning_frame['half_x'], 2 * turning_frame['half_y'], 1e-6])
    b_lo = np.array([tc[:, 0].min(), tc[:, 1].min(), turning_frame['top_z']])
    b_hi = np.array([tc[:, 0].max(), max(tc[:, 1].max(), t['exit_y_m']), turning_frame['top_z'] + height])
    T2 = np.eye(4); T2[:3, 3] = (b_lo + b_hi) / 2
    until = float(released_at_s) + clearing['clearing_time_s']
    basis = ('USER_DECISION_2026_12_07_5 "下层箱的接近被带上的箱子挡住时：等清空后再规划": the released carton swept along -Y '
             '(user decision 4) to the transverse exit and through the turning belt, an obstacle until the clearing time')
    return [dict(id='outfeed_corridor_transverse', pose=T1.tolist(), size=(a_hi - a_lo).tolist(), category=OUTFEED_CORRIDOR,
                 valid_until_s=until, basis=basis),
            dict(id='outfeed_corridor_turning', pose=T2.tolist(), size=(b_hi - b_lo).tolist(), category=OUTFEED_CORRIDOR,
                 valid_until_s=until, basis=basis)]


def dict_pose(frame):
    """Pose matrix of a receiver frame's rectangle (axes ax, ay, z = ax x ay) centred on the rectangle."""
    T = np.eye(4); z = np.cross(frame['ax'], frame['ay'])
    T[:3, 0], T[:3, 1], T[:3, 2] = frame['ax'], frame['ay'], z / np.linalg.norm(z)
    T[:3, 3] = [frame['center'][0], frame['center'][1], frame['top_z']]
    return T


def blocked_only_by_corridor(failure_pairs):
    """True when every failing pair names an outfeed corridor object (task 4.5: wait, not a target failure)."""
    pairs = [list(p) for p in failure_pairs if p]
    return bool(pairs) and all(any(str(x).startswith('outfeed_corridor') for x in p) for p in pairs)


def failure_cause(pair, raised_ids):
    """PLAN_A_NO_SEGMENT cause: RAISED_TRANSVERSE_BELT when the pair names a part of the raised lift."""
    names = set(pair or [])
    if names & set(raised_ids):
        return RAISED_TRANSVERSE_BELT
    if any(str(x).startswith('outfeed_corridor') for x in names):
        return 'OUTFEED_CORRIDOR'
    return 'OTHER'


def lift_part_ids(world):
    """Ids of the site layout objects that move with the lift (LIFT_TOP, BELT_INCLINED, BELT_SLIDER, interior)."""
    return sorted(o['id'] for o in world if o.get('category') == 'site_layout_cad'
                  and o.get('role') in ('LIFT_TOP', 'BELT_INCLINED', 'BELT_SLIDER', 'LIFT_INTERIOR'))


def world_at_lift(world, mechanism, T_base_layout, h, excluded_part_ids=(), source_sha256=None, workspace_bounds=None, h_high=None):
    """The task world with the moving lift parts replaced by mechanism.boxes(h) (task 4.2.3); every other object
    unchanged and in order. h enters every moved object's lift_h_m (and so the scene fingerprint).

    Every moving part is re-placed at h and pruned again by the site layout's own workspace rule (wholly outside
    the bounds = beyond the boundary walls), so a part that a raised lift brings into the workspace is kept.

    ``h_high`` (a lift move, user 2026-12-12 "把横带升降加入抓放环节"): every moving part is the envelope it sweeps over
    [h, h_high] (mechanism.boxes(h, h_high): translations exact, the turning belt sampled and padded), recorded in
    lift_h_range_m; lift_h_m is h. The robot held at rest is checked against it once, which covers every height of the
    move (the 2026-10-19 reference checked 10 mm steps)."""
    moving = set(lift_part_ids(world))
    kept = [o for o in world if o['id'] not in moving]
    T = np.asarray(T_base_layout, float); moved = []; excluded = set(excluded_part_ids)
    lo = hi = None
    if workspace_bounds is not None:
        lo, hi = np.asarray(workspace_bounds, float)
    for box in (mechanism.boxes(float(h)) if h_high is None else mechanism.boxes(float(h), float(h_high))):
        if box['role'] == 'FIXED' or (box['role'] != 'LIFT_INTERIOR' and box['part_ids'][0] in excluded):
            continue
        P = T @ np.asarray(box['pose'], float)
        if lo is not None:
            half = abs(P[:3, :3]) @ (np.asarray(box['size'], float) / 2)
            if not (np.all(P[:3, 3] + half >= lo) and np.all(P[:3, 3] - half <= hi)):
                continue
        moved.append(dict(id='site_layout_' + box['id'], pose=P.tolist(), size=box['size'], category='site_layout_cad',
                          basis='CAD_DESIGN_GEOMETRY_NOT_FIELD_MEASUREMENT', source_sha256=source_sha256, part_id=box['id'],
                          name=box['name'], role=box['role'], part_ids=box['part_ids'], lift_h_m=float(h),
                          **({} if h_high is None else dict(lift_h_range_m=[float(h), float(h_high)]))))
    return kept + moved


def plan_a_policy(policy):
    """Plan A's cycle structure: the configured OBSERVATION_RELEASE_SEPARATE fields with the straight pull, the transfer
    along / onto the belt and the withdraw along the face normal as their own segments (task 4.2.4, 4.2.7):
    approach, contact, detach, transfer, withdraw, return_empty. Plan B keeps the configured structure."""
    from . import cycle_structure as cs
    if not policy or policy.get('mode') != cs.OBSERVATION_MODE:
        raise ValueError('RELEASE_STRATEGY_NEEDS_OBSERVATION_RELEASE_SEPARATE')
    keys = ('mode', 'transfer_j1', 'return_j1', 'basis', 'return_to', 'return_to_basis')
    configured = {k: policy.get(k) for k in keys if policy.get(k) is not None}
    configured.update(withdraw='LIN_OFF_RELEASED_CARTON', loaded_motion='SEPARATE_SEGMENTS')
    return cs.settings(dict(cycle_structure=configured))


def find_part(world, pattern):
    """The one site layout object whose body name matches ``pattern`` (receiver / turning belt)."""
    rows = [o for o in world if o.get('category') == 'site_layout_cad' and re.search(pattern, o.get('name') or '')]
    if len(rows) != 1:
        raise ValueError('RELEASE_STRATEGY_RECEIVER_PART_NOT_UNIQUE:' + json.dumps(dict(pattern=pattern, found=[o['id'] for o in rows])))
    return rows[0]


def mechanism_part_frame(mechanism, T_base_layout, pattern, h):
    """receiver_frame of the one STEP part whose body name matches ``pattern``, placed by mechanism.boxes(h) in base.

    Taken from the lift model, not from the task world: at the home height the belts lie below the site workspace's
    lower bound and the site layout prunes them (beyond the boundary wall); raised they are inside again."""
    rows = [p for p in mechanism.manifest['parts'] if re.search(pattern, p.get('body_name') or '')]
    if len(rows) != 1:
        raise ValueError('RELEASE_STRATEGY_RECEIVER_PART_NOT_UNIQUE:' + json.dumps(dict(pattern=pattern, found=[p['id'] for p in rows])))
    box = next((b for b in mechanism.boxes(float(h)) if b['id'] == rows[0]['id']), None)
    if box is None:
        raise ValueError('RELEASE_STRATEGY_RECEIVER_PART_EXCLUDED_BY_ROLE:' + rows[0]['id'])
    return receiver_frame(dict(id='site_layout_' + box['id'], pose=np.asarray(T_base_layout, float) @ np.asarray(box['pose'], float),
                               size=box['size']))


def receiver_volumes(policy, mechanism, T_base_layout, h):
    """Task 4.6: the transverse and turning belt rectangles from their belt surface up by receiver_vision.height_m,
    as (pose, size) boxes in base at the observation's lift height h."""
    rv = policy.get('receiver_vision')
    if rv is None:
        return []
    out = []
    for key in ('receiver_part_pattern', 'turning_part_pattern'):
        f = mechanism_part_frame(mechanism, T_base_layout, policy['transverse'][key], h)
        T = dict_pose(f); T[:3, 3] = T[:3, 3] + T[:3, 2] * rv['height_m'] / 2
        out.append(dict(id='receiver_volume_' + f['id'], pose=T, size=np.array([2 * f['half_x'], 2 * f['half_y'], rv['height_m']])))
    return out


def inside_volume(point, volume):
    T = np.asarray(volume['pose'], float); p = T[:3, :3].T @ (np.asarray(point, float) - T[:3, 3])
    return bool(np.all(np.abs(p) <= np.asarray(volume['size'], float) / 2 + 1e-12))


def touches_volume(obj, volume):
    """Conservative: the object's oriented box and the volume overlap (separating-axis test on the 15 axes)."""
    A = np.asarray(obj['pose'], float); B = np.asarray(volume['pose'], float)
    a = np.asarray(obj.get('size', obj.get('size_m')), float) / 2; b = np.asarray(volume['size'], float) / 2
    Ra, Rb = A[:3, :3], B[:3, :3]; t = B[:3, 3] - A[:3, 3]
    axes = [Ra[:, i] for i in range(3)] + [Rb[:, i] for i in range(3)]
    axes += [np.cross(Ra[:, i], Rb[:, j]) for i in range(3) for j in range(3)]
    for L in axes:
        n = np.linalg.norm(L)
        if n < 1e-12:
            continue
        L = L / n
        if abs(t @ L) > np.abs(Ra.T @ L) @ a + np.abs(Rb.T @ L) @ b + 1e-12:
            return False
    return True
