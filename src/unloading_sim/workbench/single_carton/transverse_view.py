"""The task 2026-12-07 release strategy in the 3D view (user request 2026-12-08 "把先有工作，做到三维查看器里给我看").

A plan A result (TRANSVERSE_SYNC_KEEP_GRASP) is shown in the world it was planned in: the STEP static layer with the
lift parts at that plan's H_sync (``transverse_sync.world_at_lift``, the same call and workspace rule as planning),
the transverse belt that receives the carton highlighted, and the released carton at the plan's own landing pose
(``release_record.landing_pose``: the release pose dropped straight down onto the belt). A plan B result and any
plan without a release strategy keep the home lift.

Display only: nothing here enters a scene, a plan, a check, a device or a valve. A plan A result stays
not executable (no lift command exists); the view says so."""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np

PLAN_A = 'TRANSVERSE_SYNC_KEEP_GRASP'
PLAN_B = 'LONGITUDINAL_TOOL_DOWN_AT_HOME_LIFT'


def strategy(plan):
    """The plan's ``release_strategy`` record, or None."""
    rs = (plan or {}).get('release_strategy') if isinstance(plan, dict) else None
    return rs if isinstance(rs, dict) else None


def plan_a(plan):
    """``plan_a_plan`` of a plan A result (h_m, belt_top_z_m, release record, ...), else None."""
    rs = strategy(plan)
    if rs is None or rs.get('plan') != PLAN_A: return None
    a = rs.get('plan_a_plan')
    return a if isinstance(a, dict) and 'h_m' in a else None


def landing_pose(plan):
    """4x4 landing pose of the released carton of a plan A result (on the transverse belt), else None."""
    a = plan_a(plan)
    pose = ((a or {}).get('release') or {}).get('landing_pose')
    return None if pose is None else np.asarray(pose, float).reshape(4, 4)


def receiver_id(plan):
    a = plan_a(plan)
    if a is None: return None
    return (a.get('release') or {}).get('support_id') or ((strategy(plan) or {}).get('plan_a') or {}).get('receiver_id')


def layout_args(manager):
    """Keyword arguments of ``load_display_layout`` for the manager's current plan (empty = home lift)."""
    explicit = getattr(manager, 'display_layout', None)      # a plan A failure state: its own lift height
    if explicit is not None: return dict(explicit)
    plan = getattr(manager, 'plan', None)
    a = plan_a(plan)
    if a is None: return {}
    rid = receiver_id(plan)
    return dict(lift_h_m=float(a['h_m']), receiver_ids=(rid,) if rid else ())


def layout_at_lift(config, kept_world, full_world, h):
    """(kept, full, top plate above ground in mm or None): the STEP layer with the lift parts at ``h``, kept by the
    same workspace rule as planning (``transverse_plan._plan_a``) and unpruned for the see-through layer."""
    from . import transverse_sync as ts
    from .transverse_plan import mechanism
    mech, T, top0, rec = mechanism(SimpleNamespace(site=config))
    bounds = (config.get('site') or {}).get('workspace_bounds_m') if isinstance(config.get('site'), dict) else None
    kept = ts.world_at_lift(kept_world, mech, T, h, rec['excluded_part_ids'], rec['source_sha256'], bounds)
    full = ts.world_at_lift(full_world, mech, T, h, rec['excluded_part_ids'], rec['source_sha256'], None)
    above = None
    try:
        policy = ts.settings(config)
        if policy is not None:
            above = (top0 - policy['transverse']['lift_range']['ground_cad_y_m'] + float(h)) * 1000
    except (ValueError, KeyError, TypeError):
        above = None
    return kept, full, above


def strategy_lines(plan):
    """Overlay lines naming the release strategy of the plan (empty without one)."""
    rs = strategy(plan)
    if rs is None or not rs.get('plan'): return []
    a = plan_a(plan)
    if a is None:
        if rs.get('plan') == PLAN_B:
            return ['◎ 方案 B：纵带、升降在 home（现规则，与 support_front_pull 变体相同的搜索）']
        return [f"◎ 释放策略 {rs.get('plan')}"]
    r = a.get('release') or {}; fit = r.get('fit') or {}
    kind = {'EXTRA_PULL_THEN_SHIFT': '续拉后横移', 'EXTRA_PULL': '续拉', 'SHIFT_ALONG_BELT': '沿带横移', 'AT_PULL_END': '直拉末端已在带内'}.get(fit.get('kind'), fit.get('kind'))
    drop = r.get('drop_envelope_m'); measured = r.get('drop_measured_m')
    free = str(r.get('rule', '')).startswith('PLAN_A_FREE_RELEASE')
    head = ('◎ 方案 A：放到横带（12-10 自由放置：升降夹到行程内再往下试，保持抓取姿态搬到任一段横带上方 5 cm）'
            if free else '◎ 方案 A：放到横带、升降同步、保持抓取姿态')
    lines = [head + ' · 离线规划，执行层拒绝（升降接口未接，不可执行）',
             f"◎ 升降 h = {1000 * float(a['h_m']):.0f} mm · 横带面 z = {float(a.get('belt_top_z_m', np.nan)):.3f} m"
             + (f" · 释放：{kind}" if kind else '')
             + (f"（续拉 {1000 * fit['extra_pull_m']:.0f} mm" if fit.get('extra_pull_m') else '')
             + (f"、横移 {1000 * fit['shift_y_m']:+.0f} mm）" if fit.get('shift_y_m') else ('）' if fit.get('extra_pull_m') else ''))]
    if drop is not None:
        lines.append(f"◎ 落差：包络 {1000 * drop:.1f} mm" + (f" / 实测箱 {1000 * measured:.1f} mm" if measured is not None else '')
                     + f" · 姿态变化 {float(r.get('attitude_change_rad', 0.)):.1e} rad · 落在 {str(r.get('support_id', '')).replace('site_layout_layout_', '')}")
    return lines


def receiver_fit_sketch(config, box, h):
    """A plan A receiver-fit failure (FOOTPRINT_WIDER_THAN_USABLE_BELT) as a sketch at lift ``h``: the belt rectangle
    shrunk by the edge reserve (planning's ``containment`` rule) and the target carton in plan A's attitude (the
    straight pull keeps the grasp attitude, i.e. the rest attitude) moved over the belt centre, its bottom the sync
    drop above the belt surface. The attitude, the size and both extents are planning's; the position is a sketch.

    Returns dict(pose, size, usable 4x3, belt 4x3, extent_m, usable_m, top_z, receiver_id)."""
    from . import transverse_sync as ts
    from .transverse_plan import mechanism
    policy = ts.settings(config)
    mech, T, _, _ = mechanism(SimpleNamespace(site=config))
    frame = ts.mechanism_part_frame(mech, T, policy['transverse']['receiver_part_pattern'], float(h))
    reserve = policy['transverse']['edge_reserve_m']
    P = np.asarray(box['pose'], float); size = np.asarray(box['size_m'], float)
    fit = ts.containment(ts.corners(P, size), frame, reserve)
    rel = ts.corners(P, size) - frame['center']; u = rel @ frame['ax']; v = rel @ frame['ay']
    Q = P.copy(); Q[:3, 3] -= frame['ax'] * (u.max() + u.min()) / 2 + frame['ay'] * (v.max() + v.min()) / 2
    Q[2, 3] += frame['top_z'] + policy['transverse']['sync_drop_m'] - ts.corners(Q, size)[:, 2].min()

    def rect(hx, hy):
        c = frame['center'].copy(); c[2] = frame['top_z'] + .002
        return np.array([c + sx * hx * frame['ax'] + sy * hy * frame['ay'] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    return dict(pose=Q, size=size, usable=rect(frame['half_x'] - reserve, frame['half_y'] - reserve),
                belt=rect(frame['half_x'], frame['half_y']), extent_m=fit['extent_m'], usable_m=fit['usable_m'],
                top_z=frame['top_z'], receiver_id=frame['id'], reserve_m=reserve)
