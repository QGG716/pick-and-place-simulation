"""Side step before the outward detach (user decision 2026-12-10, on the proposal "靠箱壁的左箱或右箱，若走直线会碰到箱壁，
可以考虑先沿着y轴横向移动再沿+x脱垛。以左箱为例，可以先向+Y运动再沿+X脱垛" and its implementation as proposed: "按这个做").

A carton on the wall side of its layer (no other measured carton between it and the nearer side wall) may, when every
straight outward profile failed, be moved first sideways away from that wall (the face's horizontal in-plane axis, a
left carton towards base +Y) by ``step_m`` - never more than the measured free gap to the next carton on that side
minus ``margin_m`` - and then pulled out along the face normal as the OUTWARD profile pulls. The two legs are planned
as native LINs and joined by a rounded corner, without stopping (loaded_merge.corner_path); the composed detach is
timed as one path (joint limits, the LIN Cartesian limits along the path) and audited in full under the detach rules,
and joins the transfer exactly as a straight detach does (DETACH_TRANSFER_ONE_SEGMENT). This module only computes the
side step (direction, amount, evidence); nothing here plans, checks or decides a path.

Lift before the side step (user 2026-12-13 "机械臂底座的位置只能有一个", on "顶3、中2、下3这8箱" with "目前所有的条件、门控和
layout都允许你修改"; implementer's construction): with ``lift_m`` (absent = no lift, unchanged) the carton is first raised
straight up by lift_m, then stepped sideways, then pulled out (three native LINs, two rounded corners, no stop). The
side-step rules then judge the lifted carton: an object counts as beside it only by the lifted height range, and an own
adjacent contact plane on the stepping side forbids the step only when its piece reaches above the lifted carton's bottom
less LIFT_PASS_MARGIN_M (a piece of the lower layer's top below the carton is passed over, not through). The top-layer
right carton of job 51dcb764 (frame dcbb19bc) at a base shift of 0.12-0.15 m: the straight pull drives J5 to its limit
near the J1 axis, and the transfer from the shortened pull sweeps it over the second layer's top; stepped 13 cm towards
the emptied middle slot it is pulled out as the middle carton is.
"""
import numpy as np

MODE = 'AWAY_FROM_SIDE_WALL_THEN_OUTWARD'
PROFILE = 'SIDE_OUTWARD'
DEFAULT_STEP_M = .03            # implementer's value (proposal accepted by the user 2026-12-10)
DEFAULT_MIN_STEP_M = .01        # below this the side step is not tried (implementer's value)
DEFAULT_MARGIN_M = .005         # kept free to the next carton on the stepping side (implementer's value)
STEP_LIMITS_M = (.005, .08)
STEP_LIMITS_WITH_LIFT_M = (.005, .20)   # a lifted carton may step across an emptied slot (2026-12-13)
LIFT_LIMITS_M = (.005, .05)
LIFT_PASS_MARGIN_M = .005               # a piece below the lifted bottom by at least this is passed over (implementer's value)
# An object counts as beside the carton when its depth (face normal) and height ranges overlap the carton's by at least
# this much: a support under the carton or a carton behind it does not limit the side step (implementer's value).
BESIDE_OVERLAP_M = .02
# Objects that may stand beside the carton on the stepping side and limit the step (every scene object with geometry
# but the target, its supports underneath - excluded by the overlap rule - and the workspace boundary). Offline replay
# 102f3c75 (2026-12-10): with measured cartons only the free gap read 13 cm, but an adjacent-contact piece of observed
# returns stood within 1 cm of the carton's side and the native detach refused the stepped carton
# (SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION).
NOT_OBSTACLES = ('workspace_boundary',)


def policy(site):
    """Validated ``detach_side_step`` -> dict or None (absent / DISABLED: unchanged)."""
    value = (site or {}).get('detach_side_step')
    if value is None or (isinstance(value, dict) and value.get('mode') == 'DISABLED'):
        return None
    issue = issues(value)
    if issue:
        raise ValueError('DETACH_SIDE_STEP_INVALID: ' + issue)
    out = dict(mode=MODE, step_m=float(value.get('step_m', DEFAULT_STEP_M)),
               min_step_m=float(value.get('min_step_m', DEFAULT_MIN_STEP_M)),
               margin_m=float(value.get('margin_m', DEFAULT_MARGIN_M)),
               walls_base_y_m=[float(x) for x in value['walls_base_y_m']], basis=str(value['basis']))
    if value.get('lift_m') is not None:
        out.update(lift_m=float(value['lift_m']), lift_basis=str(value['lift_basis']))
    return out


def issues(value):
    """'' when ``value`` is a valid detach_side_step, else the reason."""
    if not isinstance(value, dict) or value.get('mode') not in ('DISABLED', MODE):
        return 'mode 为 DISABLED 或 ' + MODE
    if value['mode'] == 'DISABLED':
        return ''
    keys = {'mode', 'step_m', 'min_step_m', 'margin_m', 'walls_base_y_m', 'walls_basis', 'basis', 'lift_m', 'lift_basis'}
    if set(value) - keys:
        return '多余的键：' + ','.join(sorted(set(value) - keys))
    if not str(value.get('basis', '')).strip():
        return '需要非空 basis'
    walls = value.get('walls_base_y_m')
    if (not isinstance(walls, (list, tuple)) or len(walls) != 2 or any(isinstance(x, bool) or not isinstance(x, (int, float)) for x in walls)
            or not walls[0] < walls[1] or not str(value.get('walls_basis', '')).strip()):
        return 'walls_base_y_m=[左壁内侧 y, 右壁内侧 y]（左 < 右）并需 walls_basis'
    numbers = {k: value.get(k, d) for k, d in (('step_m', DEFAULT_STEP_M), ('min_step_m', DEFAULT_MIN_STEP_M), ('margin_m', DEFAULT_MARGIN_M))}
    if any(isinstance(x, bool) or not isinstance(x, (int, float)) for x in numbers.values()):
        return 'step_m / min_step_m / margin_m 必须是数'
    lift = value.get('lift_m')
    if lift is not None and (isinstance(lift, bool) or not isinstance(lift, (int, float)) or not LIFT_LIMITS_M[0] <= lift <= LIFT_LIMITS_M[1]
                             or not str(value.get('lift_basis', '')).strip()):
        return f"lift_m 为 {LIFT_LIMITS_M[0]}..{LIFT_LIMITS_M[1]} m 并需 lift_basis"
    limits = STEP_LIMITS_M if lift is None else STEP_LIMITS_WITH_LIFT_M
    if not limits[0] <= numbers['min_step_m'] <= numbers['step_m'] <= limits[1] or not 0 <= numbers['margin_m'] <= .02:
        return f"{limits[0]} <= min_step_m <= step_m <= {limits[1]}，0 <= margin_m <= 0.02"
    return ''


def _corners(o):
    T = np.asarray(o['pose'], float)
    if 'convex_mesh' in o:
        return np.asarray(o['convex_mesh']['vertices'], float) @ T[:3, :3].T + T[:3, 3]
    size = np.asarray(o.get('size_m', o.get('size')), float); h = size / 2
    signs = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    return (T[:3, :3] @ (signs * h).T).T + T[:3, 3]


def _has_geometry(o):
    return 'pose' in o and ('convex_mesh' in o or 'size' in o or 'size_m' in o)


def axes(candidate):
    """(u, n, z): horizontal in-plane axis of the gripped face, horizontal face normal, world up."""
    z = np.array([0., 0., 1.])
    n = np.asarray(candidate['face']['normal'], float); n = n - (n @ z) * z
    if np.linalg.norm(n) < 1e-6:
        return None
    n /= np.linalg.norm(n)
    u = np.cross(z, n); u /= np.linalg.norm(u)
    return u, n, z


def side_step(world, box, candidate, setting):
    """dict(direction, step_m, ...) of the side step for ``box`` gripped on ``candidate``'s face, or
    dict(applies=False, reason) when it does not apply. ``world``: the target's planning world (measured
    cartons are its ``category == 'carton'`` objects)."""
    frame = axes(candidate)
    if frame is None:
        return dict(applies=False, reason='FACE_NOT_UPRIGHT')
    u, n, z = frame
    T = _corners(dict(pose=box['pose'], size_m=box['size_m']))
    centre_y = float(np.asarray(box['pose'], float)[1, 3])
    left, right = setting['walls_base_y_m']
    wall = 'LEFT' if abs(centre_y - left) <= abs(right - centre_y) else 'RIGHT'
    wall_y = left if wall == 'LEFT' else right
    away = u if (u[1] > 0) == (wall == 'LEFT') else -u          # left wall (base -Y): away = towards +Y
    lift = float(setting.get('lift_m') or 0.)
    lo_n, hi_n = (T @ n).min(), (T @ n).max(); lo_z, hi_z = (T @ z).min() + lift, (T @ z).max() + lift
    lo_a, hi_a = (T @ away).min(), (T @ away).max()
    # The target's own adjacent contact planes (a touching neighbour found at its side, adjacent_contact.py): the native
    # rule lets the carried carton pass such a plane by at most 0.4 mm, so a plane on the stepping side forbids the step
    # whatever the piece's size (offline replay 102f3c75: an 11 mm high piece at the bottom corner).
    own_planes, passed_over = [], []
    for o in world or ():
        plane = o.get('support_plane') or {}
        if o.get('category') == 'adjacent_contact' and o.get('supports_target_id') == box['id'] and plane.get('normal_world') is not None:
            normal = np.asarray(plane['normal_world'], float)
            if float(normal @ away) < -.5:                  # the plane's normal points into the carton from the stepping side
                if lift > 0 and _has_geometry(o) and float((_corners(o) @ z).max()) <= lo_z - LIFT_PASS_MARGIN_M:
                    passed_over.append(o['id'])             # below the lifted carton: passed over, not through
                else:
                    own_planes.append(o['id'])
    beside_away, beside_wall = [], []
    for o in world or ():
        if o.get('id') == box['id'] or o.get('category') in NOT_OBSTACLES or not _has_geometry(o):
            continue
        C = _corners(o)
        if min((C @ n).max(), hi_n) - max((C @ n).min(), lo_n) < BESIDE_OVERLAP_M:
            continue
        if min((C @ z).max(), hi_z) - max((C @ z).min(), lo_z) < BESIDE_OVERLAP_M:
            continue
        c_lo, c_hi = (C @ away).min(), (C @ away).max()
        if c_hi <= lo_a + 1e-9:
            # on the wall side of the target: a measured carton between it and the wall?
            between = (min(wall_y, centre_y) <= float(C[:, 1].mean()) <= max(wall_y, centre_y))
            if between and o.get('category') == 'carton':
                beside_wall.append(o['id'])
        elif c_lo > lo_a:
            # on the stepping side (an object reaching over both sides of the carton is not beside it)
            beside_away.append((max(0., float(c_lo - hi_a)), o['id']))
    record = dict(wall=wall, wall_base_y_m=wall_y, direction=away.tolist(), basis=setting['basis'])
    if lift > 0:
        record.update(lift_m=lift, lift_basis=setting.get('lift_basis'), lifted_bottom_z_m=float(lo_z),
                      own_planes_passed_over=sorted(passed_over), lift_pass_margin_m=LIFT_PASS_MARGIN_M)
    if beside_wall:
        return dict(record, applies=False, reason='NOT_THE_WALL_SIDE_CARTON', cartons_towards_the_wall=sorted(beside_wall))
    if own_planes:
        return dict(record, applies=False, reason='OWN_ADJACENT_CONTACT_PLANE_ON_THE_STEPPING_SIDE', step_m=0., free_gap_m=0.,
                    adjacent_contact=sorted(own_planes))
    gap, neighbour = min(beside_away) if beside_away else (np.inf, None)
    step = min(setting['step_m'], gap - setting['margin_m'])
    record.update(free_gap_m=None if not np.isfinite(gap) else float(gap), nearest_object=neighbour, configured_step_m=setting['step_m'],
                  margin_m=setting['margin_m'])
    if step < setting['min_step_m'] - 1e-12:
        return dict(record, applies=False, reason='FREE_GAP_TOO_SMALL', step_m=float(max(step, 0.)))
    return dict(record, applies=True, step_m=float(step), profile=PROFILE)
