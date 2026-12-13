"""Release with the tool facing down at the unchanged release position
(user decision 2026-11-26: "释放的姿态要改为吸具朝向-Z，释放位置保持不变";
after the release "释放时相机已经面向箱堆，可以做下一箱的轨迹规划，所以机械臂
直接从释放点规划到下一箱的接近点").

``release_pose={mode: TOOL_DOWN_SAME_POSITION, basis}`` with the original
four-segment cycle (no ``cycle_structure``): the loaded return ends at
q_release instead of q_start, where

* the TCP position is the TCP position at the frozen q_start (the release
  position used so far) - same X and Y; when the tool cannot face down there
  (field 9ec45e42: 0.58 m from the base axis at 0.484 m height is out of
  reach with the tool down) the height is lowered, coarse 2 cm then 1 cm
  steps, to the highest height with an IK solution, never below the
  workspace floor (user decision 2026-11-26 "水平位置不变，自动降高度"), and
* the tool axis (TCP +Z, the suction direction) is world -Z, reached from the
  q_start orientation by the smallest rotation (no other turn about Z);

the carton is released there and the round ends there; the next round
observes and plans from that pose (its frozen q_start). When q_start already
has the tool facing down within ``ALREADY_DOWN_DEG`` the release is at q_start,
as before. q_release is a native IK solution checked by FK; its loaded end
state and the loaded return keep every check (see loaded_return_collision for
the record-only option).

``position_region={x_m: [lo, hi], y_m: [lo, hi], step_m, basis}`` (user
decision 2026-12-02 "释放位置可以不固定，在当前区域内就行"), only with
cycle_structure OBSERVATION_RELEASE_SEPARATE: the release point is any grid
point of that base_link rectangle at the configured height, the configured
``position_xy_m`` first, then the others by distance from it
(``region_points``); the planner takes, per candidate, the first point whose
loaded endpoint, direct transfer line and empty return line pass. The tool
orientation rule, the height rule and every check are unchanged per point.
"""
import numpy as np

MODE = 'TOOL_DOWN_SAME_POSITION'
ALREADY_DOWN_DEG = 1.0
FK_POSITION_TOLERANCE_M = 1e-3
FK_AXIS_TOLERANCE_DEG = 0.5


def policy(c):
    value = (c or {}).get('release_pose')
    if value is None or (isinstance(value, dict) and value.get('mode') == 'DISABLED'):
        return None
    if (not isinstance(value, dict) or value.get('mode') != MODE
            or set(value) - {'mode', 'basis', 'position_xy_m', 'start_height_m', 'position_basis', 'j1', 'j1_basis', 'position_region',
                             'edge_alignment', 'transverse_belts'}
            or not isinstance(value.get('basis'), str) or not value['basis'].strip()):
        raise ValueError('RELEASE_POSE_POLICY_INVALID')
    # Fixed release point (user 2026-11-26: the release position does not
    # follow the start pose; field ef4773e6 started elsewhere and its derived
    # point was out of reach at every height).
    if ('position_xy_m' in value) != ('start_height_m' in value):
        raise ValueError('RELEASE_POSE_POSITION_NEEDS_XY_AND_START_HEIGHT')
    if 'position_xy_m' in value:
        xy, z = value['position_xy_m'], value['start_height_m']
        if (not isinstance(xy, (list, tuple)) or len(xy) != 2 or not all(isinstance(x, (int, float)) and np.isfinite(x) for x in xy)
                or not isinstance(z, (int, float)) or not np.isfinite(z) or not str(value.get('position_basis', '')).strip()):
            raise ValueError('RELEASE_POSE_POSITION_INVALID')
    if value.get('j1', J1_FROM_POINT) not in (J1_FROM_POINT, J1_SAME_AS_START) or (
            value.get('j1') == J1_SAME_AS_START and not str(value.get('j1_basis', '')).strip()):
        raise ValueError('RELEASE_POSE_J1_INVALID: j1 FROM_RELEASE_POINT|SAME_AS_START (basis required)')
    cycle = (c or {}).get('cycle_structure')
    separated = isinstance(cycle, dict) and cycle.get('mode') == OBSERVATION_CYCLE_MODE
    if cycle is not None and not separated:
        raise ValueError('RELEASE_POSE_REQUIRES_THE_FOUR_SEGMENT_CYCLE_OR_OBSERVATION_RELEASE_SEPARATE')
    if separated and ('position_xy_m' not in value or value.get('j1') == J1_SAME_AS_START):
        raise ValueError('RELEASE_POSE_OBSERVATION_RELEASE_SEPARATE_NEEDS_A_FIXED_POINT_AND_J1_FROM_THE_POINT')
    if 'position_region' in value:
        if not separated:
            raise ValueError('RELEASE_POSE_REGION_REQUIRES_OBSERVATION_RELEASE_SEPARATE')
        region_points(value)
    if value.get('edge_alignment') is not None:
        if not separated:
            raise ValueError('RELEASE_POSE_EDGE_ALIGNMENT_REQUIRES_OBSERVATION_RELEASE_SEPARATE')
        edge_alignment(value)
    if value.get('transverse_belts') is not None:
        if not separated:
            raise ValueError('RELEASE_POSE_TRANSVERSE_BELTS_REQUIRE_OBSERVATION_RELEASE_SEPARATE')
        belt_points(value)
    return dict(value)


# User decision 2026-12-09 ("释放时要求箱子的边要平行于x轴或y轴，这样才能被纵带很好的运走"):
# ``edge_alignment={mode: CARTON_EDGES_PARALLEL_TO_BASE_XY, basis}`` (absent = unchanged). The tool
# still faces -Z at the same release point; the release pose is turned about the vertical through
# the TCP by the smallest angle (|turn| <= 45 deg) that puts the carried carton's two horizontal
# edges parallel to base X and Y, then by that angle +90, -90 and 180 deg when the smaller one
# has no IK solution. The carton orientation is the measured one carried rigidly from the contact
# (its measurement error stays). FK evidence: the edge angle from the nearest base axis at the
# solved q_release within EDGE_TOLERANCE_DEG (implementer's value, the tool-axis FK tolerance).
EDGE_MODE = 'CARTON_EDGES_PARALLEL_TO_BASE_XY'
EDGE_TOLERANCE_DEG = 0.5


def edge_alignment(value):
    """The validated ``edge_alignment`` of a release_pose policy, or None (absent)."""
    e = (value or {}).get('edge_alignment')
    if e is None:
        return None
    if not isinstance(e, dict) or e.get('mode') != EDGE_MODE or set(e) - {'mode', 'basis'} or not str(e.get('basis', '')).strip():
        raise ValueError('RELEASE_POSE_EDGE_ALIGNMENT_INVALID: {mode: ' + EDGE_MODE + ', basis}')
    return dict(mode=EDGE_MODE, basis=str(e['basis']), tolerance_deg=EDGE_TOLERANCE_DEG)


def _vertical_axis(R):
    """Index of the carton axis closest to base Z and the two horizontal ones."""
    k = int(np.argmax(np.abs(np.asarray(R, float)[2, :])))
    return k, [i for i in range(3) if i != k]


def edge_angle(R_carton):
    """(signed angle rad of the carton's horizontal edges from the nearest base X/Y axis, in [-45, 45) deg,
    tilt deg of its near-vertical axis from base Z)."""
    R = np.asarray(R_carton, float)
    k, (i, _) = _vertical_axis(R)
    a = R[:, i]
    psi = float(np.arctan2(a[1], a[0]))
    off = (psi + np.pi / 4) % (np.pi / 2) - np.pi / 4
    tilt = float(np.degrees(np.arccos(np.clip(abs(R[2, k]), -1, 1))))
    return off, tilt


def edge_turns(R_tcp_goal, R_carton_in_tcp):
    """Turns (rad) about base Z for the goal TCP rotation that align the carton's edges, smallest first."""
    off, _ = edge_angle(np.asarray(R_tcp_goal, float) @ np.asarray(R_carton_in_tcp, float))
    base = -off
    return sorted([wrap(base), wrap(base + np.pi / 2), wrap(base - np.pi / 2), wrap(base + np.pi)], key=lambda t: (round(abs(t), 9), t))


def turned(G, angle):
    """The TCP pose G turned by ``angle`` about the vertical through its own position."""
    c, s = np.cos(angle), np.sin(angle)
    out = np.array(G, float).copy()
    out[:3, :3] = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]) @ out[:3, :3]
    return out


def edge_check(T_tcp, R_carton_in_tcp):
    """FK evidence of the carton edge alignment at a solved release."""
    off, tilt = edge_angle(np.asarray(T_tcp, float)[:3, :3] @ np.asarray(R_carton_in_tcp, float))
    deg = float(np.degrees(off))
    return dict(edge_from_base_xy_deg=deg, carton_vertical_axis_tilt_deg=tilt, tolerance_deg=EDGE_TOLERANCE_DEG,
                valid=abs(deg) <= EDGE_TOLERANCE_DEG)


OBSERVATION_CYCLE_MODE = 'OBSERVATION_RELEASE_SEPARATE'
REGION_STEP_M = (.005, .10)
REGION_MAX_POINTS = 121


def region_points(value):
    """Release points (x, y) of ``position_region``: the configured point first,
    then every grid point of the rectangle by increasing distance from it
    (ties: x, then y). Without a region: the configured point only."""
    nominal = tuple(float(v) for v in value['position_xy_m'])
    region = value.get('position_region')
    if region is None:
        return [nominal]
    if (not isinstance(region, dict) or set(region) - {'x_m', 'y_m', 'step_m', 'basis'}
            or not str(region.get('basis', '')).strip()):
        raise ValueError('RELEASE_POSE_REGION_INVALID: {x_m: [lo, hi], y_m: [lo, hi], step_m, basis}')
    bounds = []
    for key in ('x_m', 'y_m'):
        b = region.get(key)
        if (not isinstance(b, (list, tuple)) or len(b) != 2 or not all(type(v) in (int, float) and np.isfinite(v) for v in b)
                or b[0] > b[1]):
            raise ValueError(f'RELEASE_POSE_REGION_{key.upper()}: [lo, hi] with lo <= hi')
        bounds.append((float(b[0]), float(b[1])))
    step = region.get('step_m')
    if type(step) not in (int, float) or not REGION_STEP_M[0] <= step <= REGION_STEP_M[1]:
        raise ValueError(f'RELEASE_POSE_REGION_STEP: {REGION_STEP_M[0]} .. {REGION_STEP_M[1]} m')
    if not all(lo - 1e-9 <= v <= hi + 1e-9 for v, (lo, hi) in zip(nominal, bounds)):
        raise ValueError('RELEASE_POSE_REGION_MUST_CONTAIN_POSITION_XY')
    axes = [np.round(np.arange(lo, hi + 1e-9, float(step)), 6) for lo, hi in bounds]
    points = {(float(x), float(y)) for x in axes[0] for y in axes[1]} - {nominal}
    if len(points) + 1 > REGION_MAX_POINTS:
        raise ValueError(f'RELEASE_POSE_REGION_TOO_MANY_POINTS: at most {REGION_MAX_POINTS}')
    ordered = sorted(points, key=lambda p: (round(np.hypot(p[0]-nominal[0], p[1]-nominal[1]), 9), p[0], p[1]))
    return [nominal] + ordered


# ``transverse_belts={mode: AFTER_THE_LONGITUDINAL_REGION, belts: [{id, x_m: [lo, hi], y_m: [lo, hi], top_z_m,
# geometry_basis}], step_m, reserve_m, basis}`` (user 2026-12-11 on round 4 of job 51dcb764, "二是0号和1号可以放横带，两条短
# 的，平行于y轴的传送带，都是横带"; absent = unchanged). After every point of the configured region (the longitudinal belt)
# the release may also be over one of the listed belts: grid points of each belt rectangle shrunk by reserve_m, the belt
# centre first, then by distance from it, belt after belt in the listed order. The release rule is the region's (tool -Z,
# start_height_m with the same lowering, edge alignment, every check unchanged); a belt point is used only with a release
# orientation that puts the carried carton's horizontal footprint (its measured box; the collision envelope's uncertainty
# pads stay a collision volume) inside the belt rectangle shrunk by reserve_m (with edge
# alignment the next turn is tried when the smaller one does not fit). The released carton still lands on the highest
# scene surface below it; top_z_m (the belt surface at the site lift height) is recorded, not modelled.
BELTS_MODE = 'AFTER_THE_LONGITUDINAL_REGION'
BELT_MAX_POINTS = 400


def belts(value):
    """The validated ``transverse_belts`` of a release_pose policy, or None (absent)."""
    t = (value or {}).get('transverse_belts')
    if t is None:
        return None
    if (not isinstance(t, dict) or t.get('mode') != BELTS_MODE or set(t) - {'mode', 'belts', 'step_m', 'reserve_m', 'basis', 'tool_orientation'}
            or not str(t.get('basis', '')).strip() or not isinstance(t.get('belts'), list) or not t['belts']):
        raise ValueError('RELEASE_POSE_TRANSVERSE_BELTS_INVALID: {mode: ' + BELTS_MODE + ', belts, step_m, reserve_m, basis}')
    step, reserve = t.get('step_m'), t.get('reserve_m')
    if type(step) not in (int, float) or not REGION_STEP_M[0] <= step <= REGION_STEP_M[1]:
        raise ValueError(f'RELEASE_POSE_TRANSVERSE_BELTS_STEP: {REGION_STEP_M[0]} .. {REGION_STEP_M[1]} m')
    if type(reserve) not in (int, float) or not 0. <= reserve <= .05:
        raise ValueError('RELEASE_POSE_TRANSVERSE_BELTS_RESERVE: 0 .. 0.05 m')
    out = []
    for b in t['belts']:
        if (not isinstance(b, dict) or set(b) != {'id', 'x_m', 'y_m', 'top_z_m', 'geometry_basis'} or not str(b['id']).strip()
                or not str(b['geometry_basis']).strip() or type(b['top_z_m']) not in (int, float) or not np.isfinite(b['top_z_m'])):
            raise ValueError('RELEASE_POSE_TRANSVERSE_BELT_INVALID: {id, x_m, y_m, top_z_m, geometry_basis}')
        for key in ('x_m', 'y_m'):
            r = b[key]
            if (not isinstance(r, (list, tuple)) or len(r) != 2 or not all(type(v) in (int, float) and np.isfinite(v) for v in r)
                    or r[1] - r[0] <= 2 * reserve):
                raise ValueError(f'RELEASE_POSE_TRANSVERSE_BELT_{key.upper()}: [lo, hi] wider than twice the reserve')
        out.append(dict(id=str(b['id']), x_m=[float(v) for v in b['x_m']], y_m=[float(v) for v in b['y_m']],
                        top_z_m=float(b['top_z_m']), geometry_basis=str(b['geometry_basis'])))
    if len({b['id'] for b in out}) != len(out):
        raise ValueError('RELEASE_POSE_TRANSVERSE_BELT_IDS_NOT_UNIQUE')
    result = dict(mode=BELTS_MODE, belts=out, step_m=float(step), reserve_m=float(reserve), basis=str(t['basis']))
    o = t.get('tool_orientation')
    if o is not None:
        bottom = o.get('carton_bottom_z_m') if isinstance(o, dict) else None
        if (not isinstance(o, dict) or o.get('mode') != TOOL_YZ_MODE or not {'mode', 'basis'} <= set(o)
                or set(o) - {'mode', 'basis', 'carton_bottom_z_m'} or not str(o['basis']).strip()
                or (bottom is not None and (type(bottom) not in (int, float) or not -0.5 <= bottom <= 0.5))):
            raise ValueError('RELEASE_POSE_TRANSVERSE_BELTS_TOOL_ORIENTATION_INVALID: {mode: ' + TOOL_YZ_MODE
                             + ', basis, carton_bottom_z_m (optional, -0.5 .. 0.5 m)}')
        result['tool_orientation'] = dict(mode=TOOL_YZ_MODE, basis=str(o['basis']), tool_axis_base=list(TOOL_YZ_AXIS),
                                          tolerance_deg=FK_AXIS_TOLERANCE_DEG,
                                          carton_bottom_z_m=None if bottom is None else float(bottom))
    return result


def belt_tool_yz(value):
    """The validated transverse_belts.tool_orientation (TOOL_FACE_PARALLEL_TO_BASE_YZ), or None (absent: tool -Z)."""
    t = belts(value)
    return None if t is None else t.get('tool_orientation')


# transverse_belts.tool_orientation={mode: TOOL_FACE_PARALLEL_TO_BASE_YZ, basis} (user 2026-12-13 "二是第二层的1号箱的正吸
# 失败，改为脱垛后以吸具平行于yz平面的姿态释放到横带上，能否成功"; absent = tool -Z as the region). On a belt point only: the
# tool axis (TCP +Z, the suction direction) is base -X, the plate parallel to the base YZ plane, reached from the contact
# orientation by the smallest rotation (no turn about Z), then rolled about base X by the smallest angle that puts the
# carried carton's near-vertical axis into the base XZ plane (it stands as gripped, no edge turn); the belt point is the
# carried carton's footprint centre (its measured box centre); its bottom is at the height the tool-down rule gives the same
# carton (TCP at start_height_m lowered by the same drop, carton hanging below the tool), or at carton_bottom_z_m when given
# (offline analysis option). Implementer's reading; the footprint, IK, FK and every later check unchanged.
TOOL_YZ_MODE = 'TOOL_FACE_PARALLEL_TO_BASE_YZ'
TOOL_YZ_AXIS = (-1., 0., 0.)
_SIGNS = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)


def tool_yz_goal(point, T_contact, T_carton_in_tcp, size, tool_down_tcp_z, bottom_z=None):
    """(goal TCP pose, evidence) of a belt point with the tool parallel to the base YZ plane (see TOOL_YZ_MODE); the carton
    bottom at the tool-down rule's height, or at ``bottom_z`` when given."""
    C = np.asarray(T_contact, float); Tr = np.asarray(T_carton_in_tcp, float)
    R1 = _rotation(C[:3, 2], TOOL_YZ_AXIS) @ C[:3, :3]
    Rc = R1 @ Tr[:3, :3]; k = int(np.argmax(np.abs(Rc[2, :]))); a = Rc[:, k]
    phi = float(np.arctan2(a[1], a[2]) if a[2] >= 0 else np.arctan2(-a[1], -a[2]))
    c, s = np.cos(phi), np.sin(phi)
    R = np.array([[1., 0., 0.], [0., c, -s], [0., s, c]]) @ R1
    corners = (Tr[:3, :3] @ (_SIGNS * np.asarray(size, float) / 2).T).T + Tr[:3, 3]      # carton corners in the TCP frame
    depth = float(corners[:, 2].max())                  # below the TCP with the tool down (TCP +Z = world -Z)
    bottom = float(tool_down_tcp_z) - depth if bottom_z is None else float(bottom_z)
    world = (R @ corners.T).T; centre = R @ Tr[:3, 3]
    G = np.eye(4); G[:3, :3] = R
    G[:3, 3] = [float(point[0]) - centre[0], float(point[1]) - centre[1], bottom - float(world[:, 2].min())]
    tilt = float(np.degrees(np.arccos(np.clip(abs((R @ Tr[:3, :3])[2, k]), -1, 1))))
    return G, dict(mode=TOOL_YZ_MODE, contact_tool_axis_from_minus_x_deg=float(np.degrees(np.arccos(np.clip(
                       np.asarray(C[:3, 2]) @ TOOL_YZ_AXIS, -1, 1)))), roll_about_base_x_deg=float(np.degrees(phi)),
                   carton_vertical_axis_tilt_deg=tilt, carton_bottom_z_m=bottom, tool_down_tcp_z_m=float(tool_down_tcp_z),
                   carton_depth_below_tool_down_m=depth, footprint_centre_xy_m=[float(point[0]), float(point[1])],
                   tcp_m=G[:3, 3].tolist(), rule=('CARTON_FOOTPRINT_CENTRE_AT_THE_BELT_POINT_BOTTOM_AT_THE_TOOL_DOWN_HEIGHT'
                                                  if bottom_z is None else 'CARTON_FOOTPRINT_CENTRE_AT_THE_BELT_POINT_BOTTOM_AT_THE_CONFIGURED_Z'))


def check_tool_yz(G, T_tcp, R_carton_in_tcp):
    """FK evidence of a solved release with the tool parallel to the base YZ plane."""
    G = np.asarray(G, float); T = np.asarray(T_tcp, float)
    position = float(np.linalg.norm(G[:3, 3] - T[:3, 3]))
    axis = float(np.degrees(np.arccos(np.clip(T[:3, 2] @ np.asarray(TOOL_YZ_AXIS), -1, 1))))
    turn = float(np.degrees(np.arccos(np.clip((np.trace(G[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1))))
    off, tilt = edge_angle(T[:3, :3] @ np.asarray(R_carton_in_tcp, float))
    return dict(position_error_m=position, tool_axis_from_minus_x_deg=axis, orientation_error_deg=turn,
                carton_edge_from_base_xy_deg=float(np.degrees(off)), carton_vertical_axis_tilt_deg=tilt,
                valid=position <= FK_POSITION_TOLERANCE_M and axis <= FK_AXIS_TOLERANCE_DEG and turn <= FK_AXIS_TOLERANCE_DEG,
                tolerance=dict(position_m=FK_POSITION_TOLERANCE_M, axis_deg=FK_AXIS_TOLERANCE_DEG))


def belt_points(value):
    """[(x, y, belt id)] of ``transverse_belts`` (see belts), [] when absent."""
    t = belts(value)
    if t is None:
        return []
    out = []
    for b in t['belts']:
        (x0, x1), (y0, y1), r = b['x_m'], b['y_m'], t['reserve_m']
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        hx, hy = (x1 - x0) / 2 - r, (y1 - y0) / 2 - r
        nx, ny = int(np.floor(hx / t['step_m'] + 1e-9)), int(np.floor(hy / t['step_m'] + 1e-9))
        grid = [(round(cx + i * t['step_m'], 6), round(cy + j * t['step_m'], 6)) for i in range(-nx, nx + 1) for j in range(-ny, ny + 1)]
        grid.sort(key=lambda p: (round(np.hypot(p[0] - cx, p[1] - cy), 9), p[0], p[1]))
        out += [(x, y, b['id']) for x, y in grid]
    if len(out) > BELT_MAX_POINTS:
        raise ValueError(f'RELEASE_POSE_TRANSVERSE_BELTS_TOO_MANY_POINTS: at most {BELT_MAX_POINTS}')
    return out


def release_points(value):
    """(points, receivers): the region points (region_points) then the belt points not among them; receivers maps a belt
    point (rounded to 6 decimals) to its belt."""
    points = list(region_points(value)); seen = {(round(p[0], 6), round(p[1], 6)) for p in points}
    t = belts(value); by_id = {} if t is None else {b['id']: b for b in t['belts']}
    receivers = {}
    for x, y, bid in belt_points(value):
        key = (round(x, 6), round(y, 6))
        if key in seen:
            continue
        seen.add(key); points.append((x, y)); receivers[key] = dict(by_id[bid], reserve_m=t['reserve_m'])
    return points, receivers


def footprint_on_belt(T_tcp, T_carton_in_tcp, size, belt):
    """The carried carton's horizontal footprint (its 8 corners projected) against the belt rectangle shrunk by the
    belt's reserve: dict(inside, shortfall_m per side, footprint bounds)."""
    P = np.asarray(T_tcp, float) @ np.asarray(T_carton_in_tcp, float); half = np.asarray(size, float) / 2
    signs = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    c = (P[:3, :3] @ (signs * half).T).T + P[:3, 3]
    r = belt['reserve_m']; (x0, x1), (y0, y1) = belt['x_m'], belt['y_m']
    short = dict(x_minus=max(0., x0 + r - float(c[:, 0].min())), x_plus=max(0., float(c[:, 0].max()) - (x1 - r)),
                 y_minus=max(0., y0 + r - float(c[:, 1].min())), y_plus=max(0., float(c[:, 1].max()) - (y1 - r)))
    return dict(belt=belt['id'], inside=all(v <= 1e-9 for v in short.values()), shortfall_m=short,
                footprint_x_m=[float(c[:, 0].min()), float(c[:, 0].max())], footprint_y_m=[float(c[:, 1].min()), float(c[:, 1].max())],
                carton_bottom_z_m=float(c[:, 2].min()), belt_top_z_m=belt['top_z_m'],
                drop_to_belt_m=float(c[:, 2].min()) - belt['top_z_m'])


# j1 (user decision 2026-12-01 "释放时 J1 与起点相同"; field job d7b30228 /
# 5a55cb6e: released at J1 71.8 deg the link_1 camera saw the stack cut at the
# image's left edge, observed at J1 90.3 deg it saw it whole): SAME_AS_START
# turns the whole release pose (the point and the tool orientation, hence the
# carried carton) about the base Z axis - the J1 axis - so that its J1 equals
# the frozen q_start J1. Every IK solution of the turned pose is the solution
# of the configured pose with J1 shifted by the same angle (J2-J6 unchanged),
# so the released carton, the height and the branch options keep their
# meaning; the camera on link_1 sees from the release what it saw from q_start.
J1_FROM_POINT = 'FROM_RELEASE_POINT'
J1_SAME_AS_START = 'SAME_AS_START'


def turn_about_base_z(world_from_base, angle):
    """4x4 rotation of ``angle`` about the base Z axis, in world coordinates."""
    W = np.asarray(world_from_base, float); c, s = np.cos(angle), np.sin(angle)
    Rz = np.eye(4); Rz[:2, :2] = [[c, -s], [s, c]]
    return W @ Rz @ np.linalg.inv(W)


def wrap(angle):
    return float(np.arctan2(np.sin(angle), np.cos(angle)))


def _rotation(a, b):
    """Smallest rotation taking unit vector a to unit vector b."""
    a = np.asarray(a, float)/np.linalg.norm(a); b = np.asarray(b, float)/np.linalg.norm(b)
    v = np.cross(a, b); c = float(a@b); s = float(np.linalg.norm(v))
    if s < 1e-12:
        if c > 0:
            return np.eye(3)
        # Opposite: half turn about any axis normal to a.
        axis = np.cross(a, [1., 0, 0]) if abs(a[0]) < .9 else np.cross(a, [0, 1., 0])
        axis /= np.linalg.norm(axis)
        return 2*np.outer(axis, axis)-np.eye(3)
    k = v/s; K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    angle = np.arctan2(s, c)
    return np.eye(3)+np.sin(angle)*K+(1-np.cos(angle))*K@K


COARSE_STEP_M = .02
FINE_STEP_M = .01


def oriented_goal(position, R_from, lower_by_m=0.):
    """Tool -Z at ``position`` lowered by lower_by_m, by the smallest rotation
    of the rotation ``R_from`` (the contact orientation): the wrist turns down
    about the horizontal axis, no extra turn about Z (field 16425baa: deriving
    it from a start with J6 at -175 deg added two half turns of J6)."""
    R = np.asarray(R_from, float)
    G = np.eye(4); G[:3, :3] = _rotation(R[:, 2], [0, 0, -1.])@R
    G[:3, 3] = np.asarray(position, float)-[0, 0, lower_by_m]
    return G


def goal(T_tcp_start, lower_by_m=0.):
    """(goal TCP pose, rotation angle deg); None when the tool already faces down."""
    T = np.asarray(T_tcp_start, float)
    z = T[:3, 2]
    angle = float(np.degrees(np.arccos(np.clip(z@np.array([0, 0, -1.]), -1, 1))))
    if angle <= ALREADY_DOWN_DEG:
        return None, angle
    G = np.eye(4); G[:3, :3] = _rotation(z, [0, 0, -1.])@T[:3, :3]; G[:3, 3] = T[:3, 3]-[0, 0, lower_by_m]
    return G, angle


def lowering_schedule(start_z, floor_z):
    """Coarse lowering steps (m) from the start height down to the floor."""
    steps = []; k = 0
    while start_z-k*COARSE_STEP_M >= floor_z-1e-9:
        steps.append(round(k*COARSE_STEP_M, 6)); k += 1
    return steps


# Highest reachable height per (fixed point, orientation): the next task only
# confirms it with one IK call (same process).
HEIGHT_CACHE = {}


def check(T_tcp_start, T_tcp_release, lower_by_m=0.):
    """FK evidence of a candidate q_release (target: same X, Y; height lowered by lower_by_m)."""
    A = np.asarray(T_tcp_start, float).copy(); A[2, 3] -= lower_by_m; B = np.asarray(T_tcp_release, float)
    position = float(np.linalg.norm(A[:3, 3]-B[:3, 3]))
    axis = float(np.degrees(np.arccos(np.clip(B[:3, 2]@np.array([0, 0, -1.]), -1, 1))))
    return dict(position_error_m=position, tool_axis_from_down_deg=axis, lowered_by_m=float(lower_by_m),
                valid=position <= FK_POSITION_TOLERANCE_M and axis <= FK_AXIS_TOLERANCE_DEG,
                tolerance=dict(position_m=FK_POSITION_TOLERANCE_M, axis_deg=FK_AXIS_TOLERANCE_DEG))


def cache_key(position, R, start_height):
    return (tuple(np.round(np.asarray(position, float)[:2], 4)), round(float(start_height), 4),
            tuple(np.round(np.asarray(R, float).ravel(), 3)))
