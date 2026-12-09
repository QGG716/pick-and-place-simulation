"""Side-by-side measured cartons end at the seam between their measured faces (user decision 2026-12-09).

Field job 9bfd2c65 (tree 20261209-a1fb97b, frame 49d029d7): three cartons stood side by side on the top layer,
their measured faces 4-8 mm apart. The side of a carton toward its neighbour had no direct depth boundary (the
fronts are nearly coplanar, the seam shows no depth step), so it was a missing boundary completed at the carton
type plus the pad (and the own-surface extension took the neighbour's fattened face pixels): the envelope reached
15 mm into the neighbour and the at-rest overlap check refused the carton (GEOMETRY_UNCERTAINTY_OVERLAP_AT_REST
16 mm) before any search. The non-interpenetration cut and the adjacent contact plane need the neighbour's returns
inside this carton's measured depth; the neighbour's front stood 10 mm in front of it, so neither applied.

User decision 2026-12-09 ("修这两处包络（下层顶边、并排侧边）", on the proposal "同层两箱紧贴、接缝处没有深度边界时，两边都只补到
两个测量面之间的缝为止"): ``geometry.measured_neighbour_seam_policy {mode: MISSING_EDGE_AT_SEAM_BETWEEN_MEASURED_FACES,
max_gap_m, basis}`` (absent = unchanged). For a measured carton A and a measured carton B beside it on the same layer
(the horizontal face axis of A; vertical overlap of the measured boxes at least MIN_VERTICAL_OVERLAP_M; fronts within
MAX_FRONT_OFFSET_M along A's face normal; B's measured near edge at most max_gap_m beyond A's measured edge, at least
-NEGATIVE_GAP_M): when A's side toward B has no depth boundary of A (a missing boundary - the seam / colour / own-surface results
included - or only the non-interpenetration cut by B's returns), it ends at the seam - the middle of the gap between the two
measured faces - never inside A's measured box; when B's side toward A has an evidence bound, A ends there instead
(the nearer of the two), never inside A's measured box. The measured box is never changed. Two rigid cartons cannot
interpenetrate and each measured face is that carton's surface: the gap between them is shared, its middle is the
user's split. max_gap_m 0.02 m and the other limits are the implementer's values.
"""
import numpy as np

MODE = 'MISSING_EDGE_AT_SEAM_BETWEEN_MEASURED_FACES'
DEFAULT_MAX_GAP_M = .02
MAX_GAP_LIMITS_M = (.002, .05)
MIN_VERTICAL_OVERLAP_M = .03
MAX_FRONT_OFFSET_M = .05
NEGATIVE_GAP_M = .005
MISSING_METHODS = ('MISSING_BOUNDARY_DEFAULT_SIZE', 'MISSING_BOUNDARY_MAXIMUM_EXTENT', 'COPLANAR_SEAM_MASK_RGB_EDGE_POLICY',
                   'RGB_COLOR_BOUNDARY_POLICY')
# A side bounded only by the neighbour's returns (non-interpenetration: the neighbour's surface minus this side's pad, never
# closer than the measured box plus pad) is not a depth boundary of this carton either: with the two faces 1-5 mm apart the
# two pads alone overlapped 8-12 mm at rest (frame 7fae1edd, cartons 1 / 2). It ends at the seam too. A direct depth
# boundary, a free-space or stereo-shadow bound and a support plane of this carton are evidence and are never moved.
ELIGIBLE_METHODS = MISSING_METHODS + ('NON_INTERPENETRATION_OTHER_INSTANCE_SURFACE', 'MEASURED_NEIGHBOUR_SEAM')


def policy(geometry):
    value = (geometry or {}).get('measured_neighbour_seam_policy')
    if value is None or (isinstance(value, dict) and value.get('mode') == 'DISABLED'):
        return None
    gap = value.get('max_gap_m', DEFAULT_MAX_GAP_M) if isinstance(value, dict) else None
    if (not isinstance(value, dict) or value.get('mode') != MODE or not str(value.get('basis', '')).strip()
            or isinstance(gap, bool) or not isinstance(gap, (int, float)) or not MAX_GAP_LIMITS_M[0] <= gap <= MAX_GAP_LIMITS_M[1]):
        raise ValueError('MEASURED_NEIGHBOUR_SEAM_POLICY_INVALID: {mode: ' + MODE + ', max_gap_m 0.002-0.05, basis}')
    return dict(mode=MODE, max_gap_m=float(gap), basis=str(value['basis']))


def _frame(box):
    m = box['measured_box']
    T = np.asarray(m['pose'], float)
    return T, np.asarray(m['size_m'], float) / 2


def _horizontal_axis(T):
    """The face's horizontal axis (adjacent_contact._sides: of the two face axes, the less vertical one)."""
    vertical = int(np.argmax(abs(T[2, :2])))
    return 1 - vertical


def _is_missing(interval):
    """A side without a depth boundary of this carton: the default size / maximum extent, the seam or colour policy (user
    premises, not depth evidence), possibly grown by the own-surface extension afterwards, or a non-interpenetration cut."""
    return interval['method'] in ELIGIBLE_METHODS


def _interval(box, axis, side):
    for interval in (box.get('uncertainty') or {}).get('intervals', []):
        if interval['axis'] == axis and interval['side'] == side:
            return interval
    return None


def _apply(box, interval, outer, record):
    from .geometry import corners
    u = box['uncertainty']
    lo = np.asarray(u['lower_m'], float); hi = np.asarray(u['upper_m'], float)
    a, s = interval['axis'], interval['side']
    previous = float(interval['outer_m'])
    interval['outer_m'] = float(outer)
    interval['interval_m'] = sorted([interval['measured_m'], interval['outer_m']])
    interval['measured_neighbour_seam'] = dict(record, previous_outer_m=previous, previous_method=interval['method'])
    interval['method'] = 'MEASURED_NEIGHBOUR_SEAM'
    if s < 0:
        lo[a] = interval['outer_m']
    else:
        hi[a] = interval['outer_m']
    T, _ = _frame(box)
    pose = T.copy(); pose[:3, 3] += T[:3, :3] @ ((lo + hi) / 2); size = hi - lo
    box.update(pose=pose.tolist(), size_m=size.tolist(), corners_m=corners(pose, size).tolist())
    box['collision_envelope'] = {k: box[k] for k in ('pose', 'size_m', 'corners_m')}
    u.update(lower_m=lo.tolist(), upper_m=hi.tolist())
    return previous


def bound_at_seams(boxes, setting):
    """Cut the missing lateral sides of side-by-side measured cartons at their seams, in place; returns records."""
    from .geometry import corners
    records = []
    usable = [b for b in boxes if (b.get('uncertainty') or {}).get('kind') == 'MEASURED_BOUNDARY_INTERVALS' and b.get('measured_box')]
    pairs = []
    for A in usable:
        TA, hA = _frame(A)
        ax = _horizontal_axis(TA)
        cA = corners(A['measured_box']['pose'], A['measured_box']['size_m'])
        normal = TA[:3, 2]
        for B in usable:
            if B is A:
                continue
            TB, hB = _frame(B)
            cB = corners(B['measured_box']['pose'], B['measured_box']['size_m'])
            overlap_z = min(cA[:, 2].max(), cB[:, 2].max()) - max(cA[:, 2].min(), cB[:, 2].min())
            if overlap_z < MIN_VERTICAL_OVERLAP_M:
                continue
            front_offset = float(abs((TB[:3, 3] + TB[:3, :3] @ np.array([0, 0, hB[2]]) - (TA[:3, 3] + normal * hA[2])) @ normal))
            if front_offset > MAX_FRONT_OFFSET_M:
                continue
            local = (cB - TA[:3, 3]) @ TA[:3, :3]
            for side in (-1, 1):
                near = float((side * local[:, ax]).min())          # B's nearest measured point along A's side
                gap = near - hA[ax]
                if not -NEGATIVE_GAP_M <= gap <= setting['max_gap_m']:
                    continue
                if float((side * local[:, ax]).max()) <= hA[ax]:
                    continue                                     # not beyond A's side
                pairs.append((A, ax, side, B, gap, overlap_z, front_offset))
    for A, ax, side, B, gap, overlap_z, front_offset in pairs:
        interval = _interval(A, ax, side)
        if interval is None:
            continue
        TA, hA = _frame(A)
        mine_missing = _is_missing(interval)
        # B's side facing A, in B's frame: the B side whose outward direction points back toward A.
        TB, hB = _frame(B)
        bx = _horizontal_axis(TB)
        toward = float(np.sign((TA[:3, 3] - TB[:3, 3]) @ TB[:3, bx])) or 1.
        other = _interval(B, bx, int(toward))
        other_missing = other is None or _is_missing(other)
        if not mine_missing:
            continue
        seam = hA[ax] + max(gap, 0.) / 2
        target = seam
        if not other_missing:
            # B's side is bounded by evidence: A ends where B's envelope begins (projected on A's axis).
            ub = B['uncertainty']; lo_b = np.asarray(ub['lower_m'], float); hi_b = np.asarray(ub['upper_m'], float)
            face = np.array(lo_b if toward < 0 else hi_b, float)
            envelope_near = TB[:3, 3] + TB[:3, :3] @ np.where(np.arange(3) == bx, face, (lo_b + hi_b) / 2)
            target = min(seam, float(side * ((envelope_near - TA[:3, 3]) @ TA[:3, ax])))
        outer_abs = max(target, hA[ax])                          # never inside A's measured box
        if outer_abs >= side * float(interval['outer_m']) - 1e-9:
            continue                                             # already at or inside the seam
        record = dict(neighbour_id=B['id'], neighbour_detection_index=B['detection_index'], gap_m=float(gap),
                      seam_m=float(side * seam), vertical_overlap_m=float(overlap_z), front_offset_m=front_offset,
                      neighbour_side_method=None if other is None else other['method'], max_gap_m=setting['max_gap_m'],
                      rule=MODE, basis=setting['basis'], evidence_kind='USER_POLICY_SEAM_BETWEEN_MEASURED_FACES_NOT_DEPTH_BOUNDARY')
        previous = _apply(A, interval, side * outer_abs, record)
        records.append(dict(target_id=A['id'], neighbour_id=B['id'], axis=ax, side=side, gap_m=float(gap),
                            previous_outer_m=previous, outer_m=float(side * outer_abs)))
        A.setdefault('quality', {}).setdefault('measured_neighbour_seam', []).append(records[-1])
    return records
