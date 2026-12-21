"""Detach and loaded transfer as one sent segment (user decision 2026-12-02 "合成一段").

Field cycles 98dc1d9d / ca7a7716 / 4503c9b9 (2026-12-02, OBSERVATION_RELEASE_SEPARATE):
the user saw the loaded motion "还是分了两段". The transfer itself was one
uniform PTP; the arm stopped between the straight detach LIN (14.8 s) and the
transfer (27.3 s): deceleration to rest, the 0.4 s arrival dwell, about 0.7 s
before the next submission, acceleration again - about 1.5-2 s. Segments are
executed from rest to rest, so as long as detach and transfer are two
segments the arm stops between them.

``cycle_structure.loaded_motion = DETACH_TRANSFER_ONE_SEGMENT`` makes them one
segment ``detach_transfer``:

* geometry: the planned detach LIN (Pilz waypoints, IK solutions on the
  straight TCP line) up to ``back_m`` before its end, a cubic Bezier in joint
  space that leaves the line tangentially and joins the direct joint line
  detach end -> q_release the same joint distance after the corner (control
  polygon of the quadratic corner arc with the LIN end as its control point,
  the start tangent taken from the LIN itself), then that joint line to
  q_release. The straight part still ends past the carton's largest extent
  (the pull the detach goal is built from), so the turn uses only part of the
  extra pull the user approved (6-10 cm); ``BLEND_BACK_M`` are tried in
  order, the first whose turn passes its checks is used;
* timing: one time-optimal parametrisation of the whole path in joint-space
  arc length, at rest only at both ends: every joint within ``fraction`` of
  the execution limits everywhere, and on the straight part also the Pilz
  Cartesian limits the LIN is planned with (TCP speed and acceleration along
  the line, rotation rate) - the straight part is never faster than the
  separate detach was allowed to be;
* fallback: when no turn passes, the straight detach and the joint line,
  each timed from rest to rest the same way, joined at rest inside the one
  segment (the arm stops at the detach end as before, without the arrival
  dwell and the new submission).

The caller screens the turn (native validate under the transfer rules), runs
the unchanged prepare() and the mandatory full sent-path audit in two parts
(straight part: detach rules; from the turn on: transfer rules). No
threshold, clearance or motion limit changes: limits are only read.
"""
from __future__ import annotations

import numpy as np
from scipy.interpolate import CubicSpline

MODE = 'DETACH_TRANSFER_ONE_SEGMENT'
# Distance of the turn's start before the detach end along the straight line
# (implementer's values pending user review; tried in order).
BLEND_BACK_M = (.02, .01, .005)
SAMPLE_STEP_RAD = np.deg2rad(.5)          # largest joint change between two path samples
MAX_BACK_FRACTION = 1/3                   # of the straight line
KNOT_DT_S = .05                           # knots about every 50 ms of the parametrised motion
FK_STEP_RAD = 1e-4                        # central-difference step of the TCP derivatives (joint arc length)


class MergeUnavailable(ValueError):
    """This turn cannot be built or timed; the caller tries the next one."""


def _rotation_angle(a, b):
    return float(np.arccos(np.clip((np.trace(a.T@b)-1.)/2., -1., 1.)))


def straight_line(waypoints, tcp):
    """The detach LIN in TCP distance: (spline q(lambda), lambda of the waypoints, start, unit direction, length)."""
    q = np.asarray(waypoints, float)
    if q.ndim != 2 or q.shape[1] != 6 or len(q) < 2 or not np.isfinite(q).all():
        raise MergeUnavailable('MERGE_INVALID_DETACH_WAYPOINTS')
    P = np.array([np.asarray(tcp(x), float)[:3, 3] for x in q])
    step = np.linalg.norm(np.diff(P, axis=0), axis=1)
    keep = np.r_[True, step > 1e-9]
    q, P = q[keep], P[keep]
    if len(q) < 2:
        raise MergeUnavailable('MERGE_DETACH_HAS_NO_TRANSLATION')
    lam = np.r_[0., np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    length = float(lam[-1]); axis = (P[-1]-P[0])/max(np.linalg.norm(P[-1]-P[0]), 1e-12)
    return CubicSpline(lam, q, axis=0), lam, P[0], axis, length


def _line(a, b, step=SAMPLE_STEP_RAD):
    n = max(1, int(np.ceil(np.max(np.abs(b-a))/step)))
    return [a+(b-a)*k/n for k in range(n+1)]


def yz_transfer(a, b, step=SAMPLE_STEP_RAD):
    """Advance J1 and J5 together to clear the stack while preserving the plate yaw.

    The lead has zero slope at both ends. Its derivative magnitude is below
    0.77, so both joints stay monotone and the 2x sampling bound suffices.
    """
    a, b = np.asarray(a, float), np.asarray(b, float)
    delta = b - a
    count = max(2, int(np.ceil(2*np.max(np.abs(delta))/step)))
    t = np.linspace(0., 1., count+1)[:, None]
    states = a + t*delta
    if delta[0]*delta[4] > 0:
        lead = np.copysign(min(abs(delta[0]), abs(delta[4])), delta[0])
        states[:, [0, 4]] += 4*lead*(t*(1-t))**2
    return states


def top_transfer(a,b,step=SAMPLE_STEP_RAD):
    """Advance the wrist roll as the carton clears the stack, without overshoot.

    f(t) = t + 6 t² (1-t)³ has derivative 1 + 6 t (1-t)² (2-5t).
    Its extrema on [0,1] are inside (0,2). Endpoint slopes are one, so
    the blend's tangent and the release angles remain unchanged.
    """
    a,b=np.asarray(a,float),np.asarray(b,float)
    delta=b-a
    n=max(2,int(np.ceil(2*np.max(np.abs(delta))/step)))
    t=np.linspace(0.,1.,n+1)
    states=a+t[:,None]*delta
    states[:,5]+=6*t**2*(1-t)**3*delta[5]
    return states


def lead_enabled(box,profile,settings):
    return bool(settings.get('top_transfer_lead') and box.get('centerline_front_backup') and
                box.get('grip_face')=='top' and profile=='TOP_GRIP_FRONT_PULL')


def blended_path(waypoints, tcp, q_release, back_m, straight_min_m, curved=False, yz=False, lead=False):
    """Dense joint samples of straight part + turn + joint line, and where the turn starts and ends.

    ``straight_min_m``: the straight part may not end before this TCP distance
    from the contact (the carton's largest extent)."""
    spline, lam, start, axis, length = straight_line(waypoints, tcp)
    qe = np.asarray(waypoints, float)[-1]; qR = np.asarray(q_release, float)
    back = float(back_m); at = length-back
    if back <= 0 or back > MAX_BACK_FRACTION*length:
        raise MergeUnavailable('MERGE_TURN_LONGER_THAN_A_THIRD_OF_THE_PULL')
    if at < straight_min_m-1e-9:
        raise MergeUnavailable('MERGE_TURN_WOULD_START_BEFORE_THE_CARTON_IS_PULLED_OUT')
    # Straight part: the waypoints before the turn plus samples no farther apart than SAMPLE_STEP_RAD.
    fine = np.linspace(0., at, 4*len(lam)+1)
    joint = np.r_[0., np.cumsum(np.linalg.norm(np.diff(spline(fine), axis=0), axis=1))]
    count = max(2, int(np.ceil(joint[-1]/SAMPLE_STEP_RAD)))
    grid = np.unique(np.r_[np.interp(np.linspace(0., joint[-1], count+1), joint, fine), lam[lam < at-1e-6]])
    grid = grid[np.r_[True, np.diff(grid) > 1e-6]]
    grid = np.r_[grid[grid < at-1e-6], at]
    straight = spline(grid)
    p1 = straight[-1]
    tail = spline(np.linspace(at, length, 64))
    d1 = float(np.linalg.norm(np.diff(tail, axis=0), axis=1).sum())    # joint path length of the replaced tail
    total = float(np.linalg.norm(qR-qe))
    if total < 1e-9 or d1 > total/2:
        raise MergeUnavailable('MERGE_TURN_LONGER_THAN_HALF_THE_TRANSFER_LINE')
    t1 = spline(at, 1); t1 = t1/max(np.linalg.norm(t1), 1e-12)
    t2 = (qR-qe)/total
    p2 = qe+t2*d1
    chord = float(np.linalg.norm(qe-p1))
    B = [p1, p1+t1*(2/3)*chord, p2-t2*(2/3)*d1, p2]
    polygon = sum(float(np.linalg.norm(B[k+1]-B[k])) for k in range(3))
    n = max(8, int(np.ceil(polygon/SAMPLE_STEP_RAD)))
    x = np.linspace(0., 1., n+1)[1:, None]
    turn = (1-x)**3*B[0]+3*(1-x)**2*x*B[1]+3*(1-x)*x**2*B[2]+x**3*B[3]
    line = (top_transfer(p2,qR) if lead else yz_transfer(p2, qR) if yz else np.asarray(_line(p2, qR)))[1:]
    samples = np.r_[straight, turn, line]
    split = len(straight)-1; joined = split+len(turn)
    corner = (1/8)*B[0]+(3/8)*B[1]+(3/8)*B[2]+(1/8)*B[3]
    return dict(samples=samples, split=split, turn_end=joined, back_m=back, straight_m=at, pull_m=length,
                line_start=start.tolist(), line_axis=axis.tolist(), joint_turn_rad=d1, **({'curved': True} if curved else {}),
                corner_offset_deg=float(np.degrees(np.linalg.norm(corner-qe))),
                turn_angle_deg=float(np.degrees(np.arccos(np.clip(float(t1@t2), -1., 1.)))))


# detach_transfer_early_turn (user request 2026-12-13 "尝试缩短外拉、提前转身这两个办法", offline what-if; the
# implementer's construction): the straight LIN ends where the carton is out by its extent along the pull, and the turn
# starts there instead of 2 / 1 / 0.5 cm before the end of a pull that adds the clearance. The corner the turn rounds is
# the LIN continued by ``tail_m`` of TCP travel, extrapolated in joint space with the LIN's own joint rate at its end
# (no IK there: near the J1/J5 lock of a horizontal tool the IK of the full pull does not exist). Tails tried in order
# (implementer's values): the 6 cm clearance of the straight profile, then half, then a quarter of it.
EARLY_TURN_TAILS_M = (.06, .03, .015)


def early_turn_path(waypoints, tcp, q_release, tail_m, straight_min_m, lower=None, upper=None):
    """Dense joint samples of the whole LIN, a turn leaving its end tangentially and the direct joint line to q_release.

    The turn is the cubic Bezier of ``blended_path`` with the corner at qv = q_end + (dq/dlambda at the end) x tail_m
    (joint extrapolation of the LIN by tail_m of TCP travel) and the joint line qv -> q_release after it; every turn
    sample must lie inside [lower, upper] when given (the corner itself need not)."""
    spline, lam, start, axis, length = straight_line(waypoints, tcp)
    tail = float(tail_m)
    if tail <= 0:
        raise MergeUnavailable('MERGE_EARLY_TURN_TAIL_NOT_POSITIVE')
    if length < straight_min_m-1e-6:
        raise MergeUnavailable('MERGE_EARLY_TURN_LIN_SHORTER_THAN_THE_PULL_EXTENT')
    qR = np.asarray(q_release, float)
    straight = straight_path(waypoints, tcp)['samples']
    qe = straight[-1]
    rate = np.asarray(spline(lam[-1], 1), float)
    if not np.isfinite(rate).all() or np.linalg.norm(rate) < 1e-9:
        raise MergeUnavailable('MERGE_EARLY_TURN_NO_JOINT_RATE_AT_THE_LIN_END')
    qv = qe+rate*tail
    d1 = float(np.linalg.norm(qv-qe)); total = float(np.linalg.norm(qR-qv))
    if total < 1e-9 or d1 > total/2:
        raise MergeUnavailable('MERGE_TURN_LONGER_THAN_HALF_THE_TRANSFER_LINE')
    t1 = rate/np.linalg.norm(rate); t2 = (qR-qv)/total
    p1 = qe; p2 = qv+t2*d1
    B = [p1, p1+t1*(2/3)*d1, p2-t2*(2/3)*d1, p2]
    polygon = sum(float(np.linalg.norm(B[k+1]-B[k])) for k in range(3))
    n = max(8, int(np.ceil(polygon/SAMPLE_STEP_RAD)))
    x = np.linspace(0., 1., n+1)[1:, None]
    turn = (1-x)**3*B[0]+3*(1-x)**2*x*B[1]+3*(1-x)*x**2*B[2]+x**3*B[3]
    if lower is not None and upper is not None:
        lo, hi = np.asarray(lower, float), np.asarray(upper, float)
        bad = np.flatnonzero(np.any((turn < lo) | (turn > hi), axis=1))
        if len(bad):
            j = int(np.argmax(np.max(np.maximum(turn[bad]-hi, lo-turn[bad]), axis=0)))
            raise MergeUnavailable(f'MERGE_EARLY_TURN_OUTSIDE_JOINT_LIMITS: joint_{j+1} '
                                   f'{np.degrees(turn[bad][:, j]).min():.1f}..{np.degrees(turn[bad][:, j]).max():.1f} deg')
    line = np.asarray(_line(p2, qR))[1:]
    samples = np.r_[straight, turn, line]
    split = len(straight)-1; joined = split+len(turn)
    corner = (1/8)*B[0]+(3/8)*B[1]+(3/8)*B[2]+(1/8)*B[3]
    P = np.array([np.asarray(tcp(q), float)[:3, 3] for q in turn])
    outward = float(np.max((P-np.asarray(tcp(qe), float)[:3, 3])@axis))
    return dict(samples=samples, split=split, turn_end=joined, back_m=0., tail_m=tail, straight_m=length, pull_m=length,
                line_start=start.tolist(), line_axis=axis.tolist(), joint_turn_rad=d1,
                corner_offset_deg=float(np.degrees(np.linalg.norm(corner-qe))),
                turn_angle_deg=float(np.degrees(np.arccos(np.clip(float(t1@t2), -1., 1.)))),
                turn_tcp_further_out_m=outward, rule='EARLY_TURN_AT_THE_PULL_EXTENT_CORNER_EXTRAPOLATED_IN_JOINT_SPACE')


# side_detach (user decision 2026-12-10 "按这个做"): the rounded corner between the side step LIN and the outward
# LIN starts this far (TCP distance) before the side step's end and ends as far after the outward LIN's start, at most
# a third of either line (implementer's value).
CORNER_BACK_M = .01


def corner_path(side_waypoints, outward_waypoints, tcp, back_m=CORNER_BACK_M):
    """Dense joint samples of: the side step LIN up to the corner, a cubic Bezier in joint space tangent to both
    lines (control polygon of the quadratic corner arc with the junction as its control point, the tangents taken
    from the LINs), the outward LIN from the corner on. The two LINs meet at rest only in their own plans; here the
    corner is passed without stopping. Returns dict(samples, ...) for retime (whole path ``curved``)."""
    sa, lam_a, start, _, len_a = straight_line(side_waypoints, tcp)
    sb, lam_b, _, axis_b, len_b = straight_line(outward_waypoints, tcp)
    qa_end = np.asarray(side_waypoints, float)[-1]; qb_start = np.asarray(outward_waypoints, float)[0]
    if float(np.max(np.abs(qa_end-qb_start))) > 1e-7:
        raise MergeUnavailable('CORNER_LINES_DO_NOT_MEET')
    back = float(min(back_m, len_a/3, len_b/3))
    if back <= 1e-4:
        raise MergeUnavailable('CORNER_LINES_TOO_SHORT')
    def dense(spline, lam, a, b):
        fine = np.linspace(a, b, 4*len(lam)+1)
        joint = np.r_[0., np.cumsum(np.linalg.norm(np.diff(spline(fine), axis=0), axis=1))]
        count = max(2, int(np.ceil(joint[-1]/SAMPLE_STEP_RAD)))
        return spline(np.interp(np.linspace(0., joint[-1], count+1), joint, fine))
    first = dense(sa, lam_a, 0., len_a-back)
    last = dense(sb, lam_b, back, len_b)
    p1, p2 = first[-1], last[0]
    t1 = sa(len_a-back, 1); t1 = t1/max(np.linalg.norm(t1), 1e-12)
    t2 = sb(back, 1); t2 = t2/max(np.linalg.norm(t2), 1e-12)
    c1 = float(np.linalg.norm(qa_end-p1)); c2 = float(np.linalg.norm(p2-qb_start))
    B = [p1, p1+t1*(2/3)*c1, p2-t2*(2/3)*c2, p2]
    polygon = sum(float(np.linalg.norm(B[k+1]-B[k])) for k in range(3))
    n = max(8, int(np.ceil(polygon/SAMPLE_STEP_RAD)))
    x = np.linspace(0., 1., n+1)[1:-1, None]
    turn = (1-x)**3*B[0]+3*(1-x)**2*x*B[1]+3*(1-x)*x**2*B[2]+x**3*B[3]
    samples = np.r_[first, turn, last]
    keep = np.r_[True, np.linalg.norm(np.diff(samples, axis=0), axis=1) > 1e-12]
    samples = samples[keep]
    P = np.array([np.asarray(tcp(q), float)[:3, 3] for q in (p1, (1/8)*B[0]+(3/8)*B[1]+(3/8)*B[2]+(1/8)*B[3], p2)])
    junction = np.asarray(tcp(qa_end), float)[:3, 3]
    return dict(samples=samples, split=len(samples)-1, line_start=start.tolist(), line_axis=axis_b.tolist(), curved=True,
                side_m=len_a, outward_m=len_b, corner_back_m=back, corner_cut_m=float(np.linalg.norm(P[1]-junction)),
                corner_angle_deg=float(np.degrees(np.arccos(np.clip(float(t1@t2), -1., 1.)))))


def chain_corner_path(legs, tcp, back_m=CORNER_BACK_M):
    """corner_path for two or more LINs meeting end to start (detach_side_step lift_m, 2026-12-13: lift, side step,
    outward): every junction rounded by the same cubic Bezier as corner_path, each leg's straight part kept between its
    corners (a leg gives at most a third of its length to each of its corners). With two legs use corner_path (kept
    unchanged). Returns dict(samples, ...) for retime (whole path ``curved``); ``side_m`` is the path length of every
    leg but the last (the turn into the transfer never starts before it plus the pull extent, as for the side step)."""
    if len(legs) < 2:
        raise MergeUnavailable('CORNER_CHAIN_NEEDS_TWO_LINES')
    lines = [straight_line(w, tcp) for w in legs]
    for a, b in zip(legs[:-1], legs[1:]):
        if float(np.max(np.abs(np.asarray(a, float)[-1]-np.asarray(b, float)[0]))) > 1e-7:
            raise MergeUnavailable('CORNER_LINES_DO_NOT_MEET')
    backs = []
    for k in range(len(legs)-1):
        back = float(min(back_m, lines[k][4]/3, lines[k+1][4]/3))
        if back <= 1e-4:
            raise MergeUnavailable('CORNER_LINES_TOO_SHORT')
        backs.append(back)
    def dense(spline, lam, a, b):
        fine = np.linspace(a, b, 4*len(lam)+1)
        joint = np.r_[0., np.cumsum(np.linalg.norm(np.diff(spline(fine), axis=0), axis=1))]
        count = max(2, int(np.ceil(joint[-1]/SAMPLE_STEP_RAD)))
        return spline(np.interp(np.linspace(0., joint[-1], count+1), joint, fine))
    parts, corners = [], []
    for k, (spline, lam, start, axis, length) in enumerate(lines):
        a = 0. if k == 0 else backs[k-1]; b = length if k == len(lines)-1 else length-backs[k]
        parts.append(dense(spline, lam, a, b))
    samples = [parts[0]]
    for k in range(len(lines)-1):
        sa, sb = lines[k][0], lines[k+1][0]; back = backs[k]
        q_end = np.asarray(legs[k], float)[-1]
        p1, p2 = parts[k][-1], parts[k+1][0]
        t1 = sa(lines[k][4]-back, 1); t1 = t1/max(np.linalg.norm(t1), 1e-12)
        t2 = sb(back, 1); t2 = t2/max(np.linalg.norm(t2), 1e-12)
        c1 = float(np.linalg.norm(q_end-p1)); c2 = float(np.linalg.norm(p2-q_end))
        B = [p1, p1+t1*(2/3)*c1, p2-t2*(2/3)*c2, p2]
        polygon = sum(float(np.linalg.norm(B[i+1]-B[i])) for i in range(3))
        n = max(8, int(np.ceil(polygon/SAMPLE_STEP_RAD)))
        x = np.linspace(0., 1., n+1)[1:-1, None]
        samples.append((1-x)**3*B[0]+3*(1-x)**2*x*B[1]+3*(1-x)*x**2*B[2]+x**3*B[3])
        samples.append(parts[k+1])
        P = np.array([np.asarray(tcp(q), float)[:3, 3] for q in (p1, (1/8)*B[0]+(3/8)*B[1]+(3/8)*B[2]+(1/8)*B[3], p2)])
        junction = np.asarray(tcp(q_end), float)[:3, 3]
        corners.append(dict(back_m=back, cut_m=float(np.linalg.norm(P[1]-junction)),
                            angle_deg=float(np.degrees(np.arccos(np.clip(float(t1@t2), -1., 1.))))))
    samples = np.concatenate(samples)
    keep = np.r_[True, np.linalg.norm(np.diff(samples, axis=0), axis=1) > 1e-12]
    samples = samples[keep]
    last = lines[-1]
    return dict(samples=samples, split=len(samples)-1, line_start=lines[0][2].tolist(), line_axis=last[3].tolist(), curved=True,
                leg_lengths_m=[float(x[4]) for x in lines], side_m=float(sum(x[4] for x in lines[:-1])), outward_m=float(last[4]),
                corner_back_m=float(backs[-1]), corner_cut_m=float(corners[-1]['cut_m']), corner_angle_deg=float(corners[-1]['angle_deg']),
                corners=corners)


def _topp(s, Q1, Q2, vmax, amax, xcap, implementation='PYTHON'):
    """Time-optimal parametrisation on grid ``s`` (rest at both ends): constraints
    |Q1 u + Q2 x| <= amax and |Q1| sqrt(x) <= vmax per column, x <= xcap; returns (t, x, u).

    ``implementation`` NATIVE_LIBRARY (switch topp_implementation, task 2026-12-03
    5e): the same loops in C++ (native_kernels.topp, src/topp.h), bitwise identical."""
    if implementation == 'NATIVE_LIBRARY':
        from .native_kernels import topp, verify
        status, t, x, u = topp(s, Q1, Q2, vmax, amax, xcap)
        reason = {'UNBOUNDED_SPEED': 'MERGE_UNBOUNDED_SPEED', 'STALLED': 'MERGE_TIMING_STALLED'}.get(status)
        verify('topp', ('RESULT', (t, x, u)) if reason is None else ('RAISED', 'MergeUnavailable:'+reason),
               lambda: _topp(s, Q1, Q2, vmax, amax, xcap),
               lambda a, b: __import__('unloading_sim.workbench.single_carton.tolerance', fromlist=['compare']).compare(
                   a, b, __import__('unloading_sim.workbench.single_carton.tolerance', fromlist=['DURATION_S']).DURATION_S))   # D9: t, x, u
        if reason is not None:
            raise MergeUnavailable(reason)
        return t, x, u
    n = len(s)-1; d = np.diff(s)
    small = abs(Q1) < 1e-12
    with np.errstate(divide='ignore', invalid='ignore'):
        alpha = np.where(small, -np.inf, -amax/abs(Q1)); gamma = -alpha
        beta = np.where(small, 0., -Q2/Q1)
        zero = np.where(small & (abs(Q2) > 1e-12), amax/np.maximum(abs(Q2), 1e-300), np.inf).min(axis=1)
        speed = np.min(np.where(small, np.inf, vmax/abs(Q1)), axis=1)
    slope = beta[:, :, None]-beta[:, None, :]; gap = gamma[:, None, :]-alpha[:, :, None]
    with np.errstate(divide='ignore', invalid='ignore'):
        pair = np.where((slope > 0) & np.isfinite(gap), gap/np.where(slope > 0, slope, 1.), np.inf)
    xmax = np.minimum.reduce([speed**2, zero, pair.reshape(n+1, -1).min(axis=1), xcap])
    if not np.all(np.isfinite(xmax)) or np.any(xmax < 0):
        raise MergeUnavailable('MERGE_UNBOUNDED_SPEED')
    A, B, G = alpha.tolist(), beta.tolist(), gamma.tolist()
    k = [0.]*(n+1)
    for i in range(n-1, -1, -1):
        best = float(xmax[i]); two = 2*d[i]; nxt = k[i+1]
        for a_, b_ in zip(A[i], B[i]):
            if a_ == -np.inf:
                continue
            coef = 1.+two*b_
            if coef > 0:
                best = min(best, (nxt-two*a_)/coef)
        k[i] = max(best, 0.)
    x = np.zeros(n+1); u = np.zeros(n)
    for i in range(n):
        hi = min(g_+b_*x[i] for g_, b_ in zip(G[i], B[i]))
        x[i+1] = max(0., min(k[i+1], x[i]+2*d[i]*hi))
        u[i] = (x[i+1]-x[i])/(2*d[i])
    x[-1] = 0.
    root = np.sqrt(np.maximum(x, 0.))
    den = root[:-1]+root[1:]
    if np.any(den <= 0):
        raise MergeUnavailable('MERGE_TIMING_STALLED')
    return np.r_[0., np.cumsum(2*d/den)], x, np.r_[u, 0.]


def path_grid(path, tcp, grid_points=None, tcp_many=None):
    """The geometry of one segment on its parametrisation grid (joint arc length):
    joint derivatives everywhere, and on the straight part the TCP distance
    along the line (first/second derivative) and the rotation rate."""
    q = np.asarray(path['samples'], float); split = int(path['split'])
    step = np.linalg.norm(np.diff(q, axis=0), axis=1)
    if np.any(step < 1e-12):
        raise MergeUnavailable('MERGE_REPEATED_SAMPLE')
    sigma = np.r_[0., np.cumsum(step)]; at = float(sigma[split]); length = float(sigma[-1])
    spline = CubicSpline(sigma, q, axis=0)
    n = int(grid_points or min(8000, max(800, 4*len(q))))
    base = np.linspace(0., length, n+1)
    s = np.sort(np.r_[base[abs(base-at) > 1e-9*max(1., length)], at]); n = len(s)-1
    i_split = int(np.flatnonzero(s == at)[0])
    axis = np.asarray(path['line_axis'], float); start = np.asarray(path['line_start'], float)
    rate = np.zeros(n+1); T1 = np.zeros(n+1); T2 = np.zeros(n+1)
    speed = np.zeros(n+1)
    if i_split > 1:
        # The straight part (none for a joint line alone, split = 0): TCP
        # derivatives by central differences of the FK along the spline.
        h = FK_STEP_RAD; at_ = s[:i_split+1]
        lo, hi = np.maximum(at_-h, 0.), np.minimum(at_+h, length)
        mid = (lo+hi)/2
        # tcp_many: the same FK batched (the planner's source-URDF chain).
        many = tcp_many or (lambda Q: np.array([np.asarray(tcp(y), float) for y in Q]))
        m = len(at_); T = np.asarray(many(spline(np.r_[lo, mid, hi, at_])), float)
        Plo, Pmid, Phi = T[:m, :3, 3], T[m:2*m, :3, 3], T[2*m:3*m, :3, 3]
        poses = T[3*m:]
        d1 = (Phi-Plo)/(hi-lo)[:, None]; d2 = 4*(Phi-2*Pmid+Plo)/((hi-lo)**2)[:, None]
        if path.get('curved'):
            # A detach with a side step and a rounded corner (side_detach, 2026-12-10): the LIN Cartesian limits
            # along the path's own tangent (TCP speed along the path, its tangential acceleration). On a straight
            # line this is the same as along its axis; straight detaches never set ``curved``.
            norm = np.linalg.norm(d1, axis=1)
            T1[:i_split+1] = norm; T2[:i_split+1] = np.einsum('ij,ij->i', d2, d1)/np.maximum(norm, 1e-12)
        else:
            T1[:i_split+1] = d1@axis; T2[:i_split+1] = d2@axis
        speed[:i_split+1] = np.linalg.norm(d1, axis=1)
        turn = np.array([_rotation_angle(poses[k][:3, :3], poses[k+1][:3, :3]) for k in range(i_split)])
        rate[:i_split+1] = np.interp(at_, (s[:i_split]+s[1:i_split+1])/2, turn/np.diff(at_))
    return dict(s=s, i_split=i_split, positions=spline(s), q1=spline(s, 1), q2=spline(s, 2), T1=T1, T2=T2, rate=rate, tcp_speed=speed,
                samples=len(q), length=length, start=start, axis=axis, curved=bool(path.get('curved')))


def _timed(grid, tcp, velocity, acceleration, cartesian, velocity_fraction, acceleration_fraction, implementation='PYTHON'):
    vc, ac, wc = float(cartesian['velocity_m_s']), float(cartesian['acceleration_m_s2']), float(cartesian['rotation_rad_s'])
    if not (vc > 0 and ac > 0 and wc > 0):
        raise MergeUnavailable('MERGE_INVALID_CARTESIAN_LIMITS')
    s, i_split, q1, q2 = grid['s'], grid['i_split'], grid['q1'], grid['q2']; n = len(s)-1
    vmax = np.asarray(velocity, float)*velocity_fraction; amax = np.asarray(acceleration, float)*acceleration_fraction
    # The Cartesian limits are the LIN's own (never scaled down below them by the joint fractions).
    xcap = np.minimum(np.where(grid['rate'] > 1e-12, (wc/np.maximum(grid['rate'], 1e-12))**2, np.inf),
                      np.where(grid['tcp_speed'] > 1e-12, (vc/np.maximum(grid['tcp_speed'], 1e-12))**2, np.inf))
    t, x, u = _topp(s, np.c_[q1, grid['T1']], np.c_[q2, grid['T2']], np.r_[vmax, vc], np.r_[amax, ac], xcap, implementation)
    root = np.sqrt(np.maximum(x, 0.))
    v = q1*root[:, None]; a = q2*x[:, None]+q1*u[:, None]
    v[[0, -1]] = 0.; a[[0, -1]] = 0.
    count = int(min(n+1, max(grid['samples']//2, 100, int(np.ceil(t[-1]/KNOT_DT_S)))))
    index = np.unique(np.r_[np.round(np.linspace(0, n, count)).astype(int), 0, n, i_split])
    positions = grid['positions']
    points = [dict(t=float(t[i]), q=positions[i].tolist(), v=v[i].tolist(), a=a[i].tolist()) for i in index]
    knot = int(np.flatnonzero(index == i_split)[0])
    return points, dict(duration_s=float(t[-1]), split_knot=knot, split_time_s=float(t[i_split]),
                        speed_at_turn_rad_s=float(np.linalg.norm(v[i_split])), knots=len(points), index=index)


def interpolation_peaks(points, velocity, acceleration, per_interval=12):
    """Largest |v|/v_limit and |a|/a_limit of the quintic Hermite through ``points``
    (the interpolation prepare() sends), sampled inside every knot interval. An
    estimate used to choose the fractions; prepare() still checks every extremum."""
    from scipy.interpolate import BPoly
    t = np.array([p['t'] for p in points], float)
    poly = BPoly.from_derivatives(t, [[p['q'], p['v'], p['a']] for p in points])
    inner = (t[:-1, None]+np.diff(t)[:, None]*np.linspace(0., 1., per_interval+1)[None, 1:-1]).ravel()
    ts = np.r_[t, inner]
    return (float(np.max(abs(poly(ts, 1))/np.asarray(velocity, float))),
            float(np.max(abs(poly(ts, 2))/np.asarray(acceleration, float))))


def retime(path, tcp, velocity, acceleration, cartesian, fraction=.95, grid_points=None, target=.97, rounds=4, tcp_many=None,
           implementation='PYTHON'):
    """Knots (t, q, v, a) of the one-segment parametrisation of ``path`` (blended_path)
    and the knot index where the turn starts.

    The time-optimal profile switches its path acceleration abruptly; the
    quintic Hermite that prepare() sends through the knots overshoots there
    (field plans 2026-12-02: every segment needed the x1.25 send slowdown,
    i.e. the whole segment 25 % slower). Here the acceleration fraction is
    lowered instead until the interpolated peaks stay within ``target`` of the
    limits: only the speed-up and slow-down phases get longer, the cruise speed
    stays at ``fraction`` of the joint limits. Never above ``fraction``."""
    grid = path_grid(path, tcp, grid_points, tcp_many)
    vf = af = float(fraction); tries = []
    for _ in range(rounds):
        points, info = _timed(grid, tcp, velocity, acceleration, cartesian, vf, af, implementation)
        pv, pa = interpolation_peaks(points, velocity, acceleration)
        tries.append(dict(velocity_fraction=vf, acceleration_fraction=af, duration_s=info['duration_s'],
                          interpolated_peak_velocity_ratio=pv, interpolated_peak_acceleration_ratio=pa))
        if pa <= target+1e-6 and pv <= .995:
            break
        if pa > target+1e-6:
            af = af*(target-.005)/pa
        if pv > .995:
            vf = vf*.99/pv
    index = info.pop('index')
    straight = [i for i in index if i <= grid['i_split']] if grid['i_split'] > 1 else []
    deviation = (None if grid['curved'] else
                 max((_line_deviation(tcp, grid['positions'][i], grid['start'], grid['axis']) for i in straight), default=None))
    return points, dict(info, method='PATH_TOPP_JOINT_ARC_LENGTH_CARTESIAN_LIMITS_ON_STRAIGHT_PART', grid_points=len(grid['s']),
                        **({'cartesian_limits_along': 'PATH_TANGENT_CURVED_DETACH'} if grid['curved'] else {}),
                        joint_limit_fraction=fraction, velocity_fraction=vf, acceleration_fraction=af, fraction_tries=tries,
                        cartesian_limits=dict(cartesian), straight_knot_max_line_deviation_m=deviation,
                        joint_path_length_rad=grid['length'])


def _line_deviation(tcp, q, start, axis):
    r = np.asarray(tcp(q), float)[:3, 3]-start
    return float(np.linalg.norm(r-np.dot(r, axis)*axis))


def straight_path(waypoints, tcp, curved=False):
    """The whole detach LIN as a path (split at its end): the at-rest join's first part (``curved``: a detach with
    a side step and a rounded corner, Cartesian limits along its tangent)."""
    spline, lam, start, axis, length = straight_line(waypoints, tcp)
    fine = np.linspace(0., length, 4*len(lam)+1)
    joint = np.r_[0., np.cumsum(np.linalg.norm(np.diff(spline(fine), axis=0), axis=1))]
    count = max(2, int(np.ceil(joint[-1]/SAMPLE_STEP_RAD)))
    grid = np.unique(np.r_[np.interp(np.linspace(0., joint[-1], count+1), joint, fine), lam])
    grid = grid[np.r_[True, np.diff(grid) > 1e-6]]
    grid = np.r_[grid[grid < length-1e-6], length]
    samples = spline(grid)
    return dict(samples=samples, split=len(samples)-1, line_start=start.tolist(), line_axis=axis.tolist(), pull_m=length,
                **({'curved': True} if curved else {}))


def line_path(q_from, q_to):
    """A joint line as a path without a straight TCP part (split 0)."""
    return dict(samples=np.asarray(_line(np.asarray(q_from, float), np.asarray(q_to, float))), split=0,
                line_start=[0., 0., 0.], line_axis=[1., 0., 0.])


def joined_at_rest(waypoints, tcp, q_release, velocity, acceleration, cartesian, fraction=.95, tcp_many=None, implementation='PYTHON',
                   curved=False):
    """Fallback when no turn passes: the straight detach (TCP limits on it) and the
    joint line to q_release, each timed from rest to rest exactly as retime()
    times a path, joined at rest at the detach end; the knot index of the junction."""
    first, a = retime(straight_path(waypoints, tcp, curved), tcp, velocity, acceleration, cartesian, fraction, tcp_many=tcp_many,
                      implementation=implementation)
    qe = np.asarray(first[-1]['q'], float)
    second, b = retime(line_path(qe, q_release), tcp, velocity, acceleration, cartesian, fraction, implementation=implementation)
    offset = first[-1]['t']
    points = first+[dict(p, t=float(p['t'])+offset) for p in second[1:]]
    return points, dict(method='STRAIGHT_DETACH_THEN_JOINT_LINE_EACH_PATH_TOPP_JOINED_AT_REST', knots=len(points),
                        duration_s=float(points[-1]['t']), split_knot=len(first)-1, split_time_s=float(offset),
                        speed_at_turn_rad_s=0., detach_timing=a, transfer_timing=b)


def split_state(collision_path, q_split, tolerance=1e-9):
    """Index of the probe state at the turn's knot (prepare() keeps every knot as a probe state)."""
    path = np.asarray(collision_path, float)
    k = int(np.argmin(np.max(abs(path-np.asarray(q_split, float)), axis=1)))
    if float(np.max(abs(path[k]-np.asarray(q_split, float)))) > tolerance or not 0 < k < len(path)-1:
        raise MergeUnavailable('MERGE_TURN_KNOT_NOT_A_PROBE_STATE')
    return k
