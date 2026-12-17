"""Through-via motion without the stop (user report 2026-12-01: "接近段和携箱返回段都分成了两段，
不连贯").

An approach or loaded return planned through via points is, until now, two (or
three) Pilz PTP legs joined at rest: the arm decelerates to zero at every via
and starts again. ``via_blend={mode: BLEND_THROUGH_VIAS, ...}`` (configured only;
off by default since the user decision 2026-12-02 "关掉圆角过渡")
replaces each corner of the joint-space polyline start -> via(s) -> goal by a
quadratic Bezier arc that starts ``fraction`` of the shorter adjacent leg before
the via and ends the same fraction after it (tangent-continuous, inside the
corner), and gives the whole path a time-optimal parametrisation in joint-space
arc length within ``joint_limit_fraction`` of the execution joint limits,
starting and ending at rest - the arm passes the via without stopping.

The blended path leaves the two screened joint lines inside the corner, so it is
checked first as one path (the native ``validate`` of the dense samples, the
same request as the joint-line screen); fractions are tried in decreasing order
and when none passes the legs stay joined at rest as before. The planned
segment then gets the unchanged prepare() and the mandatory full sent-path
audit. Display, thresholds and limits are unchanged.
"""
from __future__ import annotations

import numpy as np
from scipy.interpolate import CubicSpline

MODE = 'BLEND_THROUGH_VIAS'
FRACTIONS = (.4, .2, .1)                  # implementer's values pending user review
SAMPLE_STEP_RAD = np.deg2rad(.5)          # dense path samples (largest joint change between two)


class BlendUnavailable(ValueError):
    pass


def policy(site):
    """The validated via_blend policy, or None (DISABLED)."""
    value = (site or {}).get('via_blend')
    if value is None:
        # Off unless configured (user decision 2026-12-02 "关掉圆角过渡": rounding
        # the corner of a two-leg segment treats the symptom, not the cause).
        return None
    if not isinstance(value, dict) or value.get('mode') not in ('DISABLED', MODE):
        raise ValueError('VIA_BLEND_INVALID: mode DISABLED|' + MODE)
    if value['mode'] == 'DISABLED':
        return None
    fractions = value.get('fractions', list(FRACTIONS))
    if (not isinstance(fractions, list) or not fractions
            or any(type(f) not in (int, float) or not 0 < f <= .5 for f in fractions)):
        raise ValueError('VIA_BLEND_FRACTIONS_INVALID: 0 < f <= 0.5')
    # without_blend (user 2026-12-17 "用a", after 2026-12-10 "到后倒点停一下，这不可接受"): JOIN_AT_REST (absent,
    # unchanged) keeps the legs joined at rest when no rounded corner passes its screen; NOT_USED drops the via path
    # instead (the direct request and its fallbacks follow), so the arm never stops at a via.
    without = value.get('without_blend', 'JOIN_AT_REST')
    if without not in ('JOIN_AT_REST', 'NOT_USED') or not set(value) <= {'mode', 'fractions', 'without_blend', 'basis'}:
        raise ValueError('VIA_BLEND_INVALID: without_blend JOIN_AT_REST|NOT_USED')
    return dict(mode=MODE, fractions=[float(f) for f in fractions], without_blend=without)


def _line(a, b):
    n = max(1, int(np.ceil(np.max(np.abs(b - a)) / SAMPLE_STEP_RAD)))
    return [a + (b - a) * k / n for k in range(n + 1)]


def blended_path(knots, fraction):
    """Dense joint samples of the polyline ``knots`` with every interior corner
    rounded by a quadratic Bezier (control point = the via). Returns (samples,
    info) with the largest joint-space distance of the arc from its via."""
    K = [np.asarray(k, float) for k in knots]
    if len(K) < 3:
        raise BlendUnavailable('VIA_BLEND_NEEDS_A_VIA')
    starts, ends = [K[0]], []
    deviations = []
    for i in range(1, len(K) - 1):
        a, v, b = K[i - 1], K[i], K[i + 1]
        la, lb = np.linalg.norm(v - a), np.linalg.norm(b - v)
        if la < 1e-9 or lb < 1e-9:
            raise BlendUnavailable('VIA_BLEND_ZERO_LENGTH_LEG')
        d = fraction * min(la, lb)
        p1, p2 = v + (a - v) * d / la, v + (b - v) * d / lb
        ends.append(p1); starts.append(p2)
        deviations.append((p1, v, p2))
    ends.append(K[-1])
    samples = []
    for k, (s, e) in enumerate(zip(starts, ends)):
        line = _line(s, e)
        samples += line if not samples else line[1:]
        if k < len(deviations):
            p1, v, p2 = deviations[k]
            n = max(8, int(np.ceil(max(np.max(np.abs(v - p1)), np.max(np.abs(p2 - v))) * 2 / SAMPLE_STEP_RAD)))
            t = np.linspace(0., 1., n + 1)[1:]
            arc = [(1 - x) ** 2 * p1 + 2 * (1 - x) * x * v + x ** 2 * p2 for x in t]
            samples += arc
    peak = [float(np.linalg.norm(.25 * (2 * v - p1 - p2))) for p1, v, p2 in deviations]
    return np.asarray(samples), dict(fraction=float(fraction), samples=len(samples),
                                     corner_offset_rad=peak, corner_offset_deg_max=float(np.degrees(max(peak))))


def retime_joint_path(samples, velocity, acceleration, fraction=.95, grid_points=None):
    """Knots (t, q, v, a) of the time-optimal parametrisation of the joint path
    ``samples`` in joint-space arc length, every joint within ``fraction`` of
    ``velocity`` / ``acceleration``, at rest at both ends."""
    q = np.asarray(samples, float)
    step = np.linalg.norm(np.diff(q, axis=0), axis=1)
    keep = np.r_[True, step > 1e-12]
    q = q[keep]
    if len(q) < 2:
        raise BlendUnavailable('VIA_BLEND_PATH_TOO_SHORT')
    sigma = np.r_[0., np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    length = float(sigma[-1])
    spline = CubicSpline(sigma, q, axis=0)
    n = int(grid_points or min(6000, max(600, 4 * len(q))))
    s = np.linspace(0., length, n + 1); d = np.diff(s)
    q1 = spline(s, 1); q2 = spline(s, 2)
    vmax = np.asarray(velocity, float) * fraction; amax = np.asarray(acceleration, float) * fraction
    small = abs(q1) < 1e-12
    with np.errstate(divide='ignore', invalid='ignore'):
        alpha = np.where(small, -np.inf, -amax / abs(q1)); gamma = -alpha
        beta = np.where(small, 0., -q2 / q1)
        zero_q1 = np.where(small & (abs(q2) > 1e-12), amax / np.maximum(abs(q2), 1e-300), np.inf).min(axis=1)
        speed = np.min(np.where(small, np.inf, vmax / abs(q1)), axis=1)
    slope = beta[:, :, None] - beta[:, None, :]; gap = gamma[:, None, :] - alpha[:, :, None]
    with np.errstate(divide='ignore', invalid='ignore'):
        pair = np.where((slope > 0) & np.isfinite(gap), gap / np.where(slope > 0, slope, 1.), np.inf)
    xmax = np.minimum(np.minimum(speed ** 2, zero_q1), pair.reshape(n + 1, -1).min(axis=1))
    if not np.all(np.isfinite(xmax)) or np.any(xmax < 0):
        raise BlendUnavailable('VIA_BLEND_UNBOUNDED_SPEED')
    A, B, G = alpha.tolist(), beta.tolist(), gamma.tolist()
    k = [0.] * (n + 1)
    for i in range(n - 1, -1, -1):
        best = float(xmax[i]); two = 2 * d[i]; nxt = k[i + 1]
        for a_, b_ in zip(A[i], B[i]):
            if a_ == -np.inf:
                continue
            coef = 1. + two * b_
            if coef > 0:
                best = min(best, (nxt - two * a_) / coef)
        k[i] = max(best, 0.)
    x = np.zeros(n + 1); u = np.zeros(n)
    for i in range(n):
        hi = min(g_ + b_ * x[i] for g_, b_ in zip(G[i], B[i]))
        x[i + 1] = max(0., min(k[i + 1], x[i] + 2 * d[i] * hi))
        u[i] = (x[i + 1] - x[i]) / (2 * d[i])
    x[-1] = 0.
    root = np.sqrt(np.maximum(x, 0.))
    den = root[:-1] + root[1:]
    if np.any(den <= 0):
        raise BlendUnavailable('VIA_BLEND_STALLED')
    t = np.r_[0., np.cumsum(2 * d / den)]
    accel = np.r_[u, 0.]
    v = q1 * root[:, None]; a = q2 * x[:, None] + q1 * accel[:, None]
    v[[0, -1]] = 0.; a[[0, -1]] = 0.
    positions = spline(s)
    count = int(min(n + 1, max(len(q) // 4, 80, int(np.ceil(t[-1] / .05)))))
    index = np.unique(np.r_[np.round(np.linspace(0, n, count)).astype(int), 0, n])
    points = [dict(t=float(t[i]), q=positions[i].tolist(), v=v[i].tolist(), a=a[i].tolist()) for i in index]
    return points, dict(method='PATH_TOPP_CUBIC_SPLINE_IN_JOINT_ARC_LENGTH', grid_points=n + 1, knots=len(points),
                        duration_s=float(t[-1]), joint_path_length_rad=length, joint_limit_fraction=fraction)
