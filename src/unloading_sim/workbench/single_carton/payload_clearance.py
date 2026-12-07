"""Carried-carton clearance to the registered site layout (user request 2026-12-01:
"加入携箱段箱子离挡板至少2cm，如果轨迹规划不出来，再减少至1cm").

``loaded_payload_layout_clearance={mode: PREFERRED_THEN_MINIMUM, preferred_m,
minimum_m, basis}`` (field configuration). After a loaded return / transfer
segment is planned, every sent state is checked: the full carried envelope
(the attached box the planner uses, flange * attachment, envelope size) against
every STEP layout object of the task world (category ``site_layout_cad``,
oriented boxes - the same geometry the collision checks use). The exact
box-box distance comes from GJK on the corner sets. States are checked
whenever the envelope corners moved 1 mm since the last checked state, so the
reported clearance is a lower bound (minimum checked distance minus 1 mm).

The planner keeps a segment reaching ``preferred_m``; one reaching only
``minimum_m`` is kept as a fallback while the remaining loaded-return options
are tried, and used only when none reaches ``preferred_m``. Below
``minimum_m`` the segment is rejected like any other loaded-return failure.
Every existing collision rule, clearance and audit is unchanged; this only
adds a requirement.
"""
from __future__ import annotations

import numpy as np

MODE = 'PREFERRED_THEN_MINIMUM'
STEP_M = 0.001                 # corner displacement between checked states
LAYOUT_CATEGORY = 'site_layout_cad'


def policy(config):
    """The validated policy, or None (absent / DISABLED)."""
    value = (config or {}).get('loaded_payload_layout_clearance')
    if value is None:
        return None
    if not isinstance(value, dict) or value.get('mode') not in ('DISABLED', MODE):
        raise ValueError('LOADED_PAYLOAD_LAYOUT_CLEARANCE_INVALID: mode DISABLED|' + MODE)
    if value['mode'] == 'DISABLED':
        return None
    if set(value) - {'mode', 'preferred_m', 'minimum_m', 'carton_size_m', 'basis'} or not str(value.get('basis', '')).strip():
        raise ValueError('LOADED_PAYLOAD_LAYOUT_CLEARANCE_INVALID: {mode, preferred_m, minimum_m, carton_size_m, basis}')
    carton = value.get('carton_size_m')
    if carton is not None and (not isinstance(carton, (list, tuple)) or len(carton) != 3
                               or any(type(x) not in (int, float) or not np.isfinite(x) or not .02 <= x <= .6 for x in carton)
                               or carton[0] < carton[1]):
        raise ValueError('LOADED_PAYLOAD_LAYOUT_CLEARANCE_INVALID: carton_size_m [face long, face short, depth] 0.02-0.6 m')
    p, m = value.get('preferred_m'), value.get('minimum_m')
    if (type(p) not in (int, float) or type(m) not in (int, float) or not np.isfinite(p) or not np.isfinite(m)
            or not 0. < m <= p <= .1):
        raise ValueError('LOADED_PAYLOAD_LAYOUT_CLEARANCE_INVALID: 0 < minimum_m <= preferred_m <= 0.1 m')
    return dict(mode=MODE, preferred_m=float(p), minimum_m=float(m), basis=str(value['basis']),
                carton_size_m=None if carton is None else [float(x) for x in carton])


def checked_size_index(uncertainty):
    """The thickness check's per-axis carton-type index (missing_boundary_policy.thickness_check, task
    2026-12-07 section 3), or None when the check is off or found no carton type."""
    check = (uncertainty or {}).get('thickness_check') or {}
    if check.get('result') in (None, 'CARTON_SIZE_MISMATCH'):
        return None
    order = check.get('size_index_per_axis')
    return list(order) if isinstance(order, list) and sorted(order) == [0, 1, 2] else None


def carried_box(attachment, envelope_size, face_normal_world, target_pose, carton_size, size_index=None):
    """The box the clearance is judged on (user decision 2026-12-01 "离障检查按真实箱子尺寸
    177×134×113 来算"): with ``carton_size`` [face long, face short, depth] the
    real carton replaces the envelope - its gripped front face on the
    envelope's front face (the measured face), centred in the face plane, the
    depth going back from it; the larger in-face envelope side takes the long
    side. Without it, the envelope itself. ``size_index`` (thickness check on,
    task 2026-12-07 section 3): the per-axis assignment of the measured box
    (index into [length, width, height] = [face long, face short, depth]) instead
    of "the depth on the face normal". Returns (attachment, size)."""
    A = np.asarray(attachment, float); size = np.asarray(envelope_size, float)
    if carton_size is None:
        return A, size
    R = np.asarray(target_pose, float)[:3, :3]; local = R.T @ np.asarray(face_normal_world, float)
    axis = int(np.argmax(np.abs(local))); sign = float(np.sign(local[axis]))
    if size_index is not None:
        real = np.array([float(carton_size[k]) for k in size_index])
        shift = np.eye(4); shift[axis, 3] = sign * (size[axis] - real[axis]) / 2      # front faces coincide
        return A @ shift, real
    others = sorted((i for i in range(3) if i != axis), key=lambda i: -size[i])
    real = np.empty(3); real[axis] = carton_size[2]; real[others[0]] = carton_size[0]; real[others[1]] = carton_size[1]
    shift = np.eye(4); shift[axis, 3] = sign * (size[axis] - real[axis]) / 2      # front faces coincide
    return A @ shift, real


def box_corners(pose, size):
    T = np.asarray(pose, float); h = np.asarray(size, float) / 2
    signs = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    return (T[:3, :3] @ (signs * h).T).T + T[:3, 3]


def _closest_on_simplex(S):
    """Point of the convex hull of S (1-4 points) nearest the origin and the subset defining it."""
    best = None
    n = len(S)
    if n == 4:
        # Origin inside the tetrahedron -> distance 0.
        M = np.column_stack((S[1] - S[0], S[2] - S[0], S[3] - S[0]))
        if abs(np.linalg.det(M)) > 1e-18:
            lam = np.linalg.solve(M, -S[0])
            if np.all(lam >= -1e-12) and lam.sum() <= 1 + 1e-12:
                return np.zeros(3), list(range(4))
    for mask in range(1, 1 << n):
        idx = [i for i in range(n) if mask >> i & 1]
        if len(idx) == 4:
            continue
        P = S[idx]
        if len(idx) == 1:
            x, w = P[0], np.ones(1)
        else:
            # Affine projection of the origin: x = P0 + D w', minimise |x|.
            D = (P[1:] - P[0]).T
            G = D.T @ D
            if abs(np.linalg.det(G)) < 1e-18:
                continue
            wp = np.linalg.solve(G, -D.T @ P[0])
            w = np.r_[1 - wp.sum(), wp]
            if np.any(w < -1e-12):
                continue
            x = P[0] + D @ wp
        d = float(x @ x)
        if best is None or d < best[0] - 1e-18:
            best = (d, x, idx)
    return best[1], best[2]


def convex_distance(A, B, max_iter=64):
    """Euclidean distance between the convex hulls of point sets A and B (0 when they intersect). GJK."""
    A = np.asarray(A, float); B = np.asarray(B, float)
    support = lambda d: A[np.argmax(A @ d)] - B[np.argmax(B @ -d)]
    v = A[0] - B[0]
    S = np.array([v])
    for _ in range(max_iter):
        if v @ v < 1e-24:
            return 0.
        w = support(-v)
        if v @ v - v @ w <= 1e-12 * max(1., v @ v):
            return float(np.linalg.norm(v))
        S = np.vstack([S, w])
        v, keep = _closest_on_simplex(S)
        S = S[keep]
        if len(S) == 4 and v @ v < 1e-24:
            return 0.
    return float(np.linalg.norm(v))


def layout_boxes(world):
    out = []
    for o in world or ():
        if o.get('category') == LAYOUT_CATEGORY and 'pose' in o and 'size' in o:
            c = box_corners(o['pose'], o['size'])
            out.append(dict(id=o['id'], name=o.get('name'), corners=c, lo=c.min(0), hi=c.max(0)))
    return out


def check(states, payload_pose, size, world, threshold_m, poses=None, implementation='PYTHON'):
    """Lower bound of the carried envelope's distance to the layout over ``states``.

    ``payload_pose(q)`` returns the 4x4 world pose of the carried envelope;
    ``poses`` (N x 4 x 4), when given, are those poses already computed for
    every state (batched FK), used instead of calling it.
    ``implementation`` NATIVE_LIBRARY (switch payload_layout_implementation,
    task 2026-12-03 5e): the same loop in C++ (native_kernels, src/payload_clearance.h).
    Returns dict(min_lower_bound_m, nearest, at_state, checked, states, step_m).
    """
    layout = layout_boxes(world)
    result = dict(min_lower_bound_m=None, nearest=None, at_state=None, checked=0, states=len(states), step_m=STEP_M,
                  layout_objects=len(layout), method='GJK_BOX_BOX_EVERY_1_MM_CORNER_DISPLACEMENT')
    if not layout or not len(states):
        return result
    if implementation == 'NATIVE_LIBRARY':
        from . import native_kernels
        if poses is None:
            poses = np.asarray([payload_pose(q) for q in states], float)
        best, box, state, checked, identity = native_kernels.payload_layout_check(poses, size, layout, threshold_m, STEP_M)
        result.update(checked=int(checked), implementation=dict(name='NATIVE_LIBRARY', library=identity))
        if np.isfinite(best):
            result.update(min_lower_bound_m=max(0., best - STEP_M), nearest=dict(id=layout[box]['id'], name=layout[box]['name']),
                          at_state=int(state))

        def same(a, b):
            if (a['nearest'], a['at_state'], a['checked']) != (b['nearest'], b['at_state'], b['checked']):
                return False
            if (a['min_lower_bound_m'] is None) != (b['min_lower_bound_m'] is None):
                return False
            return a['min_lower_bound_m'] is None or abs(a['min_lower_bound_m'] - b['min_lower_bound_m']) < 1e-9
        native_kernels.verify('payload_layout', ('RESULT', result),
                              lambda: check(states, payload_pose, size, world, threshold_m, poses=poses), same)
        return result
    last = None; best = np.inf
    n = len(states)
    for i, q in enumerate(states):
        corners = box_corners(payload_pose(q) if poses is None else poses[i], size)
        if last is not None and i != n - 1 and np.max(np.linalg.norm(corners - last, axis=1)) < STEP_M:
            continue
        last = corners; result['checked'] += 1
        lo, hi = corners.min(0), corners.max(0)
        for b in layout:
            gap = float(np.linalg.norm(np.maximum(0., np.maximum(b['lo'] - hi, lo - b['hi']))))
            if gap >= min(best, threshold_m + .05):
                continue
            d = convex_distance(corners, b['corners'])
            if d < best:
                best = d; result.update(nearest=dict(id=b['id'], name=b['name']), at_state=i)
    if np.isfinite(best):
        result['min_lower_bound_m'] = max(0., best - STEP_M)
    return result
