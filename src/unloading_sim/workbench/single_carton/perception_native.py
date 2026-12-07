"""Box recovery kernels in C++ (round 4 task 2.2, user decision D12 2026-12-06).

``libm710_perception.so`` from the configured native install prefix (``M710_MOVEIT_INSTALL_PREFIX``, the
same rule as libm710_prepare / libm710_kernels), through ctypes: the interpreter lock is released during a
call, the library carries an interface version, and the first use in a process runs a self-test against
the Python reference; any difference refuses the library (NATIVE_PERCEPTION_SELF_TEST_FAILED), never a
silent fallback. Used only with ``box_recovery_implementation: NATIVE_LIBRARY`` (box_recovery_options).

Kernels (interface 2):
- ``ransac_best(fit, triplets, residual_m)``: the inner RANSAC loop of geometry._visible_planes for one
  outer iteration (the 180 triplets drawn in Python by the unchanged numpy Generator calls); returns the
  best triplet's inlier mask (numpy bool array), or None when every triplet is degenerate. Bitwise
  identical to the Python loop (decisions are integer counts and a boolean mask: any difference is a
  mismatch). ``ECO65_VERIFY_BOX_RECOVERY=1`` additionally runs the Python loop on every call.
- ``free_witnesses(points, normal, s, margin, guard, t, R, queries)`` (interface 2): the whole-image part of
  measured_envelope.plane_free_witnesses (ray/plane crossing, free test, 2 px erosion, face-local
  coordinates, the first extreme witness per boundary); bitwise identical (numpy's (H,W,3)@(3,) and @(3,3)
  kernels reproduced as measured; the self-test runs the original function at the field image size).
"""
import ctypes
import hashlib
import os
import threading
from pathlib import Path

import numpy as np

ABI_VERSION = 2
LOCK = threading.RLock()   # load() runs the witness self-test, which calls free_witnesses() in the same thread
_STATE = {}
STATS = dict(calls=0, verified=0, mismatches=0)


def library_path():
    prefix = os.environ.get('M710_MOVEIT_INSTALL_PREFIX') or str(Path(__file__).resolve().parents[4] / 'install' / 'moveit')
    return Path(prefix) / 'lib' / 'libm710_perception.so'


def python_best(fit, triplets, residual_m):
    """The reference: the original loop of _visible_planes on given triplets (same expressions)."""
    best = None
    for i, j, k in triplets:
        a, b, c = fit[[i, j, k]]
        n = np.cross(b - a, c - a); length = np.linalg.norm(n)
        if length < 1e-9:
            continue
        n /= length; inliers = abs((fit - a) @ n) <= residual_m
        if best is None or inliers.sum() > best.sum():
            best = inliers
    return best


def _native(lib, fit, triplets, residual_m):
    fit = np.ascontiguousarray(fit, dtype=np.float64)
    tri = np.ascontiguousarray(triplets, dtype=np.int64).reshape(-1, 3)
    if fit.ndim != 2 or fit.shape[1] != 3:
        raise ValueError('NATIVE_PERCEPTION_FIT_SHAPE')
    mask = np.zeros(len(fit), np.uint8); count = ctypes.c_int64(-1)
    best = lib.eco65_ransac_best_plane(fit.ctypes.data_as(ctypes.c_void_p), len(fit), tri.ctypes.data_as(ctypes.c_void_p),
                                       len(tri), float(residual_m), mask.ctypes.data_as(ctypes.c_void_p), ctypes.byref(count))
    if best == -2:
        raise ValueError('NATIVE_PERCEPTION_TRIPLET_INDEX_OUT_OF_RANGE')
    return None if best < 0 else mask.astype(bool)


def _free_witnesses(lib, points, normal, s, margin, guard, t, R, queries):
    p = np.ascontiguousarray(points, dtype=np.float64)
    if p.ndim != 3 or p.shape[2] != 3:
        raise ValueError('NATIVE_PERCEPTION_POINTS_SHAPE')
    nq = len(queries)
    qi = np.ascontiguousarray([[int(a), int(o), int(sg)] for a, o, sg, _, _, _ in queries], dtype=np.int32).reshape(-1, 3)
    qd = np.ascontiguousarray([[float(lo), float(hi), float(e)] for _, _, _, lo, hi, e in queries], dtype=np.float64).reshape(-1, 3)
    ri = np.zeros((nq, 4), np.int64); rd = np.zeros((nq, 5), np.float64)
    n = np.ascontiguousarray(normal, dtype=np.float64); tt = np.ascontiguousarray(t, dtype=np.float64)
    RR = np.ascontiguousarray(R, dtype=np.float64)
    lib.eco65_plane_free_witnesses(p.ctypes.data_as(ctypes.c_void_p), p.shape[0], p.shape[1], n.ctypes.data_as(ctypes.c_void_p),
                                   float(s), float(margin), int(guard), tt.ctypes.data_as(ctypes.c_void_p),
                                   RR.ctypes.data_as(ctypes.c_void_p), qi.ctypes.data_as(ctypes.c_void_p),
                                   qd.ctypes.data_as(ctypes.c_void_p), nq, ri.ctypes.data_as(ctypes.c_void_p),
                                   rd.ctypes.data_as(ctypes.c_void_p))
    return [(int(ri[k, 0]), bool(ri[k, 1]), int(ri[k, 2]), int(ri[k, 3]), float(rd[k, 0]), float(rd[k, 1]),
             (float(rd[k, 2]), float(rd[k, 3]), float(rd[k, 4]))) for k in range(nq)]


def _witness_case(rng, h=480, w=640):
    """A field-sized RGB-D frame: a carton face in front of a farther background, holes, stereo shadow band."""
    fx = 380. + rng.normal() * 5
    ys, xs = np.mgrid[0:h, 0:w]
    ray = np.dstack(((xs - w / 2) / fx, (ys - h / 2) / fx, np.ones((h, w))))
    depth = np.full((h, w), 1.6 + rng.normal() * .1)
    x0, x1, y0, y1 = sorted(rng.integers(100, 540, 2)), None, *sorted(rng.integers(80, 400, 2))
    x0, x1 = x0
    depth[y0:y1, x0:x1] = 1.0 + rng.normal() * .05 + (xs[y0:y1, x0:x1] - x0) * rng.normal() * 1e-4
    depth[rng.random((h, w)) < .02] = np.nan
    depth[:, x0 - 6:x0] = 0.
    points = ray * depth[..., None]
    angle = rng.normal(size=3) * .2
    from scipy.spatial.transform import Rotation
    T = np.eye(4); T[:3, :3] = Rotation.from_rotvec(angle).as_matrix(); T[:3, 3] = [((x0 + x1) / 2 - w / 2) / fx, ((y0 + y1) / 2 - h / 2) / fx, 1.04]
    half = np.array([(x1 - x0) / fx / 2, (y1 - y0) / fx / 2, .05])
    return points, T, -half, half, np.abs(rng.normal(size=3)) * .003 + .001


def witness_self_test(cases=6, seed=20261207):
    """The original plane_free_witnesses (PYTHON) against the native one on field-sized frames, every face axis."""
    from .measured_envelope import IMPLEMENTATION, plane_free_witnesses
    rng = np.random.default_rng(seed); failures = 0; compared = 0
    for _ in range(cases):
        points, T, lo, hi, pad = _witness_case(rng)
        for axis, position in ((2, hi[2]), (0, hi[0]), (1, lo[1])):
            out = {}
            for impl in ('PYTHON', 'NATIVE_LIBRARY'):
                token = IMPLEMENTATION.set(impl)
                try:
                    out[impl] = plane_free_witnesses(points, T, axis, position, lo, hi, pad)
                finally:
                    IMPLEMENTATION.reset(token)
            compared += 1
            if repr(out['PYTHON']) != repr(out['NATIVE_LIBRARY']):
                failures += 1
    return dict(cases=compared, failures=failures, comparison='BITWISE_EQUAL_WITNESS_RECORDS' if not failures else 'DIFFERENT')


def _same(a, b):
    return (a is None and b is None) or (a is not None and b is not None and a.dtype == b.dtype and np.array_equal(a, b))


def self_test(lib, cases=48, seed=20261206):
    """Random fits shaped like the field ones (a dominant plane, a second face, noise, near-degenerate
    triplets, points exactly at the residual); every case bitwise equal or the library is refused."""
    rng = np.random.default_rng(seed)
    failures = 0
    for case in range(cases):
        n = int(rng.integers(50, 6001))
        normal = rng.normal(size=3); normal /= np.linalg.norm(normal)
        u = np.cross(normal, [1., 0., 0.]); u /= np.linalg.norm(u); v = np.cross(normal, u)
        centre = rng.normal(size=3) * .2 + [0., 0., 1.2]
        uv = rng.uniform(-.15, .15, size=(n, 2))
        fit = centre + uv[:, :1] * u + uv[:, 1:] * v + rng.normal(scale=rng.choice([.0005, .002, .004]), size=(n, 1)) * normal
        if case % 3 == 0:   # a second face
            k = n // 3
            fit[:k] = centre + rng.uniform(-.15, .15, size=(k, 1)) * u + rng.uniform(0, .1, size=(k, 1)) * normal
        residual = float(rng.choice([.002, .003, .004]))
        if case % 4 == 1:   # points exactly at the plane distance boundary of a triplet
            fit[3:6] = fit[0] + residual * normal
        tri = np.array([rng.choice(n, 3, replace=False) for _ in range(180)], dtype=np.int64)
        if case % 5 == 2:   # degenerate triplets (collinear, duplicate coordinates)
            fit[tri[0, 1]] = fit[tri[0, 0]]; fit[tri[1, 2]] = 2 * fit[tri[1, 1]] - fit[tri[1, 0]]
        if case == cases - 1:   # every triplet degenerate -> None
            fit = np.repeat(fit[:1], n, axis=0)
        if not _same(_native(lib, fit, tri, residual), python_best(fit, tri, residual)):
            failures += 1
    # Boundary cases: the residual exactly at one point's numpy distance and one ulp below it, so that a
    # last-bit difference in the normal or in any distance changes the mask.
    boundary = 0
    for case in range(256):
        n = int(rng.integers(20, 400))
        fit = rng.normal(size=(n, 3)) * rng.choice([.01, .1, 1.]) + rng.normal(size=3)
        i, j, k = rng.choice(n, 3, replace=False)
        a, b, c = fit[[i, j, k]]; nn = np.cross(b - a, c - a); length = np.linalg.norm(nn)
        if length < 1e-9:
            continue
        nn = nn / length; d = abs((fit - a) @ nn); r = float(d[int(rng.integers(n))])
        tri = np.array([[i, j, k]], np.int64)
        for residual in (r, float(np.nextafter(r, 0.))):
            boundary += 1
            if not _same(_native(lib, fit, tri, residual), python_best(fit, tri, residual)):
                failures += 1
    return dict(cases=cases, boundary_cases=boundary, failures=failures,
                comparison='BITWISE_EQUAL_BOOLEAN_MASK' if not failures else 'DIFFERENT')


def load():
    """The library, its identity and the self-test result; raises (fail closed) when unusable."""
    path = library_path()
    with LOCK:
        cached = _STATE.get(str(path))
        if cached is not None:
            if cached.get('error'):
                raise RuntimeError(cached['error'])
            return cached
        state = dict(path=str(path))
        try:
            if not path.is_file():
                raise RuntimeError(f'NATIVE_PERCEPTION_LIBRARY_MISSING:{path}')
            lib = ctypes.CDLL(str(path))
            lib.eco65_perception_abi_version.restype = ctypes.c_int
            version = int(lib.eco65_perception_abi_version())
            if version < ABI_VERSION:
                raise RuntimeError(f'NATIVE_PERCEPTION_ABI_TOO_OLD:{version}<{ABI_VERSION}')
            lib.eco65_ransac_best_plane.restype = ctypes.c_int64
            lib.eco65_ransac_best_plane.argtypes = [ctypes.c_void_p, ctypes.c_int64, ctypes.c_void_p, ctypes.c_int64,
                                                    ctypes.c_double, ctypes.c_void_p, ctypes.POINTER(ctypes.c_int64)]
            lib.eco65_plane_free_witnesses.restype = None
            lib.eco65_plane_free_witnesses.argtypes = [ctypes.c_void_p, ctypes.c_int64, ctypes.c_int64, ctypes.c_void_p, ctypes.c_double,
                                                       ctypes.c_double, ctypes.c_int32, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
                                                       ctypes.c_void_p, ctypes.c_int32, ctypes.c_void_p, ctypes.c_void_p]
            test = self_test(lib)
            state.update(lib=lib)   # the witness self-test calls through free_witnesses()
            _STATE[str(path)] = state
            witness = witness_self_test() if not test['failures'] else None
            _STATE.pop(str(path), None)
            if test['failures'] or (witness and witness['failures']):
                raise RuntimeError(f'NATIVE_PERCEPTION_SELF_TEST_FAILED:{dict(ransac=test, witnesses=witness)}')
            test = dict(test, witnesses=witness)
            state.update(lib=lib, abi_version=version, sha256=hashlib.sha256(path.read_bytes()).hexdigest(), self_test=test)
        except Exception as error:
            state['error'] = f'{type(error).__name__}: {error}' if not str(error).startswith('NATIVE_PERCEPTION') else str(error)
            _STATE[str(path)] = state
            raise RuntimeError(state['error']) from error
        _STATE[str(path)] = state
        return state


def identity():
    """For the observation record: path, SHA-256, interface version, self-test (loads if needed)."""
    s = load()
    return dict(path=s['path'], sha256=s['sha256'], abi_version=s['abi_version'], self_test=s['self_test'],
                kernels=['ransac_best_plane', 'plane_free_witnesses'])


def ransac_best(fit, triplets, residual_m):
    lib = load()['lib']
    out = _native(lib, fit, triplets, residual_m)
    verify = os.environ.get('ECO65_VERIFY_BOX_RECOVERY') == '1'
    with LOCK:
        STATS['calls'] += 1
    if verify:
        reference = python_best(np.asarray(fit), triplets, residual_m)
        same = _same(out, reference)
        with LOCK:
            STATS['verified'] += 1
            if not same:
                STATS['mismatches'] += 1
        if not same:
            raise ValueError('NATIVE_PERCEPTION_MISMATCH:ransac_best_plane')
    return out


def free_witnesses(points, normal, s, margin, guard, t, R, queries):
    """[(count, found, y, x, value, z, (local0, local1, local2)) per query] - see _plane_free_witnesses_native."""
    with LOCK:
        cached = _STATE.get(str(library_path()))
    lib = cached['lib'] if cached is not None and cached.get('lib') is not None else load()['lib']
    with LOCK:
        STATS['calls'] += 1
    return _free_witnesses(lib, points, normal, s, margin, guard, t, R, queries)
