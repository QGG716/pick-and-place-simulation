"""Equal to rounding (round 3 user decision D9 2026-12-06 "切片这项工作继续做，按'到舍入相同'").

The native slices, the box recovery in C++ and their verification modes compare with the Python
reference to these tolerances; decisions, labels, structure and every non-number must be identical:

- sent points / joint values: |dq| <= 1e-12 rad (SENT_RAD);
- segment durations and every time: <= 1e-9 s (DURATION_S); the time derivatives that come with a
  retimed knot (velocity, acceleration, path speed) use the same 1e-9 (implementer's value: a last-bit
  time difference is amplified by 1/dt there);
- carton geometry: position and size <= 1e-9 m, orientation <= 1e-9 rad (BOX_M, BOX_RAD).

``compare`` walks two values (dicts, lists, tuples, numpy arrays, numbers, strings) and reports
whether they are bitwise identical, whether they agree within the tolerances, the largest numeric
difference and where. Anything but a number must be equal; a structural difference (keys, lengths,
types, NaN on one side only) is never within tolerance.
"""
from __future__ import annotations

import math

import numpy as np

SENT_RAD = 1e-12
DURATION_S = 1e-9
DERIVATIVE = 1e-9
BOX_M = 1e-9
BOX_RAD = 1e-9

# Keys whose numbers (and everything below them) are times or time derivatives.
TIME_KEYS = frozenset({'t', 'v', 'a', 'u', 'x', 'time_s', 'times', 'speed', 'velocity', 'acceleration'})


def key_tolerance(key, default):
    """The tolerance for the subtree under ``key``: times (names 't', '*_s', ...) 1e-9, else ``default``."""
    if not isinstance(key, str):
        return default
    if key in TIME_KEYS or key.endswith('_s') or key.endswith('_rad_s') or key.endswith('_rad_s2') or 'duration' in key:
        return DURATION_S
    return default


class Result:
    __slots__ = ('bitwise', 'within', 'max_abs', 'where', 'structural', 'tolerance_at_worst')

    def __init__(self):
        self.bitwise = True; self.within = True; self.max_abs = 0.; self.where = None; self.structural = None
        self.tolerance_at_worst = None

    def as_dict(self):
        return dict(bitwise=self.bitwise, within_tolerance=self.within, max_abs_difference=self.max_abs, where=self.where,
                    structural_difference=self.structural, tolerance_at_worst=self.tolerance_at_worst)

    @property
    def status(self):
        return 'BITWISE_EQUAL' if self.bitwise else 'WITHIN_TOLERANCE' if self.within else 'MISMATCH'


def _structural(r, path, what):
    r.bitwise = False; r.within = False
    if r.structural is None:
        r.structural = f'{path or "<root>"}: {what}'


def _numbers(r, a, b, tol, path):
    a = np.asarray(a, dtype=float); b = np.asarray(b, dtype=float)
    if a.shape != b.shape:
        return _structural(r, path, f'shape {a.shape} != {b.shape}')
    if a.size == 0:
        return
    nan_a, nan_b = np.isnan(a), np.isnan(b)
    if not np.array_equal(nan_a, nan_b):
        return _structural(r, path, 'NaN on one side only')
    if not np.array_equal(a.view(np.uint64)[~nan_a], b.view(np.uint64)[~nan_b]):
        r.bitwise = False
        with np.errstate(invalid='ignore'):
            d = np.where(nan_a, 0., np.abs(a - b))
        inf = np.isinf(a) | np.isinf(b)
        if np.any(inf & (a != b)):
            return _structural(r, path, 'infinite value differs')
        d = np.where(inf, 0., d)
        worst = float(d.max())
        if worst > r.max_abs:
            r.max_abs = worst; r.where = path; r.tolerance_at_worst = tol
        if worst > tol:
            r.within = False


def _walk(r, a, b, tol, path, key_tol):
    if isinstance(a, dict) and isinstance(b, dict):
        if set(a) != set(b):
            return _structural(r, path, f'keys differ: {sorted(set(a) ^ set(b))[:6]}')
        for k in a:
            t = key_tol(k, tol) if key_tol is not None else tol
            _walk(r, a[k], b[k], t, f'{path}.{k}' if path else str(k), key_tol)
        return
    num = (int, float, np.integer, np.floating)
    if isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
        try:
            return _numbers(r, a, b, tol, path)
        except (TypeError, ValueError):
            return _structural(r, path, 'array not numeric')
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        if len(a) != len(b):
            return _structural(r, path, f'length {len(a)} != {len(b)}')
        if a and all(isinstance(x, num) and not isinstance(x, bool) for x in a) and all(
                isinstance(x, num) and not isinstance(x, bool) for x in b):
            return _numbers(r, a, b, tol, path)
        for i, (x, y) in enumerate(zip(a, b)):
            _walk(r, x, y, tol, f'{path}[{i}]', key_tol)
        return
    if isinstance(a, bool) or isinstance(b, bool) or a is None or b is None or isinstance(a, str) or isinstance(b, str):
        if type(a) is not type(b) or a != b:
            _structural(r, path, f'{a!r:.60} != {b!r:.60}')
        return
    if isinstance(a, num) and isinstance(b, num):
        fa, fb = float(a), float(b)
        if math.isnan(fa) or math.isnan(fb):
            if not (math.isnan(fa) and math.isnan(fb)):
                _structural(r, path, 'NaN on one side only')
            return
        return _numbers(r, [fa], [fb], tol, path)
    if a != b:
        _structural(r, path, f'{type(a).__name__} {a!r:.60} != {b!r:.60}')


def compare(a, b, tol=SENT_RAD, key_tol=key_tolerance):
    """Result of comparing ``a`` (native) and ``b`` (reference) to rounding (D9)."""
    r = Result()
    _walk(r, a, b, tol, '', key_tol)
    return r
