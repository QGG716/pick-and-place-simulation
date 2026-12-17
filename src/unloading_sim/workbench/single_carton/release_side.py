"""Release-side work that does not depend on the current frame, done once (user decision 2026-12-16, PYTHON flow only).

User: "释放侧和当前画面无关的计算（释放区逆解、回程线）每次作业只算一次".

``release_side_cache: {mode: ONCE_PER_JOB, basis, return_j6_tolerance_deg?, return_start_tolerance_deg?, store?}`` (absent = off).

1. Release IK. At a release point the tool faces straight down and the TCP lies on the J6 axis (T_flange_tcp is a pure
   offset along the tool axis), so another carton angle at the same point only turns J6. The solutions of a point are
   solved once by the native IK (all branches its seeds find) and stored; a later carton takes them with J6 turned by
   the difference. Every solution is checked by FK against this carton's own goal within the native IK tolerances
   (2e-5 m, 2e-4 rad) before it is used; one that does not match is dropped, and a point left without one is solved by
   the native IK again. Every later rule (edge angle, belt footprint, least travel, collision checks) is unchanged.
2. Empty return line. The release-region screen checks the joint line from the release pose back to the observation pose
   before the return is planned. Once that line passed for a release pose, the same release pose (J1-J5 equal, J6 within
   the tolerance, the same observation pose within the tolerance) skips this extra line check. The return itself is still planned
   against the current scene and its full sent-path audit is unchanged and decides; after any later rejection in the
   same target the screen checks every line again.

The results are kept in ``<record_root>/release-side-cache.json`` so that the UI process (batch heads) and the separate
planning process (next cartons) share them. A lost or unreadable file only costs the computation again.
"""
from __future__ import annotations

import fcntl
import hashlib
import json
import math
import os
import threading
from pathlib import Path

import numpy as np

MODE = 'ONCE_PER_JOB'
SCHEMA = 'eco65_release_side_cache_v1'
DEFAULTS = dict(return_j6_tolerance_deg=10., return_start_tolerance_deg=1., store='release-side-cache.json')
KEYS = {'mode', 'basis', *DEFAULTS}
POSITION_TOLERANCE_M = 2e-5          # the native IK request's own tolerances (endpoint_ik)
ORIENTATION_TOLERANCE_RAD = 2e-4
MAX_RETURN_LINES = 400


def policy(site):
    value = (site or {}).get('release_side_cache')
    if value is None:
        return None
    if not isinstance(value, dict) or set(value) - KEYS or value.get('mode') not in ('OFF', MODE):
        raise ValueError('RELEASE_SIDE_CACHE_INVALID: {mode: OFF|ONCE_PER_JOB, basis, return_j6_tolerance_deg, return_start_tolerance_deg, store}')
    if value['mode'] == 'OFF':
        return None
    if not str(value.get('basis', '')).strip():
        raise ValueError('RELEASE_SIDE_CACHE_BASIS_REQUIRED')
    out = dict(DEFAULTS, **value)
    for key, low, high in (('return_j6_tolerance_deg', 0., 45.), ('return_start_tolerance_deg', 0., 3.)):
        if type(out[key]) not in (int, float) or not math.isfinite(out[key]) or not low <= out[key] <= high:
            raise ValueError('RELEASE_SIDE_CACHE_TOLERANCE_INVALID:' + key)
    if not isinstance(out['store'], str) or not out['store'].endswith('.json') or '/' in out['store'] or out['store'].startswith('.'):
        raise ValueError('RELEASE_SIDE_CACHE_STORE_INVALID')
    return out


# What the static part of a return line depends on. The whole configuration also holds per-run entries (record
# folders), which would make every start of the UI begin with an empty list.
STATIC_KEYS = ('site_layout', 'release_pose', 'cycle_structure', 'tool_robot_clearance', 'layout_exclusions', 'clearance')


def static_digest(site):
    from .job_cache import canonical
    part = {k: (site or {}).get(k) for k in STATIC_KEYS}
    part['snapshot'] = ((site or {}).get('execution') or {}).get('snapshot')
    return hashlib.sha256(canonical(part).encode()).hexdigest()


def config_issues(config):
    try:
        setting = policy(config)
    except ValueError as error:
        return ['release_side_cache：' + str(error)]
    if setting is None:
        return []
    errors = []
    if config.get('planning_module') == 'NATIVE':
        errors.append('release_side_cache：仅 PYTHON 规划流程支持')
    if (config.get('cycle_structure') or {}).get('mode') != 'OBSERVATION_RELEASE_SEPARATE':
        errors.append('release_side_cache：需 cycle_structure.mode OBSERVATION_RELEASE_SEPARATE')
    if config.get('concurrent_native_checks') is not None or 'REGION_POINT' in str(config.get('candidate_loop_implementation')):
        errors.append('release_side_cache：与释放点的成组 / 链式原生检查（concurrent_native_checks、REGION_POINT）不能同时打开')
    return errors


def _yaw(R):
    return float(math.atan2(R[1][0], R[0][0]))


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _pose_error(A, B):
    c = (float(np.trace(A[:3, :3].T @ B[:3, :3])) - 1.) / 2.
    # sin form near zero: arccos loses precision there.
    s = np.linalg.norm(A[:3, :3] - B[:3, :3]) / (2 * math.sqrt(2.))
    return float(np.linalg.norm(A[:3, 3] - B[:3, 3])), (2 * math.asin(min(1., s)) if c > 0 else math.acos(max(-1., min(1., c))))


class ReleaseSideCache:
    def __init__(self, path, setting, config_digest):
        self.path = Path(path); self.setting = setting; self.digest = str(config_digest)
        self.lock = threading.Lock(); self.ik = {}; self.lines = []; self.dirty = False; self.stamp = None
        self.counts = dict(ik_reused=0, ik_solved=0, ik_fk_mismatch=0, return_line_reused=0, return_line_checked=0)

    # -- file -------------------------------------------------------------------------------------------------------
    def _read(self):
        try:
            stat = self.path.stat(); data = json.loads(self.path.read_text())
            if data.get('schema') != SCHEMA:
                return None, {}, []
            ik = {tuple(row['point']): [list(map(float, s)) for s in row['solutions']] for row in data['ik']
                  if len(row['point']) == 3 and all(len(s) == 7 for s in row['solutions'])}
            lines = [row for row in data['return_lines'] if len(row['q_release']) == len(row['q_goal']) == 6 and isinstance(row['config'], str)]
            return (stat.st_mtime_ns, stat.st_size), ik, lines
        except (OSError, ValueError, KeyError, TypeError):
            return None, {}, []

    def _merge(self, ik, lines):
        for key, rows in ik.items():
            self.ik.setdefault(key, rows)
        for row in lines:
            if not any(self._same_line(row, x, 1e-6, 1e-6) for x in self.lines):
                self.lines.append(row)
        self.lines = self.lines[-MAX_RETURN_LINES:]

    def refresh(self):
        """What the other planning process stored since the last look."""
        try:
            stat = self.path.stat(); stamp = (stat.st_mtime_ns, stat.st_size)
        except OSError:
            return
        if stamp == self.stamp:
            return
        stamp, ik, lines = self._read()
        with self.lock:
            self._merge(ik, lines); self.stamp = stamp

    def save(self):
        """Merge with the file and replace it; a failure is returned, never raised (the cache is only an aid)."""
        if not self.dirty:
            return None
        try:
            with open(self.path.with_name(self.path.name + '.lock'), 'w') as guard:
                fcntl.flock(guard, fcntl.LOCK_EX)
                _, ik, lines = self._read()
                with self.lock:
                    self._merge(ik, lines)
                    data = dict(schema=SCHEMA, ik=[dict(point=list(k), solutions=v) for k, v in sorted(self.ik.items())], return_lines=self.lines)
                    self.dirty = False
                tmp = self.path.with_name(self.path.name + f'.tmp{os.getpid()}')
                tmp.write_text(json.dumps(data)); os.replace(tmp, self.path)
                stat = self.path.stat(); self.stamp = (stat.st_mtime_ns, stat.st_size)
            return None
        except OSError as error:
            return str(error)[:200]

    # -- release IK -------------------------------------------------------------------------------------------------
    @staticmethod
    def _key(goal):
        return tuple(round(float(x), 6) for x in np.asarray(goal, float)[:3, 3])

    def solutions(self, goal, tcp, lower, upper):
        """The stored branches of this release point with J6 turned to ``goal``; [] when unknown or none matches by FK."""
        goal = np.asarray(goal, float)
        with self.lock:
            rows = [list(r) for r in self.ik.get(self._key(goal), [])]
        return self._turned(rows, goal, tcp, lower, upper, self.counts)

    @staticmethod
    def _turned(rows, goal, tcp, lower, upper, counts):
        """``solutions`` on given stored rows, counting into ``counts``."""
        goal = np.asarray(goal, float)
        out = []
        for row in rows:
            q = np.asarray(row[:6], float)
            # Tool down: a J6 turn by d turns the TCP about base Z by -d.
            q[5] += _wrap(row[6] - _yaw(goal))
            if q[5] > upper[5]:
                q[5] -= 2 * math.pi
            elif q[5] < lower[5]:
                q[5] += 2 * math.pi
            if np.any(q < lower) or np.any(q > upper):
                continue
            position, angle = _pose_error(np.asarray(tcp(q), float), goal)
            if position <= POSITION_TOLERANCE_M and angle <= ORIENTATION_TOLERANCE_RAD:
                out.append(q.tolist())
            else:
                counts['ik_fk_mismatch'] += 1
        if out:
            counts['ik_reused'] += 1
        return out

    def store(self, goal, solutions):
        self.counts['ik_solved'] += 1
        if not solutions:
            return
        yaw = _yaw(np.asarray(goal, float))
        with self.lock:
            self.ik[self._key(goal)] = [[*map(float, s), yaw] for s in solutions]
            self.dirty = True

    # -- empty return line ------------------------------------------------------------------------------------------
    @staticmethod
    def _same_line(a, b, j6, goal):
        qa, qb = np.asarray(a['q_release'], float), np.asarray(b['q_release'], float)
        return (a['config'] == b['config'] and np.max(np.abs(qa[:5] - qb[:5])) <= 1e-3 and abs(qa[5] - qb[5]) <= j6
                and np.max(np.abs(np.asarray(a['q_goal'], float) - np.asarray(b['q_goal'], float))) <= goal)

    def _line(self, q_release, q_goal):
        return dict(config=self.digest, q_release=[float(x) for x in q_release], q_goal=[float(x) for x in q_goal])

    def return_line_passed(self, q_release, q_goal):
        row = self._line(q_release, q_goal); j6 = math.radians(self.setting['return_j6_tolerance_deg']); goal = math.radians(self.setting['return_start_tolerance_deg'])
        with self.lock:
            known = any(self._same_line(row, x, j6, goal) for x in self.lines)
        self.counts['return_line_reused' if known else 'return_line_checked'] += 1
        return known

    def store_return_line(self, q_release, q_goal):
        """A plan's empty return passed its full audit from this release pose."""
        row = self._line(q_release, q_goal)
        with self.lock:
            if not any(self._same_line(row, x, math.radians(1.), math.radians(.1)) for x in self.lines):
                self.lines = (self.lines + [row])[-MAX_RETURN_LINES:]; self.dirty = True


class SpeculativeView:
    """The cache as one release point screened ahead of its turn sees it (release_region_point_dispatch IN_ORDER_WINDOW,
    2026-12-18): reads go to the shared store as the point's own screen would, its own stores are kept here (and read
    back by its later turn options, as the shared store would give them) until the point is taken in order
    (``commit``); a point never taken leaves nothing in the store or its counts."""

    def __init__(self, cache):
        self.cache = cache; self.ik = {}; self.stores = []
        self.counts = {k: 0 for k in cache.counts}

    def solutions(self, goal, tcp, lower, upper):
        goal = np.asarray(goal, float); key = ReleaseSideCache._key(goal)
        if key in self.ik:
            rows = [list(r) for r in self.ik[key]]
        else:
            with self.cache.lock:
                rows = [list(r) for r in self.cache.ik.get(key, [])]
        return ReleaseSideCache._turned(rows, goal, tcp, lower, upper, self.counts)

    def store(self, goal, solutions):
        goal = np.asarray(goal, float); solutions = [list(map(float, s)) for s in solutions]
        self.stores.append((goal.copy(), solutions))
        if solutions:
            yaw = _yaw(goal)
            self.ik[ReleaseSideCache._key(goal)] = [[*s, yaw] for s in solutions]

    def return_line_passed(self, q_release, q_goal):
        row = self.cache._line(q_release, q_goal)
        j6 = math.radians(self.cache.setting['return_j6_tolerance_deg']); goal = math.radians(self.cache.setting['return_start_tolerance_deg'])
        with self.cache.lock:
            known = any(self.cache._same_line(row, x, j6, goal) for x in self.cache.lines)
        self.counts['return_line_reused' if known else 'return_line_checked'] += 1
        return known

    def commit(self):
        """The point is taken in order: its stores and counts go to the shared cache, as its screen would have left them."""
        for goal, solutions in self.stores:
            self.cache.store(goal, solutions)
        for key, value in self.counts.items():
            self.cache.counts[key] = self.cache.counts.get(key, 0) + value
