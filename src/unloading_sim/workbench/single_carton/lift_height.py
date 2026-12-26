"""Board millimetres <-> the site model's lift height, the height frozen with an observation, and the swept check.

The board reports its own draw-wire millimetres; their zero is not documented. The relation to the site model
(overall height: base plate bottom to top plate top) is measured on site and kept in a local calibration file
(``site_layout.lift.sensor.calibration_file``, written by the operator panel, loaded at start). Without it the
lift can still be moved by the operator, but every plan is refused: the static scene would stand at a wrong height.
"""
from __future__ import annotations

from copy import deepcopy
import json
import os
import time
from pathlib import Path

import numpy as np

from ...eco65.site_mechanism import FIXED, INTERIOR, LiftMechanism, cad_robot_base, load_manifest, load_roles
from .lift_sensor import CHECKED, SOURCE, LiftSample, freeze_lift, overall_height, sensor_config

CALIBRATION_SCHEMA = 'eco65_lift_calibration_v1'
# Between two calibration points the board scale and the tape must agree this well, or one of them was misread.
SCALE_LIMITS = (.9, 1.1)
MIN_POINT_SPAN_M = .05
SWEEP_STEP_M, SWEEP_GRID_M, SWEEP_CLEARANCE_M = .01, .01, .03


# What the operator reads for a height that cannot be used (the code stays in the records).
REASONS = {'LIFT_SENSOR_CALIBRATION_REQUIRED': '升降高度还没标定', 'LIFT_NOT_SETTLED': '升降读数还不稳定',
           'LIFT_SENSOR_NO_SAMPLES': '还没收到升降读数', 'LIFT_SENSOR_STALE': '升降读数过期', 'LIFT_SENSOR_NOT_STATIONARY': '升降还在动',
           'LIFT_SENSOR_STATIONARY_WINDOW_NOT_COVERED': '升降停稳还不到 1 秒',
           'LIFT_SENSOR_OUTSIDE_CALIBRATED_SPAN': '现在的高度在两个标定点之外，请在更低或更高处补一个点',
           'LIFT_SENSOR_H_OUTSIDE_RANGE': '换算出的高度超出剪叉行程，请检查标定'}


def reason_text(error):
    return REASONS.get(str(error), str(error))


def sensor_source(config):
    """True when the site layout takes its lift height from the frozen sensor state."""
    lift = ((config or {}).get('site_layout') or {}).get('lift')
    return isinstance(lift, dict) and lift.get('source') == SOURCE


def load_calibration(config, root):
    """Merge the local calibration file into the sensor section (config.load). Returns the path when it was read."""
    if not sensor_source(config):
        return None
    sensor = config['site_layout']['lift'].get('sensor')
    name = sensor.get('calibration_file') if isinstance(sensor, dict) else None
    if name is None:
        return None
    path = (Path(root) / name).resolve()
    if not path.is_file():
        return None
    value = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(value, dict) or value.get('schema') != CALIBRATION_SCHEMA:
        raise ValueError('LIFT_CALIBRATION_FILE_INVALID:' + str(path))
    sensor['calibration'] = {k: value[k] for k in ('mode', 'points', 'scale', 'scale_basis', 'basis') if k in value}
    return str(path)


def reference_config(config):
    """The configuration with the lift at its configured reference height, for consumers that run before any
    observation (process prebuild, fixed mounts, file hashes, the 3D view before a reading). Never a plan's scene."""
    if not sensor_source(config):
        return config
    lift = config['site_layout']['lift']
    h, basis = lift.get('reference_h_m'), lift.get('reference_basis')
    if type(h) not in (int, float) or not np.isfinite(h) or not str(basis or '').strip():
        raise ValueError('SITE_LIFT_REFERENCE_HEIGHT_REQUIRED: reference_h_m, reference_basis')
    fixed = dict({k: lift[k] for k in ('range_m', 'range_basis') if k in lift}, h_m=float(h),
                 h_basis='REFERENCE_HEIGHT_NOT_MEASURED: ' + str(basis))
    return dict(config, site_layout=dict(config['site_layout'], lift=fixed))


def reference_layout(config, root):
    from .site_layout import load_layout
    return load_layout(reference_config(config), root)


def issues(config):
    """Configuration problems of the lift (empty: usable for planning)."""
    out = []
    from .lift import settings
    try:
        setting = settings(config)
    except ValueError as e:
        return ['lift_control: ' + str(e)]
    if not sensor_source(config):
        if setting is not None:
            out.append('lift_control: 升降能动时场景高度必须来自板子读数（site_layout.lift.source ' + SOURCE + '）')
        return out
    if setting is None:
        out.append('site_layout.lift: ' + SOURCE + ' 需要 lift_control')
    try:
        sensor_config(config['site_layout']['lift'])
    except ValueError as e:
        missing = str(e) == 'LIFT_SENSOR_CALIBRATION_REQUIRED'
        out.append('升降高度未标定：打开“剪叉升降…”，量一次底板底到顶板上表面的高度并保存，重启后生效'
                   if missing else 'site_layout.lift: ' + str(e))
    return out


def _identity(path):
    s = os.stat(path)
    return s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns


_MECHANISMS = {}
# A file changed this shortly before it was read could change again within the same time stamp: read it every time.
_RACY_NS = 2_000_000_000


def mechanism_files(manifest, roles):
    """(mechanism, roles) of the two site files, parsed again only when a file's device, inode, size, mtime or ctime
    differs (the rule of the layout cache and of the binding hashes). Both are read only by every caller."""
    key = str(manifest), str(roles)
    before = tuple(map(_identity, key))
    kept = _MECHANISMS.get(key)
    if kept is not None and kept[0] == before:
        return kept[1], kept[2]
    parsed = load_roles(roles)
    mechanism = LiftMechanism(load_manifest(manifest), parsed)
    if tuple(map(_identity, key)) == before and time.time_ns() - max(max(i[3:]) for i in before) > _RACY_NS:
        _MECHANISMS[key] = before, mechanism, parsed
    else:
        _MECHANISMS.pop(key, None)
    return mechanism, parsed


class LiftHeight:
    def __init__(self, config, root):
        self.config = config
        self.root = Path(root)
        site = config['site_layout']
        self.lift = site['lift']
        self.mechanism, roles = mechanism_files((self.root / site['manifest']).resolve(), (self.root / site['roles']).resolve())
        self.T_base_cad = cad_robot_base(roles)
        self.range_m = self.lift.get('range_m') or self.mechanism.range_h_m
        try:
            self.sensor = sensor_config(self.lift)
            self.error = None
        except ValueError as e:
            self.sensor, self.error = None, str(e)
        name = (self.lift.get('sensor') or {}).get('calibration_file')
        self.calibration_path = None if name is None else (self.root / name).resolve()

    @property
    def calibrated(self):
        return self.sensor is not None

    def h_m(self, board_mm):
        return overall_height(self.sensor['calibration'], board_mm / 1000.) - self.mechanism.overall_height_cad_m

    def describe(self, board_mm):
        if not self.calibrated:
            return '场景高度：未标定，不能规划（升降仍可单独操作）'
        if board_mm is None:
            return '场景高度：等待稳定读数'
        try:
            h = self.h_m(board_mm)
        except ValueError as e:
            return '场景高度：' + reason_text(e)
        return f'场景高度：整体 {1000 * (h + self.mechanism.overall_height_cad_m):.0f} mm（底板底到顶板上表面），h {h:+.3f} m'

    def canonical(self, board_mm):
        """The lift state a scene is built from: no clock values, so an unchanged height reuses the built layer."""
        h = round(float(self.h_m(board_mm)), 6)
        u = float(self.sensor['uncertainty_m'])
        lo, hi = self.range_m
        if not lo - 1e-6 <= h <= hi + 1e-6:
            raise ValueError('LIFT_SENSOR_H_OUTSIDE_RANGE')
        interval = [round(h - u, 6), round(h + u, 6)]
        for value in interval:
            self.mechanism.state(value)
        return dict(source=SOURCE, h_m=h, h_interval_m=interval, overall_height_m=round(h + self.mechanism.overall_height_cad_m, 6),
                    reading_m=board_mm / 1000., config_sha256=self.sensor['identity_sha256'],
                    h_basis='BOARD_DRAW_WIRE_READING_0X83_AT_STANDSTILL',
                    calibration_basis=self.sensor['calibration']['basis'])

    def for_frame(self, reports, settled_mm, frame_ns):
        """(canonical state, evidence) for a frame received at ``frame_ns``, or ValueError naming what is missing."""
        if not self.calibrated:
            raise ValueError(self.error)
        if settled_mm is None:
            raise ValueError('LIFT_NOT_SETTLED')
        rows = [LiftSample(r.current_mm / 1000., int(r.received_s * 1e9), CHECKED, r.raw_hex)
                for r in reports if int(r.received_s * 1e9) <= frame_ns and not r.moving]
        evidence = freeze_lift(rows, self.sensor, self.mechanism, frame_ns, self.range_m)
        if abs(evidence['reading_m'] - settled_mm / 1000.) > self.sensor['stationary_tolerance_m']:
            raise ValueError('LIFT_NOT_SETTLED')
        return self.canonical(settled_mm), evidence

    def sweep_check(self, current_mm, target_mm, manager):
        """Does any moving lift part pass within ``SWEEP_CLEARANCE_M`` of the robot or tool at the live joints?"""
        sample = manager.service.snapshot()
        if not sample or sample.get('source') != 'LIVE' or not 0 <= time.monotonic() - sample.get('received_s', -1) <= .5:
            return dict(status='NOT_RUN', reason='没有机械臂实时关节')
        if manager.self_filter is None:
            from .self_filter import RobotSelfFilter
            planner = manager.planner
            if not getattr(planner, 'ready', False):
                planner.build()
            manager.self_filter = RobotSelfFilter(planner.init['parameters']['robot_description'], manager.model)
        q = np.asarray(sample['q'], float)
        solids = manager.self_filter.world_solids(q)
        target = self.h_m(target_mm)
        lo, hi = self.range_m
        if not lo - 1e-6 <= target <= hi + 1e-6:
            return dict(status='ROBOT_IN_THE_WAY', reason='目标换算的整体高度超出场景模型的行程')
        hit = swept_hit(self.mechanism, self.T_base_cad, self.h_m(current_mm), target, solids)
        return dict(status='CLEAR' if hit is None else 'ROBOT_IN_THE_WAY', reason='' if hit is None else hit['part'],
                    hit=hit, q=q.tolist(), clearance_m=SWEEP_CLEARANCE_M, grid_m=SWEEP_GRID_M,
                    scope='LIFT_PARTS_AGAINST_ROBOT_AND_TOOL_ONLY_NOT_PEOPLE_OR_CARTONS')

    def save_calibration(self, board_mm, overall_mm, second=False):
        """Write the operator's measurement; effective after a restart."""
        if self.calibration_path is None:
            raise ValueError('LIFT_CALIBRATION_FILE_NOT_CONFIGURED')
        lo, hi = (1000 * (v + self.mechanism.overall_height_cad_m) for v in self.mechanism.range_h_m)
        if not lo - .5 <= overall_mm <= hi + .5:
            raise ValueError(f'整体高度应在 {lo:.0f}–{hi:.0f} mm 之间（底板底到顶板上表面）')
        stamp = time.strftime('%Y-%m-%d %H:%M')
        point = dict(reading_m=board_mm / 1000., overall_height_m=overall_mm / 1000., measured_at=stamp)
        if second:
            points = ((self.lift.get('sensor') or {}).get('calibration') or {}).get('points') or []
            saved = self._saved_points()
            points = saved or points
            if not points:
                raise ValueError('还没有第 1 点，先保存第 1 点')
            first = points[0]
            span = point['reading_m'] - first['reading_m']
            if abs(span) < MIN_POINT_SPAN_M:
                raise ValueError('第 2 点的读数要和第 1 点相差至少 50 mm')
            scale = (point['overall_height_m'] - first['overall_height_m']) / span
            if not SCALE_LIMITS[0] <= scale <= SCALE_LIMITS[1]:
                raise ValueError(f'两点算出的比例是 {scale:.3f}，应接近 1：请重新量')
            value = dict(mode='TWO_POINT', points=sorted([first, point], key=lambda p: p['reading_m']))
        else:
            value = dict(mode='ONE_POINT_SCALE', points=[point], scale=1.0,
                         scale_basis='The board reports millimetres of height (protocol document 2026-12-15); one point fixes the zero, 1:1')
        value = dict(schema=CALIBRATION_SCHEMA, **value,
                     basis='操作员现场量取：底板底到顶板上表面的整体高度，对应板子 0x83 的当前高度；' + stamp)
        path = self.calibration_path
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix('.tmp')
        temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
        os.replace(temporary, path)
        return value

    def _saved_points(self):
        try:
            return json.loads(self.calibration_path.read_text(encoding='utf-8')).get('points')
        except (OSError, ValueError, AttributeError):
            return None


def swept_hit(mechanism, T_base_cad, h0, h1, solids, *, step_m=SWEEP_STEP_M, grid_m=SWEEP_GRID_M, clearance_m=SWEEP_CLEARANCE_M):
    """First moving lift part that comes within ``clearance_m`` of a convex robot solid between two heights, or None.

    Each ``step_m`` of travel is covered by the mechanism's conservative interval boxes; a box is sampled on a
    ``grid_m`` grid (ends included) and tested against the solids' half-spaces moved out by the clearance, which
    exceeds the grid's half diagonal (0.87 cm), so an actual intersection cannot fall between the samples."""
    if not solids:
        return None
    if clearance_m <= grid_m * np.sqrt(3) / 2:
        raise ValueError('SWEEP_CLEARANCE_BELOW_GRID')
    lo, hi = sorted((float(h0), float(h1)))
    edges = np.linspace(lo, hi, max(1, int(np.ceil((hi - lo) / step_m))) + 1)
    lower = np.array([s['lower'] for s in solids]) - clearance_m
    upper = np.array([s['upper'] for s in solids]) + clearance_m
    for a, b in zip(edges[:-1], edges[1:]):
        for box in mechanism.boxes(a, b):
            if box['role'] == FIXED:
                continue
            P = T_base_cad @ np.asarray(box['pose'], float)
            half = np.asarray(box['size'], float) / 2
            reach = abs(P[:3, :3]) @ half
            near = np.flatnonzero(np.all((P[:3, 3] + reach >= lower) & (P[:3, 3] - reach <= upper), axis=1))
            if not len(near):
                continue
            # Only the part of the box inside the near solids' common bounds, in box coordinates.
            wlo, whi = lower[near].min(0), upper[near].max(0)
            corners = np.array([[x, y, z] for x in (wlo[0], whi[0]) for y in (wlo[1], whi[1]) for z in (wlo[2], whi[2])])
            local = (corners - P[:3, 3]) @ P[:3, :3]
            axes = []
            for k in range(3):
                s0, s1 = max(-half[k], local[:, k].min()), min(half[k], local[:, k].max())
                if s1 < s0:
                    axes = None
                    break
                axes.append(np.linspace(s0, s1, max(1, int(np.ceil((s1 - s0) / grid_m))) + 1))
            if axes is None:
                continue
            grid = np.stack(np.meshgrid(*axes, indexing='ij'), -1).reshape(-1, 3) @ P[:3, :3].T + P[:3, 3]
            for k in near:
                inside = grid[np.all((grid >= lower[k]) & (grid <= upper[k]), axis=1)]
                if not len(inside):
                    continue
                eq = solids[k]['equations']
                distance = (inside @ eq[:, :3].T + eq[:, 3]).max(1)
                i = int(distance.argmin())
                if distance[i] <= clearance_m:
                    return dict(part=(box.get('name') or box['id']) if box['role'] != INTERIOR else '剪叉内部', part_id=box['id'],
                                role=box['role'], h_interval_m=[float(a), float(b)], point_m=inside[i].tolist(),
                                distance_bound_m=float(distance[i]),solid_id=solids[k].get('id'),
                                pair=[box['id'],solids[k].get('id')])
    return None


def offline_state(config, root, recorded=None):
    """Replay tools only: (config, lift state) for a record. A record taken before the lift was connected has no
    reading; it is replayed at the reference height its field layout used then, marked as such."""
    if not sensor_source(config):
        return config, None
    config = dict(config, site_layout=deepcopy(config['site_layout']))
    lift = config['site_layout']['lift']
    if recorded is not None:
        height = LiftHeight(config, root)
        if height.calibrated and height.sensor['identity_sha256'] == recorded.get('config_sha256'):
            return config, recorded
    mechanism_h = recorded['h_m'] if recorded is not None else float(lift['reference_h_m'])
    lift['sensor'].pop('calibration', None)
    height = LiftHeight(config, root)
    overall = mechanism_h + height.mechanism.overall_height_cad_m
    lift['sensor']['calibration'] = dict(mode='ONE_POINT_SCALE', points=[dict(reading_m=overall, overall_height_m=overall)], scale=1.0,
                                         scale_basis='OFFLINE_REPLAY', basis='OFFLINE_REPLAY_NOT_A_FIELD_CALIBRATION')
    state = LiftHeight(config, root).canonical(1000 * overall)
    return config, dict(state, offline_replay='RECORDED_HEIGHT' if recorded is not None else 'REFERENCE_HEIGHT_RECORD_HAS_NO_READING')
