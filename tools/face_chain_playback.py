"""Chained full-face playback for the face-layer 3D viewer (user 2026-12-12: "一是从上箱的释放点直接去下一箱的抓取点，相邻两箱的抓放要
衔接起来 ... 三是把横带升降加入抓放环节").

One timeline over every unloaded carton of a ``--decisions-20261212`` run (its ``chain-timeline.json``): each carton's
planned sent points in order, the grip / release dwells, the waits for the belts to clear, the lift moves (the robot
held at rest, the lift parts moving in the view), the last empty return. The cartons still in the stack, the carried
one and the released ones riding the belts are drawn as the time goes; the released carton's travel along the belts
is a display of the clearing-time model (belt speed, exit), not a simulation. Display only: nothing here plans,
checks or connects a device; every plan shown is an offline simulation result (OFFLINE_SIMULATION_NOT_EXECUTABLE).
"""
from __future__ import annotations

from bisect import bisect_right
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from unloading_sim.workbench.single_carton import scene_motion as sm

TRACE_SAMPLES = 40
HOLD_CN = dict(grip='建立真空（示意停顿 1 s，实际按压力判定）', release='释放（示意停顿 1 s，实际按压力判定）',
               wait_clear='等横带 / 纵带上的箱子走空', wait_transfer_gate='等纵带落箱位清空后再转运（规则 L）')
MOVE_CN = dict(return_previous='衔接不上：先按上一箱的计划空载回观测起点', return_last='最后一箱：空载回观测起点')


def _flange(model, q):
    return sm._flange(model, q)


class ChainTimeline:
    """The PlanTimeline interface MotionDisplay reads (entries, q, entry, carton, carton_pose, label, traces, total,
    motion_s, plan, kind, strategy_lines, landing, error) over a whole chained run, plus the lift height and the
    task scene of each instant."""

    def __init__(self, folder, record, stack, model, config, rows):
        self.folder = Path(folder); self.record = record; self.model = model; self.kind = 'cycle'
        self.plan = dict(chain=True, q_start=None, segments=[])        # identity only (MotionDisplay.sync)
        self.strategy_lines = []; self.landing = None; self.error = None; self.motion = None
        self.entries = []; self._traces = []; self._plans = {}; self.cartons = {}; self.lift = []
        t_cfg = ((config.get('release_strategy') or {}).get('transverse') or {})
        self.belt_speed = float(t_cfg.get('belt_speed_m_s', .2)); self.exit_y = float(t_cfg.get('exit_y_m', -.1605))
        self.stack = stack; self.rows = rows
        q_last = None if record.get('q_observation') is None else np.asarray(record['q_observation'], float); order = []
        for e in record['events']:
            cid = e['carton']
            if e['kind'] in ('segment', 'return_previous', 'return_last'):
                plan = self._plan(e['folder'])
                index = e.get('index')
                if index is None:
                    index = next(k for k, s in enumerate(plan['segments']) if s['stage'] == 'return_empty')
                seg = plan['segments'][index]; pts = seg['prepared']['points']
                q = np.array([p['q'] for p in pts], float); times = np.array([p['t'] for p in pts], float)
                times = times - times[0]
                span = max(e['t1'] - e['t0'], 1e-6)
                if times[-1] > 0: times = times * (span / times[-1])
                k = len(self._traces)
                self.entries.append(dict(kind='move', stage=seg['stage'], event=e['kind'], carton=cid if e['kind'] != 'return_previous' else e.get('previous', cid),
                                         index=k, t0=e['t0'], t1=e['t1'], times=times, q=q))
                idx = np.unique(np.linspace(0, len(q) - 1, min(TRACE_SAMPLES, len(q))).round().astype(int))
                try: xyz = np.array([sm._tcp(model, q[i]) for i in idx])
                except Exception as ex: xyz = np.zeros((0, 3)); self.error = self.error or f'{type(ex).__name__}: {ex}'
                self._traces.append(dict(stage=seg['stage'], index=k, xyz=xyz, fractions=idx / max(1, len(q) - 1),
                                        carton=self.entries[-1]['carton']))
                q_last = q[-1]
                if e['kind'] == 'segment' and cid not in self.cartons:
                    self.cartons[cid] = self._carton(cid, e['folder'], plan); order.append(cid)
            else:
                if q_last is None:
                    q_last = np.zeros(6)
                self.entries.append(dict(kind=e['kind'], stage=e['kind'], carton=cid, index=len(self._traces) - 1 if self._traces else None,
                                         t0=e['t0'], t1=e['t1'], q_hold=q_last, event=e['kind'], extra=e))
                if e['kind'] == 'lift':
                    self.lift.append((e['t0'], e['t1'], e['h_from_m'], e['h_to_m']))
                if e['kind'] == 'grip' and cid in self.cartons: self.cartons[cid]['grip_t'] = e['t1']
                if e['kind'] == 'release' and cid in self.cartons:
                    self.cartons[cid]['release_t'] = e['t1']; self.cartons[cid]['q_release'] = q_last
        self.entries.sort(key=lambda x: x['t0'])
        self._starts = [x['t0'] for x in self.entries]
        self.total = max((x['t1'] for x in self.entries), default=0.)
        self.motion_s = sum(x['t1'] - x['t0'] for x in self.entries if x['kind'] == 'move')
        self.order = order
        for cid in order:
            row = (rows.get(cid) or {}); ch = row.get('chain') or {}
            c = self.cartons[cid]
            c['clear_t'] = c.get('release_t', 0.) + float((ch.get('clearing') or {}).get('clearing_time_s', 3.))
            c['release_to'] = row.get('release_to'); c['row'] = row
        self.h0 = self.lift[0][2] if self.lift else float(record.get('lift_h_end_m', 0.))
        self.q_start = self.entries[0]['q'][0] if self.entries and self.entries[0]['kind'] == 'move' else (
            self.entries[0]['q_hold'] if self.entries else None)

    def _plan(self, name):
        if name not in self._plans:
            self._plans[name] = json.loads((self.folder / name / 'plan.json').read_text())
        return self._plans[name]

    def _carton(self, cid, folder, plan):
        world = json.loads((self.folder / folder / 'native-scene.json').read_text())['world'] if (self.folder / folder / 'native-scene.json').is_file() else []
        box = next((o for o in world if o.get('id') == cid), None)
        if box is None:
            spec = next(s for s in self.stack if s['id'] == cid)
            P = np.eye(4); P[:3, 3] = spec['centre']; box = dict(pose=P.tolist(), size=spec['extent_m'])
        landing = None; released = None
        rel = ((plan.get('plan_a') or {}).get('release') or {})
        if rel.get('landing_pose') is not None:
            landing = np.asarray(rel['landing_pose'], float)
        for s in plan['segments']:
            c = (((s.get('evidence') or {}).get('released_carton') or {}).get('released_carton'))
            if isinstance(c, dict) and c.get('pose') is not None: released = np.asarray(c['pose'], float)
        return dict(id=cid, rest=np.asarray(box['pose'], float), size=np.asarray(box.get('size') or box.get('size_m'), float),
                    attachment=np.asarray(plan['attachment'], float), landing=landing if landing is not None else released,
                    on_transverse=landing is not None, folder=folder)

    # -- the PlanTimeline interface ------------------------------------------------------------------------------
    def entry(self, t):
        t = float(np.clip(t, 0., self.total))
        return self.entries[max(0, min(len(self.entries) - 1, bisect_right(self._starts, t) - 1))]

    def q(self, t):
        e = self.entry(t)
        if e['kind'] != 'move': return e['q_hold']
        local = float(np.clip(t - e['t0'], 0., e['times'][-1])); times = e['times']
        if len(times) < 2: return e['q'][0]
        i = int(np.clip(np.searchsorted(times, local, side='right') - 1, 0, len(times) - 2))
        span = times[i + 1] - times[i]; f = 0. if span <= 0 else (local - times[i]) / span
        return e['q'][i] + f * (e['q'][i + 1] - e['q'][i])

    def _now(self):
        return 0. if self.motion is None or self.motion.mode != 'PLAYBACK' else float(self.motion.t)

    @property
    def traces(self):
        """The planned TCP traces of the carton being handled now (the others empty: a whole face of paths hides the stack)."""
        cid = self.entry(self._now())['carton']
        return [tr if tr['carton'] == cid else dict(tr, xyz=np.zeros((0, 3))) for tr in self._traces]

    def active(self, t):
        """The carton whose cycle runs at t: the one of the current entry (an empty return belongs to its carton)."""
        cid = self.entry(t)['carton']
        return cid if cid in self.cartons else None

    @property
    def carton(self):
        cid = self.active(self._now())
        if cid is None: return None
        c = self.cartons[cid]
        return dict(id=cid, size=c['size'], attachment=c['attachment'], rest=c['rest'])

    def carton_state(self, t):
        cid = self.active(t)
        if cid is None: return None
        c = self.cartons[cid]
        if t < c.get('grip_t', np.inf): return 'rest'
        if t < c.get('release_t', np.inf): return 'carried'
        return 'released'

    def released_pose(self, c, t):
        """Where a released carton is shown at t: plan A rides the transverse belt along -Y, then the turning belt along
        +X (the clearing-time model, display only); plan B stays at its drop pose; None after its clearing time."""
        if c.get('landing') is None or t >= c['clear_t']: return None
        P = c['landing'].copy(); tau = max(0., t - c['release_t'])
        if not c['on_transverse']: return P
        corners = (P[:3, :3] @ (np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]) * c['size'] / 2).T).T + P[:3, 3]
        y_hi = float(corners[:, 1].max()); width = float(corners[:, 1].max() - corners[:, 1].min())
        along_y = max(0., y_hi - (self.exit_y - width - .02))          # until the whole carton is on the turning belt
        d = self.belt_speed * tau
        P[1, 3] -= min(d, along_y)
        if d > along_y: P[0, 3] += d - along_y
        return P

    def carton_pose(self, t, q=None):
        cid = self.active(t)
        if cid is None: return None, None
        c = self.cartons[cid]; state = self.carton_state(t)
        if state == 'rest': return state, c['rest']
        if state == 'carried':
            return state, _flange(self.model, self.q(t) if q is None else q) @ c['attachment']
        pose = self.released_pose(c, t)
        return (state, pose) if pose is not None else (None, None)

    def lift_h(self, t):
        h = self.h0
        for t0, t1, a, b in self.lift:
            if t < t0: break
            h = b if t >= t1 else a + (b - a) * (t - t0) / max(t1 - t0, 1e-9)
        return h

    def label(self, t):
        e = self.entry(t); cid = e['carton']; n = self.order.index(cid) + 1 if cid in self.order else 0
        spec = next((s for s in self.stack if s['id'] == cid), None)
        name = f"第 {n}/{len(self.order)} 箱 L{spec['layer']} C{spec['column']}" if spec else cid
        if e['kind'] == 'move':
            if e['event'] in MOVE_CN: return f"{name} · {MOVE_CN[e['event']]}"
            return f"{name} · {sm.STAGE_NAMES.get(e['stage'], e['stage'])}"
        if e['kind'] == 'lift':
            x = e['extra']; return f"{name} · 升降 h {x['h_from_m']:.3f} → {x['h_to_m']:.3f} m（机器人静止，扫掠包络已检查）"
        return f"{name} · {HOLD_CN.get(e['kind'], e['kind'])}"

    # -- what the scene shows at t --------------------------------------------------------------------------------
    def scene_world(self, t):
        """Task objects at t: cartons still on the stack (the active one is drawn by the motion), the released ones on
        the belts until their clearing time."""
        out = []; active = self.active(t)
        for spec in self.stack:
            c = self.cartons.get(spec['id'])
            if c is not None and spec['id'] != active and t >= c.get('grip_t', np.inf):
                pose = self.released_pose(c, t) if t >= c.get('release_t', np.inf) else None
                if pose is not None:
                    out.append(dict(id='released-' + spec['id'], pose=pose.tolist(), size=c['size'].tolist(), category='carton'))
                continue
            if c is not None and spec['id'] == active:
                if t < c.get('grip_t', np.inf):     # drawn by the motion (hidden here by its id); kept for the frame before
                    out.append(dict(id=spec['id'], pose=c['rest'].tolist(), size=c['size'].tolist(), category='carton'))
                continue
            P = np.eye(4); P[:3, 3] = spec['centre']
            out.append(dict(id=spec['id'], pose=P.tolist(), size=list(spec['extent_m']), category='carton'))
        return out

    def counts(self, t):
        done = sum(1 for c in self.cartons.values() if t >= c.get('release_t', np.inf))
        on_belt = sum(1 for c in self.cartons.values() if c.get('release_t', np.inf) <= t < c['clear_t'])
        return done, on_belt


def install(viewer, manager, timeline, mechanism, T_base_layout):
    """Make the viewer play ``timeline``: its MotionDisplay keeps this timeline, each frame moves the lift parts to the
    timeline's height and swaps the task scene (display only)."""
    from unloading_sim.workbench.single_carton import transverse_sync as ts
    from unloading_sim.workbench.single_carton.scene_gpu import _quat
    motion = viewer.motion; timeline.motion = motion
    motion.timeline = timeline; motion.error = timeline.error
    motion.sync = lambda m: False
    original = motion.frame
    cache = dict(h=None, scene_key=None)

    def place_lift(h):
        d = getattr(viewer, 'display', None)
        if d is None or (cache['h'] is not None and abs(cache['h'] - h) < 5e-5): return
        for o in ts.world_at_lift([], mechanism, T_base_layout, h):
            P = np.asarray(o['pose'], float); half = np.maximum(np.asarray(o['size'], float) / 2, 1e-4)
            for g in d.ids(o['id']):
                d.model.geom_pos[g] = P[:3, 3]; d.model.geom_quat[g] = _quat(P[:3, :3])
                d.model.geom_size[g] = half; d.model.geom_rbound[g] = float(np.linalg.norm(half))
        cache['h'] = h
        if isinstance(getattr(viewer, 'layout', None), dict):          # the belt labels and the note follow the playback
            viewer.layout['lift_h_m'] = float(h)
            viewer.layout_note = f'STEP 静态层：与规划相同（当前配置）· 升降随回放移动：h = {1000 * h:.0f} mm（紫色 = 两条横带）'

    def frame(m, fallback):
        f = original(m, fallback)
        t = motion.t if motion.mode == 'PLAYBACK' else 0.
        h = timeline.lift_h(t); place_lift(h)
        world = timeline.scene_world(t)
        key = tuple((o['id'], tuple(np.round(np.asarray(o['pose'])[:3, 3], 3))) for o in world)
        if key != cache['scene_key']:
            m.scene = dict(world=world); cache['scene_key'] = key
        done, on_belt = timeline.counts(t)
        f = dict(f, lines=list(f['lines']) + [
            f"● 升降 h {1000 * h:.0f} mm · 已放 {done}/{len(timeline.order)} 箱 · 带上 {on_belt} 箱（离开时间按横带 0.2 m/s 的清空模型）"])
        return f
    motion.frame = frame
    manager.scene = dict(world=timeline.scene_world(0.))


def chain_manager(folder, record, stack, rows, model, config, notes):
    """(manager, timeline) of a chained run for the face viewer."""
    import view_plan_in_sim as vp
    tl = ChainTimeline(folder, record, stack, model, config, rows)
    m = vp.record_manager(tl.plan, dict(world=tl.scene_world(0.)), [], notes)
    m.observation = SimpleNamespace(q_start=tl.q_start)
    receivers = sorted({c['row'].get('chain', {}).get('clearing', {}).get('receiver_id') for c in tl.cartons.values()} - {None})
    m.display_layout = dict(lift_h_m=tl.h0, receiver_ids=tuple(receivers))
    return m, tl
