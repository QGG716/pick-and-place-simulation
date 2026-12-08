"""Motion shown in the 3D simulation view (user request 2026-11-29: "一是规划出的路径
可以在仿真环境中查看，二是真机运行时，仿真也同步运行").

Two display modes, both read-only and without any device call of their own:

* PLAYBACK - the complete plan's exact sent points (``package.prepared.points`` of
  every segment, in order) replayed on the display robot, with the target carton
  riding the tool from the end of the contact segment to the release. The vacuum
  and release dwells are display pauses of a fixed length; the real dwells follow
  the pressure gate. A planning result, never robot feedback.
* LIVE - the display robot at the measured joints (the running cycle's own
  feedback, else the robot view's sample). While the cycle holds the target the
  carton is drawn on the tool by the plan's attachment transform (the planned
  attachment, not a measured carton pose); after the release it stays where it was
  let go. The measured TCP trail is drawn next to the planned TCP path.

Nothing here enters a scene, a plan, a check, a device or a valve.
"""
from __future__ import annotations

from bisect import bisect_right
from collections import deque
import time

import numpy as np

from . import transverse_view as _transverse_view

STAGE_NAMES = {'approach': '接近', 'contact': '接触', 'detach': '脱离', 'return': '带载返回', 'transfer': '带载转运',
               'detach_transfer': '脱垛并带载转运', 'withdraw': '空载退离', 'return_empty': '空载返回'}
STAGE_COLOURS = {'approach': '#ffbf69', 'contact': '#66dce6', 'detach': '#9be564', 'return': '#ff7080', 'transfer': '#ff7080',
                 'detach_transfer': '#ff7080', 'withdraw': '#c39bff', 'return_empty': '#f5f5a0'}
LOADED_STAGES = ('detach', 'return', 'transfer', 'detach_transfer')
# Cycle state -> stage of the plan being executed (single_carton.cycle).
MOVEMENT_STAGE = {'APPROACH': 'approach', 'CONTACT': 'contact', 'ESTABLISH_VACUUM': 'contact', 'ATTACHMENT_CONFIRMED': 'detach',
                  'DETACH': 'detach', 'RETURN_LOADED': 'return', 'TRANSFER_LOADED': 'transfer', 'WITHDRAW_EMPTY': 'withdraw',
                  'RETURN_EMPTY': 'return_empty', 'DETACH_TRANSFER_LOADED': 'detach_transfer'}
CARRY_STATES = ('ATTACHMENT_CONFIRMED', 'DETACH', 'RETURN_LOADED', 'TRANSFER_LOADED', 'DETACH_TRANSFER_LOADED', 'RELEASE',
                'WAIT_RECEIVER_CLEAR')
STATE_NAMES = {'APPROACH': '接近', 'CONTACT': '接触', 'ESTABLISH_VACUUM': '建立真空', 'ATTACHMENT_CONFIRMED': '吸附已确认', 'DETACH': '脱离',
               'RETURN_LOADED': '带载返回', 'TRANSFER_LOADED': '带载转运', 'DETACH_TRANSFER_LOADED': '脱垛并带载转运', 'RELEASE': '释放', 'WITHDRAW_EMPTY': '空载退离',
               'RETURN_EMPTY': '空载返回', 'COMPLETE': '完成', 'STOPPING': '正在停止', 'FAILED': '失败', 'CANCELLED': '已取消',
               'STOP_UNCONFIRMED': '停止未确认', 'PLAN_READY': '计划就绪', 'WAIT_RECEIVER_CLEAR': '等待落箱位清空'}
DISPLAY_PAUSE_S = 1.0          # vacuum / release dwell in playback: display only
TRACE_SAMPLES = 100            # TCP trace points per segment
TRAIL_POINTS = 1500            # measured TCP trail (bounded)
TRAIL_STEP_M = 0.002
SPEEDS = (0.5, 1., 2., 4., 8.)
CARTON_COLOURS = dict(rest='#ffd166', carried='#ff9f1c', released='#7bd88f')


def _rigid(pose):
    return np.asarray(pose, float).reshape(4, 4)


def _flange(model, q):
    frames = model.frames(np.asarray(q, float))
    return np.asarray(getattr(model, 'world_from_base', np.eye(4)), float) @ frames['link_6']


def _tcp(model, q):
    try:
        return np.asarray(model.tcp(np.asarray(q, float)), float)[:3, 3]
    except Exception:
        return _flange(model, q)[:3, 3]


def plan_carton(plan):
    """(id, rest pose, size, link_6-from-carton attachment) of the plan's target, or None."""
    target = (plan or {}).get('target') or {}
    attachment = (((plan or {}).get('binding') or {}).get('physical_cycle') or {}).get('attachment')
    if 'pose' not in target or 'size_m' not in target or attachment is None:
        return None
    return dict(id=target.get('id'), rest=_rigid(target['pose']), size=np.asarray(target['size_m'], float),
                attachment=_rigid(attachment), detection_index=target.get('detection_index'))


def _plan_candidate(plan):
    c = (plan or {}).get('candidate')
    if not isinstance(c, dict):
        c = (((plan or {}).get('binding') or {}).get('physical_cycle') or {}).get('candidate')
    return c if isinstance(c, dict) else None


def suction_layout(plan):
    """Where every cup meets the measured target face at the planned contact
    (user request 2026-12-01 "把吸附情况，在3维查看器里给我看"): the face rectangle,
    per cup its lip ring and the contour the seal rules judge (the central air
    opening under seal_contour CENTRE_OPENING, else the CAD lip ring), whether it
    counts as sealing, its opening's edge margin and how far its lip overhangs
    the face. Display only: computed from the plan's own candidate."""
    c = _plan_candidate(plan)
    if c is None or not all(k in c for k in ('face', 'tcp_pose', 'target_lip_rings_tcp')): return None
    face = c['face']; T = _rigid(c['tcp_pose'])
    centre = np.asarray(face['center_m'], float); n = np.asarray(face['normal'], float); n /= np.linalg.norm(n)
    u = np.asarray(face['u'], float); v = np.asarray(face['v'], float); half = np.asarray(face['size_m'], float) / 2
    sealing = set(c.get('active_ids') or ()); seal_rings = c.get('rings_tcp') or {}
    policy = (c.get('contact_search') or {}).get('seal_contour') or {}
    opening = policy.get('mode') == 'CENTRE_OPENING'
    world = lambda P: (T[:3, :3] @ np.asarray(P, float).T).T + T[:3, 3]
    cups = []
    for k, lip in c['target_lip_rings_tcp'].items():
        lip = np.asarray(lip, float); lip = lip[::max(1, len(lip) // 48)]
        L = world(lip); mid = L.mean(0)
        judged = np.asarray(seal_rings[k], float) if k in seal_rings else None
        r = (float(np.linalg.norm(judged - judged.mean(0), axis=1).mean()) if judged is not None
             else float(policy.get('opening_radius_m', .003)) if opening else float(np.linalg.norm(lip - lip.mean(0), axis=1).mean()))
        d = mid - centre; pu, pv = float(d @ u), float(d @ v)
        Lu, Lv = (L - centre) @ u, (L - centre) @ v
        over = float(max(0., np.max(np.abs(Lu) - half[0]), np.max(np.abs(Lv) - half[1])))
        margin = float(min(half[0] - abs(pu), half[1] - abs(pv)) - r)
        cups.append(dict(id=k, sealing=k in sealing, lip_tcp=lip, centre_tcp=lip.mean(0), lip_world=L, centre_world=mid,
                         judged_radius_m=r, uv_m=(pu, pv), lip_radius_m=float(np.linalg.norm(lip - lip.mean(0), axis=1).mean()),
                         lip_overhang_m=over, judged_edge_margin_m=margin))
    return dict(face=dict(center=centre, normal=n, u=u, v=v, half=half), cups=cups, contact_tcp=T,
                rule='CENTRE_OPENING' if opening else 'CAD_LIP_RING', target=(plan or {}).get('target', {}).get('id'))


class PlanTimeline:
    """One plan as a display timeline: the sent joint points of every segment in
    order, a display pause for the vacuum and for the release, and the planned TCP
    trace of each segment."""

    def __init__(self, plan, model, kind='cycle'):
        self.plan, self.model, self.kind = plan, model, kind
        self.carton = plan_carton(plan) if kind == 'cycle' else None
        # Plan A of the task 2026-12-07: the released carton lands on the transverse belt (the plan's own landing pose).
        self.landing = _transverse_view.landing_pose(plan) if kind == 'cycle' else None
        self.strategy_lines = _transverse_view.strategy_lines(plan) if kind == 'cycle' else []
        self.entries = []; self.traces = []; self.error = None
        stages = [s['stage'] for s in plan['segments']]
        release_after = max((k for k, s in enumerate(stages) if s in LOADED_STAGES), default=None)
        t = 0.
        for k, segment in enumerate(plan['segments']):
            prepared = segment['package']['prepared']; points = prepared['points']
            times = np.array([p['t'] for p in points], float); q = np.array([p['q'] for p in points], float)
            duration = max(float(prepared.get('send_duration_s', times[-1])), float(times[-1]), 1e-6)
            self.entries.append(dict(kind='move', stage=segment['stage'], index=k, t0=t, t1=t + duration, times=times, q=q))
            t += duration
            index = np.unique(np.linspace(0, len(q) - 1, min(TRACE_SAMPLES, len(q))).round().astype(int))
            try:
                xyz = np.array([_tcp(model, q[i]) for i in index])
            except Exception as e:
                xyz = np.zeros((0, 3)); self.error = self.error or f'{type(e).__name__}: {e}'
            self.traces.append(dict(stage=segment['stage'], index=k, xyz=xyz, fractions=index / max(1, len(q) - 1)))
            if self.carton is not None and segment['stage'] == 'contact':
                self.entries.append(dict(kind='vacuum', stage='contact', index=k, t0=t, t1=t + DISPLAY_PAUSE_S, q_hold=q[-1])); t += DISPLAY_PAUSE_S
            if self.carton is not None and k == release_after:
                self.entries.append(dict(kind='release', stage=segment['stage'], index=k, t0=t, t1=t + DISPLAY_PAUSE_S, q_hold=q[-1])); t += DISPLAY_PAUSE_S
        self.total = t
        self._starts = [e['t0'] for e in self.entries]
        grip = next((e for e in self.entries if e['kind'] == 'vacuum'), None)
        release = next((e for e in self.entries if e['kind'] == 'release'), None)
        self.grip_t = None if grip is None else grip['t1']
        self.release_t = None if release is None else release['t1']
        self.q_release = None if release is None else release['q_hold']
        self.motion_s = sum(e['t1'] - e['t0'] for e in self.entries if e['kind'] == 'move')

    def entry(self, t):
        t = float(np.clip(t, 0., self.total))
        return self.entries[max(0, min(len(self.entries) - 1, bisect_right(self._starts, t) - 1))]

    def q(self, t):
        e = self.entry(t)
        if e['kind'] != 'move':
            return e['q_hold']
        local = float(np.clip(t - e['t0'], 0., e['times'][-1])); times = e['times']
        i = int(np.clip(np.searchsorted(times, local, side='right') - 1, 0, len(times) - 2)) if len(times) > 1 else 0
        if len(times) < 2:
            return e['q'][0]
        span = times[i + 1] - times[i]; f = 0. if span <= 0 else (local - times[i]) / span
        return e['q'][i] + f * (e['q'][i + 1] - e['q'][i])

    def carton_state(self, t):
        """'rest' | 'carried' | 'released' (None without a target)."""
        if self.carton is None: return None
        if self.grip_t is None or t < self.grip_t: return 'rest'
        if self.release_t is None or t < self.release_t: return 'carried'
        return 'released'

    def carton_pose(self, t, q=None):
        state = self.carton_state(t)
        if state is None: return None, None
        if state == 'rest': return state, self.carton['rest']
        if state == 'released' and self.landing is not None: return state, self.landing
        joints = self.q_release if state == 'released' else (self.q(t) if q is None else q)
        return state, _flange(self.model, joints) @ self.carton['attachment']

    def label(self, t):
        e = self.entry(t); name = STAGE_NAMES.get(e['stage'], e['stage'])
        if e['kind'] == 'vacuum': return '建立真空（示意停顿，实际按压力判定）'
        if e['kind'] == 'release': return '释放（示意停顿，实际按压力判定）'
        moves = [x for x in self.entries if x['kind'] == 'move']
        return f"第 {moves.index(e) + 1}/{len(moves)} 段 {name}"


def manager_plan(manager):
    """(plan dict, kind) the view follows: a pending reset/move plan, else the task's complete plan."""
    reset = getattr(manager, 'reset', None)
    if isinstance(reset, dict) and reset.get('segments'): return reset, 'reset'
    plan = getattr(manager, 'plan', None)
    if isinstance(plan, dict) and plan.get('segments'): return plan, 'cycle'
    return None, None


class LiveFollower:
    """Carton and measured trail of the cycle that executes ``plan`` (display state only)."""

    def __init__(self):
        self.plan = None; self.attached = False; self.released_pose = None; self.last_pose = None
        self.trail = deque(maxlen=TRAIL_POINTS); self.state = None

    def reset(self, plan):
        self.plan = plan; self.attached = False; self.released_pose = None; self.last_pose = None; self.trail.clear(); self.state = None

    def update(self, manager, plan, carton, q, model):
        if plan is not self.plan: self.reset(plan)
        cycle = getattr(manager, 'cycle', None)
        mine = cycle is not None and getattr(cycle, 'plan', None) is plan
        state = cycle.state if mine else None
        holding = bool(getattr(getattr(manager, 'vacuum', None), 'holding', False))
        if state in ('APPROACH',) and self.state not in ('APPROACH',): self.trail.clear()   # a new execution of this plan
        self.state = state
        if carton is not None and mine:
            if state in CARRY_STATES and getattr(cycle, 'dry_run', None) is None: self.attached = True
            # Released: the pressure-confirmed release cleared the holding flag (a stop never does).
            # Decided before this sample's pose: the carton stays where it was while still held.
            if self.attached and not holding and state not in CARRY_STATES:
                self.attached = False; self.released_pose = self.last_pose
            if self.attached and q is not None:
                try: self.last_pose = _flange(model, q) @ carton['attachment']
                except Exception: pass
        if q is not None and mine and getattr(cycle, 'active', False):
            try:
                p = _tcp(model, q)
                if not self.trail or np.linalg.norm(p - self.trail[-1]) >= TRAIL_STEP_M: self.trail.append(p)
            except Exception: pass

    def carton_state(self):
        if self.attached and self.last_pose is not None: return 'carried', self.last_pose
        if self.released_pose is not None: return 'released', self.released_pose
        return 'rest', None


class MotionDisplay:
    """What the 3D view shows at one instant: robot joints, optional ghost joints,
    the target carton, the planned TCP traces and the measured trail."""

    def __init__(self, model, clock=time.monotonic):
        self.model, self.clock = model, clock
        self.timeline = None; self.mode = 'LIVE'; self.playing = False; self.t = 0.; self.speed = 1.; self._wall = None
        self.live = LiveFollower(); self.error = None
        self._suction_plan = None; self._suction = None

    # -- plan binding -----------------------------------------------------------
    def sync(self, manager):
        """Follow the manager's current plan; a changed plan ends any playback. True when it changed."""
        plan, kind = manager_plan(manager)
        if plan is None and getattr(manager, 'phase', None) == 'RESETTING' and self.timeline is not None and self.timeline.kind == 'reset':
            return False   # the reset being executed keeps its path on screen
        current = None if self.timeline is None else self.timeline.plan
        if plan is current: return False
        self.stop()
        if plan is None or self.model is None:
            self.timeline = None; return True
        try:
            self.timeline = PlanTimeline(plan, self.model, kind); self.error = self.timeline.error
        except Exception as e:
            self.timeline = None; self.error = f'{type(e).__name__}: {e}'
        return True

    def suction(self, manager, q, source):
        """suction_layout of the task's plan plus, at the displayed joints, each
        cup centre's distance to the face plane (negative = pressed past it)."""
        plan = getattr(manager, 'plan', None)
        if plan is not self._suction_plan:
            self._suction_plan = plan
            try: self._suction = suction_layout(plan) if isinstance(plan, dict) else None
            except Exception: self._suction = None
        layout = self._suction
        if layout is None: return None
        live = None
        if q is not None and self.model is not None:
            try:
                T = np.asarray(self.model.tcp(np.asarray(q, float)), float); f = layout['face']
                gaps = [float((T[:3, :3] @ c['centre_tcp'] + T[:3, 3] - f['center']) @ f['normal']) for c in layout['cups']]
                live = dict(tcp=T, gaps_m=gaps, source=source)
            except Exception: live = None
        pressure = None
        try:
            vacuum = getattr(manager, 'vacuum', None)
            if vacuum is not None and getattr(vacuum, 'connected', False): pressure = vacuum.pressure()['kpa']
        except Exception: pressure = None
        cycle = getattr(manager, 'cycle', None)
        return dict(layout, live=live, pressure_kpa=pressure, holding=bool(getattr(getattr(manager, 'vacuum', None), 'holding', False)),
                    cycle_state=getattr(cycle, 'state', None) if cycle is not None and getattr(cycle, 'plan', None) is plan else None)

    @staticmethod
    def executing(manager):
        cycle = getattr(manager, 'cycle', None)
        return bool(cycle is not None and getattr(cycle, 'active', False)) or getattr(manager, 'phase', None) == 'RESETTING'

    # -- playback ---------------------------------------------------------------
    def play(self):
        if self.timeline is None: raise ValueError('没有可回放的计划：请先完成规划')
        if self.mode != 'PLAYBACK' or self.t >= self.timeline.total - 1e-9: self.t = 0.
        self.mode = 'PLAYBACK'; self.playing = True; self._wall = self.clock()

    def pause(self):
        self.advance(); self.playing = False

    def seek(self, t):
        if self.timeline is None: return
        self.mode = 'PLAYBACK'; self.t = float(np.clip(t, 0., self.timeline.total)); self._wall = self.clock()

    def stop(self):
        """Back to the live view."""
        self.mode = 'LIVE'; self.playing = False; self.t = 0.; self._wall = None

    def advance(self):
        if self.mode != 'PLAYBACK' or not self.playing or self.timeline is None: return
        now = self.clock(); self.t += (now - (self._wall if self._wall is not None else now)) * self.speed; self._wall = now
        if self.t >= self.timeline.total:
            self.t = self.timeline.total; self.playing = False

    # -- one frame --------------------------------------------------------------
    def live_joints(self, manager, fallback):
        """Measured joints: the running cycle's own 50 Hz feedback, else ``fallback`` (q, source)."""
        cycle = getattr(manager, 'cycle', None)
        feedback = getattr(cycle, 'last_feedback', None) if cycle is not None and getattr(cycle, 'active', False) else None
        if feedback and feedback.get('actual_q') is not None:
            return np.asarray(feedback['actual_q'], float), '实测关节（执行反馈）'
        return fallback

    def frame(self, manager, fallback):
        """dict(robot_q, source, ghost_q, carton, hide_box, traces, trail, marker, lines, playback)."""
        self.sync(manager)
        if self.mode == 'PLAYBACK' and (self.executing(manager) or self.timeline is None): self.stop()
        self.advance()
        q_live, source = self.live_joints(manager, fallback)
        tl = self.timeline; lines = []; carton = None; hide = None; marker = None; ghost = None; current = None; progress = None
        plan_carton_ = None if tl is None else tl.carton
        if tl is not None:
            self.live.update(manager, tl.plan, plan_carton_, q_live, self.model)
        if self.mode == 'PLAYBACK':
            q = tl.q(self.t); entry = tl.entry(self.t); current = entry['index']
            if entry['kind'] == 'move': progress = (self.t - entry['t0']) / max(entry['t1'] - entry['t0'], 1e-9)
            else: progress = 1.
            state, pose = tl.carton_pose(self.t, q)
            if state is not None: carton = (state, pose, plan_carton_['size']); hide = plan_carton_['id']
            if q_live is not None and np.max(np.abs(q_live - q)) > np.deg2rad(1.): ghost = q_live
            lines.append(f"▶ 规划回放（规划结果，不是机器人反馈）· {tl.label(self.t)} · {self.t:.1f}/{tl.total:.1f} s · ×{self.speed:g}"
                         + ('' if self.playing else ' · 已暂停'))
            robot_q, robot_source = q, '规划回放'
        else:
            robot_q, robot_source = q_live, source
            cycle = getattr(manager, 'cycle', None)
            mine = tl is not None and cycle is not None and getattr(cycle, 'plan', None) is tl.plan
            if tl is not None and plan_carton_ is not None:
                state, pose = self.live.carton_state()
                if state != 'rest': carton = (state, pose, plan_carton_['size']); hide = plan_carton_['id']
            if mine and getattr(cycle, 'active', False):
                stage = MOVEMENT_STAGE.get(cycle.state)
                current = next((e['index'] for e in tl.entries if e['kind'] == 'move' and e['stage'] == stage), None)
                if current is None and stage == 'detach':    # detach_transfer (one loaded segment)
                    current = next((e['index'] for e in tl.entries if e['kind'] == 'move' and e['stage'] == 'detach_transfer'), None)
                feedback = getattr(cycle, 'last_feedback', None) or {}
                text = f"● 真机同步 · {STATE_NAMES.get(cycle.state, cycle.state)}"
                total = feedback.get('total_points') or 0
                if cycle.state in MOVEMENT_STAGE and total and cycle.state not in ('ESTABLISH_VACUUM', 'ATTACHMENT_CONFIRMED'):
                    progress = min(1., (feedback.get('sent_points') or 0) / total)
                    text += f" · 已发送 {100 * progress:.0f}%"
                error = feedback.get('tracking_error_rad')
                if error is not None:
                    try: text += f" · 跟踪误差最大 {np.rad2deg(np.max(np.abs(np.asarray(error, float)))):.2f}°"
                    except Exception: pass
                if getattr(cycle, 'dry_run', None) is not None: text += ' · 空载演练（不吸附，箱子不随动）'
                lines.append(text)
            elif tl is not None and tl.kind == 'reset' and getattr(manager, 'phase', None) == 'RESETTING':
                lines.append('● 真机同步 · 复位 / 移动执行中')
            elif tl is not None:
                lines.append(('复位 / 移动路径' if tl.kind == 'reset' else '计划路径') + f"已显示：{len(tl.traces)} 段 · 运动 {tl.motion_s:.1f} s · 点“▶ 回放计划”查看")
            if carton is not None:
                lines.append({'carried': '箱子按计划附着变换随吸具显示（非实测箱位）', 'released': '箱子显示在释放时的位置（之后去向未建模）'}[carton[0]])
        if tl is not None:
            lines += tl.strategy_lines
            if tl.landing is not None and carton is not None and carton[0] == 'released':
                lines.append('◎ 已释放的箱 = 方案 A 的落点：释放位竖直落到横带面（按包络），之后随横带出料未建模')
        if tl is not None and current is not None and progress is not None and len(tl.traces[current]['xyz']):
            trace = tl.traces[current]; f = trace['fractions']
            marker = np.array([np.interp(progress, f, trace['xyz'][:, k]) for k in range(3)])
        if self.error: lines.append('计划路径显示错误：' + self.error)
        suction = self.suction(manager, robot_q, robot_source)
        return dict(suction=suction, robot_q=robot_q, source=robot_source, ghost_q=ghost, live_source=source, carton=carton, hide_box=hide,
                    traces=[] if tl is None else tl.traces, current=current, trail=list(self.live.trail) if self.mode == 'LIVE' else [],
                    marker=marker, lines=lines, playback=self.mode == 'PLAYBACK')
