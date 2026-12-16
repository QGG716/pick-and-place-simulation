"""Fake-IO continuous job on the real scheduling code (task 2026-12-03, step 0d).

Runs the real ``TaskManager`` (50 Hz supervisor, standing observation thread,
prepare_plan/execute entries), the real ``ContinuousJob`` and the real
``Cycle`` state machine against simulated devices on the wall clock:

- robot: a sample stream (``--sample-hz``, measured-speed style), linear motion
  of each submitted segment for ``send_duration_s x --motion-scale`` and the
  supervisor's arrival confirmation after the 0.4 s dwell (motion, not software);
- vacuum: pressure heartbeats (10 Hz) following the valve commands;
- camera: a 30 fps frame stream (stamp of the latest 1/30 s tick);
- detection / perception+scene / planning: fixed sleeps (``--detect-s``,
  ``--scene-s``, ``--plan-s``), so only the scheduling between them is measured.

Every device is fake; nothing is sent anywhere and nothing is executable. The
software gap G of each round boundary is the previous COMPLETE to the next
approach submit; it is broken down at every junction from the logged times.

Usage: python tools/software_gap_fake_job.py --output DIR [--boxes 4] [--motion-scale 0] [--batch [--per-frame N]]
       [--clearing-s 3] [--wait-position BEFORE_NEXT_ROUND|BEFORE_TRANSFER] [--after-cycle AFTER_COMPLETE|...]
       [--grip-fail-at 1[,3]] [--grip-failed-target SKIP_REST_OF_JOB]

``--grip-fail-at N``: the N-th grip of the job builds no vacuum (the field's grip failure,
job 11d94875); the cycle follows grip_failure_policy RECORD_RELEASE_AND_CONTINUE_EMPTY and that
carton stays in the frames. ``--grip-failed-target`` sets continuous_job.grip_failed_target.
"""
from __future__ import annotations

import argparse
from dataclasses import replace
import json
import math
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(ROOT / 'tests'))

from unloading_sim.workbench.contracts import RGBDFrame, DeviceTime, Stamp, Source  # noqa: E402
from unloading_sim.workbench.single_carton import cycle_structure as cs  # noqa: E402
from unloading_sim.workbench.single_carton import runtime  # noqa: E402
from unloading_sim.workbench.single_carton.config import load  # noqa: E402
from unloading_sim.workbench.continuous import job as J  # noqa: E402

# Field plan 98dc1d9d (2026-12-02, merged detach+transfer): send durations of the four segments.
FIELD_DURATIONS = dict(approach=18.0, contact=4.7, detach_transfer=34.1, return_empty=9.3)
Q0 = np.deg2rad([92.4, 60, -110, 30, 90, -87.3])
LOG = []
LOG_LOCK = threading.Lock()


def log(kind, **values):
    with LOG_LOCK:
        LOG.append(dict(t=time.monotonic(), kind=kind, thread=threading.current_thread().name, **values))


class SimRobot:
    """Execution service stand-in: sample stream, timed segments, arrival after the dwell."""

    def __init__(self, scale, sample_hz=200., dwell_s=0.4):
        self.scale, self.dwell_s = scale, dwell_s
        self.q = Q0.copy(); self.motion = None; self.ticket = 0; self.calls = 0; self.task = None
        self.lock = threading.Lock(); self.sequence = 0; self.sample = None; self.closing = threading.Event()
        self.period = 1. / sample_hz
        self._sample()
        threading.Thread(target=self._run, daemon=True, name='sim-robot-feedback').start()

    def _state(self, now):
        m = self.motion
        if m is None:
            return self.q, np.zeros(6)
        f = 1. if m['T'] <= 0 else min(1., max(0., (now - m['t0']) / m['T']))
        q = m['a'] + (m['b'] - m['a']) * f
        v = np.zeros(6) if f >= 1 or m['T'] <= 0 else (m['b'] - m['a']) / m['T']
        return q, v

    def _sample(self):
        now = time.monotonic()
        with self.lock:
            q, v = self._state(now)
            self.sequence += 1
            self.sample = dict(source='LIVE', q=list(map(float, q)), velocity=list(map(float, v)), received_s=now,
                               sequence=self.sequence, alarm=False, enabled=True, velocity_source='MEASURED_UDP_SPEED')

    def _run(self):
        while not self.closing.wait(self.period):
            self._sample()

    def submission_ticket(self):
        return self.ticket

    def submit(self, package, cancel_ticket=None):
        points = package['prepared']['points']
        with self.lock:
            q, _ = self._state(time.monotonic())
            self.q = q
            self.calls += 1; self.task = f'motion-{self.calls}'
            T = float(package['prepared'].get('send_duration_s', 0.)) * self.scale
            self.motion = dict(a=np.asarray(points[0]['q'], float), b=np.asarray(points[-1]['q'], float), t0=time.monotonic(), T=T)
        log('submit', stage=package.get('stage'), motion=self.task, duration_s=T)
        return self.task

    def snapshot(self):
        with self.lock:
            return dict(self.sample)

    def feedback(self):
        now = time.monotonic()
        with self.lock:
            m = self.motion
            if m is None:
                return dict(task_id=self.task, state='READY', arrival_confirmed=False, stop_confirmed=False)
            done = now >= m['t0'] + m['T']
            arrived = now >= m['t0'] + m['T'] + self.dwell_s
            if done:
                self.q = m['b']
            return dict(task_id=self.task, state='SUCCEEDED' if done else 'EXECUTING', arrival_confirmed=arrived, stop_confirmed=False)

    def request_stop(self):
        self.ticket += 1

    def close(self):
        self.closing.set()


class SimVacuum:
    def __init__(self, fail_at=()):
        self.holding = False; self.monitor_holding = False; self.task_id = None; self.inhibited = True
        self.target = 0.; self.changed = 0.; self.lock = threading.Lock()
        self.fail_at = set(fail_at); self.grips = 0

    def pressure(self):
        now = time.monotonic()
        kpa = self.target if now - self.changed > 0.05 else 0.
        return dict(source='LIVE', channel='gripper', integrity='CHECKED_BINARY', kpa=kpa, received_s=math.floor(now * 10) / 10)

    def claim(self, task, record, on_fault):
        self.task_id = task; self.inhibited = False

    def establish(self, task):
        self.grips += 1
        failed = self.grips in self.fail_at          # no seal: the pressure stays at 0 kPa (field 11d94875: -2..-4 kPa)
        self.holding = True; self.target = 0. if failed else -65.; self.changed = time.monotonic()
        log('valve', command='grip', no_vacuum=failed)

    def release(self, task):
        self.monitor_holding = False; self.target = 0.; self.changed = time.monotonic(); log('valve', command='release')

    def inhibit(self):
        self.inhibited = True

    def unclaim(self, released=False):
        if released:
            self.holding = False
        if not self.holding:
            self.task_id = None


class SimCamera:
    """30 fps stream: the frame of the latest 1/30 s tick."""

    def __init__(self):
        self.base = Stamp.receive(Source.LIVE); self.obstacle = False
        self.gone = set()               # detection indices of cartons taken away (their face no longer seen)

    @property
    def frame(self):
        now = time.monotonic_ns(); tick = now - now % int(1e9 / 30); n = tick // int(1e9 / 30)
        stamp = replace(self.base, received_monotonic_ns=int(tick))
        return RGBDFrame(f'frame-{n}', 'sim-serial', dict(fps=30), int(n), int(n), DeviceTime(n / 30 * 1000, 'camera'),
                         DeviceTime(n / 30 * 1000, 'camera'), stamp,
                         dict(width=W, height=H, fx=150, fy=150, ppx=W / 2, ppy=H / 2, model='SYNTHETIC_PINHOLE', coeffs=[0] * 5), .001,
                         np.full((H, W, 3), 120, np.uint8), self.depth())

    def depth(self):
        d = np.full((H, W), 1500, np.uint16)
        for index in self.gone:
            d[mask_of(index)] = 1800        # the carton left: its pixels now see 30 cm deeper (batch recheck taken_gone)
        if self.obstacle:
            d[55:65, 75:85] = 1450          # a new object 5 cm in front of the seen surface, inside the recheck sweep
        return d


W, H = 160, 120


def mask_of(index):
    m = np.zeros((H, W), bool); m[40:80, 5 + 25 * index:25 + 25 * index] = True
    return m


def box(index, y):
    c = np.array([-0.70, y, 0.30]); h = np.array([0.08, 0.075, 0.05])
    corners = [list(c + np.array([sx, sy, sz]) * h) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    T = np.eye(4); T[:3, 3] = c
    return dict(detection_index=index, id=f'carton-{index}', corners_m=corners, measured_box=dict(corners_m=corners),
                pose=T.tolist(), size_m=list(2 * h))


def make_plan(observation, policy, release):
    q0 = list(map(float, observation.q_start))
    # --direct-next (return_to OBSERVATION_START_KEEP_J1): poses relative to the observation start Q0, so a carton
    # planned from the previous release pose still grasps and releases where the others do; else relative to q_start.
    anchor = Q0 if cs.returns_to_observation(policy) else np.asarray(q0)
    qr = list(np.asarray(anchor) + np.deg2rad([-40, -10, 20, -30, 0, 0]))
    q_back = q0
    extra = {}
    if cs.returns_to_observation(policy):
        j1 = getattr(observation, 'return_j1_rad', None)
        q_back = list(cs.observation_return([q0[0] if j1 is None else j1] + q0[1:], np.rad2deg(Q0)))
        extra = dict(q_return=q_back, observation_return=dict(rule='OBSERVATION_START_ARM_WITH_Q_START_J1', basis='fake-io',
                                                               observation_start_q_deg=[float(x) for x in np.rad2deg(Q0)],
                                                               **({} if j1 is None else dict(j1_rule=cs.BATCH_HEAD_J1_RULE, j1_rad=j1))))
    ends = [list(np.asarray(anchor) + np.deg2rad([0, 5, -5, 0, 0, 0])), list(np.asarray(anchor) + np.deg2rad([0, 6, -6, 0, 0, 0])), qr, q_back]
    segments, start = [], q0
    for stage, end in zip(cs.stages(policy), ends):
        segments.append(dict(stage=stage, package=dict(stage=stage, prepared=dict(
            points=[dict(q=list(start)), dict(q=list(end))], send_duration_s=FIELD_DURATIONS[stage]))))
        start = end
    # The empty return's world carries the released carton (planner.plan_empty_return), the drop envelope.
    segments[-1]['package']['evidence'] = dict(released_carton=dict(released_carton=dict(
        id='released', size=[0.15, 0.19, 0.21], pose=np.eye(4).tolist(), category='released_carton')))
    return dict(full_path_validated=True, segments=segments, q_start=q0, q_release=qr, cycle_structure=policy, **extra,
                release_pose=dict(release, q_release=qr, evidence=dict(check=dict(valid=True))),
                target=None, binding=dict(physical_cycle=dict(attachment=np.eye(4).tolist(), site_scene=dict(world=[]))), candidate=dict())


class Probe(runtime.TaskManager):
    def _cycle_transition(self, cycle, state):
        log('cycle', state=state, task=cycle.task_id)
        super()._cycle_transition(cycle, state)

    def install_standing(self, standing, forced=False):
        ok = super().install_standing(standing, forced=forced)
        log('standing_install', ok=ok, frame_received=standing.observation.frame.stamp.received_monotonic_ns / 1e9,
            build_s=standing.build_s, window_s=standing.observation.capture_checks.get('window_s'),
            seeded=getattr(getattr(self.standing_observer, 'gate', None), 'seeded', None))
        return ok

    def prepare_plan(self, selected=None):
        log('prepare_plan_enter')
        try:
            return super().prepare_plan(selected)
        finally:
            log('prepare_plan_return', phase=self.phase)

    def execute(self):
        log('execute_enter')
        try:
            return super().execute()
        finally:
            log('execute_return')


def build(args, folder):
    from test_detach_transfer_one_segment_20261202 import MERGED
    from test_observation_release_separate_20261202 import RELEASE
    from eco65_test_inputs import use_synthetic_remote_detector
    from unloading_sim.workbench.single_carton import self_filter
    from unloading_sim.workbench.controlled.trajectory import Authority  # noqa: F401
    self_filter.RobotSelfFilter = lambda *a: None
    c = use_synthetic_remote_detector(load(ROOT / 'configs/workbench/single_carton.example.json'), folder)
    standing = dict(refresh_s=30, basis='fake-io measurement')
    if args.after_cycle != 'AFTER_COMPLETE':
        standing['after_cycle'] = dict(mode=args.after_cycle, basis='decision Q 2026-12-03 (fake-io measurement)')
    receiver = dict(mode='USER_CONFIRMED_SELF_CLEARING', clearing_time_s=args.clearing_s, basis='fake-io measurement')
    if args.wait_position != 'BEFORE_NEXT_ROUND':
        receiver.update(wait_position=args.wait_position, wait_position_basis='decision L 2026-12-03 (fake-io measurement)')
    c.update(record_root=str(folder / 'records'), scene_build='SEQUENTIAL', observation_mode='CONTINUOUS_STANDING',
             standing_observation=standing, resident_workers=False, start_joint_check='ENABLED',
             continuous_job=dict(max_cartons=args.boxes, receiver_clearing=receiver,
                                 **(dict(batch=dict(mode='SINGLE_VIEW_BATCH', basis='B1-B8 fake-io measurement',
                                                    **({} if not args.direct_next else dict(next_carton_start=dict(
                                                        mode='RELEASE_POSE_DIRECT', basis='user decision 2026-12-09 (fake-io)'))),
                                                    **({} if args.taken_presence is None else dict(taken_presence=dict(
                                                        mode=args.taken_presence, basis='fake-io measurement')))))
                                    if args.batch else {}),
                                 **(dict(grip_failed_target=dict(mode=args.grip_failed_target, basis='user decision 2026-12-07 (fake-io)'))
                                    if args.grip_failed_target else {})))
    if args.pressure_record_only:
        grip, release = (float(x) for x in args.pressure_record_only.split(','))
        c['vacuum']['pressure_record_only'] = dict(mode='RECORD_ONLY_SHORT_DWELL', grip_dwell_s=grip, release_dwell_s=release,
                                                   basis='user decision 2026-12-16 (fake-io)')
    if args.grip_fail_at:
        c['grip_failure_policy'] = dict(mode='RECORD_RELEASE_AND_CONTINUE_EMPTY', basis='user decision 2026-12-01 (fake-io)')
    if args.live_pause:
        c['live_inference_during_cycle'] = dict(mode='PAUSED', basis='4a fake-io measurement')
    c['vacuum'] = dict(c['vacuum'], grip_dwell_s=args.grip_dwell_s, release_dwell_s=args.release_dwell_s)
    # Fake devices only: the example's execution lock (2026-11-14 incident) is dropped from this
    # in-memory copy so the simulated robot runs; no file is changed and nothing reaches a device.
    c.pop('execution_lock', None)
    cycle = dict(MERGED)
    if args.direct_next:
        # batch.next_carton_start RELEASE_POSE_DIRECT needs the return to the observation start (config_issues).
        cycle.update(return_to='OBSERVATION_START_KEEP_J1', return_to_basis='user decision 2026-12-02 (fake-io)')
        c.update(cycle_structure=cycle, pre_execute_visual_recheck='DISABLED_BY_USER', pre_execute_visual_recheck_basis='fake-io',
                 observation_start=dict(q_deg=[float(x) for x in np.rad2deg(Q0)], basis='fake-io'), release_pose=dict(RELEASE))
        issues = J.config_issues(c)
        if issues:
            raise SystemExit('config_issues: ' + '; '.join(issues))
    policy = cs.settings(dict(cycle_structure=cycle))
    robot = SimRobot(args.motion_scale, args.sample_hz); camera = SimCamera()
    vacuum = SimVacuum(int(x) for x in str(args.grip_fail_at or '').split(',') if x)
    boxes = [box(i, 0.15 * (i - 1.5)) for i in range(args.boxes + 1)]

    def infer_standing(frame, generation, cancelled):
        log('detect_start', frame=frame.observation_id); time.sleep(args.detect_s); log('detect_end')
        return SimpleNamespace(detections=[{}] * len(boxes), masks=[mask_of(b['detection_index']) for b in boxes], observation_id=frame.observation_id)

    vision = SimpleNamespace(infer_standing=infer_standing)
    backend = _Backend(vision, camera)
    authority = SimpleNamespace(invalidate=lambda: None, verify=lambda *a: None, _lock=threading.Lock())

    def plan_cycle(observation, boxes_, folder_, progress=None, selected=None, cancelled=None, scene=None, finalize=None, deadline=None):
        log('plan_start'); time.sleep(args.plan_s)
        plan = make_plan(observation, policy, RELEASE)
        plan['target'] = next(b for b in boxes_ if b['detection_index'] == selected[0])
        if finalize is not None:
            finalize(plan, lambda stage: None)
        log('plan_end')
        return plan

    def plan_cycle_isolated(observation, boxes_, folder_, progress=None, selected=None, cancelled=None, scene=None, finalize=None, deadline=None,
                            fast_only=False):
        log('preplan_start', selected=list(selected)); time.sleep(args.preplan_s if args.preplan_s is not None else args.plan_s)
        plan = make_plan(observation, policy, RELEASE)
        plan['target'] = next(b for b in boxes_ if b['detection_index'] == selected[0])
        plan['binding']['physical_cycle']['site_scene'] = scene
        log('preplan_end')
        return SimpleNamespace(plan=plan, promote=lambda: plan, discard=lambda reason='': None)

    planner = SimpleNamespace(authority=authority, build=lambda: None, init=dict(parameters=dict(robot_description='fake')),
                              track=lambda path: None, plan_cycle=plan_cycle, plan_cycle_isolated=plan_cycle_isolated,
                              binding=lambda: 'sim-binding', close=lambda: None, next_drop_obstacle=None)
    model = SimpleNamespace(camera=lambda q, cal: {'T_world_camera': np.eye(4)}, tcp=lambda q: np.eye(4),
                            frames=lambda q: {'link_6': np.eye(4)}, world_from_base=np.eye(4))
    calibration = SimpleNamespace(parent_frame='link_1', raw={})
    manager = Probe(backend, robot, vacuum, planner, model, calibration, c)
    remaining = list(boxes)

    def perceive(observation, result, target, record, record_npz, track, cancelled, progress, precomputed=None):
        log('perceive_start'); time.sleep(args.scene_s)
        # --per-frame N: only the first N remaining cartons are measurable in this frame (field 0f: 2 per view), so
        # a batch ends after them and the next batch starts with a new observation (G_batch boundaries).
        target.boxes = [b for b in remaining][:args.per_frame or None]; target.scene = dict(world=[], observation_id=observation.frame.observation_id)
        log('perceive_end')
        return []

    manager.perceive = perceive
    manager.classify = lambda boxes_, rejected, scene: ('TARGET_READY', '') if boxes_ else ('GEOMETRY_UNRESOLVED', 'none')
    manager.submit_scene_precompute = lambda observation: (log('scene_precompute'), None)[1]
    manager.check_contact = lambda q, plan: None
    manager.check_release = lambda q, plan: None
    # Recheck sweep stand-in: one solid around the optical axis at 1.4-1.6 m (sees the flat 1.5 m scene, unchanged).
    manager.self_filter = SimpleNamespace(world_solids=lambda q: [dict(lower=np.array([-.1, -.1, 1.4]), upper=np.array([.1, .1, 1.6]))],
                                          contains=lambda pts, q, group_size=1: np.zeros(len(pts), bool))
    original_ready = manager._cycle_transition

    completes = []

    def on_cycle(cycle, state, _orig=original_ready):
        if state == 'COMPLETE':
            completes.append(1)
        # --still-present-after N: the N-th COMPLETE carried nothing (pressure said released, the carton never
        # left - 12-01 bf0ab8b6): it stays measurable and its face stays in the frame. A failed grip
        # (--grip-fail-at) leaves its carton in place too.
        stays = args.still_present_after is not None and len(completes) == args.still_present_after
        if (state == 'COMPLETE' and cycle.plan and cycle.plan.get('target') in remaining and not stays
                and not cycle.grip_failed):
            remaining.remove(cycle.plan['target'])
            camera.gone.add(cycle.plan['target']['detection_index'])
        if state == 'COMPLETE':
            camera.obstacle = args.obstacle_after is not None and len(completes) == args.obstacle_after
        _orig(cycle, state)
    manager._cycle_transition = on_cycle
    return manager, robot, c


class _Backend:
    def __init__(self, vision, camera):
        self.vision, self.camera = vision, camera
        self.observation_generation = 1; self.observation_lock = threading.Lock()

    @property
    def frame(self):
        return self.camera.frame

    def device_state(self, k):
        return '数据有效'

    def sample_state(self, *a):
        return 'LIVE_VALID'


def analyse(job_status):
    """G per boundary: COMPLETE of the previous round -> approach submit of the next, with junctions."""
    rounds = []
    completes = [e for e in LOG if e['kind'] == 'cycle' and e['state'] == 'COMPLETE']
    submits = [e for e in LOG if e['kind'] == 'submit' and e['stage'] == 'approach']
    for c in completes:
        nxt = next((s for s in submits if s['t'] > c['t']), None)
        if nxt is None:
            continue
        window = [e for e in LOG if c['t'] <= e['t'] <= nxt['t']]
        first = lambda kind, **m: next((e['t'] - c['t'] for e in window if e['kind'] == kind and all(e.get(k) == v for k, v in m.items())), None)
        install = next((e for e in window if e['kind'] == 'standing_install' and e['ok']), None)
        rounds.append(dict(
            G_s=round(nxt['t'] - c['t'], 4),
            frame_received_after_complete_s=None if install is None else round(install['frame_received'] - c['t'], 4),
            detect_start_s=first('detect_start'), detect_end_s=first('detect_end'),
            perceive_end_s=first('perceive_end'), standing_installed_s=first('standing_install', ok=True),
            prepare_plan_enter_s=first('prepare_plan_enter'), plan_start_s=first('plan_start'), plan_end_s=first('plan_end'),
            prepare_plan_return_s=first('prepare_plan_return'), execute_enter_s=first('execute_enter'),
            approach_submit_s=round(nxt['t'] - c['t'], 4), stationary_window_s=None if install is None else install['window_s'],
            seeded_samples=None if install is None else install['seeded']))
    return rounds


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--boxes', type=int, default=4)
    ap.add_argument('--motion-scale', type=float, default=0.)
    ap.add_argument('--sample-hz', type=float, default=200.)
    ap.add_argument('--clearing-s', type=float, default=3.)
    ap.add_argument('--wait-position', default='BEFORE_NEXT_ROUND')
    ap.add_argument('--after-cycle', default='AFTER_COMPLETE')
    ap.add_argument('--detect-s', type=float, default=0.)
    ap.add_argument('--scene-s', type=float, default=0.)
    ap.add_argument('--plan-s', type=float, default=0.)
    ap.add_argument('--grip-dwell-s', type=float, default=1.)
    ap.add_argument('--release-dwell-s', type=float, default=1.)
    ap.add_argument('--timeout-s', type=float, default=600.)
    ap.add_argument('--batch', action='store_true')
    ap.add_argument('--per-frame', type=int, default=None, help='measurable cartons per frame (default all)')
    ap.add_argument('--preplan-s', type=float, default=None)
    ap.add_argument('--live-pause', action='store_true')
    ap.add_argument('--obstacle-after', type=int, default=None, help='an object appears in the recheck sweep after this COMPLETE only')
    ap.add_argument('--still-present-after', type=int, default=None,
                    help='the carton of this COMPLETE never left (pressure released, carton in place)')
    ap.add_argument('--taken-presence', choices=('REQUIRE_GONE', 'OFF'), default=None,
                    help='continuous_job.batch.taken_presence mode (absent = not configured = OFF)')
    ap.add_argument('--grip-fail-at', default=None, help='comma list: these grips (1-based, in job order) build no vacuum')
    ap.add_argument('--pressure-record-only', default=None, metavar='GRIP_S,RELEASE_S',
                    help='vacuum.pressure_record_only with these valve dwells (user decision 2026-12-16)')
    ap.add_argument('--grip-failed-target', default=None, choices=['SKIP_REST_OF_JOB'])
    ap.add_argument('--direct-next', action='store_true',
                    help='continuous_job.batch.next_carton_start RELEASE_POSE_DIRECT (user decision 2026-12-09)')
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    manager, robot, config = build(args, args.output)
    manager.start_standing()
    # first observation: wait until the standing observation is installed
    deadline = time.monotonic() + 30
    while manager.standing is None and time.monotonic() < deadline:
        time.sleep(.01)
    job = J.ContinuousJob(manager, config, execute_gate=lambda: [], record_root=args.output / 'records')
    started = time.monotonic(); job.start(); job.thread.join(args.timeout_s)
    status = job.status()
    rounds = analyse(status)
    result = dict(schema='eco65_software_gap_fake_job_v1', args={k: (str(v) if isinstance(v, Path) else v) for k, v in vars(args).items()},
                  field_send_durations_s=FIELD_DURATIONS, end=status['end'], completed=status['completed'],
                  grip_failed_rounds=status['grip_failed_rounds'], grip_failed_targets=status.get('grip_failed_targets'),
                  job_wall_s=time.monotonic() - started, boundaries=rounds, job_folder=status['folder'],
                  scope='FAKE_IO_SCHEDULING_MEASUREMENT_NOT_EXECUTABLE_PHYSICAL_NOT_RUN')
    (args.output / 'fake-job-result.json').write_text(json.dumps(result, indent=1, ensure_ascii=False, default=str))
    (args.output / 'fake-job-log.json').write_text(json.dumps(LOG, default=str))
    G = [r['G_s'] for r in rounds]
    print(json.dumps(dict(end=status['end']['reason'], completed=status['completed'], G_s=G), ensure_ascii=False))
    for r in rounds:
        print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()})
    robot.close(); manager.closing.set()
    if manager.standing_observer is not None:
        manager.standing_observer.close()


if __name__ == '__main__':
    main()
