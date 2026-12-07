"""End-to-end fake-IO batch job on the real planner, with UI-process stall measurement (round 3 task 3.2).

Runs, in this one process (the stand-in for the UI process), the production ``TaskManager``
(50 Hz supervisor, standing observation, prepare_plan/execute), the production
``ContinuousJob`` in batch mode and the real ``SinglePlanner`` of the given configuration
(its native workers, its planning process when ``batch_preplan_process`` is on, its
record-only audit worker, its box-recovery and rejected-contact children) on one saved field
record:

- camera: the record's RGB-D re-stamped every 33 ms in this process (labelled
  SYNTHETIC_IN_PROCESS_LIVE_STAMP); the depth of a carton is removed (no return) from its release
  confirmation on, and the full frame is restored at the release of the batch's last carton (or at
  the batch end): the same cartons stand again for the next batch (a simulated restock);
- detection / segmentation: the real continuous LiveVision with a fake model returning the
  record's own detections and SAM masks after ``--detect-s`` / ``--segment-s``;
- robot: a sample stream (``--sample-hz``), each submitted segment followed point by point
  along its sent points in ``send_duration_s x --motion-scale``, arrival after a 0.4 s dwell;
  it starts at the record's q_start;
- vacuum: pressure heartbeats (10 Hz) following the valve commands.

Measured in this process while the job runs:

- a ticker thread sleeping 20 ms per step (like the field cycle check), its wake-up gaps;
- every call of ``Cycle.tick`` (the supervisor's cycle check), its actual intervals;
- every garbage collection (``gc.callbacks``): generation, duration, thread, cycle state;
- every cycle transition.

Windows: a cycle is *active* from APPROACH to the release confirmation (RETURN_EMPTY), as in
the round 3 task 3.2; *moving* also covers the empty return (to COMPLETE). Planning only on
fake devices: nothing reaches a device, no valve, nothing executable; physical NOT_RUN.

Usage: python tools/e2e_fake_io_job.py RECORD --config CFG --output DIR [--cartons 6] [--motion-scale 1]
"""
from __future__ import annotations

import argparse
from dataclasses import replace
import gc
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

from unloading_sim.workbench.contracts import RGBDFrame, DeviceTime, Stamp, Source, DetectionResult  # noqa: E402

LOG = []
LOG_LOCK = threading.Lock()
# Round 3 task 5.1: detection, box recovery + scene build (TaskManager.perceive) and the scene
# precompute child, each call's time; inside a batch (after its head to its end) all must be 0.
PERCEPTION_CALLS = dict(detect=[], standing_detect=[], perceive=[], scene_precompute=[])
# detect: every fake-model detection (the live display inference included); standing_detect: the
# standing observation's own detection (LiveVision.infer_standing), the one a batch must not run.


def log(kind, **values):
    with LOG_LOCK:
        LOG.append(dict(t=time.monotonic(), kind=kind, thread=threading.current_thread().name, **values))


class SimRobot:
    """Execution service stand-in: sample stream, segments followed along their sent points."""

    def __init__(self, q0, scale, sample_hz=200., dwell_s=0.4):
        self.scale, self.dwell_s = scale, dwell_s
        self.q = np.asarray(q0, float); self.motion = None; self.ticket = 0; self.calls = 0; self.task = None
        self.lock = threading.Lock(); self.sequence = 0; self.sample = None; self.closing = threading.Event()
        self.period = 1. / sample_hz
        self._sample()
        threading.Thread(target=self._run, daemon=True, name='sim-robot-feedback').start()

    def _state(self, now):
        m = self.motion
        if m is None:
            return self.q, np.zeros(6)
        if m['T'] <= 0:
            return m['path'][-1], np.zeros(6)
        f = min(1., max(0., (now - m['t0']) / m['T'])) * (len(m['path']) - 1)
        k = min(int(f), len(m['path']) - 2); u = f - k
        q = m['path'][k] + (m['path'][k + 1] - m['path'][k]) * u
        v = np.zeros(6) if f >= len(m['path']) - 1 else (m['path'][k + 1] - m['path'][k]) * (len(m['path']) - 1) / m['T']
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
            path = np.asarray([p['q'] for p in points], float)
            self.motion = dict(path=path if len(path) > 1 else np.vstack([path, path]), t0=time.monotonic(), T=T)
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
                self.q = m['path'][-1]
            return dict(task_id=self.task, state='SUCCEEDED' if done else 'EXECUTING', arrival_confirmed=arrived, stop_confirmed=False)

    def request_stop(self):
        self.ticket += 1
        log('robot_stop_requested')

    def close(self):
        self.closing.set()


class SimVacuum:
    def __init__(self):
        self.holding = False; self.monitor_holding = False; self.task_id = None; self.inhibited = True
        self.target = 0.; self.changed = 0.

    def pressure(self):
        now = time.monotonic()
        kpa = self.target if now - self.changed > 0.05 else 0.
        return dict(source='LIVE', channel='gripper', integrity='CHECKED_BINARY', kpa=kpa, received_s=math.floor(now * 10) / 10)

    def claim(self, task, record, on_fault):
        self.task_id = task; self.inhibited = False

    def establish(self, task):
        self.holding = True; self.target = -65.; self.changed = time.monotonic(); log('valve', command='grip')

    def release(self, task):
        self.monitor_holding = False; self.target = 0.; self.changed = time.monotonic(); log('valve', command='release')

    def inhibit(self):
        self.inhibited = True

    def unclaim(self, released=False):
        if released:
            self.holding = False
        if not self.holding:
            self.task_id = None


class RecordCameraModel:
    """The real coordinate model, with the record's own camera pose (picklable for the scene child)."""
    def __init__(self, real, T_world_camera):
        self.real = real; self.T = np.asarray(T_world_camera, float); self.world_from_base = real.world_from_base

    def camera(self, q, calibration):
        return {'T_world_camera': self.T}

    def tcp(self, q):
        return self.real.tcp(q)

    def frames(self, q):
        return self.real.frames(q)


class RecordModel:
    """Fake detector: the record's own detections and masks, after a fixed delay."""
    def __init__(self, detections, masks, detect_s, segment_s):
        self.detections, self.masks, self.detect_s, self.segment_s = detections, masks, detect_s, segment_s
        self.description = 'saved record masks (offline e2e fake IO)'; self.calls = 0

    def detect_boxes(self, f):
        PERCEPTION_CALLS['detect'].append(time.monotonic())
        time.sleep(self.detect_s); self.calls += 1
        return DetectionResult(f.observation_id, f.stamp.source, time.monotonic_ns(), tuple(self.detections), ())

    def segment(self, f, d):
        time.sleep(self.segment_s)
        return replace(d, masks=tuple(self.masks))


class Recorder:
    """Ticker, Cycle.tick intervals, gc callbacks, cycle transitions (all in this process)."""

    def __init__(self):
        self.ticker = []; self.ticks = []; self.gcs = []; self.states = []; self.stop = threading.Event()
        self._gc_start = {}; self.state = 'IDLE'

    def start(self):
        def ticker():
            last = time.monotonic()
            while not self.stop.is_set():
                time.sleep(.02)
                now = time.monotonic(); self.ticker.append((now, now - last)); last = now
        threading.Thread(target=ticker, daemon=True, name='e2e-ticker-20ms').start()
        gc.callbacks.append(self._gc)
        from unloading_sim.workbench.single_carton import cycle as cycle_module
        original = cycle_module.Cycle.tick
        recorder = self

        def tick(cycle_self):
            recorder.ticks.append((time.monotonic(), cycle_self.state))
            return original(cycle_self)
        cycle_module.Cycle.tick = tick

    def _gc(self, phase, info):
        now = time.perf_counter()
        key = threading.get_ident()
        if phase == 'start':
            self._gc_start[key] = (now, time.monotonic())
        else:
            started = self._gc_start.pop(key, None)
            if started is not None:
                self.gcs.append(dict(t=started[1], generation=info.get('generation'), duration_s=now - started[0],
                                     collected=info.get('collected'), uncollectable=info.get('uncollectable'),
                                     thread=threading.current_thread().name, state=self.state))

    def transition(self, state, task):
        self.state = state
        self.states.append((time.monotonic(), state, task))

    def close(self):
        self.stop.set()
        try:
            gc.callbacks.remove(self._gc)
        except ValueError:
            pass


def windows(states, start_state, end_states):
    """[(t0, t1, task)] from entering start_state to the first of end_states (or a terminal state)."""
    out, open_ = [], None
    for t, s, task in states:
        if s == start_state and open_ is None:
            open_ = (t, task)
        elif open_ is not None and (s in end_states or s in ('COMPLETE', 'FAILED', 'CANCELLED', 'STOP_UNCONFIRMED', 'STOPPING')):
            out.append((open_[0], t, open_[1])); open_ = None
    return out


def stats(values):
    if not values:
        return dict(n=0)
    a = np.asarray(values, float)
    return dict(n=int(a.size), max_ms=round(float(a.max()) * 1e3, 2), p99_ms=round(float(np.percentile(a, 99)) * 1e3, 2),
                median_ms=round(float(np.median(a)) * 1e3, 2), over_50ms=int((a > .05).sum()), over_100ms=int((a > .1).sum()))


def analyse(rec):
    active = windows(rec.states, 'APPROACH', {'RETURN_EMPTY'})
    moving = windows(rec.states, 'APPROACH', {'COMPLETE'})
    inside = lambda t, ws: any(a <= t <= b for a, b, _ in ws)
    tick_times = [t for t, _ in rec.ticks]
    tick_gaps = [(tick_times[k], tick_times[k] - tick_times[k - 1]) for k in range(1, len(tick_times))]
    # A tick gap belongs to a window when both ticks around it lie in that window (the supervisor ran late
    # there); a gap from one cycle's end to the next cycle's start is not a late tick.
    within = lambda t, g, ws: any(a <= t - g and t <= b for a, b, _ in ws)
    out = dict(active_windows=[dict(task=w[2], start_s=w[0], seconds=round(w[1] - w[0], 2)) for w in active])
    for name, ws in (('active', active), ('moving', moving)):
        out[name] = dict(
            cycle_tick_interval=stats([g for t, g in tick_gaps if within(t, g, ws)]),
            ticker_20ms_gap=stats([g for t, g in rec.ticker if inside(t, ws)]),
            gc=dict(count=sum(1 for g in rec.gcs if inside(g['t'], ws)),
                    over_20ms=[dict(g, t=round(g['t'], 3)) for g in rec.gcs if inside(g['t'], ws) and g['duration_s'] > .02],
                    max_ms=round(max([g['duration_s'] for g in rec.gcs if inside(g['t'], ws)] or [0.]) * 1e3, 2)))
    out['inactive'] = dict(
        cycle_tick_interval=stats([g for t, g in tick_gaps if not inside(t, moving) and not inside(t - g, moving)]),
        ticker_20ms_gap=stats([g for t, g in rec.ticker if not inside(t, moving)]),
        gc=dict(count=sum(1 for g in rec.gcs if not inside(g['t'], moving)),
                max_ms=round(max([g['duration_s'] for g in rec.gcs if not inside(g['t'], moving)] or [0.]) * 1e3, 2),
                over_20ms=len([g for g in rec.gcs if not inside(g['t'], moving) and g['duration_s'] > .02])))
    # Per active window: the largest supervisor gap and the ticker samples around it.
    per = []
    for a, b, task in active:
        g = [x for x in tick_gaps if a <= x[0] - x[1] and x[0] <= b]
        worst = max(g, key=lambda x: x[1]) if g else None
        per.append(dict(task=task, seconds=round(b - a, 2), max_tick_interval_ms=None if worst is None else round(worst[1] * 1e3, 2),
                        at_s_from_approach=None if worst is None else round(worst[0] - a, 3),
                        ticker_max_ms=round(max([x[1] for x in rec.ticker if a <= x[0] <= b] or [0.]) * 1e3, 2),
                        gc_in_window=[dict(generation=x['generation'], ms=round(x['duration_s'] * 1e3, 2), thread=x['thread'])
                                      for x in rec.gcs if a <= x['t'] <= b and x['duration_s'] > .005]))
    out['per_active_window'] = per
    return out


def reanalyse(folder):
    """Recompute the measurement of a finished run from its e2e-series.json (same analysis code)."""
    folder = Path(folder); series = json.loads((folder / 'e2e-series.json').read_text())
    rec = SimpleNamespace(ticker=[(t, g / 1e3) for t, g in series['ticker']], ticks=[tuple(x) for x in series['ticks']],
                          states=[tuple(x) for x in series['states']], gcs=[dict(x) for x in series['gcs']])
    report = json.loads((folder / 'e2e-report.json').read_text())
    report['measurement'] = analyse(rec); report['reanalysed'] = True
    (folder / 'e2e-report.json').write_text(json.dumps(report, ensure_ascii=False, indent=1, default=str))
    return report


def main():
    if len(sys.argv) == 3 and sys.argv[1] == '--reanalyse':
        print(json.dumps(reanalyse(sys.argv[2])['measurement']['active'], ensure_ascii=False)); return
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('record')
    ap.add_argument('--config', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--cartons', type=int, default=6)
    ap.add_argument('--motion-scale', type=float, default=1.)
    ap.add_argument('--sample-hz', type=float, default=200.)
    ap.add_argument('--detect-s', type=float, default=.35)
    ap.add_argument('--segment-s', type=float, default=.25)
    ap.add_argument('--timeout-s', type=float, default=2400.)
    ap.add_argument('--label', default='')
    args = ap.parse_args()
    record = Path(args.record)
    if not record.is_dir():
        record = ROOT / 'outputs/single_carton' / args.record
    args.output.mkdir(parents=True, exist_ok=False)
    # A derived configuration file (the planning process loads the same file): the variant with the
    # carton count of this run and the record root under the output; nothing else changes.
    source = json.loads(Path(args.config).read_text())
    derived = dict(source, record_root=str((args.output / 'records').resolve()))
    derived['continuous_job'] = dict(source['continuous_job'], max_cartons=args.cartons)
    derived_path = args.output / 'config.json'
    derived_path.write_text(json.dumps(derived, ensure_ascii=False, indent=2))
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.single_carton.live import LiveVision
    from unloading_sim.workbench.single_carton import runtime
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.continuous import job as J
    config = load(derived_path)
    obs = json.loads((record / 'observation.json').read_text())
    with np.load(record / 'observation.npz', allow_pickle=False) as saved:
        rgb, depth = saved['rgb'], saved['depth']
    with np.load(record / 'segmentation.npz', allow_pickle=False) as saved:
        masks = [saved[f'mask_{i}'].astype(bool) for i in range(len(saved.files))]
    detections = json.loads((record / 'detections.json').read_text())['detections']
    installation = Installation.load(config['execution']['installation'])
    real = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    model = RecordCameraModel(real, obs['T_world_camera'])
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), real)
    q_start = np.asarray(obs['q_start'], float)
    rec = Recorder(); rec.start()

    taken = set(); counter = [0]; stop = threading.Event()

    class Backend:
        observation_generation = 1
        vision = None
        observation_lock = threading.Lock()

        def __init__(self):
            self.current = None

        @property
        def frame(self):
            return self.current

        def sample_state(self, *a):
            return 'LIVE_VALID'

        def device_state(self, k):
            return '数据有效'
    backend = Backend()

    def camera():
        while not stop.wait(1 / 30):
            counter[0] += 1; n = counter[0]
            d = depth
            if taken:
                d = depth.copy()
                for i in list(taken):
                    if 0 <= i < len(masks):
                        d[masks[i]] = 0
            backend.current = RGBDFrame(f'e2e-{record.name[:8]}-{n}', 'OFFLINE_REPLAY', dict(obs['stream']), n, n,
                                        DeviceTime(n * 33.3, 'camera'), DeviceTime(n * 33.3, 'camera'), Stamp.receive(Source.LIVE),
                                        obs['intrinsics'], obs['depth_scale_m'], rgb, d)
            if backend.vision is not None:
                backend.vision.offer(backend.current, None, 1)

    robot = SimRobot(q_start, args.motion_scale, args.sample_hz); vacuum = SimVacuum()
    events = []
    t0 = time.monotonic()
    manager = runtime.TaskManager(backend, robot, vacuum, planner, model, SimpleNamespace(parent_frame='link_1', raw={}), config,
                                  lambda kind, value: events.append((round(time.monotonic() - t0, 3), kind)))
    original_transition = manager._cycle_transition

    batch_queue = []

    def on_cycle(cycle, state, _orig=original_transition):
        rec.transition(state, cycle.task_id)
        log('cycle', state=state, task=cycle.task_id, reason=getattr(cycle, 'reason', ''))
        if state == 'RETURN_EMPTY' and cycle.plan and cycle.plan.get('target') is not None:
            # The carton left the stack (release confirmed). When it was the batch's last one, the stack is
            # restocked at once: the standing observation captures the next batch head's frame right after
            # the release confirmation (after_cycle capture), before the batch formally ends.
            taken.add(int(cycle.plan['target']['detection_index']))
            if batch_queue and taken >= set(batch_queue):
                taken.clear(); log('restock_at_last_release', queue=list(batch_queue))
        _orig(cycle, state)
    manager._cycle_transition = on_cycle
    for name, attr in (('perceive', 'perceive'), ('scene_precompute', 'submit_scene_precompute')):
        def counted(*a, _orig=getattr(manager, attr), _name=name, **k):
            PERCEPTION_CALLS[_name].append(time.monotonic())
            return _orig(*a, **k)
        setattr(manager, attr, counted)
    original_end = manager.batch_end

    def batch_end():
        taken.clear(); log('batch_end_restock')
        return original_end()
    manager.batch_end = batch_end
    fake = RecordModel(detections, masks, args.detect_s, args.segment_s)
    vision = LiveVision({}, factory=lambda **_: fake); backend.vision = vision
    original_standing = vision.infer_standing

    def infer_standing(*a, **k):
        PERCEPTION_CALLS['standing_detect'].append(time.monotonic())
        return original_standing(*a, **k)
    vision.infer_standing = infer_standing
    vision.invalidate(backend.observation_generation); vision.start()
    threading.Thread(target=camera, daemon=True, name='e2e-camera').start()
    report = dict(schema='eco65_e2e_fake_io_job_v1', label=args.label, scope='FAKE_IO_END_TO_END_NOT_EXECUTABLE_PHYSICAL_NOT_RUN',
                  record=str(record), config=str(args.config), derived_config=str(derived_path), cartons=args.cartons,
                  motion_scale=args.motion_scale, detect_s=args.detect_s, segment_s=args.segment_s,
                  frame_stamp='SYNTHETIC_IN_PROCESS_LIVE_STAMP',
                  taken_cartons='DEPTH_REMOVED_AT_RELEASE_CONFIRMATION_RESTOCKED_AT_THE_BATCH_LAST_RELEASE_OR_BATCH_END',
                  record_only_audits=config.get('record_only_audits'), rejected_contact_evidence=config.get('rejected_contact_evidence'),
                  ui_gc=config.get('ui_gc'), batch_preplan_process=config.get('batch_preplan_process'),
                  not_covered=['Tk UI, 3D view and display refresh of the field UI process (no window here)',
                               'remote GPU detection (fake model with fixed delays)', 'real devices and their drivers'])
    try:
        manager.start_standing()
        deadline = time.monotonic() + 240
        while manager.standing is None and time.monotonic() < deadline:
            time.sleep(.05)
        if manager.standing is None:
            raise SystemExit(f'NO_STANDING_OBSERVATION: {manager.standing_status()} / {manager.reason}')
        job = J.ContinuousJob(manager, config, execute_gate=lambda: [], record_root=args.output / 'records')
        original_queue = job._batch_queue

        def batch_queue_of(*a, **k):
            queue, membership = original_queue(*a, **k)
            batch_queue[:] = list(queue)
            return queue, membership
        job._batch_queue = batch_queue_of
        started = time.monotonic(); job.start(); job.thread.join(args.timeout_s)
        status = job.status()
        report.update(end=status['end'], completed=status['completed'], job_wall_s=round(time.monotonic() - started, 2),
                      job_folder=status['folder'])
        jobs_events = []
        try:
            for line in (Path(status['folder']) / 'events.jsonl').read_text().splitlines():
                e = json.loads(line)
                if e.get('kind') in ('batch_ended', 'round_cycle_terminal', 'round_plan_ready', 'batch_preplan_finished', 'job_ended',
                                     'box_recheck', 'ui_gc'):
                    jobs_events.append({k: e.get(k) for k in ('kind', 'batch', 'batch_position', 'reason', 'cycle', 'target', 'result',
                                                                'preplan_s', 'plan_source', 'collections', 'freeze') if k in e})
        except Exception as e:
            jobs_events.append(dict(error=str(e)))
        report['job_events'] = jobs_events
        # 5.1: perception calls inside each batch (head PLAN_READY to batch end) and in total.
        heads, ends = [], []
        for line in (Path(status['folder']) / 'events.jsonl').read_text().splitlines():
            e = json.loads(line)
            if e.get('kind') == 'round_plan_ready' and e.get('plan_source') == 'BATCH_HEAD':
                heads.append(e['host_monotonic_s'])
            elif e.get('kind') == 'batch_ended':
                ends.append(e['host_monotonic_s'])
        # A batch ends at its last carton's release confirmation: the next head's frame is captured right then.
        restocks = [x['t'] for x in LOG if x['kind'] == 'restock_at_last_release']
        ends = [min([r for r in restocks if h <= r <= e] or [e]) for h, e in zip(heads, ends)]
        windows_ = list(zip(heads, ends))
        report['perception_calls'] = dict(
            batch_heads=len(heads), batches_ended=len(ends),
            total={k: len(v) for k, v in PERCEPTION_CALLS.items()},
            inside_batches={k: sum(1 for t in v if any(a <= t <= b for a, b in windows_)) for k, v in PERCEPTION_CALLS.items()},
            scope='inside = after the batch head PLAN_READY until the release confirmation of the batch last carton (the next head frame is '
                  'captured then) or batch_ended; totals include standing refreshes between batches')
    finally:
        stop.set()
        rec.close()
        cycles = [dict(task=x['task'], state=x['state'], reason=x.get('reason')) for x in LOG if x['kind'] == 'cycle'
                  and x['state'] in ('COMPLETE', 'FAILED', 'CANCELLED', 'STOP_UNCONFIRMED', 'STOPPING')]
        report['cycle_terminals'] = cycles
        report['live_robot_stale'] = sum(1 for c in cycles if 'LIVE_ROBOT_STALE' in str(c.get('reason')))
        report['measurement'] = analyse(rec)
        report['gc_all'] = dict(count=len(rec.gcs), by_generation={g: sum(1 for x in rec.gcs if x['generation'] == g) for g in (0, 1, 2)},
                                over_20ms=[dict(x, t=round(x['t'] - t0, 3)) for x in rec.gcs if x['duration_s'] > .02])
        (args.output / 'e2e-report.json').write_text(json.dumps(report, ensure_ascii=False, indent=1, default=str))
        (args.output / 'e2e-series.json').write_text(json.dumps(dict(
            t0=t0, ticker=[(round(t - t0, 4), round(g * 1e3, 2)) for t, g in rec.ticker],
            ticks=[(round(t - t0, 4), s) for t, s in rec.ticks], states=[(round(t - t0, 4), s, k) for t, s, k in rec.states],
            gcs=[dict(x, t=round(x['t'] - t0, 4)) for x in rec.gcs], log=[dict(x, t=round(x['t'] - t0, 4)) for x in LOG]),
            default=str))
        print(json.dumps({k: report.get(k) for k in ('end', 'completed', 'live_robot_stale')}, ensure_ascii=False, default=str))
        print(json.dumps(report['measurement']['active'], ensure_ascii=False))
        vision.close(); robot.close()
        try:
            manager.close()
        except Exception as e:
            print('close:', e)
        manager.closing.set()
        try:
            if manager.standing_observer is not None:
                manager.standing_observer.close()
        except Exception:
            pass


if __name__ == '__main__':
    main()
