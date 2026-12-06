"""Software gap per carton (task 2026-12-03, user decisions L/Q and batch B1-B8): fakes only.

No device, no motion and no valve command exist in these tests.
"""
import json
import os
from pathlib import Path
from collections import deque
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import cycle_structure as cs
from unloading_sim.workbench.single_carton.cycle import Cycle, WAIT_RECEIVER
from test_single_carton_cycle import Clock, Robot, Vacuum
from test_single_carton_start_release_cycle import separate_plan
from test_detach_transfer_one_segment_20261202 import CONFIG, merged_plan, grip


class Gate:
    def __init__(self, clock, opens_at):
        self.clock, self.opens_at = clock, opens_at

    def __call__(self):
        return dict(remaining_s=lambda: self.opens_at - self.clock(), evidence=dict(t_release_s=0., clearing_time_s=3.))


def merged_cycle(gate=None, records=None):
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock)
    c = Cycle(robot, vacuum, CONFIG, (lambda **e: records.append(e)) if records is not None else (lambda **e: None),
              lambda *a: None, lambda *a: None, clock)
    c.ready('t', merged_plan())
    if gate is not None:
        c.transfer_gate = gate(clock)
    return c, clock, robot, vacuum


# -- 3a: the receiver gate before the transfer ----------------------------------------

def test_open_gate_submits_the_transfer_at_once():
    records = []
    c, clock, robot, vacuum = merged_cycle(lambda clock: Gate(clock, opens_at=0.)(), records)
    grip(c, clock, robot, vacuum)
    assert c.state == 'DETACH_TRANSFER_LOADED' and len(robot.calls) == 3
    assert [e for e in records if e.get('kind') == 'receiver_gate_open'][0]['waited_s'] == 0.


def test_closed_gate_waits_at_rest_holding_then_opens():
    records = []
    c, clock, robot, vacuum = merged_cycle(lambda clock: Gate(clock, opens_at=clock() + 5.)(), records)
    grip(c, clock, robot, vacuum)
    assert c.state == WAIT_RECEIVER and len(robot.calls) == 2 and c.gate_index == 2
    assert 0 < c.status()['receiver_gate_remaining_s'] <= 5.
    clock.step(1.); vacuum.stamp = clock(); c.tick()
    assert c.state == WAIT_RECEIVER and len(robot.calls) == 2
    clock.step(3.); vacuum.stamp = clock(); c.tick()
    assert c.state == 'DETACH_TRANSFER_LOADED' and len(robot.calls) == 3
    opened = [e for e in records if e.get('kind') == 'receiver_gate_open']
    assert len(opened) == 1 and opened[0]['waited_s'] >= 4.


def test_pressure_loss_while_waiting_stops_and_never_releases():
    c, clock, robot, vacuum = merged_cycle(lambda clock: Gate(clock, opens_at=clock() + 5.)())
    grip(c, clock, robot, vacuum)
    assert c.state == WAIT_RECEIVER
    vacuum.kpa = -20.; clock.step(); vacuum.stamp = clock(); c.tick()
    assert c.state == 'STOPPING' and 'GRIPPER_PRESSURE_LOST' in c.reason and 'release' not in vacuum.commands


def test_moving_while_waiting_stops():
    c, clock, robot, vacuum = merged_cycle(lambda clock: Gate(clock, opens_at=clock() + 5.)())
    grip(c, clock, robot, vacuum)
    robot.q = [x + 0.02 for x in robot.q]; clock.step(); vacuum.stamp = clock(); c.tick()
    assert c.state == 'STOPPING' and 'ROBOT_MOVED_WHILE_WAITING_FOR_RECEIVER' in c.reason


def test_separate_segments_wait_at_the_detach_end():
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock)
    c = Cycle(robot, vacuum, CONFIG, lambda **e: None, lambda *a: None, lambda *a: None, clock)
    c.ready('t', separate_plan()); c.transfer_gate = Gate(clock, opens_at=clock() + 10.)()
    grip(c, clock, robot, vacuum)
    assert c.state == 'DETACH'                       # approach, contact, detach never wait
    robot.finish(); vacuum.stamp = clock(); c.tick()
    assert c.state == WAIT_RECEIVER and c.gate_index == c.movements.index('TRANSFER_LOADED')
    clock.step(10.); vacuum.stamp = clock(); c.tick()
    assert c.state == 'TRANSFER_LOADED'


def test_without_a_gate_nothing_changes():
    records = []
    c, clock, robot, vacuum = merged_cycle(None, records)
    grip(c, clock, robot, vacuum)
    assert c.state == 'DETACH_TRANSFER_LOADED' and not [e for e in records if 'receiver' in str(e.get('kind'))]
    assert c.status()['receiver_gate_remaining_s'] is None


def test_plan_assuming_the_previous_drop_needs_the_gate():
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock)
    c = Cycle(robot, vacuum, CONFIG, lambda **e: None, lambda *a: None, lambda *a: None, clock)
    plan = merged_plan(); plan['receiver_drop_assumption'] = dict(stages_with_previous_drop=['approach', 'contact', 'detach'])
    c.ready('t', plan)
    with pytest.raises(ValueError, match='RECEIVER_GATE_REQUIRED'):
        c.start()
    assert robot.calls == [] and vacuum.commands == []


def test_release_time_and_rest_samples_after_the_release_only():
    c, clock, robot, vacuum = merged_cycle()
    c.rest_samples = deque(maxlen=100)
    grip(c, clock, robot, vacuum)
    assert c.rest_samples == deque() and c.release_s is None
    robot.finish(); vacuum.stamp = None; c.tick(); assert c.state == 'RELEASE'
    vacuum.kpa = 0; clock.step(); c.tick(); clock.step(1.01); c.tick()
    assert c.state == 'RETURN_EMPTY' and c.release_s == clock()
    clock.step(); c.tick()
    assert len(c.rest_samples) >= 1 and all(s['received_s'] >= c.release_s for s in c.rest_samples)
    assert c.status()['release_confirmed_monotonic_s'] == c.release_s


def test_transition_listener_sees_every_state():
    seen = []
    c, clock, robot, vacuum = merged_cycle()
    c.on_transition = lambda cycle, state: seen.append(state)
    grip(c, clock, robot, vacuum)
    assert seen[:3] == ['APPROACH', 'CONTACT', 'ESTABLISH_VACUUM'] and seen[-1] == 'DETACH_TRANSFER_LOADED'


# -- 3a: the continuous job with wait_position BEFORE_TRANSFER ------------------------

import threading
import time
from types import SimpleNamespace

from unloading_sim.workbench.continuous import job as J
from test_continuous_job import FakeManager, FakeCycle, frame, events


def gate_config(tmp_path, clearing=3., **job):
    value = dict(max_cartons=2, receiver_clearing=dict(mode='USER_CONFIRMED_SELF_CLEARING', clearing_time_s=clearing, basis='t',
                                                       wait_position='BEFORE_TRANSFER', wait_position_basis='decision L'))
    value.update(job)
    return dict(record_root=str(tmp_path), start_joint_check='ENABLED', continuous_job=value)


def test_wait_position_is_validated(tmp_path):
    c = gate_config(tmp_path)
    assert J.settings(c)['receiver_clearing']['wait_position'] == 'BEFORE_TRANSFER'
    del c['continuous_job']['receiver_clearing']['wait_position_basis']
    with pytest.raises(ValueError, match='RECEIVER_WAIT_POSITION_BASIS_REQUIRED'):
        J.settings(c)
    c = gate_config(tmp_path); c['continuous_job']['receiver_clearing'].update(mode='OPERATOR_CONFIRM_EACH')
    with pytest.raises(ValueError, match='ONLY_FOR_USER_CONFIRMED_SELF_CLEARING'):
        J.settings(c)
    c = gate_config(tmp_path); c['continuous_job']['receiver_clearing']['wait_position'] = 'LATER'
    with pytest.raises(ValueError, match='RECEIVER_WAIT_POSITION_INVALID'):
        J.settings(c)
    # absent: unchanged settings record (no new keys)
    plain = dict(record_root=str(tmp_path), start_joint_check='ENABLED',
                 continuous_job=dict(receiver_clearing=dict(mode='USER_CONFIRMED_SELF_CLEARING', clearing_time_s=3, basis='t')))
    assert 'wait_position' not in J.settings(plain)['receiver_clearing']


class GateManager(FakeManager):
    """FakeManager whose cycles record a release time and carry the job's gate."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.planner = SimpleNamespace(next_drop_obstacle=None)
        self.last_release = None
        self.seen_drop = []
        self.gates = []
        self.changed = threading.Condition()

    def prepare_plan(self, selected):
        self.seen_drop.append(self.planner.next_drop_obstacle)
        super().prepare_plan(selected)
        self.cycle = FakeCycle()          # as TaskManager: the cycle exists at PLAN_READY
        self.cycle.state = 'PLAN_READY'
        self.cycle.transfer_gate = None

    def execute(self):
        self.executed += 1
        cycle = self.cycle
        cycle.state = 'APPROACH'
        threading.Timer(0.01, cycle.tick).start()
        self.gates.append(cycle.transfer_gate)
        cycle.release_s = time.monotonic()
        self.last_release = dict(monotonic_s=cycle.release_s, task_id=self.task_id,
                                 drop=dict(object=dict(id='previous-release-' + self.task_id, size=[.1] * 3, pose=np.eye(4).tolist(),
                                                       category='released_carton')))


def test_before_transfer_skips_the_round_wait_and_gates_the_next_transfer(tmp_path):
    m = GateManager([frame(0, 1), frame(1)])
    job = J.ContinuousJob(m, gate_config(tmp_path, clearing=30.))
    J.ContinuousJob.POLL_S = 0.002
    started = time.monotonic()
    job.start(); job.thread.join(5)
    assert job.status()['end']['reason'] == 'CARTON_COUNT_REACHED' and time.monotonic() - started < 5   # no 30 s round wait
    assert m.gates[0] is None and m.seen_drop[0] is None                                              # first carton: no gate
    gate = m.gates[1]
    assert gate is not None and 25 < gate['remaining_s']() <= 30
    assert m.seen_drop[1]['object']['id'] == 'previous-release-task-1' and m.planner.next_drop_obstacle is None
    kinds = [e['kind'] for e in events(job)]
    assert 'receiver_gate' in kinds and [e for e in events(job) if e['kind'] == 'receiver_clearing'][0]['wait_position'] == 'BEFORE_TRANSFER'


def test_a_new_job_counts_from_the_last_release_of_this_process(tmp_path):
    m = GateManager([frame(0)])
    m.last_release = dict(monotonic_s=time.monotonic(), task_id='old', drop=dict(object=dict(id='previous-release-old')))
    job = J.ContinuousJob(m, gate_config(tmp_path, max_cartons=1))
    J.ContinuousJob.POLL_S = 0.002
    job.start(); job.thread.join(5)
    assert m.gates[0] is not None and m.seen_drop[0]['object']['id'] == 'previous-release-old'
    assert job.status()['rounds'][0]['receiver_gate']['source_task_id'] == 'old'


def test_unknown_drop_envelope_waits_in_full_before_planning(tmp_path):
    m = GateManager([frame(0)])
    m.last_release = dict(monotonic_s=time.monotonic(), task_id='old', drop=None)
    job = J.ContinuousJob(m, gate_config(tmp_path, clearing=0.2, max_cartons=1))
    J.ContinuousJob.POLL_S = 0.002
    started = time.monotonic()
    job.start(); job.thread.join(5)
    assert time.monotonic() - started >= 0.2 and m.seen_drop[0] is None
    assert job.status()['rounds'][0]['receiver_gate']['waited_before_planning'] == 'DROP_ENVELOPE_UNKNOWN'


def test_expired_window_plans_without_the_previous_drop(tmp_path):
    m = GateManager([frame(0)])
    m.last_release = dict(monotonic_s=time.monotonic() - 10, task_id='old', drop=dict(object=dict(id='x')))
    job = J.ContinuousJob(m, gate_config(tmp_path, max_cartons=1))
    J.ContinuousJob.POLL_S = 0.002
    job.start(); job.thread.join(5)
    assert m.seen_drop[0] is None and m.gates[0]['remaining_s']() < 0


# -- 3a: the planning world of the segments before the gate ----------------------------

from test_single_carton_planner import case  # noqa: F401,E402
from test_single_carton_start_release_cycle import POLICY, long_moves  # noqa: E402


def test_previous_drop_is_an_obstacle_before_the_gate_only(case):
    p, obs, box, folder, calls, opts = case
    p.site['cycle_structure'] = POLICY; p.cycle_policy = cs.settings(p.site)
    from unloading_sim.workbench.controlled.trajectory import Limits
    p.limits = Limits((-4.,)*6, (4.,)*6, (.1,)*6, (.2,)*6)
    long_moves(opts)
    drop = dict(object=dict(id='previous-release-t0', size=[.1, .1, .1], pose=np.eye(4).tolist(), category='released_carton'),
                source_task_id='t0', basis='test')
    p.next_drop_obstacle = drop
    plan = p.plan_cycle(obs, [box], folder)
    assert p.next_drop_obstacle is None
    motions = {c['stage']: c for c in calls if c.get('op') == 'plan'}
    has = {stage: any(o['id'] == 'previous-release-t0' for o in m['world']) for stage, m in motions.items()}
    assert has['approach'] and has['contact'] and has['detach']
    assert not has['transfer'] and not has['return_empty'] and not has['withdraw']
    a = plan['receiver_drop_assumption']
    assert a['stages_with_previous_drop'] == ['approach', 'contact', 'detach'] and 'transfer' in a['stages_previous_drop_cleared']
    assert plan['binding']['physical_cycle']['previous_drop_obstacle']['object']['id'] == 'previous-release-t0'


def test_without_a_previous_drop_requests_are_unchanged(case):
    p, obs, box, folder, calls, opts = case
    p.site['cycle_structure'] = POLICY; p.cycle_policy = cs.settings(p.site)
    from unloading_sim.workbench.controlled.trajectory import Limits
    p.limits = Limits((-4.,)*6, (4.,)*6, (.1,)*6, (.2,)*6)
    long_moves(opts)
    plan = p.plan_cycle(obs, [box], folder)
    assert 'receiver_drop_assumption' not in plan and 'previous_drop_obstacle' not in plan['binding']['physical_cycle']


# -- 3b: rest proven with samples received after the release confirmation -------------

from test_single_carton_standing_observation import gate_case  # noqa: E402
from unloading_sim.workbench.single_carton.config import observation_mode  # noqa: E402


def test_seeded_gate_locks_without_a_new_window_but_never_before_the_release():
    from unloading_sim.workbench.single_carton import perception
    gate, clock = gate_case(cutoff_s=10.0)
    old = perception.monotonic_ns
    perception.monotonic_ns = lambda: int(clock()*1e9)
    try:
        before = [dict(source='LIVE', q=[0.]*6, received_s=9.9 + .02*k, sequence=-k-1, alarm=False, enabled=True) for k in range(3)]
        rest = [dict(source='LIVE', q=[0.]*6, received_s=10.0 + .02*k, sequence=1000+k, alarm=False, enabled=True) for k in range(25)]
        clock.t = rest[-1]['received_s']
        gate.seed(before + rest)
        assert min(h['received_s'] for h in gate.history) >= 10.0      # nothing before the release confirmation
        found = gate.poll(clock)
        assert found is not None and found.capture_checks['window_s'] >= .4 and gate.polls == 1
        assert found.frame.stamp.received_monotonic_ns >= 10.0e9
    finally:
        perception.monotonic_ns = old


def test_after_cycle_setting_is_explicit():
    base = dict(observation_mode='CONTINUOUS_STANDING', standing_observation=dict(refresh_s=30, basis='b'))
    assert observation_mode(base)['after_cycle']['mode'] == 'AFTER_COMPLETE'
    c = dict(base, standing_observation=dict(refresh_s=30, basis='b', after_cycle=dict(mode='RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE')))
    with pytest.raises(ValueError, match='AFTER_CYCLE_BASIS_REQUIRED'):
        observation_mode(c)
    c['standing_observation']['after_cycle']['basis'] = 'decision Q'
    assert observation_mode(c)['after_cycle']['mode'] == 'RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE'


def test_manager_records_the_release_and_captures_at_complete(monkeypatch, tmp_path):
    from test_single_carton_standing_observation import standing_manager
    from unloading_sim.workbench.single_carton import runtime as rt
    manager, obs, _ = standing_manager(monkeypatch, tmp_path)
    try:
        manager.config['standing_observation'] = dict(manager.config['standing_observation'],
                                                      after_cycle=dict(mode='RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE', basis='Q'))
        carton = dict(id='carton-a', size=[.1, .2, .3], pose=np.eye(4).tolist(), category='released_carton')
        plan = dict(segments=[dict(package=dict(evidence=dict(released_carton=dict(released_carton=carton))))])
        cycle = SimpleNamespace(task_id='task-a', plan=plan, release_s=None, state='RELEASE', rest_samples=deque([dict(received_s=5.)]))
        manager._cycle_transition(cycle, 'RELEASE')
        assert manager.last_release is None
        cycle.release_s = 4.5; manager._cycle_transition(cycle, 'RETURN_EMPTY')
        assert manager.last_release['monotonic_s'] == 4.5 and manager.last_release['drop']['object']['id'] == 'previous-release-task-a'
        assert manager.last_release['drop']['object']['size'] == [.1, .2, .3]
        manager.standing_observer.force.clear()
        cycle.state = 'COMPLETE'; manager.cycle = cycle; manager._cycle_transition(cycle, 'COMPLETE')
        assert manager.standing_observer.force.is_set()
        assert manager.rest_since_release() == (int(4.5e9), [dict(received_s=5.)])
        assert rt.released_drop_object(dict(segments=[]), 'x') is None
    finally:
        manager.closing.set()


def test_seed_keeps_only_the_trailing_run_at_rest():
    from unloading_sim.workbench.single_carton import perception
    gate, clock = gate_case(cutoff_s=10.0)
    old = perception.monotonic_ns
    perception.monotonic_ns = lambda: int(clock()*1e9)
    try:
        moving = [dict(source='LIVE', q=[0.01*(20-k)]+[0.]*5, received_s=10.0 + .02*k, sequence=k, alarm=False, enabled=True) for k in range(20)]
        rest = [dict(source='LIVE', q=[0.]*6, received_s=10.4 + .02*k, sequence=100+k, alarm=False, enabled=True) for k in range(22)]
        clock.t = rest[-1]['received_s']
        gate.seed(moving + rest)
        assert gate.seeded == len(rest) and gate.history[0]['received_s'] == rest[0]['received_s']
        found = gate.poll(clock)
        assert found is not None and gate.polls == 1 and found.capture_checks['range_deg'] <= .02
        gate2, clock2 = gate_case(cutoff_s=10.0)
        clock2.t = 10.5
        gate2.seed(moving + rest[:5])          # only 0.08 s at rest: the window is not yet 0.4 s
        assert gate2.poll(clock2) is None
    finally:
        perception.monotonic_ns = old


# -- 5a: record-only audits after PLAN_READY (decision M) -----------------------------

def _mast_case(case, mode):
    p, obs, box, folder, calls, opts = case
    p.site['cycle_structure'] = POLICY; p.cycle_policy = cs.settings(p.site)
    from unloading_sim.workbench.controlled.trajectory import Limits
    p.limits = Limits((-4.,)*6, (4.,)*6, (.1,)*6, (.2,)*6)
    long_moves(opts)
    p.site['mast_contact'] = dict(mode='ROBOT_MAST_CONTACT_RECORD_ONLY', basis='test')
    opts['capabilities'] = dict(opts.get('capabilities', {}), mast_contact_record_only_v1=True)
    if mode:
        p.site['record_only_audits'] = dict(mode=mode, basis='decision M test')
    return p, obs, box, folder


def test_record_only_audits_after_plan_ready_never_enter_packages(case):
    p, obs, box, folder = _mast_case(case, 'AFTER_PLAN_READY_ASYNC')
    plan = p.plan_cycle(obs, [box], folder)
    assert all('mast_contact' not in s['package']['evidence'] for s in plan['segments'])
    assert plan['record_only_audits']['status'] == 'PENDING_AFTER_PLAN_READY'
    assert p.wait_record_audits(60)
    if p.evidence is not None:
        p.evidence.flush(timeout=60)
    record = json.loads((folder / 'record-only-audits.json').read_text())
    assert [r['stage'] for r in record['results']] == [s['stage'] for s in plan['segments']]
    assert all(r['result'] is None or r['result']['status'].startswith('RECORD') for r in record['results'])
    assert [x['plan_id'] for x in record['packages']] == [s['package']['plan_id'] for s in plan['segments']]


def test_record_only_audits_inline_is_unchanged(case):
    p, obs, box, folder = _mast_case(case, None)
    plan = p.plan_cycle(obs, [box], folder)
    assert 'record_only_audits' not in plan and getattr(p, 'record_thread', None) is None
    assert all('mast_contact' in s['package']['evidence'] for s in plan['segments'])


def test_record_only_audits_setting_is_validated():
    from unloading_sim.workbench.single_carton.planner import record_audits_after_plan_ready
    assert record_audits_after_plan_ready({}) is False
    assert record_audits_after_plan_ready(dict(record_only_audits=dict(mode='INLINE'))) is False
    with pytest.raises(ValueError, match='BASIS_REQUIRED'):
        record_audits_after_plan_ready(dict(record_only_audits=dict(mode='AFTER_PLAN_READY_ASYNC')))
    with pytest.raises(ValueError, match='INVALID'):
        record_audits_after_plan_ready(dict(record_only_audits=dict(mode='LATER')))


# -- 4a / 4b: perception scheduling -----------------------------------------------------

def test_paused_live_vision_skips_display_frames_but_serves_the_standing_frame():
    from test_single_carton_live import Model, exposure, until
    from unloading_sim.workbench.single_carton.live import LiveVision
    model = Model(); v = LiveVision({}, factory=lambda **kw: model); v.start()
    try:
        v.pause('运动中暂停实时检测')
        for i in range(1, 6):
            v.offer(exposure(i), None, 0)
        time.sleep(.05)
        assert model.seen == [] and v.pending is None
        result = v.infer_standing(exposure(7), 0)          # the standing/task frame is still inferred at once
        assert result.observation_id == 'frame-7' and model.seen == [7]
        v.resume(); v.offer(exposure(8), None, 0)
        until(lambda: 8 in model.seen)
    finally:
        v.close()


def test_live_inference_setting_is_explicit():
    from unloading_sim.workbench.single_carton.runtime import live_inference_paused
    assert live_inference_paused({}) is False
    assert live_inference_paused(dict(live_inference_during_cycle=dict(mode='RUNNING'))) is False
    with pytest.raises(ValueError, match='BASIS_REQUIRED'):
        live_inference_paused(dict(live_inference_during_cycle=dict(mode='PAUSED')))
    assert live_inference_paused(dict(live_inference_during_cycle=dict(mode='PAUSED', basis='4a')))


def test_segment_reuses_the_detect_encoding_with_identical_results(monkeypatch):
    from test_single_carton_remote_detector import detector, frame, models as _models  # noqa: F401
    from unloading_sim.workbench.single_carton import remote_detector as rd
    import shutil, uuid
    base = Path(__file__).resolve().parents[1] / '.test-tmp' / uuid.uuid4().hex; dirs = {}
    for key in ('dino', 'sam'):
        d = base / key; d.mkdir(parents=True); (d / 'model.safetensors').write_bytes(key.encode() * 100); (d / 'config.json').write_text('{}')
        dirs[key] = d
    calls = []
    real = rd.encode_image
    monkeypatch.setattr(rd, 'encode_image', lambda rgb, enc='JPEG95': calls.append(enc) or real(rgb, enc))
    try:
        results = {}
        for reuse in (False, True):
            d = detector(dirs); d.reuse_encoded_frame = reuse
            try:
                calls.clear(); f = frame()
                det = d.detect_boxes(f); seg = d.segment(f, det)
                results[reuse] = (len(calls), [m.tobytes() for m in seg.masks], [x['bbox_xyxy'] for x in seg.detections])
            finally:
                d.close()
        assert results[False][0] == 2 and results[True][0] == 1
        assert results[False][1:] == results[True][1:]
    finally:
        shutil.rmtree(base)


def test_single_round_trip_gives_the_same_detections_and_masks_in_one_exchange(monkeypatch):
    from test_single_carton_remote_detector import detector, frame, models as _models  # noqa: F401
    import shutil, uuid
    base = Path(__file__).resolve().parents[1] / '.test-tmp' / uuid.uuid4().hex; dirs = {}
    for key in ('dino', 'sam'):
        d = base / key; d.mkdir(parents=True); (d / 'model.safetensors').write_bytes(key.encode() * 100); (d / 'config.json').write_text('{}')
        dirs[key] = d
    try:
        results = {}
        for merged in (False, True):
            d = detector(dirs); d.single_round_trip = merged
            ops = []; real = d.exchange
            d.exchange = lambda header, payload, timeout: ops.append(header['op']) or real(header, payload, timeout)
            try:
                f = frame(); det = d.detect_boxes(f); seg = d.segment(f, det)
                results[merged] = (ops, [m.tobytes() for m in seg.masks], [x['bbox_xyxy'] for x in seg.detections],
                                   [x['sam_predicted_iou'] for x in seg.detections], [x['score'] for x in det.detections])
            finally:
                d.close()
        assert results[False][0] == ['detect', 'segment'] and results[True][0] == ['detect_segment']
        assert results[False][1:] == results[True][1:] and results[True][1]
    finally:
        shutil.rmtree(base)


def test_single_round_trip_setting_is_explicit():
    from unloading_sim.workbench.single_carton.config import issues
    from unloading_sim.workbench.single_carton.config import load
    base = load(Path(__file__).resolve().parents[1] / 'configs/workbench/single_carton.example.json')
    c = json.loads(json.dumps(base)); c['detector']['single_round_trip'] = 'yes'
    assert any('single_round_trip' in x for x in issues(c))
    c['detector']['single_round_trip'] = True; c['detector']['backend'] = 'local'
    assert any('single_round_trip' in x for x in issues(c))


def test_manager_pauses_live_inference_while_the_cycle_moves(monkeypatch, tmp_path):
    from test_single_carton_standing_observation import standing_manager
    manager, obs, _ = standing_manager(monkeypatch, tmp_path)
    try:
        calls = []
        manager.backend.vision.pause = lambda reason: calls.append('pause')
        manager.backend.vision.resume = lambda: calls.append('resume')
        manager.config['live_inference_during_cycle'] = dict(mode='PAUSED', basis='4a')
        cycle = SimpleNamespace(task_id='t', plan={}, release_s=None, state='APPROACH', active=True)
        manager._cycle_transition(cycle, 'APPROACH')
        cycle.active = False; cycle.state = 'COMPLETE'; manager._cycle_transition(cycle, 'COMPLETE')
        # Round 2 (2.5): with a standing observer the resume waits for the next installed observation.
        assert calls == ['pause'] and manager.display_resume_pending
        manager._display_resume_after_install()
        assert calls == ['pause', 'resume'] and not manager.display_resume_pending
        del manager.config['live_inference_during_cycle']; calls.clear()
        manager._cycle_transition(SimpleNamespace(task_id='u', plan={}, release_s=None, state='APPROACH', active=True), 'APPROACH')
        assert calls == []
    finally:
        manager.closing.set()


# -- 6a: isolated planning context ----------------------------------------------------

def test_isolated_plan_leaves_the_executing_plan_alone_until_promoted(case):
    p, obs, box, folder, calls, opts = case
    a = p.plan_cycle(obs, [box], folder)
    a_ids = set(p.authority._plans)
    world_a = p.task_world; evidence_a = p.evidence; binding_a = p.cycle_binding
    for s in a['segments']:
        p.authority.verify(s['package'], a['binding'])
    nxt = folder.parent / 'preplan-b'; nxt.mkdir()
    pre = p.plan_cycle_isolated(obs, [box], nxt)
    # The executing plan keeps its permits, scene, binding and evidence writer.
    assert set(p.authority._plans) == a_ids and p.task_world is world_a and p.cycle_binding is binding_a
    assert p.evidence is evidence_a and (evidence_a is None or evidence_a.alive)
    for s in a['segments']:
        p.authority.verify(s['package'], a['binding'])
    b = pre.plan
    assert not set(pre.task.authority._plans) & a_ids
    with pytest.raises(Exception):
        p.authority.verify(b['segments'][0]['package'], b['binding'])
    assert pre.wait_cleanup(30) and pre.status.get('pool_returned_to_owner') in (None, True)
    promoted = pre.promote()
    assert promoted is b and set(p.authority._plans) == set(pre.task.authority._plans)
    for s in b['segments']:
        p.authority.verify(s['package'], b['binding'])
    with pytest.raises(Exception):
        p.authority.verify(a['segments'][0]['package'], a['binding'])
    assert p.task_world is pre.task.task_world and pre.status['status'] == 'PROMOTED'


def test_discarded_or_superseded_preplans_publish_nothing(case):
    p, obs, box, folder, calls, opts = case
    a = p.plan_cycle(obs, [box], folder); a_ids = set(p.authority._plans)
    nxt = folder.parent / 'preplan-c'; nxt.mkdir()
    pre = p.plan_cycle_isolated(obs, [box], nxt)
    pre.discard()
    assert set(p.authority._plans) == a_ids and not pre.task.authority._plans
    with pytest.raises(RuntimeError, match='PREPLAN_NOT_READY'):
        pre.promote()
    # A newer task started after the preplan invalidates it.
    other = folder.parent / 'preplan-d'; other.mkdir()
    pre2 = p.plan_cycle_isolated(obs, [box], other)
    newer = folder.parent / 'normal-e'; newer.mkdir()
    p.plan_cycle(obs, [box], newer)
    with pytest.raises(RuntimeError, match='PREPLAN_INVALIDATED'):
        pre2.promote()


def test_isolated_plan_never_closes_the_executing_evidence_writer(case):
    p, obs, box, folder, calls, opts = case
    p.site['async_evidence'] = True
    p.plan_cycle(obs, [box], folder)
    writer = p.evidence
    assert writer is not None and writer.alive
    nxt = folder.parent / 'preplan-w'; nxt.mkdir()
    pre = p.plan_cycle_isolated(obs, [box], nxt)
    assert pre.wait_cleanup(30)
    assert p.evidence is writer and writer.alive and pre.task.evidence is not writer
    pre.promote()
    assert p.evidence is pre.task.evidence
    time.sleep(.2)
    assert not writer.alive                                  # the finished task's writer is closed at promotion


# -- 6b: middle, then left, then right ---------------------------------------------------

from test_continuous_job import box as job_box  # noqa: E402

MLR = dict(mode='TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT', layer_tolerance_m=0.05, basis='B7')


def test_middle_then_left_then_right_with_left_hand_facing_the_stack():
    # Stack at base -X: facing -X, the left hand is base -Y.
    boxes = [job_box(i, (-0.6, y, 0.05)) for i, y in enumerate((0.30, 0.15, 0.0, -0.15, -0.30, -0.45))]
    r = J.target_order(boxes, [], dict(MLR, facing_base_xy=[-1., 0.], facing_basis='site: stack at base -X'))
    line = r['layers'][0]['line']
    assert line['left_axis_base_xy'] == pytest.approx([0., -1.], abs=1e-6)
    # span y -0.525 .. 0.375 -> middle at y -0.075: boxes 2 (y 0) and 3 (y -0.15) are equidistant -> the left one (3)
    assert r['order'][0] == 3
    assert r['order'] == [3, 4, 5, 2, 1, 0]
    side = r['layers'][0]['side']
    assert side[3] == 'MIDDLE' and side[4] == side[5] == 'LEFT' and side[2] == side[1] == side[0] == 'RIGHT'


def test_layer_line_is_fixed_at_the_first_frame_of_the_layer_and_new_layer_gets_its_own():
    state = []
    first = [job_box(i, (-0.6, y, 0.05)) for i, y in enumerate((0.15, 0.0, -0.15))]
    a = J.target_order(first, [], MLR, layers_state=state)
    assert a['layers'][0]['line']['middle_m'] == pytest.approx(0.) and len(state) == 1
    # Later frame of the same layer: only the right part is left; the line stays.
    b = J.target_order([job_box(5, (-0.6, 0.15, 0.05))], [], MLR, layers_state=state)
    assert b['layers'][0]['line']['reused'] and b['layers'][0]['line']['middle_m'] == pytest.approx(0.)
    c = J.target_order([job_box(7, (-0.6, 0.3, -0.06))], [], MLR, layers_state=state)
    assert not c['layers'][0]['line']['reused'] and len(state) == 2


def test_channel_bounds_clip_the_middle():
    boxes = [job_box(i, (-0.6, y, 0.05)) for i, y in enumerate((0.0, -0.15))]
    s = J.settings(dict(record_root='x', continuous_job=dict(receiver_clearing=dict(mode='OPERATOR_CONFIRM_EACH', basis='b'),
                        target_order=dict(MLR, channel_lateral_bounds_m=[0., 0.4], channel_basis='STEP panels test',
                                          facing_base_xy=[-1., 0.], facing_basis='test'))))
    r = J.target_order(boxes, [], s['target_order'])
    # left = base -Y; detections span lateral -0.05 .. 0.2 (y half width 0.05), clipped by the channel to 0 .. 0.2
    assert r['layers'][0]['line']['span_m'] == [0., 0.2] and r['layers'][0]['line']['middle_m'] == pytest.approx(0.1)
    with pytest.raises(ValueError, match='TARGET_ORDER_CHANNEL_INVALID'):
        J.settings(dict(record_root='x', continuous_job=dict(receiver_clearing=dict(mode='OPERATOR_CONFIRM_EACH', basis='b'),
                        target_order=dict(MLR, channel_lateral_bounds_m=[0.4, -0.2], channel_basis='x'))))


def test_old_order_mode_is_unchanged():
    boxes = [job_box(0, (-0.5, 0.30, 0.05)), job_box(1, (-0.5, 0.15, 0.05)), job_box(2, (-0.5, 0.0, 0.05))]
    r = J.target_order(boxes, [], dict(mode='TOP_LAYER_FIRST_CENTRE_OUT', layer_tolerance_m=0.05, basis='t'))
    assert r['order'] == [1, 0, 2] and 'line' not in r['layers'][0]


# -- 6c: predicted scene ----------------------------------------------------------------

def test_predicted_scene_removes_taken_boxes_and_keeps_their_hidden_space():
    from unloading_sim.workbench.single_carton import batch as B
    T1 = np.eye(4); T1[:3, 3] = [-0.6, 0.0, 0.3]
    T2 = np.eye(4); T2[:3, 3] = [-0.6, 0.2, 0.3]
    boxes = [dict(id='a', pose=T1.tolist(), size_m=[0.2, 0.15, 0.1]), dict(id='b', pose=T2.tolist(), size_m=[0.2, 0.15, 0.1])]
    inside = np.eye(4); inside[:3, 3] = [-0.6, 0.0, 0.3]
    outside = np.eye(4); outside[:3, 3] = [-0.6, 0.5, 0.3]
    support = dict(id='sup', category='confirmed_stack_support', pose=np.eye(4).tolist(), size=[1, 1, .1], supports_target_id='a')
    scene = dict(observation_id='o', world=[dict(id='v-in', category='observed', pose=inside.tolist(), size=[.01] * 3),
                                            dict(id='v-out', category='observed', pose=outside.tolist(), size=[.01] * 3), support])
    out, left, ev = B.predicted_scene(scene, boxes, ['a'], camera_position=[0., 0., 0.5])
    ids = [o['id'] for o in out['world']]
    assert [b['id'] for b in left] == ['b'] and 'v-in' not in ids and 'v-out' in ids and 'sup' in ids
    hidden = next(o for o in out['world'] if o['id'] == 'batch_hidden_behind_a')
    assert hidden['category'] == 'neighbor_shadow'
    # camera at x 0 -> away is -X: the hidden OBB starts at the envelope's far face x -0.7 and goes 0.40 m further
    c = np.asarray(hidden['pose'])[:3, 3]
    assert c[0] == pytest.approx(-0.7 - 0.2) and hidden['size'] == pytest.approx([0.4, 0.15, 0.1])
    assert scene['world'][0]['id'] == 'v-in'                                   # input untouched
    with pytest.raises(ValueError, match='UNKNOWN_TAKEN_BOX'):
        B.predicted_scene(scene, boxes, ['zz'], camera_position=[0, 0, 0.5])


def test_taken_cartons_support_body_is_clipped_laterally_to_its_footprint_only():
    """User decision 2026-12-04 "可以，按建议裁": lateral axis only, depth/height kept, pieces and others unchanged."""
    from unloading_sim.workbench.single_carton import batch as B
    Ta = np.eye(4); Ta[:3, 3] = [-0.6, 0.0, 0.3]
    Tb = np.eye(4); Tb[:3, 3] = [-0.6, 0.3, 0.3]
    boxes = [dict(id='a', pose=Ta.tolist(), size_m=[0.2, 0.15, 0.1]), dict(id='b', pose=Tb.tolist(), size_m=[0.2, 0.15, 0.1])]
    # body frame (front, lateral, normal): rotated 90 deg about z so its lateral axis is world -X... use a tilt-free
    # frame whose lateral column is world +Y, centred off the carton, 1.6 m wide like field 16729295
    F = np.eye(4); F[:3, 3] = [-0.7, 0.1, 0.2]
    body = dict(id='rgbd_resting_support_0_for_a', category='confirmed_stack_support', pose=F.tolist(), size=[0.4, 1.6, 0.2],
                supports_target_id='a', detection_index=0, support_plane=dict(normal_world=[0, 0, 1], offset_m=.25))
    piece = dict(body, id='rgbd_resting_support_0_for_a_beside_0', beside_piece_of=body['id'], size=[.01, .01, .005])
    other = dict(body, id='rgbd_resting_support_0_for_b', supports_target_id='b')
    rest = dict(body, id='rest_piece', rule='UNRESOLVED_REST_OVERLAP_IGNORED_2026_11_26')
    scene = dict(observation_id='o', world=[body, piece, other, rest])
    out, left, ev = B.predicted_scene(scene, boxes, ['a'], camera_position=[0., 0., 0.5])
    got = {o['id']: o for o in out['world']}
    clipped = got['rgbd_resting_support_0_for_a']
    c = np.asarray(clipped['pose'])[:3, 3]
    assert clipped['size'] == pytest.approx([0.4, 0.15, 0.2])                   # lateral = envelope y -0.075..0.075
    assert c == pytest.approx([-0.7, 0.0, 0.2])                                  # depth and height centre unchanged
    assert np.asarray(clipped['pose'])[:3, :3] == pytest.approx(np.eye(3))
    assert clipped['batch_footprint_clip']['result'] == 'CLIPPED_TO_TAKEN_ENVELOPE_FOOTPRINT'
    assert got['rgbd_resting_support_0_for_a_beside_0'] == piece and got['rgbd_resting_support_0_for_b'] == other
    assert got['rest_piece'] == rest
    assert [r['result'] for r in ev['taken_support_bodies']] == ['CLIPPED_TO_TAKEN_ENVELOPE_FOOTPRINT']
    assert '可以，按建议裁' in ev['taken_support_bodies'][0]['basis']
    assert scene['world'][0] is body and body['size'] == [0.4, 1.6, 0.2]        # input untouched
    # a body that does not reach the taken envelope laterally is removed; one inside it is unchanged
    far = dict(body, pose=(lambda T: (T.__setitem__((1, 3), 2.0), T)[1])(np.eye(4)).tolist())
    o, r = B.clip_support_to_footprint(far, boxes[0])
    assert o is None and r['result'] == 'REMOVED_NO_LATERAL_OVERLAP_WITH_TAKEN_ENVELOPE'
    narrow = dict(body, pose=Ta.tolist(), size=[0.4, 0.1, 0.2])
    o, r = B.clip_support_to_footprint(narrow, boxes[0])
    assert o is narrow and r['result'] == 'UNCHANGED_WITHIN_TAKEN_ENVELOPE'


def test_taken_carton_stays_an_other_upper_for_the_shared_lower_rule_in_a_batch():
    """User decision 2026-12-05 "可以，按共用下层箱裁": after the footprint clip, the taken carton's body is cut
    at the next target's side facing it and becomes that target's adjacent contact; single frame unchanged."""
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton import batch as B
    from unloading_sim.workbench.single_carton.geometry import corners
    from unloading_sim.workbench.single_carton.planner import SinglePlanner

    def upper(ident, y):
        T = np.eye(4); T[:3, :3] = [[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]]; T[:3, 3] = [-.5, y, .35]
        size = [.13, .1, .2]
        return dict(id=ident, detection_index=0 if ident == 'a' else 1, pose=T.tolist(), size_m=size,
                    corners_m=corners(T, size).tolist())

    def body(for_id, top):
        T = np.eye(4); T[:3, :3] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]; T[:3, 3] = [-.5, 0., top - .15]
        return dict(id=f'support_2_for_{for_id}', category='confirmed_stack_support', pose=T.tolist(), size=[.6, 1., .3],
                    supports_target_id=for_id, detection_index=2, support_plane=dict(normal_world=[0., 0., 1.], offset_m=top))
    # a (taken) spans y 0.005..0.135 and b (next) -0.135..-0.005 -> a 1 cm gap; make them overlap like 16729295
    a, b = upper('a', .062), upper('b', -.062)                       # a: -0.003..0.127, b: -0.127..0.003 (6 mm overlap)
    scene = dict(observation_id='o', world=[body('a', .30), body('b', .31)])
    out, left, ev = B.predicted_scene(scene, [a, b], ['a'], camera_position=[0., 0., 0.5])
    assert [t['id'] for t in out['batch_taken_boxes']] == ['a'] and '可以，按共用下层箱裁' in ev['taken_shared_lower_basis']
    footprint = next(o for o in out['world'] if o['id'] == 'support_2_for_a')
    lateral = (np.asarray(footprint['pose'])[1, 3] - footprint['size'][1] / 2, np.asarray(footprint['pose'])[1, 3] + footprint['size'][1] / 2)
    assert lateral == pytest.approx((-.003, .127))                    # footprint clip still reaches under b
    stub = SimpleNamespace(site=None, enabled=lambda name: False, scene_world=None, written=[],
                           detach_supports=lambda world, box: [])
    stub.write_evidence = lambda path, data, *args, **kw: stub.written.append(data)
    world = SinglePlanner.target_world(stub, out['world'], left[0], left, out, Path('/nonexistent'))
    clipped = next(o for o in world if o.get('shared_lower_clip'))
    v = np.asarray(clipped['convex_mesh']['vertices'])
    assert v[:, 1].min() == pytest.approx(.003, abs=1e-9)            # cut at b's envelope side facing a
    assert clipped['category'] == 'adjacent_contact' and clipped['supports_target_id'] == 'b'
    assert not any(o['id'] == 'support_2_for_a' for o in world)
    rec = stub.written[0]['shared_lower_support'][0]
    assert rec['bound_to'] == 'a' and rec['bound_to_taken_carton'] is True and rec['boundary'] == 'TARGET_ENVELOPE_LATERAL_SIDE'
    # single-frame scene (no batch_taken_boxes) with only b among the boxes: the body passes unchanged
    stub.written.clear()
    plain = SinglePlanner.target_world(stub, out['world'], left[0], left, dict(scene, world=out['world']), Path('/nonexistent'))
    assert plain is out['world'] and not stub.written


# -- 6d: local depth recheck --------------------------------------------------------------

def _obs(depth_m, q0=0., rgb=None, ident='f'):
    from types import SimpleNamespace as NS
    h, w = depth_m.shape
    frame = NS(depth=np.round(depth_m / .001).astype(np.uint16), rgb=np.full((h, w, 3), 120, np.uint8) if rgb is None else rgb,
               depth_scale_m=.001, intrinsics=dict(fx=100., fy=100., ppx=w / 2, ppy=h / 2), observation_id=ident)
    return NS(frame=frame, q_start=(q0, 0, 0, 0, 0, 0))


def _recheck(head, cur, *, removed=(), q_current=(0,) * 6, sweep_box=((-.3, -.3, .5), (.3, .3, .95))):
    from unloading_sim.workbench.single_carton import batch as B
    lo, hi = np.asarray(sweep_box[0]), np.asarray(sweep_box[1])
    sweep = B.swept_voxels([(0,) * 6], lambda q: [dict(lower=lo, upper=hi)], inflate_m=0.)
    h, w = head.frame.depth.shape
    mask = np.zeros((h, w), bool); mask[20:40, 20:40] = True
    return B.recheck(head, cur, T_head=np.eye(4), T_current=np.eye(4), cycle_ok=dict(ok=True), mask_next=mask, taken_masks=[],
                     sweep=sweep, predicted_world=[], removed=list(removed), q_plan_start=(0,) * 6, q_current=q_current,
                     start_tolerance_rad=np.deg2rad(.02), start_hard_cap_rad=np.deg2rad(.5))


def test_recheck_passes_on_an_unchanged_view():
    wall = np.full((60, 80), 1.0)
    rec, images = _recheck(_obs(wall), _obs(wall.copy(), ident='g'))
    assert rec['result'] == 'PASS' and rec['items']['camera_pose']['comparison'] == 'PIXEL_BY_PIXEL' and not images


def test_new_object_in_seen_free_space_inside_the_sweep_fails():
    wall = np.full((60, 80), 1.0); cur = wall.copy(); cur[5:15, 50:62] = .8     # 20 cm in front of the wall, in the sweep
    rec, images = _recheck(_obs(wall), _obs(cur))
    assert rec['items']['free_space']['status'] == 'FAIL' and rec['result'] == 'FAIL' and images['new_points'].sum() == 120
    # the same object outside the sweep is not this check's business
    rec2, _ = _recheck(_obs(wall), _obs(cur), sweep_box=((-.3, -.3, .5), (.3, .3, .7)))
    assert rec2['items']['free_space']['status'] == 'PASS'
    # isolated speckles are ignored
    speck = wall.copy(); speck[5, 50] = .8; speck[30, 70] = .8
    assert _recheck(_obs(wall), _obs(speck))[0]['items']['free_space']['status'] == 'PASS'


def test_point_inside_a_taken_carton_fails_even_behind_the_old_surface():
    wall = np.full((60, 80), 1.0); cur = wall.copy(); cur[40:55, 55:75] = .95
    T = np.eye(4); T[:3, 3] = [.35, .15, .95]
    rec, _ = _recheck(_obs(wall), _obs(cur), removed=[dict(id='x', pose=T.tolist(), size_m=[.4, .4, .2])],
                      sweep_box=((-.5, -.5, .5), (.5, .5, 1.1)))
    assert rec['items']['free_space']['status'] == 'FAIL'


def test_target_change_and_start_offset_items():
    wall = np.full((60, 80), 1.0); cur = wall.copy(); cur[20:40, 20:40] = 1.02
    rec, images = _recheck(_obs(wall), _obs(cur))
    assert rec['items']['target_unchanged']['status'] == 'FAIL' and 'target_mask' in images
    rec, _ = _recheck(_obs(wall), _obs(wall.copy()), q_current=(np.deg2rad(.1),) + (0,) * 5)
    assert rec['items']['start']['action'] == 'REPLAN_FROM_ACTUAL_JOINTS' and rec['result'] == 'PASS'
    rec, _ = _recheck(_obs(wall), _obs(wall.copy()), q_current=(np.deg2rad(.6),) + (0,) * 5)
    assert rec['items']['start']['status'] == 'FAIL'


def test_other_view_reprojects_the_head_frame():
    wall = np.full((60, 80), 1.0)
    head = _obs(wall); cur = _obs(wall.copy(), q0=np.deg2rad(.5))
    rec, _ = _recheck(head, cur)
    assert rec['items']['camera_pose']['comparison'] == 'HEAD_DEPTH_REPROJECTED_TO_CURRENT_CAMERA'
    assert rec['items']['target_unchanged']['status'] == 'PASS' and rec['elapsed_s'] < 1.


# -- 6c-6e: the batch loop on the real TaskManager/Job/Cycle with fake IO ---------------------

def _fake_job(tmp_path, *extra):
    import subprocess, sys
    root = Path(__file__).resolve().parents[1]
    out = tmp_path / 'fake'
    done = subprocess.run([sys.executable, str(root / 'tools/software_gap_fake_job.py'), '--output', str(out), '--boxes', '3',
                           '--wait-position', 'BEFORE_TRANSFER', '--after-cycle', 'RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE',
                           '--batch', *extra], capture_output=True, text=True, timeout=240)
    assert done.returncode == 0, done.stderr[-2000:]
    events = [json.loads(line) for f in (out / 'records' / 'jobs').glob('*/events.jsonl') for line in f.read_text().splitlines()]
    return json.loads((out / 'fake-job-result.json').read_text()), events


def test_batch_plans_the_next_carton_during_the_cycle_and_promotes_it(tmp_path):
    result, events = _fake_job(tmp_path)
    assert result['end']['reason'] == 'CARTON_COUNT_REACHED' and result['completed'] == 3
    kinds = [e['kind'] for e in events]
    assert kinds.count('box_recheck') == 2 and all(e['result'] == 'PASS' for e in events if e['kind'] == 'box_recheck')
    sources = [e['plan_source'] for e in events if e['kind'] == 'round_plan_ready']
    assert sources == ['BATCH_HEAD', 'BATCH_PREPLAN', 'BATCH_PREPLAN']
    assert [e['batch'] for e in events if e['kind'] == 'round_plan_ready'] == [1, 1, 1]
    assert max(b['G_s'] for b in result['boundaries']) < 1.0


def test_failed_recheck_ends_the_batch_and_observes_again(tmp_path):
    result, events = _fake_job(tmp_path, '--obstacle-after', '1')
    first = next(e for e in events if e['kind'] == 'box_recheck')
    assert first['result'] == 'FAIL' and first['failed'] == ['free_space']
    ended = [e for e in events if e['kind'] == 'batch_ended']
    assert ended[0]['reason'] == 'RECHECK_FAILED' and ended[0]['cartons'] == 1
    heads = [e for e in events if e['kind'] == 'round_plan_ready' and e['plan_source'] == 'BATCH_HEAD']
    assert len(heads) >= 2 and result['completed'] == 3


# -- 4e: rejected-face contact evidence after PLAN_READY -------------------------------------

def test_rejected_contact_evidence_after_plan_ready_is_the_same_record(monkeypatch, tmp_path):
    from test_single_carton_standing_observation import standing_manager
    from unloading_sim.workbench.single_carton import runtime as rt
    from unloading_sim.workbench.single_carton.rejected_contact import check
    manager, obs, planner = standing_manager(monkeypatch, tmp_path)
    try:
        root = Path(__file__).resolve().parents[1]
        tool = json.loads((root / 'configs/local/eco65_desktop/tool.json').read_text())
        planner.source = dict(tool=tool)
        manager.config['rejected_contact_check_processes'] = 0
        face = dict(observed=True, center_m=[-0.6, 0., 0.3], normal=[1., 0., 0.], u=[0., 1., 0.], v=[0., 0., 1.], size_m=[0.15, 0.10])
        manager.folder = tmp_path / 'task'; manager.folder.mkdir()
        manager.rejected_contact_faces = [(3, face)]
        thread = manager._rejected_contact_after_plan_ready()
        thread.join(60)
        record = json.loads((manager.folder / rt.REJECTED_CONTACT_FILE).read_text())
        expected = json.loads(json.dumps(check(face, tool, manager.config['topology'], manager.config.get('contact_search'))))
        assert record['records'] == [dict(detection_index=3, contact_candidate_check=expected)]
        assert manager.rejected_contact_faces is None and manager._rejected_contact_after_plan_ready() is None
    finally:
        manager.closing.set()


def test_rejected_contact_setting_is_explicit():
    from unloading_sim.workbench.single_carton.runtime import rejected_contact_after_plan_ready
    assert rejected_contact_after_plan_ready({}) is False
    with pytest.raises(ValueError, match='BASIS_REQUIRED'):
        rejected_contact_after_plan_ready(dict(rejected_contact_evidence=dict(mode='AFTER_PLAN_READY_FILE')))


# -- 6f: view table -----------------------------------------------------------------------------

def _table(*views):
    return dict(schema='eco65_view_table_v1', basis='test', views=[dict(name=n, label=l, q_deg=[j1, 60, -110, 30, 90, -87.3],
                                                                            source='test', basis='test') for n, l, j1 in views])


BOUNDS = [(-np.pi, np.pi)] * 6


def test_view_table_loads_and_rejects_bad_tables():
    from unloading_sim.workbench.single_carton import view_table as V
    t = V.load(_table(('中', 'MIDDLE', 92.4), ('左', 'LEFT', 100.), ('右', 'RIGHT', 85.)), BOUNDS)
    assert t['views'][1]['q_rad'][0] == pytest.approx(np.deg2rad(100.))
    for bad, text in ((_table(('左', 'LEFT', 100.)), 'MIDDLE_VIEW_REQUIRED'), (_table(('中', 'MIDDLE', 200.)), 'outside the official bounds'),
                      (_table(('中', 'MIDDLE', 90.), ('中', 'LEFT', 95.)), 'duplicated'), (_table(('中', 'UP', 90.)), 'label')):
        with pytest.raises(ValueError, match=text):
            V.load(bad, BOUNDS)


def test_left_right_labels_must_match_facing_the_stack():
    from unloading_sim.workbench.single_carton import view_table as V
    def camera_at(q):
        # camera on link_1 looking horizontally along link_1 -X: heading rotates with J1 (J1 90 deg -> base -Y... )
        a = q[0]; T = np.eye(4)
        heading = np.array([-np.cos(a - np.pi / 2), -np.sin(a - np.pi / 2), 0.])   # J1 = 90 deg -> looks along -X
        T[:3, 2] = heading
        return T
    facing = [-1., 0.]                      # stack at base -X: left = base -Y
    # J1 larger -> heading turns toward -Y (left) for this camera model
    ok = V.load(_table(('中', 'MIDDLE', 90.), ('左', 'LEFT', 100.), ('右', 'RIGHT', 80.)), BOUNDS)
    ev = V.left_right_check(ok, camera_at, facing)
    lat = {r['label']: r['lateral'] for r in ev['views']}
    assert lat['LEFT'] > lat['MIDDLE'] > lat['RIGHT']
    swapped = V.load(_table(('中', 'MIDDLE', 90.), ('左', 'LEFT', 80.), ('右', 'RIGHT', 100.)), BOUNDS)
    with pytest.raises(ValueError, match='LEFT_RIGHT_MISMATCH'):
        V.left_right_check(swapped, camera_at, facing)


# -- 5b: fast tier and time box -----------------------------------------------------------------

def _fast_case(case, approach_pilz_fails, budget=2.0, slow_s=0.):
    p, obs, box, folder, calls, opts = case
    p.site['cycle_structure'] = POLICY; p.cycle_policy = cs.settings(p.site)
    from unloading_sim.workbench.controlled.trajectory import Limits
    p.limits = Limits((-4.,)*6, (4.,)*6, (.1,)*6, (.2,)*6)
    def override(r):
        if slow_s:
            time.sleep(slow_s)
        if approach_pilz_fails and r['stage'] == 'approach' and r.get('pipeline_id') != 'ompl':
            return dict(status='PLANNING_FAILED', native_output_status='FAIL')
        return None
    long_moves(opts, override)
    p.site['fast_planning'] = dict(mode='FAST_THEN_FULL', per_target_budget_s=budget, basis='decision N test')
    return p, obs, box, folder, calls


def test_fast_tier_success_uses_no_ompl(case):
    p, obs, box, folder, calls = _fast_case(case, False)
    plan = p.plan_cycle(obs, [box], folder)
    assert plan['fast_planning']['tier'] == 'FAST' and not any(c.get('pipeline_id') == 'ompl' for c in calls)
    assert p.fast_tier is False


def test_no_fast_plan_falls_back_to_the_full_chain_on_the_same_frame(case):
    p, obs, box, folder, calls = _fast_case(case, True)
    plan = p.plan_cycle(obs, [box], folder)
    assert plan['fast_planning']['tier'] == 'FULL_CHAIN_FALLBACK'
    assert plan['fast_planning']['full_chain_fallback'] == 'FULL_CHAIN_FALLBACK'
    assert any(c.get('pipeline_id') == 'ompl' for c in calls)          # OMPL only in the full chain
    assert plan['fast_planning']['targets'][0]['result'] == 'NO_FAST_PLAN'


def test_in_batch_plans_use_the_fast_tier_only(case):
    p, obs, box, folder, calls = _fast_case(case, True)
    with pytest.raises(Exception, match='NO_COMPLETE_FEASIBLE'):
        p.plan_cycle_isolated(obs, [box], folder, fast_only=True)
    assert not any(c.get('pipeline_id') == 'ompl' for c in calls)


def test_time_box_marks_the_target_unsearched_and_moves_on(case):
    p, obs, box, folder, calls = _fast_case(case, False, budget=0.5, slow_s=0.3)
    plan = p.plan_cycle(obs, [box], folder)
    first = plan['fast_planning']['targets'][0]
    assert first['result'] == 'FAST_TIER_TIME_BOX_EXHAUSTED_NOT_SEARCHED_TO_COMPLETION'
    assert plan['fast_planning']['tier'] == 'FULL_CHAIN_FALLBACK'


def test_fast_planning_setting_is_validated():
    from unloading_sim.workbench.single_carton.planner import fast_planning
    assert fast_planning({}) is None
    with pytest.raises(ValueError, match='BASIS_REQUIRED'):
        fast_planning(dict(fast_planning=dict(mode='FAST_THEN_FULL')))
    with pytest.raises(ValueError, match='BUDGET_INVALID'):
        fast_planning(dict(fast_planning=dict(mode='FAST_THEN_FULL', per_target_budget_s=30, basis='b')))


# -- 6d item 6: approach replanned from the actual joints ---------------------------------------

def test_only_the_approach_is_planned_again_from_the_actual_joints(case):
    p, obs, box, folder, calls, opts = case
    p.site['cycle_structure'] = POLICY; p.cycle_policy = cs.settings(p.site)
    from unloading_sim.workbench.controlled.trajectory import Limits
    p.limits = Limits((-4.,)*6, (4.,)*6, (.1,)*6, (.2,)*6)
    long_moves(opts)
    plan = p.plan_cycle(obs, [box], folder)
    q_now = [0.002, 0., 0., 0., 0., 0.]
    out = p.plan_approach_from(q_now, plan, folder)
    assert out['q_start'] == q_now and out['segments'][0]['package']['prepared']['points'][0]['q'] == pytest.approx(q_now)
    assert out['segments'][0]['package']['prepared']['points'][-1]['q'] == pytest.approx(plan['segments'][0]['package']['prepared']['points'][-1]['q'], abs=1e-12)
    assert [s['package'] for s in out['segments'][1:]] == [s['package'] for s in plan['segments'][1:]]
    for s in out['segments']:
        p.authority.verify(s['package'], out['binding'])
    assert out['approach_replanned']['rule'] == 'START_OFFSET_WITHIN_HARD_CAP_APPROACH_REPLANNED_FROM_ACTUAL_JOINTS'
    from test_single_carton_cycle import Clock, Robot, Vacuum
    c = Cycle(Robot(Clock()), Vacuum(Clock()), {}, lambda **e: None, lambda *a: None, lambda *a: None, Clock())
    c.ready('t', out)                                                            # the chain is still continuous


def test_cycle_ready_keeps_the_observation_return_after_an_approach_replan():
    from test_observation_release_separate_20261202 import observation_return_plan, make_cycle
    plan = observation_return_plan()
    moved = [plan['q_start'][0] + np.deg2rad(.3)] + list(plan['q_start'][1:])
    replanned = dict(plan, q_start=moved, approach_replanned=dict(q_planned_start=list(plan['q_start'])))
    replanned['segments'] = [dict(plan['segments'][0], package=dict(prepared=dict(points=[dict(q=moved)] + plan['segments'][0]['package']['prepared']['points'][1:])))] \
        + list(plan['segments'][1:])
    c = make_cycle(); c.ready('t', replanned)
    assert np.allclose(c.end_q(), plan['q_return'])
    with pytest.raises(ValueError, match='Q_RETURN_NOT_OBSERVATION_ARM_WITH_START_J1'):
        make_cycle().ready('t', dict(replanned, approach_replanned=None))


def test_fast_time_box_readmits_only_idle_live_workers():
    import threading
    from concurrent.futures import ThreadPoolExecutor
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    class Proc:
        def __init__(self, code=None): self.code = code
        def poll(self): return self.code
    idle = SimpleNamespace(process=Proc(), retired=None)
    retired = SimpleNamespace(process=Proc(), retired='CANCEL_NOT_ACKNOWLEDGED')
    dead = SimpleNamespace(process=Proc(-9), retired=None)
    busy = SimpleNamespace(process=Proc(), retired=None)
    gate = threading.Event()
    executors = {id(c): (c, ThreadPoolExecutor(max_workers=1)) for c in (idle, retired, dead, busy)}
    executors[id(busy)][1].submit(gate.wait)            # its late reply has not arrived yet
    planner = SimpleNamespace(pool_lock=threading.Lock(), ipc_executors=executors, abandoned={id(c) for c in (idle, retired, dead, busy)})
    try:
        result = SinglePlanner.readmit_after_time_box(planner, timeout=.2)
        assert result == dict(readmitted=1, still_excluded=3)
        assert planner.abandoned == {id(retired), id(dead), id(busy)}
    finally:
        gate.set()
        for _, ex in executors.values(): ex.shutdown(wait=True)


# -- 5d: job cache (user decision P) -----------------------------------------------------

def _cache_planner(tmp_path, site, replies):
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    p = SimpleNamespace(site=site, job_cache=None, evidence={}, dispatched=[])
    for name in ('native_call', 'config_digest', 'job_cache_begin', 'job_cache_end'):
        setattr(p, name, getattr(SinglePlanner, name).__get__(p))
    p.enabled = lambda name: False

    def dispatch(request, folder, name, timeout, cancelled=None, client=None, record_view=None):
        p.dispatched.append(name)
        return json.loads(json.dumps(replies(request, name)))
    p.native_dispatch = dispatch
    p.write_evidence = lambda path, data, kind: p.evidence.__setitem__(path.name, data)
    return p


JOB_CACHE = dict(mode='PURE_FUNCTION_BYTE_IDENTICAL', basis='user decision P 2026-12-03 test')


def test_job_cache_is_off_unless_configured_and_outside_a_job(tmp_path):
    from unloading_sim.workbench.single_carton import job_cache as C
    assert C.policy({}) is None and C.policy(dict(job_cache=dict(mode='OFF'))) is None
    for bad in (dict(mode=C.MODE), dict(mode='ON', basis='b'), dict(JOB_CACHE, x=1)):
        with pytest.raises(ValueError, match='JOB_CACHE'):
            C.policy(dict(job_cache=bad))
    p = _cache_planner(tmp_path, {}, lambda r, n: dict(solutions=[[0.] * 6]))
    assert p.job_cache_begin('job') is None
    for _ in range(2):
        p.native_call(dict(op='ik', goal_pose=[1]), tmp_path, 'release-region-ik-outward-0', 120)
    assert p.dispatched == ['release-region-ik-outward-0'] * 2
    p = _cache_planner(tmp_path, dict(job_cache=JOB_CACHE), lambda r, n: dict(solutions=[[0.] * 6]))
    for _ in range(2):                                                        # configured, but no job running
        p.native_call(dict(op='ik', goal_pose=[1]), tmp_path, 'release-region-ik-outward-0', 120)
    assert len(p.dispatched) == 2


def test_job_cache_reuses_only_byte_identical_listed_requests_inside_one_job(tmp_path, monkeypatch):
    monkeypatch.delenv('ECO65_VERIFY_JOB_CACHE', raising=False)
    from unloading_sim.workbench.single_carton import job_cache as C
    p = _cache_planner(tmp_path, dict(job_cache=JOB_CACHE), lambda r, n: dict(solutions=[r.get('goal_pose')], status='OK'))
    started = p.job_cache_begin('job-1')
    assert started['scope'] == 'job-1' and started['verify'] is False
    ik = dict(op='ik', goal_pose=[1, 2], request_budget_s=3., scene_fingerprint='f', scene_handle='scene-2')
    first = p.native_call(dict(ik), tmp_path, 'release-region-ik-outward-0', 120)
    again = p.native_call(dict(ik, request_budget_s=9., scene_handle='scene-7'), tmp_path, 'release-region-ik-outward_100mm-3', 120)
    with pytest.raises(ValueError, match='SCENE_HANDLE_WITHOUT_FINGERPRINT'):
        p.native_call(dict(op='ik', scene_handle='scene-2'), tmp_path, 'release-region-ik-outward-0', 120)
    assert first == again and p.dispatched == ['release-region-ik-outward-0']           # budget/handle name are not inputs
    record = p.evidence['release-region-ik-outward_100mm-3-native.json']
    assert record['status'] == 'REUSED_FROM_JOB_CACHE' and record['source_record'].endswith('release-region-ik-outward-0-native.json')
    p.native_call(dict(ik, goal_pose=[1, 3]), tmp_path, 'release-region-ik-outward-1', 120)  # other input: recomputed
    world = [dict(id='w')]
    p.native_call(dict(op='validate', world=world, scene_fingerprint='f'), tmp_path, 'release-region-loaded-outward-0', 120)
    p.native_call(dict(op='validate', world=world + [dict(id='x')], scene_fingerprint='f'), tmp_path, 'release-region-loaded-outward-0', 120)
    assert p.dispatched.count('release-region-loaded-outward-0') == 2                  # world content is in the key
    for name in ('return_empty-sent-p0', 'detach', 'approach-pilz', 'return_empty-retry-ompl'):   # never cached
        for _ in range(2):
            p.native_call(dict(ik), tmp_path, name, 120)
        assert p.dispatched.count(name) == 2
    for _ in range(2):
        p.native_call(dict(op='plan', q=[0]), tmp_path, 'return_empty-pilz', 120)
    assert p.dispatched.count('return_empty-pilz') == 1
    ended = p.job_cache_end('JOB_ENDED')
    assert ended['hits'] == 2 and ended['reason'] == 'JOB_ENDED'
    p.native_call(dict(ik), tmp_path, 'release-region-ik-outward-0', 120)             # after the job: recomputed
    assert p.dispatched.count('release-region-ik-outward-0') == 2
    p.job_cache_begin('job-2')                                                         # a new job starts empty
    p.native_call(dict(ik), tmp_path, 'release-region-ik-outward-0', 120)
    assert p.dispatched.count('release-region-ik-outward-0') == 3
    p.site = dict(p.site, other=1)                                                     # configuration change: cache off
    p.native_call(dict(ik), tmp_path, 'release-region-ik-outward-0', 120)
    p.native_call(dict(ik), tmp_path, 'release-region-ik-outward-0', 120)
    assert p.dispatched.count('release-region-ik-outward-0') == 5 and p.job_cache.scope is None
    assert C.storable(dict(status='NATIVE_SOLVER_BUDGET_EXHAUSTED')) is False and C.storable(dict(pipeline_id='ompl')) is False


def test_job_cache_verification_recomputes_every_hit_and_fails_on_a_difference(tmp_path, monkeypatch):
    """Timing and worker bookkeeping (request id, pipeline call / MTC attempt counters, scene import) are not compared;
    a real difference fails the hit and, through job_cache_check, the whole task (0f 21610fb9 2026-12-04: the
    first verification compared pipeline_calls/request_id and the candidate screen swallowed the error)."""
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    monkeypatch.setenv('ECO65_VERIFY_JOB_CACHE', '1')
    calls = []

    def replies(r, n):
        calls.append(n)
        return dict(solutions=[[0.] * 6], request_wall_s=len(calls) * .1, clearance=dict(prepare_s=len(calls)),
                    request_id=f'main-0-{len(calls)}', pipeline_calls={'LIN': 8 + len(calls)}, mtc_attempt_index=len(calls),
                    scene_updated=len(calls) == 1)
    p = _cache_planner(tmp_path, dict(job_cache=JOB_CACHE), replies)
    p.job_cache_begin('job')
    ik = dict(op='ik', goal_pose=[1])
    p.native_call(dict(ik), tmp_path, 'release-grasp-reference-ik', 120)
    p.native_call(dict(ik), tmp_path, 'release-grasp-reference-ik', 120)              # timing fields differ only
    assert calls == ['release-grasp-reference-ik', 'release-grasp-reference-ik-job-cache-verify']
    assert p.evidence['release-grasp-reference-ik-native.json']['verification'] == 'IDENTICAL_TO_RECOMPUTED'
    p.native_dispatch = lambda *a, **k: dict(solutions=[[1.] * 6])
    p.job_cache_check = SinglePlanner.job_cache_check.__get__(p)
    p.job_cache_check()                                                                 # nothing failed yet
    with pytest.raises(ValueError, match='JOB_CACHE_MISMATCH'):
        p.native_call(dict(ik), tmp_path, 'release-grasp-reference-ik', 120)
    mismatch = p.evidence['release-grasp-reference-ik-job-cache-mismatch.json']
    assert mismatch['cached']['solutions'] != mismatch['recomputed']['solutions']
    # a caller that swallows the exception (a candidate failure) does not hide it: the task is refused
    with pytest.raises(ValueError, match='JOB_CACHE_MISMATCH:release-grasp-reference-ik'):
        p.job_cache_check()
    assert p.job_cache_end('JOB_ENDED')['failed'].startswith('JOB_CACHE_MISMATCH')
    p.job_cache_begin('next-job'); p.job_cache_check()                                  # a new job starts clean


def test_continuous_job_opens_and_closes_the_planner_job_cache(tmp_path):
    from test_continuous_job import FakeManager as M, frame as f, config as cfg, run as go, events as ev
    m = M([f(0, 1), f(1)])
    opened = []
    m.planner = SimpleNamespace(next_drop_obstacle=None,
                                job_cache_begin=lambda scope: (opened.append(scope), dict(scope=scope, mode='X'))[1],
                                job_cache_end=lambda reason: dict(scope=opened[-1], reason=reason, hits=4))
    job = J.ContinuousJob(m, cfg(tmp_path, max_cartons=1))
    go(job)
    kinds = [e['kind'] for e in ev(job)]
    assert opened == [job.folder.name] and kinds.index('job_cache_started') < kinds.index('job_cache_ended') < kinds.index('job_ended')
    assert next(e for e in ev(job) if e['kind'] == 'job_cache_ended')['hits'] == 4


# -- 5c: multi-target planning (user decision 2026-12-05) ---------------------------------

def test_multi_target_policy_is_explicit_and_bounded():
    from unloading_sim.workbench.single_carton import multi_target as M
    assert M.policy({}) is None and M.policy(dict(multi_target_planning=dict(mode='OFF'))) is None
    s = M.policy(dict(multi_target_planning=dict(mode=M.MODE, basis='u')))
    assert s == dict(mode=M.MODE, k=3, workers_per_target=4, basis='u')
    for bad in (dict(mode='X', basis='u'), dict(mode=M.MODE), dict(mode=M.MODE, k=5, basis='u'), dict(mode=M.MODE, k=True, basis='u'),
                dict(mode=M.MODE, workers_per_target=1, basis='u'), dict(mode=M.MODE, basis='u', extra=1)):
        with pytest.raises(ValueError):
            M.policy(dict(multi_target_planning=bad))
    cfg = dict(multi_target_planning=dict(mode=M.MODE, basis='u'))
    assert M.validate(dict(cfg, resident_workers=True)) == []
    assert len(M.validate(dict(cfg))) == 1 and len(M.validate(dict(cfg, resident_workers=True, planning_module='NATIVE'))) == 1
    # the speculative copy's site differs only in its worker allocation
    site = dict(native_check_workers=12, pipelined_audits=True, pipelined_audit_mode='RESERVED_WORKERS', pipelined_audit_workers=10, x=1)
    assert M.sub_site(site, 4) == dict(site, native_check_workers=3, pipelined_audit_workers=1)
    small = M.sub_site(site, 3)
    assert small['pipelined_audits'] is False and 'pipelined_audit_workers' not in small and small['native_check_workers'] == 2


class _FakePool:
    def __init__(self):
        self.count = 3; self.ended = 0
    def end_task(self):
        self.ended += 1
    def close(self):
        pass


def _multi_planner(tmp_path, monkeypatch, outcomes, busy=False):
    """A stub planner and fake speculative copies: outcomes[target] = found or None."""
    import threading
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton import multi_target as M
    pools = [_FakePool(), _FakePool()]
    holder = M.Holder(); holder.pools_for = lambda planner, setting: pools
    if busy:
        holder.busy.acquire()
    written = {}
    planner = SimpleNamespace(multi_target_holder=holder, search_counts={}, fallback_not_started={}, fast_record=None, fast_tier=None,
                              q_release='main', release_evidence=None, release_for=None, wrist_reference=None, _last_blend=None,
                              job_cache_check=lambda: None, write_evidence=lambda path, value, name, **kw: written.setdefault(name, value))
    calls = []
    def fake_copy(p, pool, setting):
        sub = SimpleNamespace(search_counts={}, fallback_not_started={}, fast_record=None, task_start=dict(reset=pools.index(pool)),
                              native_call=lambda request, *a, **k: None, q_release=None, release_evidence=None, release_for=None,
                              wrist_reference=None)   # _last_blend absent: the real planner sets it only on a blend attempt
        return sub
    monkeypatch.setattr(M, 'speculative_copy', fake_copy)
    def search_one(owner, tier, box, base, progress, cancelled, failures):
        calls.append((box['id'], owner is planner, threading.current_thread().name))
        found = outcomes[box['id']]
        if found is None:
            failures.append(dict(target=box['id'], reason='NO'))
        else:
            owner.q_release = 'q-' + box['id']
        owner.search_counts[box['id']] = dict(phase='DONE')
        return found, 'world-' + box['id']
    return planner, search_one, calls, pools, written


def test_multi_target_first_target_accepted_is_the_serial_result(tmp_path, monkeypatch):
    from unloading_sim.workbench.single_carton import multi_target as M
    planner, search_one, calls, pools, written = _multi_planner(tmp_path, monkeypatch, dict(a=dict(index=0), b=dict(index=1), c=None, d=None))
    tiers = [(None, dict(id=t)) for t in 'abcd']
    failures = []
    setting = dict(mode=M.MODE, k=3, workers_per_target=4, basis='u')
    gen = M.iterate(planner, tiers, search_one, lambda b: 'retarget-' + b['id'], setting, tmp_path, lambda _: None, lambda: False, failures)
    tier, box, found, world = next(gen)
    gen.close()
    assert box['id'] == 'a' and found == dict(index=0) and world == 'world-a' and planner.q_release == 'q-a'
    assert ('a', True, calls[[c[0] for c in calls].index('a')][2]) in calls       # target a ran on the task planner
    assert failures == []                                                         # speculative failures are not merged
    rec = planner.multi_target_record
    assert rec['targets'][0] == dict(index=0, tier=None, target='a', used=True, searched_on='TASK_POOL', result='PLAN_FOUND')
    assert {t['target'] for t in rec['targets'][1:]} <= {'b', 'c'} and all(not t['used'] for t in rec['targets'][1:])
    assert written[M.EVIDENCE] is rec


def test_multi_target_uses_speculative_results_in_order_after_earlier_failures(tmp_path, monkeypatch):
    from unloading_sim.workbench.single_carton import multi_target as M
    planner, search_one, calls, pools, written = _multi_planner(tmp_path, monkeypatch, dict(a=None, b=None, c=dict(index=4), d=dict(index=0)))
    tiers = [(None, dict(id=t)) for t in 'abcd']
    failures = []
    setting = dict(mode=M.MODE, k=3, workers_per_target=4, basis='u')
    seen = []
    for tier, box, found, world in M.iterate(planner, tiers, search_one, lambda b: 'retarget-' + b['id'], setting, tmp_path,
                                             lambda _: None, lambda: False, failures):
        seen.append((box['id'], found, world))
        if found is not None:
            break
    # a on the task pool, b and c speculative; c is the first of the order with a plan; d (later) never used
    assert seen == [('a', None, 'world-a'), ('b', None, 'world-b'), ('c', dict(index=4), 'retarget-c')]
    assert [f['target'] for f in failures] == ['a', 'b']                         # failures merged in order
    assert planner.q_release == 'q-c' and set(planner.search_counts) == {'a', 'b', 'c'}
    used = [t for t in planner.multi_target_record['targets'] if t['used']]
    assert [(t['target'], t['searched_on']) for t in used] == [('a', 'TASK_POOL'), ('b', 'SPECULATIVE_POOL'), ('c', 'SPECULATIVE_POOL')]
    assert all(t['result'] in ('NO_PLAN', 'PLAN_FOUND') and t['ompl_requests'] == 0 for t in used[1:])


def test_multi_target_pools_busy_falls_back_to_the_serial_loop(tmp_path, monkeypatch):
    from unloading_sim.workbench.single_carton import multi_target as M
    planner, search_one, calls, pools, written = _multi_planner(tmp_path, monkeypatch, dict(a=None, b=dict(index=0)), busy=True)
    tiers = [(None, dict(id='a')), (None, dict(id='b'))]
    out = [(b['id'], f) for _, b, f, _ in M.iterate(planner, tiers, search_one, lambda b: None, dict(mode=M.MODE, k=3, workers_per_target=4, basis='u'),
                                                    tmp_path, lambda _: None, lambda: False, [])]
    assert out == [('a', None), ('b', dict(index=0))] and all(c[1] for c in calls)
    assert planner.multi_target_record['speculation'] == 'NOT_STARTED_POOLS_BUSY_WITH_AN_EARLIER_TASK'


# -- 5e step 3: C++ planning kernels (user decision 2026-12-05) ----------------------------

def test_payload_layout_kernel_matches_python(monkeypatch):
    """payload_layout_implementation=NATIVE_LIBRARY: same decisions as the Python loop (values to rounding)."""
    _kernels_prefix(monkeypatch)
    from scipy.spatial.transform import Rotation
    from unloading_sim.workbench.single_carton import payload_clearance as PC, native_kernels as NK
    rng = np.random.default_rng(5)
    for case in range(40):
        world = []
        for b in range(int(rng.integers(1, 6))):
            T = np.eye(4); T[:3, :3] = Rotation.from_rotvec(rng.normal(size=3) * .3).as_matrix(); T[:3, 3] = rng.uniform(-.8, .8, 3)
            world.append(dict(id=f'b{b}', category='site_layout_cad', pose=T.tolist(), size=rng.uniform(.01, .5, 3).tolist()))
        world.append(dict(id='other', category='observed', pose=np.eye(4).tolist(), size=[.1] * 3))
        n = int(rng.integers(1, 200)); c0, c1 = rng.uniform(-.8, .8, (2, 3)); a0, a1 = rng.normal(size=(2, 3))
        poses = []
        for t in np.linspace(0, 1, n):
            T = np.eye(4); T[:3, :3] = Rotation.from_rotvec(a0 * (1 - t) + a1 * t).as_matrix(); T[:3, 3] = c0 * (1 - t) + c1 * t
            poses.append(T)
        poses = np.asarray(poses); size = rng.uniform(.05, .4, 3)
        a = PC.check(list(range(n)), None, size, world, .02, poses=poses)
        b = PC.check(list(range(n)), lambda q: poses[q], size, world, .02, implementation='NATIVE_LIBRARY')
        assert (a['nearest'], a['at_state'], a['checked']) == (b['nearest'], b['at_state'], b['checked'])
        assert (a['min_lower_bound_m'] is None) == (b['min_lower_bound_m'] is None)
        if a['min_lower_bound_m'] is not None:
            assert abs(a['min_lower_bound_m'] - b['min_lower_bound_m']) < 1e-12
        assert b['implementation']['name'] == 'NATIVE_LIBRARY'
    assert NK.validate(dict(payload_layout_implementation='X')) and not NK.validate(dict(payload_layout_implementation='NATIVE_LIBRARY'))


def _kernels_prefix(monkeypatch):
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    prefix = Path(os.environ.get('ECO65_TEST_KERNELS_PREFIX') or root / 'install' / 'moveit-dev14')
    if not (prefix / 'lib' / 'libm710_kernels.so').is_file():
        pytest.skip('libm710_kernels.so not built')
    monkeypatch.setenv('M710_MOVEIT_INSTALL_PREFIX', str(prefix))


def _rotating_tcp():
    from scipy.spatial.transform import Rotation
    M = np.array([[.4, .1, 0., 0., .05, 0.], [0., .3, .2, 0., 0., .05], [.1, 0., .1, .3, 0., 0.]])
    R = np.array([[0., 0., 0., .2, .1, .3], [0., 0., 0., -.1, .2, 0.], [0., 0., 0., 0., -.1, .25]])

    def tcp(q):
        q = np.asarray(q, float); T = np.eye(4); T[:3, 3] = M@q; T[:3, :3] = Rotation.from_rotvec(R@q).as_matrix(); return T
    return tcp


def test_topp_kernel_is_bitwise_identical_to_the_python_loops(monkeypatch):
    """topp_implementation=NATIVE_LIBRARY (task 2026-12-03 5e, second kernel): lin_retiming.retime and
    loaded_merge.retime give the identical knots (every float bit) with the C++ backward/forward passes."""
    import json
    _kernels_prefix(monkeypatch)
    from unloading_sim.workbench.single_carton import lin_retiming as LR, loaded_merge as LM, native_kernels as NK
    tcp = _rotating_tcp(); rng = np.random.default_rng(11)
    vmax, amax = np.array([1., 1., 1.2, 2., 2., 3.]), np.array([2., 2., 2.4, 4., 4., 6.])
    for case in range(12):
        K = int(rng.integers(3, 120)); u = np.linspace(0., 1., K)
        a, b, c = rng.normal(size=(3, 6))
        way = a[None]*u[:, None]*.4+b[None]*np.sin(3*u)[:, None]*.05+c[None]*u[:, None]**2*.1
        cart = dict(velocity_m_s=float(rng.uniform(.05, .5)), acceleration_m_s2=float(rng.uniform(.1, 1.)),
                    rotation_rad_s=float(rng.uniform(.2, 1.5)))
        frac = float(rng.uniform(.5, .95))
        ref = LR.retime(way, tcp, vmax, amax, cart, fraction=frac)
        nat = LR.retime(way, tcp, vmax, amax, cart, fraction=frac, implementation='NATIVE_LIBRARY')
        assert json.dumps(ref) == json.dumps(nat)
        P = [tcp(q)[:3, 3] for q in way]; split = int(rng.integers(1, K-1)) if K > 3 else 1
        axis = (P[split]-P[0])/max(np.linalg.norm(P[split]-P[0]), 1e-12)
        path = dict(samples=way, split=split, line_start=P[0].tolist(), line_axis=axis.tolist())
        try:
            ref = LM.retime(path, tcp, vmax, amax, cart, frac)
        except LM.MergeUnavailable as error:
            with pytest.raises(LM.MergeUnavailable, match=str(error)):
                LM.retime(path, tcp, vmax, amax, cart, frac, implementation='NATIVE_LIBRARY')
            continue
        nat = LM.retime(path, tcp, vmax, amax, cart, frac, implementation='NATIVE_LIBRARY')
        assert json.dumps(ref[0]) == json.dumps(nat[0]) and json.dumps(ref[1], default=str) == json.dumps(nat[1], default=str)
    # Failure statuses map to the same exceptions.
    s = np.linspace(0., 1., 6)
    for Q1, Q2, cap, reason in ((np.zeros((6, 2)), np.zeros((6, 2)), np.full(6, np.inf), 'MERGE_UNBOUNDED_SPEED'),
                                (np.ones((6, 2)), np.zeros((6, 2)), np.zeros(6), 'MERGE_TIMING_STALLED')):
        for impl in ('PYTHON', 'NATIVE_LIBRARY'):
            with pytest.raises(LM.MergeUnavailable, match=reason):
                LM._topp(s, Q1, Q2, np.ones(2), np.ones(2), cap, impl)
    assert 'topp_implementation' in NK.SWITCHES and NK.validate(dict(topp_implementation='X'))


def test_reach_over_kernel_matches_python(monkeypatch):
    """reach_over_implementation=NATIVE_LIBRARY (task 2026-12-03 5e, third kernel): the same first state above
    90 deg as posture.reach_over_violation on random joint lines (angles to rounding)."""
    _kernels_prefix(monkeypatch)
    from unloading_sim.workbench.single_carton import posture
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.ui import ROOT, URDF, URDF_SHA
    c = load(ROOT / 'configs/workbench/single_carton.example.json', code_defaults=False)
    i = Installation.load(c['execution']['installation']); model = CoordinateModel(URDF, URDF_SHA, i.world_from_base, i.tool)
    policy = posture.bind(dict(c, posture_preference=dict(
        mode='SOFT_LINK_DIRECTIONS', upper_up_weight=1., forearm_horizontal_weight=1., joint_travel_weight=.05,
        arm_facing='FRONT_ONLY', basis='test')), model)
    assert posture.front_only(policy)
    rng = np.random.default_rng(3); hits = 0
    for case in range(60):
        a, b = rng.uniform(-2.5, 2.5, (2, 6))
        Q = a+(b-a)*np.linspace(0., 1., int(rng.integers(2, 3000)))[:, None]
        ref = posture.reach_over_violation(policy, Q)
        nat = posture.reach_over_violation(policy, Q, implementation='NATIVE_LIBRARY')
        assert (ref is None) == (nat is None)
        if ref is not None:
            hits += 1
            assert ref['index'] == nat['index'] and ref['q'] == nat['q'] and ref['states'] == nat['states']
            for k in ('arm_facing_deg', 'max_arm_facing_deg', 'wrist_radius_m'):
                assert abs(ref[k]-nat[k]) < 1e-9
    assert 0 < hits < 60


def test_native_kernel_verification_compares_every_call(monkeypatch):
    """ECO65_VERIFY_NATIVE_KERNELS=1: each native call is compared with the Python reference; a difference raises."""
    _kernels_prefix(monkeypatch)
    from unloading_sim.workbench.single_carton import lin_retiming as LR, loaded_merge as LM, native_kernels as NK
    monkeypatch.setenv('ECO65_VERIFY_NATIVE_KERNELS', '1')
    monkeypatch.setattr(NK, 'STATS', NK.Counter()); monkeypatch.setattr(NK, 'MISMATCHES', [])
    tcp = _rotating_tcp(); way = np.linspace(0., 1., 30)[:, None]*np.array([.3, -.2, .5, .1, .2, -.1])
    cart = dict(velocity_m_s=.2, acceleration_m_s2=.5, rotation_rad_s=.8)
    LR.retime(way, tcp, np.ones(6), 2*np.ones(6), cart, implementation='NATIVE_LIBRARY')
    s = np.linspace(0., 1., 6)
    with pytest.raises(LM.MergeUnavailable, match='MERGE_TIMING_STALLED'):
        LM._topp(s, np.ones((6, 2)), np.zeros((6, 2)), np.ones(2), np.ones(2), np.zeros(6), 'NATIVE_LIBRARY')
    v = NK.verification()
    assert v['enabled'] and v['counts'] == {'lin_retime:calls': 1, 'topp:calls': 1} and v['mismatches'] == []
    with pytest.raises(RuntimeError, match='NATIVE_KERNEL_MISMATCH:x'):
        NK.verify('x', ('RESULT', 1), lambda: 2, lambda a, b: a == b)
    assert NK.verification()['counts']['x:mismatch'] == 1
    monkeypatch.delenv('ECO65_VERIFY_NATIVE_KERNELS')
    assert NK.verify('y', ('RESULT', 1), lambda: 2, lambda a, b: a == b) is None   # off: nothing compared


# -- round 3 task 5.1 (D11): detection, box recovery and scene build only for the batch head ------------

def _batch_windows(events):
    heads = [e['host_monotonic_s'] for e in events if e['kind'] == 'round_plan_ready' and e.get('plan_source') == 'BATCH_HEAD']
    ends = [e['host_monotonic_s'] for e in events if e['kind'] == 'batch_ended']
    return list(zip(sorted(heads), sorted(ends)))


@pytest.mark.parametrize('extra', [(), ('--obstacle-after', '1')])
def test_no_detection_recovery_or_scene_inside_a_batch(tmp_path, extra):
    # 4 cartons, 2 measurable per frame: two batches of two (or the failed recheck case). Between the
    # head's PLAN_READY and the batch end the cartons use the rest frame only (_capture_rest_frame).
    import subprocess, sys
    root = Path(__file__).resolve().parents[1]
    out = tmp_path / 'fake'
    done = subprocess.run([sys.executable, str(root / 'tools/software_gap_fake_job.py'), '--output', str(out), '--boxes', '4',
                           '--per-frame', '2', '--wait-position', 'BEFORE_TRANSFER',
                           '--after-cycle', 'RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE', '--batch', *extra],
                          capture_output=True, text=True, timeout=240)
    assert done.returncode == 0, done.stderr[-2000:]
    events = [json.loads(line) for f in (out / 'records' / 'jobs').glob('*/events.jsonl') for line in f.read_text().splitlines()]
    log = json.loads((out / 'fake-job-log.json').read_text())
    windows = _batch_windows(events)
    assert len(windows) >= 2 and json.loads((out / 'fake-job-result.json').read_text())['completed'] == 4
    for kind in ('detect_start', 'perceive_start', 'scene_precompute'):
        inside = [e for e in log if e['kind'] == kind and any(a <= e['t'] <= b for a, b in windows)]
        assert inside == [], kind
        assert sum(1 for e in log if e['kind'] == kind) >= len(windows)   # every batch head had its own
    assert sum(1 for e in events if e['kind'] == 'box_recheck') >= 1      # in-batch cartons: rest frame + recheck
