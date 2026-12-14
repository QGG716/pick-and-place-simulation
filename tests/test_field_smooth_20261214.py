"""User decisions 2026-12-14 "一是1-5都改，二是到位规则'0.5°、持续 0.4 s'取消，三是吸盘压力读快一点": the explicit switches
of branch feat/eco65-field-smooth-20261214. No physical devices; time advances only when the test clock does."""
import json
from types import SimpleNamespace
import numpy as np
import pytest
from unloading_sim.workbench.controlled.engine import (Supervisor, MonitorConfig, arrival_rule_settings, segment_chain_settings,
                                                       CHAIN_MODE, ARRIVAL_RULE_MODE)
from unloading_sim.workbench.controlled.trajectory import prepare, Limits
from unloading_sim.workbench.controlled.service import PackageRecordWriter, package_record_settings, motion_task_dir
from unloading_sim.workbench.single_carton.cycle import Cycle

LIMITS = Limits((-3.,)*6, (3.,)*6, (.2,)*6, (1.,)*6)
ARRIVAL = dict(mode=ARRIVAL_RULE_MODE, basis='test')


def pts(a, b):
    return [dict(t=t, q=[q]*6, v=[0.]*6, a=[0.]*6) for t, q in [(0., a), (.13, (a+b)/2), (.5, b)]]


class Clock:
    def __init__(self): self.now = 10.
    def __call__(self): return self.now


class FakeSDK:
    def __init__(self, clock): self.clock = clock; self.sent = []; self.stops = 0
    def send(self, q): self.sent.append((self.clock(), list(q))); return 0
    def request_stop(self): self.stops += 1
    def stop_result(self): return 0 if self.stops else None


class Harness:
    def __init__(self, **kw):
        self.clock = Clock(); self.io = FakeSDK(self.clock); self.logs = []; self.seq = 0
        self.engine = Supervisor(self.io, self.clock, self.logs.append, **kw)
    def sample(self, q=None, velocity=None):
        self.seq += 1
        return dict(source='LIVE', sequence=self.seq, received_s=self.clock(), q=[0.]*6 if q is None else list(q),
                    velocity=[0.]*6 if velocity is None else velocity, alarm=False, enabled=True)
    def tick(self, q=None, velocity=None, dt=.005):
        self.clock.now += dt; self.engine.tick(self.sample(q, velocity))
    def send_all(self, q_of=None):
        while self.engine.state == 'EXECUTING' and self.engine.index < len(self.engine.prepared['points']):
            self.tick(None if q_of is None else q_of(self.engine))


def results(logs):
    return [x for x in logs if x.get('kind') == 'result']


def test_reviewed_arrival_rule_unchanged_without_switch():
    h = Harness(); p = prepare(pts(0., .002), LIMITS, 1)
    h.engine.submit(p, h.sample()); h.send_all()
    h.tick(q=[.0015]*6, velocity=[.05]*6)          # 1.5 mrad off and moving: not arrived
    assert h.engine.state == 'EXECUTING'


def test_arrival_rule_last_command_sent_ends_without_dwell_or_goal_bound():
    h = Harness(arrival_rule=ARRIVAL); p = prepare(pts(0., .002), LIMITS, 1)
    h.engine.submit(p, h.sample()); h.send_all()
    h.tick(q=[.0015]*6, velocity=[.05]*6)          # still closing and moving
    assert h.engine.state == 'SUCCEEDED' and h.engine.hold_command == p['points'][-1]['q']
    r = results(h.logs)[-1]
    assert r['arrival_rule'] == ARRIVAL_RULE_MODE and np.allclose(r['goal_error_rad'], [-.0005]*6)
    # A continuation of the held command may start while the arm still closes (tracking bound, no stationary check).
    nxt = prepare(pts(.002, .004), LIMITS, 1)
    h.engine.submit(nxt, h.sample(q=[.0018]*6, velocity=[.05]*6))
    accepted = [x for x in h.logs if x.get('kind') == 'accepted'][-1]
    assert accepted['start_rule'] == 'CONTINUES_HELD_COMMAND_WHILE_THE_ARM_CLOSES_ON_IT'


def test_arrival_rule_keeps_a_fresh_start_strict():
    h = Harness(arrival_rule=ARRIVAL); p = prepare(pts(0., .002), LIMITS, 1)
    with pytest.raises(ValueError, match='START_NOT_STATIONARY'):
        h.engine.submit(p, h.sample(velocity=[.05]*6))
    with pytest.raises(ValueError):
        arrival_rule_settings(dict(mode=ARRIVAL_RULE_MODE))


def test_stop_still_needs_the_stationary_dwell_under_the_arrival_rule():
    h = Harness(arrival_rule=ARRIVAL); p = prepare(pts(0., .002), LIMITS, 1)
    h.engine.submit(p, h.sample()); h.tick(); h.engine.cancel()
    h.tick(); h.tick(dt=.2)
    assert h.engine.state == 'STOPPING'
    h.tick(dt=.25)
    assert h.engine.state == 'CANCELLED'


def test_segment_chain_continues_at_the_next_period_without_a_gap():
    h = Harness(); a = prepare(pts(0., .002), LIMITS, 1); b = prepare(pts(.002, .004), LIMITS, 1)
    h.engine.submit(a, h.sample(), 'a'*32, then=dict(prepared=b, task_id='b'*32, handle='HANDLE'))
    assert h.engine.feedback(None)['queued_task_id'] == 'b'*32
    while h.engine.task_id == 'a'*32 and h.engine.state == 'EXECUTING':
        h.tick()
    assert h.engine.task_id == 'b'*32 and h.engine.state == 'EXECUTING' and h.engine.index == 1   # chained at the last send
    assert {'_file': 'HANDLE'} in h.logs
    first = [x for x in results(h.logs)]
    assert first[0]['segment_end_rule'] == 'CHAINED_TO_THE_QUEUED_SEGMENT_NO_ARRIVAL_WAIT' and first[0]['chained_to'] == 'b'*32
    h.send_all()
    times = [t for t, _ in h.io.sent]; qs = [q[0] for _, q in h.io.sent]
    assert np.max(np.diff(times)) <= .0051 + 1e-9                         # one command stream, no gap
    assert len(h.io.sent) == len(a['points']) + len(b['points']) - 1      # the shared point is sent once
    assert np.all(np.diff(qs) >= -1e-12) and qs[-1] == pytest.approx(b['points'][-1]['q'][0])


def test_segment_chain_refuses_a_discontinuous_segment_and_a_stop_drops_it():
    h = Harness(); a = prepare(pts(0., .002), LIMITS, 1); b = prepare(pts(.003, .004), LIMITS, 1)
    with pytest.raises(ValueError, match='CHAINED_SEGMENT_NOT_CONTINUOUS'):
        h.engine.submit(a, h.sample(), then=dict(prepared=b, task_id='b'*32, handle=None))
    b = prepare(pts(.002, .004), LIMITS, 1)
    h.engine.submit(a, h.sample(), 'a'*32, then=dict(prepared=b, task_id='b'*32, handle='H'))
    h.tick(); h.engine.cancel()
    assert h.engine.queued is None
    assert any('_queued_dropped' in x for x in h.logs)
    assert any(x.get('kind') == 'chained_segment_dropped' for x in h.logs)
    with pytest.raises(ValueError):
        segment_chain_settings(dict(mode=CHAIN_MODE))


class Robot:
    def __init__(self): self.state = dict(task_id='a', state='EXECUTING', arrival_confirmed=False); self.submits = []
    def submission_ticket(self): return 0
    def submit_chain(self, first, second, cancel_ticket=None): self.submits.append(('chain', first, second)); return ['a', 'b']
    def submit(self, package, cancel_ticket=None): self.submits.append(('one', package)); return 'x'
    def feedback(self): return dict(self.state)
    def snapshot(self): return dict(source='LIVE', received_s=Cycle.__init__.__defaults__ and 0., q=[0.]*6, velocity=[0.]*6)
    def request_stop(self): pass


def test_cycle_submits_approach_and_contact_together_and_follows_the_chain():
    records = []
    config = dict(segment_chain=dict(mode=CHAIN_MODE, basis='t'), max_age_s=3.)
    c = Cycle(Robot(), SimpleNamespace(holding=False), config, lambda **k: records.append(k), None, None, clock=lambda: 0.)
    c.movements = ('APPROACH', 'CONTACT', 'DETACH_TRANSFER_LOADED', 'RETURN_EMPTY')
    c.plan = dict(segments=[dict(package='P0'), dict(package='P1')]); c.state = 'PLAN_READY'
    c._motion(0)
    assert c.robot.submits == [('chain', 'P0', 'P1')] and c.motion_id == 'a' and c.chained_id == 'b'
    assert [r['kind'] for r in records if r['kind'].startswith('motion_task')] == ['motion_task', 'motion_task_queued']


def test_pressure_heartbeat_rule_confirms_on_two_consecutive_heartbeats():
    c = Cycle(None, None, dict(grip_dwell_s=1., release_dwell_s=1.,
                               pressure_heartbeat_rule=dict(mode='TWO_CONSECUTIVE_HEARTBEATS', min_span_s=.9, basis='t')), None, None, None)
    assert c._dwell('grip') == .9 and c._dwell('release') == .9
    c = Cycle(None, None, dict(grip_dwell_s=1., release_dwell_s=1.), None, None, None)
    assert c._dwell('grip') == 1.


def test_vacuum_heartbeat_rule_validation():
    from unloading_sim.workbench.single_carton import config as C
    assert C.PRESSURE_HEARTBEAT_MODE == 'TWO_CONSECUTIVE_HEARTBEATS'


def test_continuous_after_grip_failure_and_preplan_budget_settings():
    from unloading_sim.workbench.continuous import job
    src = (job.__file__)
    text = open(src, encoding='utf-8').read()
    assert "AFTER_GRIP_NEW_LOOK = 'NEW_OBSERVATION'" in text


def test_package_record_writer_writes_the_same_bytes(tmp_path):
    package = dict(schema='x', prepared=dict(points=[dict(t=0., q=[0.1]*6)]), nested=dict(a=[1, 2, 3]))
    w = PackageRecordWriter(); w.put(tmp_path, package); w.close()
    assert (tmp_path/'trajectory-package.json').read_text() == json.dumps(package, indent=2, allow_nan=False)
    record = json.loads((tmp_path/'trajectory-package-record.json').read_text())
    assert record['mode'] == 'BACKGROUND_IN_UI_PROCESS' and record['bytes'] > 0 and w.error is None
    assert not (tmp_path/'trajectory-package.json.partial').exists()
    w = PackageRecordWriter(); w.put(tmp_path, dict(bad=float('nan'))); w.close()
    assert w.error and 'ValueError' in w.error
    with pytest.raises(ValueError):
        package_record_settings(dict(mode='BACKGROUND_IN_UI_PROCESS'))
    assert motion_task_dir(dict(record_root=str(tmp_path)), dict(schema='other'), 'f'*32) == tmp_path/('f'*32)


def test_grip_face_other_face_and_rotated_front_prefers_top():
    from unloading_sim.workbench.single_carton import top_grip as T
    base = dict(mode=T.GRIP_FACE_MODE, max_top_z_m=.36, basis='b')
    assert 'rotated_front_top_deg' not in T.grip_face_settings(base)
    s = T.grip_face_settings(dict(base, other_face=T.OTHER_FACE_MODE, rotated_front_top_deg=45, other_face_basis='u'))
    assert s['rotated_front_top_deg'] == 45.
    with pytest.raises(ValueError):
        T.grip_face_settings(dict(base, other_face=T.OTHER_FACE_MODE, rotated_front_top_deg=45))
    def front(yaw_deg):
        y = np.deg2rad(yaw_deg); z = np.array([np.cos(y), np.sin(y), 0.]); x = np.array([0., 0., 1.]); yy = np.cross(z, x)
        T4 = np.eye(4); T4[:3, :3] = np.column_stack((x, yy, z)); return dict(pose=T4.tolist())
    assert T.front_yaw_from_base_x_deg(front(10.)) == pytest.approx(10.)
    assert T.front_yaw_from_base_x_deg(front(50.)) == pytest.approx(50.)
    assert T.front_yaw_from_base_x_deg(front(180.-60.)) == pytest.approx(60.)


def test_unmodeled_detection_ray_span():
    from unloading_sim.workbench.single_carton import site_scene as S
    from unloading_sim.workbench.single_carton.size_policy import unmodeled_cartons
    policy = S.unmodeled_detection_policy(dict(unmodeled_detection_policy=dict(mode=S.UNMODELED_RAY_MODE, basis='u')))
    assert policy['ring_px'] == 8 and policy['pixel_step'] == 2
    h, w = 60, 80
    frame = SimpleNamespace(intrinsics=dict(width=w, height=h, fx=60., fy=60., ppx=40., ppy=30., coeffs=[0.]*5, model='SYNTHETIC_PINHOLE'))
    mask = np.zeros((h, w), bool); mask[20:30, 30:40] = True
    depth = np.full((h, w), 1.2); depth[mask] = 0.
    yy, xx = np.indices((h, w)); points = np.stack(((xx-40)/60*depth, (yy-30)/60*depth, depth), -1)
    valid = depth > .1
    record, samples = S.no_depth_ray_span(frame, mask, points, valid, .25, .02, policy)
    assert record['rule'] == 'RING_DEPTH_SPAN' and record['optical_depth_m'] == pytest.approx([1.15, 1.45])
    assert samples[:, 2].min() == pytest.approx(1.15) and samples[:, 2].max() <= 1.45 + 1e-9
    record, _ = S.no_depth_ray_span(frame, mask, points, np.zeros_like(valid), .25, .02, policy)
    assert record['rule'] == 'NO_RING_DEPTH_WHOLE_SENSOR_RANGE' and record['optical_depth_m'] == [.1, 3.]
    scene = dict(unbounded_carton_indices=[4], unresolved_neighbor_extrusion=[dict(detection_index=4, status='NO_DEPTH_RAY_SPAN_REPRESENTED')])
    assert unmodeled_cartons(scene) == []


def test_worker_runs_a_chained_pair_as_one_stream_and_records_both(tmp_path, monkeypatch):
    """The execution process with a fake transport: approach + contact in one submission, both recorded apart."""
    import multiprocessing as mp
    import threading
    import time
    import unloading_sim.workbench.controlled.service as svc
    instances = []
    class FakeTransport:
        def __init__(self, mapping, config):
            self.connected = False; self.capabilities = {}; self.sender = self; self.stops = 0; self.seq = 0; self.q = [0.]*6; self.sends = []
            instances.append(self)
        def connect(self, *args): self.connected = True; return self.capabilities
        @property
        def latest(self):
            if not self.connected: return None
            self.seq += 1
            return dict(source='LIVE', sequence=self.seq, received_s=time.monotonic(), q=self.q, velocity=[0.]*6, enabled=True, alarm=False)
        def rm_get_current_tool_frame(self): return 0, dict(name='Fake_tip', payload=3.)
        def arm(self): pass
        def check_limits(self, p): pass
        def send(self, q): self.sends.append((time.monotonic(), list(q))); self.q = q; return 0
        def request_stop(self): self.stops += 1
        def stop_result(self): return 0 if self.stops else None
        def disconnect(self): self.connected = False
    monkeypatch.setattr(svc, 'RealmanTransport', FakeTransport)
    parent, child = mp.Pipe(); stop = threading.Event()
    config = dict(record_root=str(tmp_path), tool_mass_kg=1.5, controller_payload_kg=3., arrival_rule=ARRIVAL,
                  monitor=dict(jitter_s=.002, max_send_gap_s=.009))
    thread = threading.Thread(target=svc.worker, args=(child, None, config, stop), daemon=True); thread.start()
    ident = 0
    def call(op, arg=None):
        nonlocal ident
        ident += 1; parent.send((ident, op, arg)); assert parent.poll(5); _, ok, value = parent.recv(); return ok, value
    try:
        assert call('connect', ('fake', 8080))[0]
        a = dict(prepared=prepare(pts(0., .002), LIMITS, 1)); b = dict(prepared=prepare(pts(.002, .004), LIMITS, 1))
        ok, ids = call('submit', dict(package=a, chain=b, defer_package_record=True)); assert ok, ids
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            _, status = call('feedback')
            if status['task_id'] == ids[1] and status['state'] == 'SUCCEEDED': break
            time.sleep(.01)
        assert status['task_id'] == ids[1] and status['state'] == 'SUCCEEDED'
        sends = instances[0].sends
        assert len(sends) == len(a['prepared']['points']) + len(b['prepared']['points']) - 1
        assert np.max(np.diff([t for t, _ in sends])) < .02
        assert call('close')[0]; thread.join(2)
        first = json.loads((tmp_path/ids[0]/'result.json').read_text()); second = json.loads((tmp_path/ids[1]/'result.json').read_text())
        assert first['segment_end_rule'] == 'CHAINED_TO_THE_QUEUED_SEGMENT_NO_ARRIVAL_WAIT' and first['chained_to'] == ids[1]
        assert second['state'] == 'SUCCEEDED' and second['arrival_rule'] == ARRIVAL_RULE_MODE
        events = [json.loads(l) for l in (tmp_path/ids[1]/'events.jsonl').read_text().splitlines()]
        assert events[0]['kind'] == 'accepted' and events[0]['start_rule'] == 'CHAINED_AFTER_THE_PREVIOUS_SEGMENT_LAST_COMMAND'
        assert json.loads((tmp_path/ids[1]/'task.json').read_text())['chained_after'] == ids[0]
        assert not (tmp_path/ids[0]/'trajectory-package.json').exists()   # deferred to the UI process
    finally: parent.close(); child.close()
