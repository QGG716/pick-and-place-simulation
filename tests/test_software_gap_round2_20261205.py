"""Software gap round 2 (task 2026-12-05, user decisions D1-D7): fakes only.

No device, no motion and no valve command exist in these tests.
"""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton.cycle import Cycle, WAIT_RECEIVER
from test_single_carton_cycle import Clock, Robot, Vacuum
from test_detach_transfer_one_segment_20261202 import CONFIG, merged_plan
from test_software_gap_20261203 import Gate


# -- D1: gate after the grip confirmation, before the detach_transfer commit ------------

def test_d1_gate_after_grip_confirmation():
    records = []
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock)
    c = Cycle(robot, vacuum, CONFIG, lambda **e: records.append(e), lambda *a: None, lambda *a: None, clock)
    c.ready('t', merged_plan()); c.transfer_gate = Gate(clock, opens_at=clock() + 30.)()
    c.start(); robot.finish(); c.tick(); robot.finish(); c.tick()
    # The gate is closed, yet approach and contact ran and the vacuum is being established.
    assert c.state == 'ESTABLISH_VACUUM' and len(robot.calls) == 2
    vacuum.kpa = -65; clock.step(); vacuum.stamp = clock(); c.tick(); clock.step(1.1); c.tick(); vacuum.stamp = clock(); c.tick()
    assert c.state == WAIT_RECEIVER and c.gate_index == 2 and len(robot.calls) == 2
    states = [e['state'] for e in records if e.get('kind') == 'stage']
    assert states.index('ESTABLISH_VACUUM') < states.index(WAIT_RECEIVER)
    # Between establishing the vacuum and the gate there is only the grip confirmation (no motion).
    assert states[states.index('ESTABLISH_VACUUM') + 1:states.index(WAIT_RECEIVER)] == ['ATTACHMENT_CONFIRMED']
    clock.step(30.); vacuum.stamp = clock(); c.tick()
    assert c.state == 'DETACH_TRANSFER_LOADED' and len(robot.calls) == 3


# -- 2.1: the taken space is the nominal box shrunk 10 mm, outside the remaining envelopes ----

from types import SimpleNamespace as NS
from unloading_sim.workbench.single_carton import batch as B

CAM = np.eye(4); CAM[:3, 3] = [.45, 0., 0.]           # camera looking along world +Z
H, W, F = 60, 80, 60.


def _aabb(lo, hi, ident, pad=.015):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    T = np.eye(4); T[:3, 3] = (lo + hi) / 2
    nominal = dict(pose=T.tolist(), size_m=(hi - lo).tolist())
    return dict(id=ident, detection_index=0, pose=T.tolist(), size_m=(hi - lo + 2 * pad).tolist(), measured_box=nominal), (lo, hi)


def _render(solids, cam=CAM):
    v, u = np.mgrid[0:H, 0:W]
    d = np.stack([(u - W / 2) / F, (v - H / 2) / F, np.ones((H, W))], -1).reshape(-1, 3)
    o = cam[:3, 3]; best = np.full(len(d), np.inf)
    for lo, hi in solids:
        with np.errstate(divide='ignore', invalid='ignore'):
            t1 = (lo - o) / d; t2 = (hi - o) / d
        near = np.nanmax(np.minimum(t1, t2), 1); far = np.nanmin(np.maximum(t1, t2), 1)
        hit = (far >= near) & (near > 0)
        best = np.where(hit & (near < best), near, best)
    z = np.where(np.isfinite(best), best, 0.).reshape(H, W)
    frame = NS(depth=np.round(z / .001).astype(np.uint16), rgb=np.full((H, W, 3), 120, np.uint8), depth_scale_m=.001,
               intrinsics=dict(fx=F, fy=F, ppx=W / 2, ppy=H / 2), observation_id='x')
    return NS(frame=frame, q_start=(0,) * 6, world_camera=cam)


def _scene():
    taken, taken_solid = _aabb([.2, -.1, .9], [.4, .1, 1.1], 'taken')
    nb, nb_solid = _aabb([0., -.1, .9], [.2, .1, 1.1], 'neighbour')
    wall = (np.array([-1., -1., 1.3]), np.array([2., 1., 1.31]))
    return taken, taken_solid, nb, nb_solid, wall


def _free_space(head, later, taken, nb, rule):
    sweep = B.swept_voxels([(0,) * 6], lambda q: [dict(lower=np.array([-.2, -.3, .5]), upper=np.array([.7, .3, 1.25]))], inflate_m=0.)
    world = [dict(id=nb['id'], pose=nb['pose'], size=nb['size_m'])]
    rec, _ = B.free_space_check(head, later, CAM, CAM, sweep, world, [taken], remaining=[nb], taken_rule=rule)
    return rec


def test_exposed_neighbour_side_face_is_not_new_under_the_round_2_rule():
    taken, ts, nb, ns, wall = _scene()
    head = _render([ts, ns, wall]); later = _render([ns, wall])
    legacy = _free_space(head, later, taken, nb, B.TAKEN_RULE_LEGACY)
    new = _free_space(head, later, taken, nb, B.TAKEN_RULE)
    assert legacy['status'] == 'FAIL' and legacy['taken_space_largest_px'] >= 9     # the 12-03 false rejection
    assert new['status'] == 'PASS' and new['taken_space_pixels'] == 0 and new['taken_rule'] == B.TAKEN_RULE
    assert new['taken_volumes'] == [dict(id='taken', source='MEASURED_BOX')]


def test_neighbour_sliding_out_of_its_envelope_into_the_slot_is_new():
    taken, ts, nb, ns, wall = _scene()
    head = _render([ts, ns, wall])
    slid = (ns[0] + [.03, 0, 0], ns[1] + [.03, 0, 0])                    # 30 mm: beyond its 15 mm pad
    rec = _free_space(head, _render([slid, wall]), taken, nb, B.TAKEN_RULE)
    assert rec['status'] == 'FAIL' and rec['taken_space_largest_px'] >= 9
    within = (ns[0] + [.01, 0, 0], ns[1] + [.01, 0, 0])                   # 10 mm: inside its own envelope (planned clearance)
    assert _free_space(head, _render([within, wall]), taken, nb, B.TAKEN_RULE)['taken_space_pixels'] == 0


def test_carton_dropped_into_the_slot_is_new():
    taken, ts, nb, ns, wall = _scene()
    head = _render([ts, ns, wall])
    recessed = (ts[0] + [0, 0, .02], ts[1] + [0, 0, .02])                 # 20 mm deeper than the taken face
    assert _free_space(head, _render([recessed, ns, wall]), taken, nb, B.TAKEN_RULE)['status'] == 'FAIL'
    forward = (ts[0] - [0, 0, .02], ts[1] - [0, 0, .02])                  # 20 mm in front: seen free in the head frame
    rec = _free_space(head, _render([forward, ns, wall]), taken, nb, B.TAKEN_RULE)
    assert rec['status'] == 'FAIL' and rec['seen_free_largest_px'] >= 9


def test_taken_volume_falls_back_to_the_envelope_and_vanishes_when_too_thin():
    T = np.eye(4).tolist()
    assert B.taken_volumes([dict(id='a', pose=T, size_m=[.1, .1, .1])]) == [
        dict(pose=T, size=pytest.approx([.08, .08, .08]), id='a', source='ENVELOPE_NO_MEASURED_BOX')]
    assert B.taken_volumes([dict(id='b', pose=T, size_m=[.1, .1, .1], measured_box=dict(pose=T, size_m=[.1, .1, .015]))]) == []
    with pytest.raises(ValueError, match='BATCH_TAKEN_RULE_UNKNOWN'):
        B.taken_points(np.zeros((1, 3)), [], [], rule='OTHER')


# -- 2.2 / 2.3: the batch loop with a scripted manager -----------------------------------

import threading
import time
from pathlib import Path

from unloading_sim.workbench.continuous import job as J
from test_continuous_job import FakeCycle, events
from test_software_gap_20261203 import GateManager, gate_config


def _box(i):
    T = np.eye(4); T[:3, 3] = [-.5, .15 * i, .05]
    c = T[:3, 3]; h = np.array([.075, .05, .05])
    corners = [list(c + np.array([sx, sy, sz]) * h) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    return dict(detection_index=i, id=f'carton-{i}', corners_m=corners, measured_box=dict(corners_m=corners, pose=T.tolist(),
                size_m=[.15, .1, .1]), pose=T.tolist(), size_m=[.15, .1, .1])


class BatchManager(GateManager):
    def __init__(self, frames, **k):
        super().__init__(frames, **k)
        self.scene = dict(observation_id='obs', world=[])
        self.discarded = []; self.promoted = []
        self.model = None; self.self_filter = None

    def batch_begin(self, limit):
        pass

    def batch_end(self):
        pass

    def promote_preplan(self, handle):
        plan = handle['preplan'].plan
        self.promoted.append(plan['target']['id'])
        self.plan = plan; self.task_id = handle['task_id']
        self.cycle = FakeCycle(); self.cycle.state = 'PLAN_READY'; self.cycle.transfer_gate = None
        return plan

    def discard_preplan(self, handle, reason):
        self.discarded.append((handle['task_id'], reason))


def _batch_frame(*indices):
    return ([_box(i) for i in indices], [], len(indices))


def _batch_job(tmp_path, manager, recheck_results, ages, monkeypatch):
    config = gate_config(tmp_path, clearing=0., max_cartons=2,
                         batch=dict(mode='SINGLE_VIEW_BATCH', basis='B1-B6', frame_validity_s=300.),
                         target_order=dict(mode='TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT', facing_base_xy=[-1, 0], facing_basis='D3'))
    job = J.ContinuousJob(manager, config)
    J.ContinuousJob.POLL_S = 0.002
    checked = []; starts = []
    def start_preplan(queue, head, taken, current_plan, current_task, q_start=None):
        k = len(starts); starts.append(dict(queue=list(queue), q_start=q_start))
        box = next(b for b in head['boxes'] if b['detection_index'] == queue[0])
        thread = threading.Thread(target=lambda: None); thread.start(); thread.join()
        handle = dict(task_id=f'pre-{k}', folder=tmp_path, plan_ready_s=job.clock() - ages[k],
                      preplan=NS(plan=dict(target=box, q_start=[0.] * 6, tag=k)), batch=1)
        return dict(cancel=threading.Event(), handle=handle, error=None, started=job.clock(), queue=list(queue),
                    q_start=[0.] * 6, thread=thread, finished=job.clock())
    def recheck(head, current, plan, taken, status, sweep=None):
        checked.append(plan['tag'])
        ok = recheck_results[len(checked) - 1]
        return dict(result='PASS' if ok else 'FAIL', failed=[] if ok else ['free_space'],
                    items=dict(start=dict(status='PASS', action='NONE'))), {}
    monkeypatch.setattr(job, '_start_preplan', start_preplan)
    monkeypatch.setattr(job, '_recheck', recheck)
    monkeypatch.setattr(job, '_capture_rest_frame', lambda *a, **k: NS(frame=NS(observation_id='rest', depth=np.zeros((2, 2))),
                                                                        q_start=[0.] * 6))
    return job, checked, starts


def test_expired_plan_is_replanned_and_rechecked_before_promotion(tmp_path, monkeypatch):
    m = BatchManager([_batch_frame(0, 1), _batch_frame(1)])
    job, checked, starts = _batch_job(tmp_path, m, [True, True], ages=[500., 0.], monkeypatch=monkeypatch)
    job.start(); job.thread.join(5)
    assert checked == [0, 1]                         # the expired preplan, then the re-made plan on the same frame
    assert m.discarded == [('pre-0', 'PLAN_EXPIRED_REPLANNED')] and m.promoted == ['carton-1']
    rechecks = [e for e in events(job) if e['kind'] == 'box_recheck']
    assert len(rechecks) == 2 and rechecks[1]['plan_source'] == 'PLAN_EXPIRED_REPLANNED' and rechecks[1]['preplan_task_id'] == 'pre-1'
    assert [e['plan_source'] for e in events(job) if e['kind'] == 'round_plan_ready'] == ['BATCH_HEAD', 'PLAN_EXPIRED_REPLANNED']


def test_failed_recheck_of_the_replanned_plan_ends_the_batch(tmp_path, monkeypatch):
    m = BatchManager([_batch_frame(0, 1), _batch_frame(1)])
    job, checked, starts = _batch_job(tmp_path, m, [True, False, True], ages=[500., 0.], monkeypatch=monkeypatch)
    job.start(); job.thread.join(5)
    assert checked[:2] == [0, 1] and 'carton-1' not in m.promoted[:1]
    assert ('pre-1', 'RECHECK_FAILED') in m.discarded
    ended = [e for e in events(job) if e['kind'] == 'batch_ended']
    assert ended[0]['reason'] == 'RECHECK_FAILED' and ended[0]['cartons'] == 1


class PreplanManager(BatchManager):
    def __init__(self):
        super().__init__([])
        self.preplanned = []
        self.cycle = FakeCycle(); self.cycle.state = 'TRANSFER_LOADED'

    def preplan(self, selected, **kw):
        self.preplanned.append((time.monotonic(), self.planner.next_drop_obstacle))
        return dict(task_id='pre', preplan=NS(plan=dict(target=_box(selected[0]))))


def _preplan_job(tmp_path):
    m = PreplanManager()
    job = J.ContinuousJob(m, gate_config(tmp_path, clearing=.15, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b', frame_validity_s=300.)))
    job.folder.mkdir(parents=True); job.batch_no = 1
    head = dict(observation=NS(world_camera=np.eye(4).tolist()), scene=dict(observation_id='o', world=[]),
                boxes=[_box(0), _box(1)], task_id='head')
    return m, job, head


def test_unknown_drop_envelope_preplan_waits_for_the_release_plus_clearing(tmp_path):
    m, job, head = _preplan_job(tmp_path)
    J.ContinuousJob.POLL_S = 0.002
    state = job._start_preplan([1], head, [_box(0)], dict(segments=[], q_start=[0.] * 6), 'current')
    time.sleep(.1)
    assert m.preplanned == [] and state['thread'].is_alive()      # no release yet: not planned
    released = time.monotonic()
    m.last_release = dict(monotonic_s=released, task_id='current', drop=None)
    state['thread'].join(5)
    assert len(m.preplanned) == 1 and m.preplanned[0][0] >= released + .15 and m.preplanned[0][1] is None
    assert state['handle'] is not None and state['waited_for_receiver']['clearing_time_s'] == .15
    started = [e for e in events(job) if e['kind'] == 'batch_preplan_started'][0]
    assert started['drop_envelope'] == 'UNKNOWN_PLANNING_WAITS_FOR_RELEASE_PLUS_CLEARING_TIME' and started['previous_drop'] is None


def test_unknown_drop_envelope_without_a_release_ends_the_batch(tmp_path):
    m, job, head = _preplan_job(tmp_path)
    J.ContinuousJob.POLL_S = 0.002
    state = job._start_preplan([1], head, [_box(0)], dict(segments=[], q_start=[0.] * 6), 'current')
    m.cycle.state = 'COMPLETE'                                    # ended, but no release record of this task
    state['thread'].join(5)
    assert m.preplanned == [] and state['handle'] is None and state['drop_unknown_error'] == 'NO_RELEASE_RECORD_FOR_current'
    assert 'DROP_ENVELOPE_UNKNOWN' in J.BATCH_END_REASONS


def test_known_drop_envelope_preplans_at_once_with_the_obstacle(tmp_path):
    m, job, head = _preplan_job(tmp_path)
    carton = dict(id='c0', size=[.1, .1, .1], pose=np.eye(4).tolist(), category='released_carton')
    plan = dict(segments=[dict(package=dict(evidence=dict(released_carton=dict(released_carton=carton))))], q_start=[0.] * 6)
    state = job._start_preplan([1], head, [_box(0)], plan, 'current')
    state['thread'].join(5)
    assert len(m.preplanned) == 1 and m.preplanned[0][1]['object']['id'] == 'previous-release-current'
    assert 'waited_for_receiver' not in state


# -- 2.5: approach replan permits and arm-facing rule; display resume; FreezeGate constants ----

from test_single_carton_planner import case  # noqa: F401,E402
from test_single_carton_start_release_cycle import POLICY, long_moves  # noqa: E402
from unloading_sim.workbench.single_carton import cycle_structure as cs  # noqa: E402


def _replan_setup(case):
    p, obs, box, folder, calls, opts = case
    p.site['cycle_structure'] = POLICY; p.cycle_policy = cs.settings(p.site)
    from unloading_sim.workbench.controlled.trajectory import Limits
    p.limits = Limits((-4.,)*6, (4.,)*6, (.1,)*6, (.2,)*6)
    long_moves(opts)
    return p, p.plan_cycle(obs, [box], folder), folder


def test_approach_replan_revokes_the_old_approach_permit(case):
    p, plan, folder = _replan_setup(case)
    out = p.plan_approach_from([0.002, 0., 0., 0., 0., 0.], plan, folder)
    for s in out['segments']:
        p.authority.verify(s['package'], out['binding'])
    with pytest.raises(ValueError, match='UNTRUSTED_STALE_OR_PREVIEW_TRAJECTORY'):
        p.authority.verify(plan['segments'][0]['package'], plan['binding'])


def test_approach_replan_applies_the_arm_facing_rule(case, monkeypatch):
    p, plan, folder = _replan_setup(case)
    from unloading_sim.workbench.single_carton import planner as P
    monkeypatch.setattr(P.posture, 'front_only', lambda policy: True)
    monkeypatch.setattr(P.posture, 'reach_over_violation', lambda policy, states, implementation='PYTHON': dict(state=0, angle_deg=120.))
    with pytest.raises(ValueError, match='REACH_OVER'):
        p.plan_approach_from([0.002, 0., 0., 0., 0., 0.], plan, folder)
    p.authority.verify(plan['segments'][0]['package'], plan['binding'])     # a failed replan keeps the old permit


def test_freeze_gate_constants_are_the_stationary_criteria():
    from unloading_sim.workbench.single_carton import perception as P
    assert (P.STATIONARY_WINDOW_S, P.STATIONARY_MAX_GAP_S, P.STATIONARY_RANGE_DEG, P.STATIONARY_SPEED_DEG_S) == (.4, .1, .02, .5)
    still = [dict(q=[0.] * 6, received_s=.05 * k) for k in range(10)]
    assert P.stationary_checks(still)['stationary']
    moving = [dict(q=[np.deg2rad(.021) * (k == 9)] + [0.] * 5, received_s=.05 * k) for k in range(10)]
    assert not P.stationary_checks(moving)['stationary']


def test_display_resume_after_stop_is_immediate_and_after_complete_waits(monkeypatch, tmp_path):
    from test_single_carton_standing_observation import standing_manager
    manager, obs, _ = standing_manager(monkeypatch, tmp_path)
    try:
        calls = []
        manager.backend.vision.pause = lambda reason: calls.append('pause')
        manager.backend.vision.resume = lambda: calls.append('resume')
        manager.config['live_inference_during_cycle'] = dict(mode='PAUSED', basis='4a')
        cycle = NS(task_id='t', plan={}, release_s=None, state='APPROACH', active=True)
        manager._cycle_transition(cycle, 'APPROACH')
        cycle.active = False; cycle.state = 'FAILED'; manager._cycle_transition(cycle, 'FAILED')
        assert calls == ['pause', 'resume']                        # a stop resumes at once
        calls.clear(); cycle.active = True; manager._cycle_transition(cycle, 'APPROACH')
        cycle.active = False; cycle.state = 'COMPLETE'; manager._cycle_transition(cycle, 'COMPLETE')
        assert calls == ['pause'] and manager.display_resume_pending
        cycle.active = True; manager._cycle_transition(cycle, 'APPROACH')       # the next cycle moves: stays paused
        assert calls == ['pause', 'pause'] and not manager.display_resume_pending
        cycle.active = False; manager.DISPLAY_RESUME_FALLBACK_S = .05
        manager._cycle_transition(cycle, 'COMPLETE'); time.sleep(.3)
        assert calls[-1] == 'resume' and not manager.display_resume_pending   # fallback without an installed observation
    finally:
        manager.closing.set()


# -- 2.4: record-only audits on their own process never hold the planning pool --------------

import json  # noqa: E402
from test_software_gap_20261203 import _mast_case  # noqa: E402


class _RecordPool:
    def __init__(self, main, gate):
        self.main, self.gate, self.tasks = main, gate, 0

    def wait_ready(self, timeout):
        return {}

    def begin_task(self, deadline=None, cancelled=None):
        assert self.gate.wait(10)
        self.tasks += 1
        return dict(reset_now=[])

    def end_task(self):
        pass

    def is_closed(self):
        return False


def test_dedicated_record_audits_do_not_block_the_next_plan(case, monkeypatch):
    p, obs, box, folder = _mast_case(case, 'AFTER_PLAN_READY_ASYNC')
    p.site['record_only_audits']['worker'] = dict(mode='DEDICATED_PROCESS', basis='round 2 section 2.4 (b)')
    from unloading_sim.moveit2_backend import ResidentMoveItClient
    sent = []
    inner = ResidentMoveItClient()
    class Recorder:
        name = 'record-main'
        def request(self, r, **k):
            sent.append(r); return inner.request(r, **k)
    gate = threading.Event()
    pool = _RecordPool(Recorder(), gate)
    monkeypatch.setattr(type(p), 'record_worker', lambda self: pool)
    first = p.plan_cycle(obs, [box], folder)
    held = p.record_thread
    assert held.is_alive() and first['record_only_audits']['status'] == 'PENDING_AFTER_PLAN_READY'
    second_folder = folder.parent / ('b' * 32); second_folder.mkdir()
    started = time.monotonic()
    second = p.plan_cycle(obs, [box], second_folder)       # the first audits are still held: no wait
    assert time.monotonic() - started < 5 and held.is_alive() and second['full_path_validated']
    gate.set()
    held.join(30); assert p.wait_record_audits(30)
    for f in (folder, second_folder):
        record = json.loads((f / 'record-only-audits.json').read_text())
        assert record['worker']['worker'] == 'DEDICATED_PROCESS' and 'error' not in record['worker']
        assert [r['stage'] for r in record['results']] == [s['stage'] for s in first['segments']]
    assert pool.tasks == 2 and any(r.get('op') == 'validate' and 'probe_path' in r for r in sent)
    assert all('mast_contact' not in s['package']['evidence'] for s in first['segments'])


@pytest.mark.parametrize('worker', [None, 'DEDICATED_PROCESS'])
def test_record_only_audits_start_after_the_plan_record_is_written(case, monkeypatch, worker):
    """Decision M: the deferred audits run after PLAN_READY - not while the plan record is written."""
    from unloading_sim.workbench import timing
    p, obs, box, folder = _mast_case(case, 'AFTER_PLAN_READY_ASYNC')
    if worker:
        p.site['record_only_audits']['worker'] = dict(mode=worker, basis='round 2 section 2.4 (b)')
        from unloading_sim.moveit2_backend import ResidentMoveItClient
        inner = ResidentMoveItClient()
        class Recorder:
            name = 'record-main'
            def request(self, r, **k):
                return inner.request(r, **k)
        always = threading.Event(); always.set()
        pool = _RecordPool(Recorder(), always)
        monkeypatch.setattr(type(p), 'record_worker', lambda self: pool)
    original_write = timing.write_json

    def slow_write(path, value, name, *a, **k):
        if name == 'complete-plan.json':
            time.sleep(.3)
        return original_write(path, value, name, *a, **k)
    monkeypatch.setattr(timing, 'write_json', slow_write)
    original_record = type(p).record_mast_contacts
    seen = []

    def record(self, segment, f):
        seen.append(any(f.glob('complete-plan*.json')))
        return original_record(self, segment, f)
    monkeypatch.setattr(type(p), 'record_mast_contacts', record)
    plan = p.plan_cycle(obs, [box], folder)
    assert plan['record_only_audits']['status'] == 'PENDING_AFTER_PLAN_READY'
    assert p.wait_record_audits(60) and seen and all(seen)


def test_record_audit_worker_setting_is_explicit():
    from unloading_sim.workbench.single_carton.planner import record_audit_worker, record_audits_after_plan_ready
    base = dict(mode='AFTER_PLAN_READY_ASYNC', basis='M')
    assert record_audit_worker(dict(record_only_audits=base)) == 'PLANNING_POOL'
    with pytest.raises(ValueError, match='WORKER_BASIS_REQUIRED'):
        record_audits_after_plan_ready(dict(record_only_audits=dict(base, worker=dict(mode='DEDICATED_PROCESS'))))
    with pytest.raises(ValueError, match='WORKER_INVALID'):
        record_audit_worker(dict(record_only_audits=dict(base, worker=dict(mode='GPU'))))


# -- 2.6: native libraries checked when the entry starts, recorded in every plan --------------

def test_native_library_startup_check_names_prefix_and_path(tmp_path, monkeypatch):
    from unloading_sim.workbench.single_carton import native_kernels as NK, native_prepare as NP
    monkeypatch.setenv('M710_MOVEIT_INSTALL_PREFIX', str(tmp_path / 'dev-missing'))
    NK.LIBRARY.clear(); NP.LIBRARY.clear()
    assert NK.needed_libraries({}) == [] and NK.startup_check({}) == []
    site = dict(topp_implementation='NATIVE_LIBRARY', reach_over_implementation='NATIVE_LIBRARY')
    assert NK.needed_libraries(site) == [('m710_kernels', ['topp_implementation', 'reach_over_implementation'])]
    with pytest.raises(RuntimeError, match='NATIVE_LIBRARY_STARTUP_CHECK_FAILED') as e:
        NK.startup_check(site)
    assert f'prefix={tmp_path / "dev-missing"}' in str(e.value) and str(tmp_path / 'dev-missing' / 'lib' / 'libm710_kernels.so') in str(e.value)
    with pytest.raises(RuntimeError, match='m710_prepare'):
        NK.startup_check(dict(prepare_implementation='NATIVE_LIBRARY'))


def test_planner_refuses_to_start_without_its_library_and_records_identities(case, monkeypatch, tmp_path):
    p, obs, box, folder, calls, opts = case
    from unloading_sim.workbench.single_carton import native_kernels as NK
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    monkeypatch.setenv('M710_MOVEIT_INSTALL_PREFIX', str(tmp_path / 'dev-missing')); NK.LIBRARY.clear()
    site = dict(p.site, payload_layout_implementation='NATIVE_LIBRARY')
    with pytest.raises(RuntimeError, match='NATIVE_LIBRARY_STARTUP_CHECK_FAILED'):
        type(p)(site, None, Authority('eco65_single_carton_segment_v1'), p.coordinate_model)
    from unloading_sim.workbench.single_carton.config import issues
    assert any('NATIVE_LIBRARY_STARTUP_CHECK_FAILED' in x for x in issues(dict(p.site, payload_layout_implementation='NATIVE_LIBRARY')))
    # A plan made with a switched-on library names it (path, SHA-256, interface version).
    p.native_library_identities = [dict(name='m710_kernels', path='/x/lib/libm710_kernels.so', sha256='ab', abi_version=3,
                                        switches=['topp_implementation'], prefix='/x')]
    plan = p.plan_cycle(obs, [box], folder)
    assert plan['native_libraries'][0]['sha256'] == 'ab' and plan['native_libraries'][0]['prefix'] == '/x'


# -- 2.7: the outward detach rise along the near-vertical carton edge (D5 5.7) ----------------

def _tilted_box(tilt_deg, about=(0., 1., 0.)):
    from unloading_sim.workbench.single_carton.geometry import corners
    a = np.asarray(about, float); a /= np.linalg.norm(a); th = np.deg2rad(tilt_deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T = np.eye(4); T[:3, :3] = np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K; T[:3, 3] = [-.6, .1, .3]
    size = [.15, .2, .12]
    return dict(pose=T.tolist(), size_m=size, corners_m=corners(T, size).tolist())


def _goals(box, rise):
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    actual = np.eye(4); actual[:3, 3] = [-.52, .1, .3]
    kw = {} if rise is None else dict(rise=rise)
    return dict(SinglePlanner.detach_goals(actual, box, dict(face=dict(normal=[1., 0., 0.])), .06, [.10], **kw)), actual


def test_untilted_carton_rise_is_bit_identical():
    box = _tilted_box(0.)
    old, _ = _goals(box, None); new, _ = _goals(box, 'ALONG_NEAR_VERTICAL_EDGE')
    assert old.keys() == new.keys()
    for k in old:
        assert old[k].tobytes() == new[k].tobytes()
    # beyond 10 deg the edge is not near vertical: the world-Z rule, also bit identical
    steep = _tilted_box(25.)
    a, _ = _goals(steep, None); b, _ = _goals(steep, 'ALONG_NEAR_VERTICAL_EDGE')
    assert all(a[k].tobytes() == b[k].tobytes() for k in a)


def test_tilted_carton_rises_along_its_edge_with_the_same_amount():
    from unloading_sim.workbench.single_carton.planner import near_vertical_lift_axis
    box = _tilted_box(4., about=(1., 0., 0.))          # leaning sideways (towards a lateral neighbour)
    old, actual = _goals(box, None); new, _ = _goals(box, 'ALONG_NEAR_VERTICAL_EDGE')
    edge = near_vertical_lift_axis(box)
    for k in ('OUTWARD', 'OUTWARD_100MM'):
        d_old = old[k][:3, 3] - new[k][:3, 3]
        rise_old = old[k][2, 3] - (actual[2, 3])
        added = new[k][:3, 3] - (old[k][:3, 3] - np.array([0., 0., rise_old]))   # the same outward base point
        assert np.linalg.norm(added) == pytest.approx(rise_old, abs=1e-12)    # same amount
        assert np.allclose(added / np.linalg.norm(added), edge)              # along the near-vertical edge
        assert abs(new[k][1, 3] - actual[1, 3]) > 1e-4 and abs(d_old[1]) > 1e-4   # follows the lean laterally
    # the other profiles are unchanged
    for k in old:
        if not k.startswith('OUTWARD'):
            assert old[k].tobytes() == new[k].tobytes()


def test_detach_rise_setting_and_record():
    from unloading_sim.workbench.single_carton.planner import detach_outward_rise, detach_rise_record
    assert detach_outward_rise({}) == 'WORLD_Z'
    with pytest.raises(ValueError, match='BASIS_REQUIRED'):
        detach_outward_rise(dict(detach_outward_rise=dict(mode='ALONG_NEAR_VERTICAL_EDGE')))
    with pytest.raises(ValueError, match='INVALID'):
        detach_outward_rise(dict(detach_outward_rise=dict(mode='DIAGONAL', basis='x')))
    site = dict(detach_outward_rise=dict(mode='ALONG_NEAR_VERTICAL_EDGE', basis='D5 5.7'))
    rec = detach_rise_record(site, _tilted_box(4., about=(1., 0., 0.)))
    assert rec['user_decision_date'] == '2026-12-05' and rec['mode'] == 'ALONG_NEAR_VERTICAL_EDGE' and rec['direction_world'][2] < 1.


# -- 2.8: facing -X, no need to face squarely (D3) -----------------------------------------------

def test_configured_facing_is_used_and_its_deviation_only_recorded():
    from unloading_sim.workbench.continuous.job import target_order
    from test_continuous_job import box
    # a stack whose detections lie 20 deg off base -X (rotated towards -Y)
    boxes = [box(i, (-.6 * np.cos(np.deg2rad(20)) - .02 * i, -.6 * np.sin(np.deg2rad(20)) + .16 * (i - 1), .05)) for i in range(3)]
    settings = dict(mode='TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT', layer_tolerance_m=.05, basis='B7',
                    facing_base_xy=[-1., 0.], facing_basis='D3 2026-12-05')
    order = target_order(boxes, [], settings, camera_position=None)
    line = order['layers'][0]['line']
    assert line['facing_source'] == 'CONFIGURED' and line['left_axis_base_xy'] == [-0.0, -1.0]
    assert line['facing_deviation_deg'] == pytest.approx(20., abs=3.)   # counterclockwise seen from +Z and line['facing_rule'].startswith('CONFIGURED_FACING_USED')
    # middle / left / right purely by the projection on base Y (left = -Y)
    lateral = {i: -float(np.mean(np.asarray(b['corners_m'])[:, 1])) for i, b in enumerate(boxes)}
    middle = min(lateral, key=lambda i: abs(lateral[i] - line['middle_m']))
    assert order['order'][0] == middle
    sides = order['layers'][0]['side']
    assert all((sides[i] == 'LEFT') == (lateral[i] - line['middle_m'] >= 0) for i in sides if i != middle)


# -- 2.9: a failed 5c evidence write is recorded, never swallowed ---------------------------------

def test_multi_target_evidence_write_failure_is_recorded(tmp_path, monkeypatch):
    from unloading_sim.workbench.single_carton import multi_target as M
    from test_software_gap_20261203 import _multi_planner
    planner, search_one, calls, pools, written = _multi_planner(tmp_path, monkeypatch, dict(a=dict(index=0), b=None, c=None, d=None))
    def broken(*a, **k):
        raise OSError('writer closed')
    planner.write_evidence = broken
    gen = M.iterate(planner, [(None, dict(id=t)) for t in 'abcd'], search_one, lambda b: b['id'],
                    dict(mode=M.MODE, k=3, workers_per_target=4, basis='u'), tmp_path, lambda _: None, lambda: False, [])
    next(gen); gen.close()
    rec = planner.multi_target_record
    assert rec['evidence_write_error'] == 'OSError: writer closed' and rec['evidence_written'] == 'DIRECT_AFTER_WRITER_FAILURE'
    on_disk = json.loads((tmp_path / M.EVIDENCE).read_text())
    assert on_disk['evidence_write_error'] == 'OSError: writer closed'


def test_final_job_record_has_the_ended_state(tmp_path):
    from test_continuous_job import FakeManager, frame, config, run
    m = FakeManager([frame(0), ([], [], 0)])
    job = J.ContinuousJob(m, config(tmp_path))
    run(job)
    record = json.loads((job.folder / 'job.json').read_text())
    assert record['state'] == 'ENDED' and record['end']['reason'] == 'NO_TARGET_DETECTED'


# -- 2.10 / D5 5.5: in-batch preplans under the plan validity as their deadline -------------------

def test_preplan_deadline_setting_and_call(tmp_path):
    base = gate_config(tmp_path, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b', frame_validity_s=300.))
    assert 'preplan_deadline' not in J.settings(base)['batch']
    with pytest.raises(ValueError, match='PREPLAN_DEADLINE_INVALID'):
        J.settings(gate_config(tmp_path, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b', preplan_deadline='SOON')))
    m, job, head = _preplan_job(tmp_path)
    job.settings = J.settings(gate_config(tmp_path, clearing=.15, plan_validity_s=60.,
                                          batch=dict(mode='SINGLE_VIEW_BATCH', basis='b', preplan_deadline='PLAN_VALIDITY')))
    seen = {}
    def preplan(selected, **kw):
        seen.update(kw); return dict(task_id='pre', preplan=NS(plan=dict(target=_box(selected[0]))))
    m.preplan = preplan
    carton = dict(id='c0', size=[.1, .1, .1], pose=np.eye(4).tolist(), category='released_carton')
    plan = dict(segments=[dict(package=dict(evidence=dict(released_carton=dict(released_carton=carton))))], q_start=[0.] * 6)
    started = time.monotonic()
    state = job._start_preplan([1], head, [_box(0)], plan, 'current'); state['thread'].join(5)
    assert 59. < seen['deadline'] - started <= 60.5 and state['deadline_s'] == 60.


# -- 3.1: plan digest - optimized implementation bit-identical; the task copy shares the issue-side memo ----

import random  # noqa: E402
from unloading_sim.workbench import plan_digest as PD  # noqa: E402


def _both(value):
    return PD._digest(value, {}), PD._digest_fast(value, {})


def _random_tree(rng, depth=0):
    r = rng.random()
    if depth > 3 or r < .3:
        return rng.choice([rng.uniform(-5, 5), rng.randint(-9, 9), True, False, None, 'x' * rng.randint(0, 3), np.float64(rng.random()),
                           -0.0, 1e-300])
    if r < .45:
        return [rng.uniform(-1, 1) for _ in range(rng.randint(0, 5))]
    if r < .55:
        k = rng.randint(1, 4)
        return [[rng.uniform(-1, 1) for _ in range(k)] for _ in range(rng.randint(0, 4))]
    if r < .65:
        keys = rng.sample(['q', 't', 'v', 'a', 'id'], 3)
        return [{k: rng.uniform(-1, 1) for k in keys} for _ in range(rng.choice([PD.TABLE_MIN - 1, PD.TABLE_MIN, 20]))]
    if r < .8:
        return tuple(_random_tree(rng, depth + 1) for _ in range(rng.randint(0, 3)))
    return {rng.choice(['b', 'a', 'é', 'z1']) + str(i): _random_tree(rng, depth + 1) for i in range(rng.randint(0, 4))}


def test_optimized_digest_is_bit_identical_on_random_trees():
    rng = random.Random(20261205)
    for _ in range(400):
        tree = _random_tree(rng)
        a, b = _both(tree)
        assert a == b


def test_optimized_digest_edge_cases():
    cases = [dict(b=1, a=2.0), dict(a=2.0, b=1), [1.0, 2.0], [1, 2.0], [True, 1.0], [np.float64(1.5), 2.0],
             [[np.float64(1.), 2.], [3., 4.]], [[1., 2.], [3.]], [[], []], {1: 'int key'}, ('t', 1), ['t', 1], [], {},
             [dict(q=[0.] * 6, t=float(i)) for i in range(PD.TABLE_MIN)], [dict(q=[0.] * 6, t=i) for i in range(PD.TABLE_MIN)],
             [dict(q=[0.] * 6, t=float(i)) for i in range(PD.TABLE_MIN - 1)], type('S', (str,), {})('sub'), -0.0, 0.0]
    for c in cases:
        a, b = _both(c)
        assert a == b, c
    assert _both(dict(b=1, a=2.0))[1] == _both(dict(a=2.0, b=1))[1]          # key order does not matter
    assert _both([1, 2.0])[1] != _both([1.0, 2.0])[1]                         # an int never equals a float
    assert _both(-0.0)[1] != _both(0.0)[1]
    for bad in (float('nan'), [1.0, float('inf')], [[1.0, float('-inf')], [0.0, 0.0]], dict(x=float('nan')),
                [dict(q=[0.] * 6, t=float('nan') if i == 3 else 0.) for i in range(PD.TABLE_MIN)]):
        with pytest.raises(ValueError, match='Out of range float'):
            PD._digest(bad, {})
        with pytest.raises(ValueError, match='Out of range float'):
            PD._digest_fast(bad, {})
    with pytest.raises(TypeError):
        PD._digest_fast(dict(x=object()), {})


def test_digest_selection_and_verification(monkeypatch):
    plan = dict(points=[dict(q=[float(i)] * 6, t=float(i)) for i in range(20)], name='p')
    reference = PD.tree_digest_reference(plan)
    try:
        PD.select('OPTIMIZED'); assert PD.tree_digest(plan) == reference
        monkeypatch.setattr(PD, '_VERIFY', True); before = PD.VERIFIED[0]
        assert PD.tree_digest(plan) == reference and PD.VERIFIED[0] == before + 1
        monkeypatch.setattr(PD, '_digest_fast', lambda value, memo: b'\0' * 32)
        with pytest.raises(ValueError, match='PLAN_DIGEST_IMPLEMENTATION_MISMATCH'):
            PD.tree_digest(plan)
    finally:
        PD.select('REFERENCE')
    with pytest.raises(ValueError, match='INVALID'):
        PD.select('GPU')


def test_task_authority_shares_the_issue_side_memo():
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.single_carton.lifecycle import StagedAuthority
    a = Authority('eco65_single_carton_segment_v1'); a.use_tree_digest(); a.use_signing_memo()
    staged = StagedAuthority(a, lambda stage: None)
    assert staged.signing_memo is a.signing_memo
    package = dict(points=[dict(q=[0.1] * 6, t=float(i)) for i in range(20)])
    plan = dict(segments=[dict(stage='approach', package=package)])
    PD.tree_digest(package, staged.signing_memo)                     # register side
    assert id(package) in a.signing_memo                             # the owner's Cycle.ready sees it
    assert PD.tree_digest(plan, a.signing_memo) == PD.tree_digest(plan)


# -- 3.3: release region screen LINE_FIRST - same accepted point, fewer endpoint requests -----------

def test_line_first_screen_keeps_the_accepted_point_and_saves_endpoint_requests(tmp_path):
    from test_observation_release_separate_20261202 import FakeRegionPlanner, transfer
    from unloading_sim.workbench.single_carton import release_pose as rp
    from test_observation_release_separate_20261202 import RELEASE
    points = rp.region_points(RELEASE)
    results = {}
    for order in ('ENDPOINT_FIRST', 'LINE_FIRST'):
        fake = FakeRegionPlanner(blocked=set(points[:4]))
        fake.site = {} if order == 'ENDPOINT_FIRST' else dict(release_region_screen_order=dict(mode='LINE_FIRST', basis='3.3'))
        calls = []
        endpoint_bad = {points[4]}
        def native_call(request, folder, name, timeout, cancelled=None, client=None, fake=fake, calls=calls):
            calls.append(name)
            bad = name.startswith('release-region-loaded') and fake.point_of(request['q_start']) in endpoint_bad
            return dict(native_valid=not bad, legacy_intersection_valid=not bad, failure=dict(reason='X') if bad else None)
        fake.native_call = native_call
        seg, r = transfer(fake, tmp_path / order)
        results[order] = (r['release_region']['chosen']['point'], fake.planned, sum(c.startswith('release-region-loaded') for c in calls),
                          [t['reason'].split(':')[0] for t in r['region_tried']])
    assert results['ENDPOINT_FIRST'][0] == results['LINE_FIRST'][0] == list(points[5])
    assert results['ENDPOINT_FIRST'][1] == results['LINE_FIRST'][1]
    assert results['ENDPOINT_FIRST'][2] == 6 and results['LINE_FIRST'][2] == 2       # only the line-passing points pay for it
    assert results['LINE_FIRST'][3] == ['TRANSFER_LINE'] * 4 + ['LOADED_ENDPOINT']


def test_release_region_screen_order_setting():
    from unloading_sim.workbench.single_carton.planner import release_region_screen_order
    assert release_region_screen_order({}) == 'ENDPOINT_FIRST'
    with pytest.raises(ValueError, match='BASIS_REQUIRED'):
        release_region_screen_order(dict(release_region_screen_order=dict(mode='LINE_FIRST')))


# -- 3.4: deterministic_search (test only) -------------------------------------------------------

def test_deterministic_search_setting_and_field_refusal():
    from unloading_sim.workbench.single_carton.planner import deterministic_search
    from unloading_sim.workbench.single_carton.config import issues
    assert deterministic_search({}) is False
    with pytest.raises(ValueError, match='BASIS_REQUIRED'):
        deterministic_search(dict(deterministic_search=dict(mode='TEST_ONLY_ATTEMPT_COUNTS')))
    field = dict(deterministic_search=dict(mode='TEST_ONLY_ATTEMPT_COUNTS', basis='3.4'), field_variant_basis='Round 2 field variant')
    assert 'deterministic_search: TEST_ONLY_NOT_FOR_A_FIELD_VARIANT' in issues(field)
    # Round 3 section 7: the word OFFLINE in a field variant's basis no longer lets it through;
    # an offline configuration is marked explicitly.
    marked = dict(field, field_variant_basis='OFFLINE equivalence run of a field variant')
    assert 'deterministic_search: TEST_ONLY_NOT_FOR_A_FIELD_VARIANT' in issues(marked)
    unmarked = dict(deterministic_search=field['deterministic_search'])
    assert 'deterministic_search: TEST_ONLY_NEEDS_OFFLINE_CONFIGURATION_MARK' in issues(unmarked)
    offline = dict(unmarked, offline_configuration=dict(basis='round 2 3.4 equivalence run'))
    assert not [e for e in issues(offline) if e.startswith('deterministic_search') or e.startswith('offline_configuration')]
    assert any(e.startswith('offline_configuration') for e in issues(dict(offline, offline_configuration=dict(basis=' '))))


def test_deterministic_search_ignores_the_wall_clock_deadline(case):
    p, obs, box, folder, calls, opts = case
    from unloading_sim.workbench.single_carton.planner import PlanningBudgetExhausted
    expired = time.monotonic() - 1.
    with pytest.raises(PlanningBudgetExhausted):
        p.plan_cycle(obs, [box], folder, deadline=expired)
    p.site['deterministic_search'] = dict(mode='TEST_ONLY_ATTEMPT_COUNTS', basis='round 2 3.4 test')
    other = folder.parent / ('d' * 32); other.mkdir()
    plan = p.plan_cycle(obs, [box], other, deadline=expired)
    assert plan['full_path_validated']


# -- 3.2: box recovery in parallel children - the serial boxes, in detection order ---------------

class _SyncPool:
    """In-process stand-in for BoxRecoveryPool: runs each submission at once (same function, same inputs)."""
    def __init__(self, points):
        self.points, self.calls = points, []

    def submit(self, frame, world_camera, item, masks, index, geometry, policy, options=None):
        from concurrent.futures import Future
        from unloading_sim.workbench.single_carton import perception as P
        self.calls.append(index)
        out = Future(); out.set_result(P._recover_one(frame, self.points, world_camera, item, masks, index, geometry, policy, options))
        return out


def test_parallel_box_recovery_returns_the_serial_boxes_in_order(monkeypatch):
    from test_single_carton_measured_policy import MEASURED
    from test_single_carton_variable_geometry import measured_box
    from unloading_sim.workbench.single_carton import perception as P
    a, ma, _, _ = measured_box((.24, .18, .12)); b, mb, _, _ = measured_box((.32, .21, .16))
    points = np.concatenate([a, b], axis=1)
    masks = [np.concatenate([ma, np.zeros_like(mb)], axis=1), np.concatenate([np.zeros_like(ma), mb], axis=1),
             np.concatenate([ma, np.zeros_like(mb)], axis=1)]                     # the third duplicates the first
    monkeypatch.setattr(P, 'metric_points', lambda _: points)
    monkeypatch.setattr('unloading_sim.workbench.single_carton.visibility_geometry.bound_visible_carton',
                        lambda *a: (None, dict(reason='POINT_FIXTURE')))
    frame = NS(rgb=np.zeros(points.shape, dtype=np.uint8), observation_id='fixture')
    geometry = dict(MEASURED)
    serial = P.recover_boxes(frame, np.eye(4), [{} for _ in masks], masks, geometry)
    pool = _SyncPool(points)
    parallel = P.recover_boxes(frame, np.eye(4), [{} for _ in masks], masks, geometry, pool=pool)
    assert pool.calls == [0, 1] and len(serial[0]) == 2
    assert json.dumps(serial, default=str, sort_keys=True) == json.dumps(parallel, default=str, sort_keys=True)


def test_box_recovery_processes_setting():
    from unloading_sim.workbench.single_carton.box_recovery_pool import settings
    assert settings({}) == 0 and settings(dict(box_recovery_processes=4)) == 4
    with pytest.raises(ValueError, match='BOX_RECOVERY_PROCESSES_INVALID'):
        settings(dict(box_recovery_processes=40))


# -- 2.4: the next preplan waits for the previous preplan's pool hand-back ----------------------

class _SlowPool:
    """A resident pool stand-in whose background reset takes a while (as end_task)."""
    def __init__(self, delay):
        self.lock = threading.Lock(); self.closed = False; self.thread = None
        self.background = threading.Thread(target=time.sleep, args=(delay,)); self.background.start()

    def close(self):
        self.closed = True


def _two_preplans(case, wait):
    p, obs, box, folder, calls, opts = case
    if wait:
        p.site['preplan_pool_handback'] = dict(mode='WAIT_FOR_RETURN', timeout_s=10)
    pool = _SlowPool(.6); p.resident = pool
    first = p.plan_cycle_isolated(obs, [box], folder); first.promote()
    second_folder = folder.parent / ('e' * 32); second_folder.mkdir()
    second = p.plan_cycle_isolated(obs, [box], second_folder)
    return pool, first, second


def test_next_preplan_waits_for_the_pool_hand_back(case):
    pool, first, second = _two_preplans(case, wait=True)
    assert first.status['resident_pool_at_start'] is True and second.status['resident_pool_at_start'] is True


def test_without_the_wait_the_next_preplan_starts_without_the_pool(case):
    pool, first, second = _two_preplans(case, wait=False)
    assert first.status['resident_pool_at_start'] is True and second.status['resident_pool_at_start'] is False


def test_third_preplan_waits_for_the_second_hand_back(case, monkeypatch):
    """Each preplan's cleanup is slow (as end_task); the promote of the second must not hand the owner
    the first's (already set) hand-back event, or the third starts without the pool (0f run 28e56ca)."""
    p, obs, box, folder, calls, opts = case
    p.site['preplan_pool_handback'] = dict(mode='WAIT_FOR_RETURN', timeout_s=10)
    original = type(p)._plan_cycle                      # the fixture's own subclass: patched on the class

    def slow_cleanup(self, *args, **kwargs):
        result = original(self, *args, **kwargs)
        sleeper = threading.Thread(target=time.sleep, args=(.5,)); sleeper.start(); self.cleanup_threads.append(sleeper)
        return result
    monkeypatch.setattr(type(p), '_plan_cycle', slow_cleanup)
    p.resident = _SlowPool(.01)
    plans = []
    for k in range(3):
        sub = folder
        if k:
            sub = folder.parent / (('%x' % (10 + k)) * 32); sub.mkdir()
        pre = p.plan_cycle_isolated(obs, [box], sub); plans.append(pre)
        if k < 2:
            pre.promote()
    assert [pre.status['resident_pool_at_start'] for pre in plans] == [True, True, True]


def test_pool_handback_setting():
    from unloading_sim.workbench.single_carton.lifecycle import pool_handback_wait
    assert pool_handback_wait({}) == 0. and pool_handback_wait(dict(preplan_pool_handback=dict(mode='WAIT_FOR_RETURN'))) == 30.
    with pytest.raises(ValueError, match='TIMEOUT_INVALID'):
        pool_handback_wait(dict(preplan_pool_handback=dict(mode='WAIT_FOR_RETURN', timeout_s=600)))


# -- 3.5: release region warm start (report only) -----------------------------------------------

def test_warm_start_screens_the_previous_point_first(tmp_path):
    from test_observation_release_separate_20261202 import FakeRegionPlanner, transfer, RELEASE
    from unloading_sim.workbench.single_carton import release_pose as rp
    from unloading_sim.workbench.single_carton.planner import release_region_warm_start
    points = rp.region_points(RELEASE)
    fake = FakeRegionPlanner(); fake.site = dict(release_region_warm_start=dict(mode='PREVIOUS_POINT_FIRST'))
    fake.region_warm_start_point = list(points[7])
    seg, r = transfer(fake, tmp_path)
    assert r['release_region']['chosen']['point'] == list(points[7]) and fake.planned == [tuple(points[7])]
    off = FakeRegionPlanner(); off.region_warm_start_point = list(points[7])
    seg, r = transfer(off, tmp_path / 'off')
    assert r['release_region']['chosen']['point'] == list(points[0])                 # the switch is off: unchanged
    assert release_region_warm_start({}) is False


# -- D8 slice: task TCP kinematics in C++ (tcp_fk_implementation) --------------------------------

def _kernels4(monkeypatch):
    """A kernels library with interface version >= 4 (install/moveit-dev15 or ECO65_TEST_KERNELS_PREFIX)."""
    import os
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    prefix = Path(os.environ.get('ECO65_TEST_KERNELS_PREFIX') or root / 'install' / 'moveit-dev15')
    if not (prefix / 'lib' / 'libm710_kernels.so').is_file():
        pytest.skip('libm710_kernels.so (interface 4) not built')
    monkeypatch.setenv('M710_MOVEIT_INSTALL_PREFIX', str(prefix))
    from unloading_sim.workbench.single_carton import native_kernels as NK
    if NK.load()[1]['abi_version'] < 4:
        pytest.skip('kernels library older than interface 4')
    return NK


def _field_model():
    from pathlib import Path
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.ui import URDF, URDF_SHA
    from unloading_sim.workbench.single_carton.config import load
    root = Path(__file__).resolve().parents[1]
    path = Path(load(root / 'configs/workbench/single_carton.example.json', code_defaults=False)['execution']['installation'])
    if not path.is_file():
        pytest.skip('installation file not present')
    installation = Installation.load(path)
    return CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)


def test_tcp_fk_native_is_bitwise_identical(monkeypatch):
    NK = _kernels4(monkeypatch)
    from unloading_sim.workbench.single_carton.holding_capacity import tcp_batch
    model = _field_model()
    limits = np.asarray(model.robot.joint_limits)
    Q = np.random.default_rng(3).uniform(limits[:, 0], limits[:, 1], size=(5000, 6))
    native = NK.tcp_poses(model, Q)
    assert np.array_equal(native.view(np.uint64), tcp_batch(model, Q).view(np.uint64))
    assert np.array_equal(native[:200].view(np.uint64), np.asarray([model.tcp(q) for q in Q[:200]]).view(np.uint64))
    with pytest.raises(ValueError, match='exceed official URDF limits'):
        NK.tcp_poses(model, [limits[:, 1] + .1])


def test_lin_retime_with_native_fk_is_bitwise_identical(monkeypatch):
    NK = _kernels4(monkeypatch)
    from unloading_sim.workbench.single_carton.lin_retiming import retime
    model = _field_model()
    q0 = np.array([.9, .5, -1.9, -.1, 1.5, -1.6]); q1 = q0 + np.array([.05, .1, -.1, .02, .05, .03])
    for count in (2, 7, 66, 258):
        waypoints = np.linspace(q0, q1, count)
        args = (waypoints, model.tcp, np.full(6, .1), np.full(6, .2), dict(velocity_m_s=.2, acceleration_m_s2=.4, rotation_rad_s=.5))
        reference = retime(*args)
        native = retime(*args, tcp_many=lambda Q: NK.tcp_poses(model, Q))
        assert json.dumps(reference) == json.dumps(native)


def test_tcp_fk_self_test_fails_closed(monkeypatch):
    NK = _kernels4(monkeypatch)
    model = _field_model()
    original = NK._tcp_native

    step = [None]

    def perturbed(chain, Q):
        out = original(chain, Q); k = len(out) // 2
        out[k, 0, 3] = np.nextafter(out[k, 0, 3], 1.) if step[0] is None else out[k, 0, 3] + step[0]
        return out
    monkeypatch.setattr(NK, '_tcp_native', perturbed)
    # Round 3 D9: a last-bit difference is recorded, the start is not refused ...
    monkeypatch.setattr(NK, 'SELF_TESTS', {}); monkeypatch.setattr(NK, 'SELF_TEST_RESULTS', {})
    NK.tcp_poses(model, [[.9, .5, -1.9, -.1, 1.5, -1.6]])
    assert NK.SELF_TEST_RESULTS['tcp_fk:tcp_batch']['status'] == 'WITHIN_TOLERANCE'
    assert NK.self_test_summary('tcp_fk:').startswith('WITHIN_TOLERANCE_MAX_')
    # ... a difference beyond 1e-12 refuses it.
    step[0] = 1e-11
    monkeypatch.setattr(NK, 'SELF_TESTS', {})
    with pytest.raises(RuntimeError, match='NATIVE_KERNEL_SELF_TEST_FAILED'):
        NK.tcp_poses(model, [[.9, .5, -1.9, -.1, 1.5, -1.6]])


def test_tcp_fk_switch_needs_interface_4(monkeypatch):
    from unloading_sim.workbench.single_carton import native_kernels as NK
    monkeypatch.setattr(NK, 'load', lambda: (None, dict(name='m710_kernels', abi_version=3, path='/x/libm710_kernels.so', sha256='0')))
    assert NK.validate(dict(tcp_fk_implementation='NATIVE_LIBRARY')) == []
    with pytest.raises(RuntimeError, match='ABI_MISMATCH.*tcp_fk_implementation'):
        NK.startup_check(dict(tcp_fk_implementation='NATIVE_LIBRARY'))
    assert NK.startup_check(dict(topp_implementation='NATIVE_LIBRARY'))[0]['abi_version'] == 3


# -- D8 slices 1-2: release region point checks and the 5f precheck as one concurrent group -------

def _group_fake(blocked, endpoint_bad, back_bad, grouped, precheck_bad=None):
    from test_observation_release_separate_20261202 import FakeRegionPlanner, NO_WITHDRAW
    from unloading_sim.workbench.single_carton import cycle_structure as cs
    from unloading_sim.workbench.single_carton.planner import SinglePlanner

    class GroupFake(FakeRegionPlanner):
        joint_line_result = staticmethod(SinglePlanner.joint_line_result)

        def joint_line_request(self, context, a, b):
            return dict(context, op='validate', probe_path=[list(map(float, a)), list(map(float, b))]), 'SAMPLED'

        def answer(self, request, name):
            if 'probe_path' in request and name.startswith('detach'):
                bad = precheck_bad is not None
                return dict(native_valid=True, legacy_intersection_valid=True, path_failure=precheck_bad if bad else None)
            if 'probe_path' in request:
                point = self.point_of(request['probe_path'][1] if request['stage'] == 'transfer' else request['probe_path'][0])
                bad = point in (blocked if request['stage'] == 'transfer' else back_bad)
                return dict(native_valid=True, legacy_intersection_valid=True,
                            path_failure=dict(pair=['carton', 'site_layout_layout_part_072'], edge=0) if bad else None)
            bad = self.point_of(request['q_start']) in endpoint_bad
            return dict(native_valid=not bad, legacy_intersection_valid=True, failure=dict(reason='X') if bad else None)

        def joint_line_check(self, context, a, b, folder, name, cancelled=None, client=None):
            check, audit = self.joint_line_request(context, a, b)
            self.calls.append(name)
            return self.joint_line_result(self.answer(check, name), audit, 0.)

        def native_call(self, request, folder, name, timeout, cancelled=None, client=None, record_view=None):
            self.calls.append(name)
            return self.answer(request, name)

        def native_group_call(self, items, folder, group_name, timeout, cancelled=None, client=None):
            self.groups.append([name for _, name, _ in items])
            return [self.answer(request, name) for request, name, _ in items]

        def group_reply(self, result, name):
            return result

    fake = GroupFake(blocked=blocked)
    fake.cycle_policy = cs.settings(dict(cycle_structure=NO_WITHDRAW))
    fake.calls, fake.groups = [], []
    fake.site = dict(release_region_screen_order=dict(mode='LINE_FIRST', basis='3.3'))
    if grouped:
        fake.site['concurrent_native_checks'] = dict(mode='REGION_POINT_AND_DETACH_END', basis='D8 test')
    return fake


def test_grouped_region_screen_takes_the_same_decisions(tmp_path):
    from test_observation_release_separate_20261202 import transfer, RELEASE
    from unloading_sim.workbench.single_carton import release_pose as rp
    points = rp.region_points(RELEASE)
    for blocked, endpoint_bad, back_bad in ((set(points[:4]), {points[4]}, {points[5]}), (set(), set(), set()),
                                            (set(points[1:3]), {points[0]}, set(points[3:6]))):
        out = {}
        for grouped in (False, True):
            fake = _group_fake(blocked, endpoint_bad, back_bad, grouped)
            seg, r = transfer(fake, tmp_path / f'{grouped}-{len(blocked)}-{len(back_bad)}')
            rows = [{k: v for k, v in row.items() if k != 'speculative_checks'} for row in r['release_region'].get('screened', [])]
            out[grouped] = (r['release_region']['chosen']['point'], fake.planned, [t['reason'] for t in r['region_tried']], rows)
            if grouped:
                assert fake.groups and all(g[0].startswith('release-region-loaded') for g in fake.groups)
                assert not any(c.startswith('release-region-transfer-line') for c in fake.calls)
        assert out[False] == out[True]


def test_concurrent_native_checks_setting():
    from unloading_sim.workbench.single_carton.planner import concurrent_native_checks
    from unloading_sim.workbench.single_carton.config import issues
    assert concurrent_native_checks({}) == 'OFF'
    with pytest.raises(ValueError, match='BASIS_REQUIRED'):
        concurrent_native_checks(dict(concurrent_native_checks=dict(mode='REGION_POINT_AND_DETACH_END')))
    with pytest.raises(ValueError, match='INVALID'):
        concurrent_native_checks(dict(concurrent_native_checks=dict(mode='ALL')))


def test_grouped_detach_end_precheck_is_decided_first(tmp_path):
    from test_observation_release_separate_20261202 import RELEASE
    from unloading_sim.workbench.single_carton import release_pose as rp
    from unloading_sim.workbench.single_carton.planner import SinglePlanner, DetachAuditRejected, SegmentRejected
    points = rp.region_points(RELEASE)
    extraction = dict(record='detach', prepared=dict(collision_path=[[0.] * 6, [0.] * 6]))
    pre = np.eye(4); pre[0, 3] = .06
    candidate = dict(tcp_pose=np.eye(4).tolist(), precontact_pose=pre.tolist(),
                     face=dict(normal=[1., 0, 0], center_m=[0., 0, 0], u=[0., 1, 0], v=[0., 0, 1]))
    box = dict(id='b', pose=np.eye(4).tolist(), size_m=[.1, .1, .1], corners_m=[[0., 0, 0]] * 8)
    floor = np.eye(4); floor[2, 3] = -1.
    world = [dict(id='b', pose=np.eye(4).tolist(), size=[.1, .1, .1], category='carton'),
             dict(id='floor', pose=floor.tolist(), size=[4., 4., .02], category='workspace_boundary')]
    for bad in (None, dict(pair=['carton', 'support'], edge=0, reason='SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION')):
        out = {}
        for grouped in (False, True):
            fake = _group_fake(set(points[:2]), set(), set(), grouped, precheck_bad=bad)
            fake.site['detach_end_precheck'] = dict(mode='BEFORE_RELEASE_REGION', basis='5f test')
            fake.detach_end_request = lambda extraction, folder: ('SAMPLED', 'detach-end-precheck-sent',
                                                                  dict(op='validate', stage='detach', probe_path=[[0.] * 6, [0.] * 6]), {})

            def result(reply, extraction, audit, folder, fake=fake):
                fake.calls.append('precheck-decided')
                failure = reply.get('path_failure')
                return None if failure is None else SegmentRejected('detach', 'detach:SENT_PATH_REJECTED:' + str(failure), {})
            fake.detach_end_result = result
            fake.detach_end_check = lambda extraction, folder, cancelled, client, fake=fake: fake.detach_end_result(
                fake.native_call(fake.detach_end_request(extraction, folder)[2], folder, 'detach-end-precheck-sent', 120),
                extraction, 'SAMPLED', folder)
            r = dict(attachment=np.eye(4), actual=np.eye(4), rejected=[], region_tried=[])
            try:
                SinglePlanner.region_transfer(fake, [0.] * 6, [0.] * 6, r, 'OUTWARD', world, box, candidate, tmp_path / f'{grouped}{bad is None}',
                                              lambda text: None, None, fake.plan, 1., None, [], extraction=extraction)
                out[grouped] = ('CHOSEN', r['release_region']['chosen']['point'], fake.planned)
            except DetachAuditRejected as error:
                out[grouped] = ('DETACH', str(error), fake.planned)
            if grouped:
                assert 'detach-end-precheck-sent' in fake.groups[0] and 'detach-end-precheck-sent' not in fake.calls
        assert out[False] == out[True]
        assert out[True][0] == ('CHOSEN' if bad is None else 'DETACH') and (bad is None or out[True][2] == [])


# --- section 4 step 1, slice SEGMENT (user decision 2026-12-06 "直接做整条车道") -------------------------

def _kernels5(monkeypatch):
    """A kernels library with interface version >= 5 (install/moveit-dev16 or ECO65_TEST_KERNELS_PREFIX)."""
    import os
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    prefix = Path(os.environ.get('ECO65_TEST_KERNELS_PREFIX') or root / 'install' / 'moveit-dev16')
    if not (prefix / 'lib' / 'libm710_kernels.so').is_file():
        pytest.skip('libm710_kernels.so (interface 5) not built')
    monkeypatch.setenv('M710_MOVEIT_INSTALL_PREFIX', str(prefix))
    from unloading_sim.workbench.single_carton import native_kernels as NK
    NK.LIBRARY.clear()
    if NK.load()[1]['abi_version'] < 5:
        pytest.skip('kernels library older than interface 5')
    return NK


def _retime_both(NK, model, w, grid=None):
    from unloading_sim.workbench.single_carton.lin_retiming import retime, RetimingUnavailable
    vmax = np.full(6, .1); amax = np.full(6, .2); cart = dict(velocity_m_s=.1, acceleration_m_s2=.2, rotation_rad_s=.3)
    try:
        ref = ('OK',) + tuple(retime(w, model.tcp, vmax, amax, cart, fraction=.95, grid_points=grid, implementation='NATIVE_LIBRARY'))
    except RetimingUnavailable as e:
        ref = (str(e), None, None)
    return ref, NK.lin_retime(model, w, vmax, amax, cart, .95, grid)


def test_lin_retime_native_is_bitwise_identical(monkeypatch):
    NK = _kernels5(monkeypatch)
    model = _field_model()
    limits = np.asarray(model.robot.joint_limits)
    rng = np.random.default_rng(11)
    compared = 0
    for k in range(40):
        n = int(rng.integers(4, 300))
        w = rng.uniform(limits[:, 0] * .4, limits[:, 1] * .4) + rng.normal(scale=2e-3, size=(n, 6)).cumsum(axis=0)
        if k % 7 == 0:
            w[n // 2:n // 2 + 2] = w[n // 2]
        ref, got = _retime_both(NK, model, w, None if k % 2 else 450)
        if got[0] == 'RETIME_DELEGATED_TO_PYTHON':
            continue
        assert ref[0] == got[0]
        if ref[0] != 'OK':
            continue
        compared += 1
        assert len(ref[1]) == len(got[1])
        for key in ('t', 'q', 'v', 'a'):
            a = np.asarray([p[key] for p in ref[1]], float); b = np.asarray([p[key] for p in got[1]], float)
            assert np.array_equal(a.view(np.uint64), b.view(np.uint64)), key
        assert json.dumps(ref[2], sort_keys=True) == json.dumps(got[2], sort_keys=True)
    assert compared >= 30


def test_lin_retime_native_delegates_three_point_spline(monkeypatch):
    NK = _kernels5(monkeypatch)
    model = _field_model()
    q0 = np.array([0., -.4, -1.9, 0., 1.6, 0.])
    w = np.array([q0, q0 + .01, q0 + .02])
    ref, got = _retime_both(NK, model, w)
    assert got[0] == 'RETIME_DELEGATED_TO_PYTHON'
    assert ref[0] in ('OK', 'LIN_RETIME_PATH_TOO_SHORT')


def test_candidate_loop_setting():
    from unloading_sim.workbench.single_carton.planner import candidate_loop_parts
    assert candidate_loop_parts({}) == frozenset()
    assert candidate_loop_parts({'candidate_loop_implementation': 'PYTHON'}) == frozenset()
    assert candidate_loop_parts({'candidate_loop_implementation': {'mode': 'PYTHON'}}) == frozenset()
    on = {'mode': 'NATIVE_IN_PROCESS', 'parts': ['SEGMENT'], 'basis': 'test'}
    assert candidate_loop_parts({'candidate_loop_implementation': on}) == frozenset({'SEGMENT'})
    for bad in ('NATIVE', {'mode': 'X'}, {'mode': 'NATIVE_IN_PROCESS', 'parts': ['SEGMENT']},
                {'mode': 'NATIVE_IN_PROCESS', 'parts': ['NOPE'], 'basis': 'b'}, {'mode': 'NATIVE_IN_PROCESS', 'parts': [], 'basis': 'b'}):
        with pytest.raises(ValueError):
            candidate_loop_parts({'candidate_loop_implementation': bad})


def test_native_segment_scope():
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    site = dict(candidate_loop_implementation={'mode': 'NATIVE_IN_PROCESS', 'parts': ['SEGMENT'], 'basis': 'test'},
                native_lin_ladder=True, prepare_implementation='NATIVE_LIBRARY', analytic_send_slowdown=True)
    p = SimpleNamespace(site=site, fast_tier=False)
    scope = lambda **k: SinglePlanner.native_segment_scope(p, k.get('context', {}), k.get('stage', 'contact'), k.get('linear', True),
                                                          k.get('via'), k.get('ompl_only', False), k.get('client'))
    assert scope() is None
    assert scope(stage='return_empty', linear=False) is None
    assert scope(via=[0.] * 6) == 'APPROACH_VIA'
    assert scope(ompl_only=True, linear=False) == 'OMPL_ONLY'
    assert scope(stage='transfer', context={'attachment': {'pose': np.eye(4).tolist(), 'size': [.1] * 3}}) == 'LOADED_LAYOUT_VERDICT'
    assert scope(client=SimpleNamespace(prepare_segment=lambda *a: None)) == 'REPLAY_CLIENT'
    p.fast_tier = True
    assert scope() == 'FAST_TIER'
    p.fast_tier = False
    p.site = dict(site, native_lin_ladder=False)
    assert scope() == 'LIN_WITHOUT_LADDER' and scope(linear=False) is None
    p.site = dict(site, analytic_send_slowdown=False)
    assert scope() == 'PREPARE_NOT_NATIVE_SEARCH'
    p.site = {}
    assert scope() == 'SWITCH_OFF'


# --- slice DETACH_TRANSFER -------------------------------------------------------------------------

def _kernels6(monkeypatch):
    """A kernels library with interface version >= 6 (install/moveit-dev17 or ECO65_TEST_KERNELS_PREFIX)."""
    import os
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    prefix = Path(os.environ.get('ECO65_TEST_KERNELS_PREFIX') or root / 'install' / 'moveit-dev17')
    if not (prefix / 'lib' / 'libm710_kernels.so').is_file():
        pytest.skip('libm710_kernels.so (interface 6) not built')
    monkeypatch.setenv('M710_MOVEIT_INSTALL_PREFIX', str(prefix))
    from unloading_sim.workbench.single_carton import native_kernels as NK
    NK.LIBRARY.clear()
    if NK.load()[1]['abi_version'] < 6:
        pytest.skip('kernels library older than interface 6')
    return NK


def _posture_policy(model):
    from unloading_sim.workbench.single_carton import posture
    return posture.bind({'posture_preference': {'mode': 'SOFT_LINK_DIRECTIONS', 'upper_up_weight': 4., 'forearm_horizontal_weight': 2.,
                                                'joint_travel_weight': .05, 'arm_facing': 'FRONT_ONLY', 'basis': 'test'}}, model)


def test_loaded_merge_native_is_bitwise_identical(monkeypatch):
    NK = _kernels6(monkeypatch)
    from unloading_sim.workbench.single_carton import loaded_merge as lm
    from unloading_sim.workbench.single_carton import posture
    model = _field_model()
    policy = _posture_policy(model)
    if policy is None:
        pytest.skip('posture policy not bound')
    tcp = model.tcp
    W = np.asarray(getattr(model, 'world_from_base', np.eye(4)), float); tool = np.asarray(model.tool.matrix, float)
    tcp_many = lambda Q: W[None] @ posture._batch_transforms(policy, np.asarray(Q, float))['link_6'] @ tool[None]
    vmax = np.full(6, .1); amax = np.full(6, .2); cart = dict(velocity_m_s=.1, acceleration_m_s2=.2, rotation_rad_s=.3)
    rng = np.random.default_rng(31)
    compared = 0
    for k in range(6):
        q0 = rng.uniform(-.5, .5, size=6) + np.array([.3, .3, -1.6, 0., 1.4, 0.])
        dq = rng.normal(scale=.003, size=6)
        wp = [list(map(float, q0 + i * dq)) for i in range(50 + 10 * k)]
        qR = list(map(float, np.asarray(wp[-1]) + rng.uniform(-.9, .9, size=6)))
        payload = dict(chain=NK.lane_chain(model), posture=NK.lane_posture(policy), waypoints=wp, q_release=qR, back_m=.02, straight_min_m=.02,
                       step=float(lm.SAMPLE_STEP_RAD), velocity=vmax.tolist(), acceleration=amax.tolist(), cartesian=cart, fraction=.95)
        try:
            path = lm.blended_path(wp, tcp, qR, .02, .02)
            knots, info = lm.retime(path, tcp, vmax, amax, cart, .95, tcp_many=tcp_many, implementation='NATIVE_LIBRARY')
            ref = 'OK'
        except lm.MergeUnavailable as e:
            ref = str(e)
        got = NK.lane_json(dict(payload, op='retime_blended'))
        assert ref == (got['status'] if got['status'] != 'UNAVAILABLE' else got['reason'])
        if ref == 'OK':
            compared += 1
            assert np.array_equal(np.asarray(path['samples']).view(np.uint64), np.asarray(got['path']['samples']).view(np.uint64))
            for key in ('t', 'q', 'v', 'a'):
                assert np.array_equal(np.asarray([p[key] for p in knots]).view(np.uint64), np.asarray([p[key] for p in got['knots']]).view(np.uint64))
            assert json.dumps(info, sort_keys=True) == json.dumps(got['timing'], sort_keys=True)
        knots, info = lm.joined_at_rest(wp, tcp, qR, vmax, amax, cart, .95, tcp_many=tcp_many, implementation='NATIVE_LIBRARY')
        got = NK.lane_json(dict(payload, op='joined_at_rest'))
        for key in ('t', 'q', 'v', 'a'):
            assert np.array_equal(np.asarray([p[key] for p in knots]).view(np.uint64), np.asarray([p[key] for p in got['knots']]).view(np.uint64))
        assert json.dumps(info, sort_keys=True) == json.dumps(got['timing'], sort_keys=True)
    assert compared >= 3


def test_lane_self_test_passes_and_fails_closed(monkeypatch):
    NK = _kernels6(monkeypatch)
    model = _field_model()
    config = {'posture_preference': {'mode': 'SOFT_LINK_DIRECTIONS', 'upper_up_weight': 4., 'forearm_horizontal_weight': 2.,
                                     'joint_travel_weight': .05, 'arm_facing': 'FRONT_ONLY', 'basis': 'test'}}
    assert NK.lane_self_test(model, config, frozenset({'SEGMENT', 'DETACH_TRANSFER'})) == dict(lin_retime=4, loaded_merge=2)
    real = NK.lin_retime
    step = [None]
    def off(*a, **k):
        status, points, info = real(*a, **k)
        if status == 'OK':
            q = points[1]['q'][0]
            points[1]['q'][0] = float(np.nextafter(q, 10.)) if step[0] is None else q + step[0]
        return status, points, info
    monkeypatch.setattr(NK, 'lin_retime', off)
    # Round 3 D9: one bit is recorded (WITHIN_TOLERANCE), beyond 1e-12 rad refuses the start.
    monkeypatch.setattr(NK, 'SELF_TEST_RESULTS', {})
    assert NK.lane_self_test(model, config, frozenset({'SEGMENT'})) == dict(lin_retime=4, loaded_merge=0)
    assert any(v['status'] == 'WITHIN_TOLERANCE' for k, v in NK.SELF_TEST_RESULTS.items() if k.startswith('lane:lin_retime'))
    step[0] = 1e-11
    with pytest.raises(RuntimeError, match='NATIVE_LANE_SELF_TEST_FAILED'):
        NK.lane_self_test(model, config, frozenset({'SEGMENT'}))


def test_native_detach_transfer_scope_and_timing_order():
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    site = dict(candidate_loop_implementation={'mode': 'NATIVE_IN_PROCESS', 'parts': ['SEGMENT', 'DETACH_TRANSFER'], 'basis': 'test'},
                topp_implementation='NATIVE_LIBRARY', prepare_implementation='NATIVE_LIBRARY', analytic_send_slowdown=True)
    p = SimpleNamespace(site=site)
    assert SinglePlanner.native_detach_transfer_scope(p, None) is None
    assert SinglePlanner.native_detach_transfer_scope(p, SimpleNamespace(prepare_segment=1)) == 'REPLAY_CLIENT'
    p.site = dict(site, candidate_loop_implementation={'mode': 'NATIVE_IN_PROCESS', 'parts': ['SEGMENT'], 'basis': 'test'})
    assert SinglePlanner.native_detach_transfer_scope(p, None) == 'SWITCH_OFF'
    one = dict(knots=3, joint_path_length_rad=1., straight_knot_max_line_deviation_m=None, method='M', grid_points=9, fraction_tries=[
        dict(interpolated_peak_acceleration_ratio=.9, duration_s=2., acceleration_fraction=.95, interpolated_peak_velocity_ratio=.9, velocity_fraction=.95)],
        cartesian_limits=dict(rotation_rad_s=.3, velocity_m_s=.1, acceleration_m_s2=.2), acceleration_fraction=.95, velocity_fraction=.95,
        joint_limit_fraction=.95, speed_at_turn_rad_s=.1, split_time_s=1., split_knot=1, duration_s=2.)
    out = SinglePlanner.lane_timing_dict(one)
    assert list(out) == ['duration_s', 'split_knot', 'split_time_s', 'speed_at_turn_rad_s', 'knots', 'method', 'grid_points', 'joint_limit_fraction',
                         'velocity_fraction', 'acceleration_fraction', 'fraction_tries', 'cartesian_limits', 'straight_knot_max_line_deviation_m',
                         'joint_path_length_rad']
    assert list(out['fraction_tries'][0])[0] == 'velocity_fraction' and list(out['cartesian_limits'])[0] == 'velocity_m_s'


# --- slice REGION_POINT ----------------------------------------------------------------------------

def _chain_fake(blocked, endpoint_bad, back_bad, chained):
    fake = _group_fake(blocked, endpoint_bad, back_bad, False)
    fake.chains = []

    def lane_request(op, client, folder, name, cancelled, pending_paths, lane_identity, timeout=600.):
        assert op['op'] == 'sc_validate_chain'
        subs, passed = [], []
        for k, it in enumerate(op['items']):
            res = fake.answer(it['request'], it['name'])
            ok = bool(res.get('native_valid') and res.get('legacy_intersection_valid'))
            if it['rule'] == 'line':
                ok = ok and res.get('path_failure') is None
            subs.append(dict(name=it['name'], result=res, index=k)); passed.append(ok)
            if not ok and it['stop_on_failure']:
                break
        fake.chains.append([s['name'] for s in subs])
        fake.calls.extend(s['name'] for s in subs)
        return dict(status='VALIDATE_CHAIN_DONE', subs=subs, passed=passed)
    fake.lane_request = lane_request
    fake.lane_sub_record = lambda sub, folder, identity: sub['result']
    fake.lane_stopped = lambda reply, name: None
    fake.init = dict(identity={})
    fake.deadline = None
    fake.enabled = lambda key: False
    if chained:
        fake.site['candidate_loop_implementation'] = dict(mode='NATIVE_IN_PROCESS', parts=['REGION_POINT'], basis='test')
    return fake


def test_chained_region_screen_takes_the_same_decisions_and_runs_no_extra_check(tmp_path):
    from test_observation_release_separate_20261202 import transfer, RELEASE
    from unloading_sim.workbench.single_carton import release_pose as rp
    points = rp.region_points(RELEASE)
    for blocked, endpoint_bad, back_bad in ((set(points[:4]), {points[4]}, {points[5]}), (set(), set(), set()),
                                            (set(points[1:3]), {points[0]}, set(points[3:6]))):
        out = {}
        for chained in (False, True):
            fake = _chain_fake(blocked, endpoint_bad, back_bad, chained)
            seg, r = transfer(fake, tmp_path / f'{chained}-{len(blocked)}-{len(back_bad)}')
            rows = r['release_region'].get('screened', [])
            out[chained] = (r['release_region']['chosen']['point'], fake.planned, [t['reason'] for t in r['region_tried']], rows,
                            sorted(c for c in fake.calls if c.startswith('release-region')))
            if chained:
                assert fake.chains
        assert out[True][:4] == out[False][:4]
        assert out[True][4] == out[False][4]      # the same native checks, none more


def test_region_point_excludes_concurrent_checks():
    from unloading_sim.workbench.single_carton.planner import candidate_loop_parts
    site = dict(candidate_loop_implementation=dict(mode='NATIVE_IN_PROCESS', parts=['REGION_POINT'], basis='t'),
                concurrent_native_checks=dict(mode='REGION_POINT_AND_DETACH_END', basis='t'))
    with pytest.raises(ValueError, match='EXCLUDES_CONCURRENT'):
        candidate_loop_parts(site)
