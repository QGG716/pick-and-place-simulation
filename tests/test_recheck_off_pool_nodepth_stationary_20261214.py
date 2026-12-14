"""User decisions 2026-12-14 on the field jobs 89ae9ad9 / d47746a3 / 38a94eaa of tree 20261214-fbe072a:

- "一是取消箱间复核，我记得之前说过取消，但一直没取消掉" -> continuous_job.batch.between_carton_recheck OFF_START_FROM_LIVE_JOINTS;
- "三是一次正常的'规划不出'之后保留常驻进程池" -> resident_pool_after_no_plan KEPT_FOR_THE_NEXT_TASK;
- "四是D按你的意见改" -> geometry.no_depth_detection_policy RING_DEPTH_OUTSIDE_WORKSPACE_IS_OUTSIDE;
- "'关节在 0.55 s 内的变化不超过 0.02°'，这个阈值太严格了，要放宽" -> stationary_rule RELAXED_POSITION_RANGE.

Every switch is explicit; absent = unchanged. Fakes only; physical acceptance NOT_RUN."""
from __future__ import annotations

import threading
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.single_carton import lifecycle as L
from unloading_sim.workbench.single_carton import perception as P
from test_continuous_job import events
from test_grip_failed_skip_right_tie_20261207 import GripFailManager, MLR, TIE, _settings, _two
from test_grip_retry_recheck_20261211 import RETRY
from test_software_gap_20261203 import gate_config

BASIS = 'user decision 2026-12-14 (test)'
OFF = dict(mode=J.RECHECK_OFF_MODE, basis=BASIS)


# -- between_carton_recheck: settings -------------------------------------------------------------

def test_recheck_switch_is_explicit_and_validated(tmp_path):
    assert 'between_carton_recheck' not in _settings(tmp_path, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b'))['batch']
    s = _settings(tmp_path, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b', between_carton_recheck=OFF))
    assert s['batch']['between_carton_recheck'] == OFF
    for bad in (dict(OFF, mode='OFF'), dict(OFF, basis=' '), dict(OFF, extra=1), 'OFF_START_FROM_LIVE_JOINTS'):
        with pytest.raises(ValueError, match='CONTINUOUS_BATCH_BETWEEN_CARTON_RECHECK_INVALID'):
            _settings(tmp_path, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b', between_carton_recheck=bad))
    with pytest.raises(ValueError, match='taken_presence REQUIRE_GONE'):
        _settings(tmp_path, batch=dict(mode='SINGLE_VIEW_BATCH', basis='b', between_carton_recheck=OFF,
                                       taken_presence=dict(mode='REQUIRE_GONE', basis='b')))


# -- the live start (fake robot service) ----------------------------------------------------------

class Service:
    """Live joints q(t) = goal + offset(t) (deg), 200 Hz, measured speed from the same function."""

    def __init__(self, offset_deg, goal=None):
        self.offset = offset_deg; self.goal = np.zeros(6) if goal is None else np.asarray(goal, float)
        self.t0 = time.monotonic(); self.calls = 0

    def snapshot(self):
        now = time.monotonic(); t = round((now - self.t0) * 200) / 200.
        self.calls += 1
        q = self.goal + np.deg2rad(self.offset(t)) * np.r_[1., np.zeros(5)]
        v = (np.deg2rad(self.offset(t + .005)) - np.deg2rad(self.offset(t))) / .005 * np.r_[1., np.zeros(5)]
        return dict(source='LIVE', sequence=int(t * 200), received_s=now, q=q.tolist(), velocity=v.tolist(),
                    velocity_source='MEASURED_UDP_SPEED', enabled=True, alarm=False)


def _start_job(tmp_path, offset, via=None):
    m = GripFailManager([], fail=set())
    m.service = Service(offset)
    j = J.ContinuousJob(m, gate_config(tmp_path, clearing=0., batch=dict(mode='SINGLE_VIEW_BATCH', basis='B1-B6',
                                                                         frame_validity_s=300., between_carton_recheck=OFF)))
    plan = dict(q_start=[0.] * 6, segments=[dict(package=dict(evidence=dict(planner=dict(approach_via=via))))])
    return j, plan


def test_within_the_start_tolerance_the_plan_starts_as_planned(tmp_path):
    j, plan = _start_job(tmp_path, lambda t: 0.01)
    start = j._live_start(plan, j.clock() + 5.)
    assert start['action'] == 'NONE' and start['status'] == 'PASS' and start['offset_deg'] <= 0.02


def test_a_settled_offset_within_the_hard_cap_replans_from_the_live_joints(tmp_path):
    j, plan = _start_job(tmp_path, lambda t: 0.10)
    start = j._live_start(plan, j.clock() + 5.)
    assert start['action'] == 'REPLAN_FROM_ACTUAL_JOINTS' and start['status'] == 'PASS'
    assert abs(np.rad2deg(start['q_actual'][0]) - 0.10) < 1e-6 and start['waited_s'] >= 0.4   # the 0.4 s window first


def test_beyond_the_hard_cap_or_with_a_via_the_batch_ends(tmp_path):
    j, plan = _start_job(tmp_path, lambda t: 0.6)
    assert j._live_start(plan, j.clock() + 5.)['reason'] == 'START_OFFSET_HARD_CAP'
    j, plan = _start_job(tmp_path, lambda t: 0.1, via=dict(mode='OBSERVATION_START_VIA'))
    assert j._live_start(plan, j.clock() + 5.)['reason'] == 'START_OFFSET_APPROACH_HAS_VIA'


def test_a_converging_arm_is_waited_for_not_refused(tmp_path):
    # Field job 89ae9ad9: the empty return ended 0.196 deg off its goal, still converging (time constant ~0.35 s).
    j, plan = _start_job(tmp_path, lambda t: 0.196 * np.exp(-t / .35))
    start = j._live_start(plan, j.clock() + 10.)
    assert start['action'] == 'NONE' and start['waited_s'] > 0.5


def test_a_replan_needs_the_range_within_the_start_tolerance_even_with_the_relaxed_rule(tmp_path):
    # Hunting +/-0.03 deg about 0.1 deg: stationary by a relaxed 0.1 deg range, not settled for a replan.
    P.configure_stationary(dict(stationary_rule=dict(mode=P.STATIONARY_RULE_MODE, range_deg=0.1, basis=BASIS)))
    try:
        j, plan = _start_job(tmp_path, lambda t: 0.1 + 0.03 * np.sin(2 * np.pi * t / 1.0))
        start = j._live_start(plan, j.clock() + 1.0)
        assert start['reason'] == 'START_NOT_SETTLED' and start['stationary']['stationary']
    finally:
        P.configure_stationary({})


# -- the batch loop without the recheck frame -----------------------------------------------------

def _batch_job(tmp_path, m, monkeypatch, **job):
    config = gate_config(tmp_path, clearing=0., batch=dict(mode='SINGLE_VIEW_BATCH', basis='B1-B6', frame_validity_s=300.,
                                                           between_carton_recheck=OFF),
                         target_order=dict(MLR, middle_tie=TIE), **job)
    j = J.ContinuousJob(m, config)
    J.ContinuousJob.POLL_S = 0.002
    starts = []
    def start_preplan(queue, head, taken, current_plan, current_task, q_start=None):
        k = len(starts); starts.append(dict(queue=list(queue), taken=[b['id'] for b in taken]))
        target = next(b for b in head['boxes'] if b['detection_index'] == queue[0])
        thread = threading.Thread(target=lambda: None); thread.start(); thread.join()
        handle = dict(task_id=f'pre-{k}', folder=tmp_path, plan_ready_s=j.clock(), batch=1,
                      preplan=NS(plan=dict(target=target, q_start=[0.] * 6, segments=[dict(package={})])))
        return dict(cancel=threading.Event(), handle=handle, error=None, started=j.clock(), queue=list(queue),
                    q_start=[0.] * 6, thread=thread, finished=j.clock())
    def never(*a, **k):
        raise AssertionError('no recheck frame under between_carton_recheck')
    monkeypatch.setattr(j, '_start_preplan', start_preplan)
    monkeypatch.setattr(j, '_recheck', never)
    monkeypatch.setattr(j, '_capture_rest_frame', never)
    return j


def test_after_a_grip_failure_the_next_carton_starts_without_a_recheck_frame(tmp_path, monkeypatch):
    m = GripFailManager([(_two(), [], 2), ([_two()[1]], [], 1)], fail={1})
    m.service = Service(lambda t: 0.005)
    j = _batch_job(tmp_path, m, monkeypatch, grip_failed_target=RETRY, max_cartons=2)
    j.start(); j.thread.join(5)
    ev = events(j)
    assert not [e for e in ev if e['kind'] == 'box_recheck']
    starts = [e for e in ev if e['kind'] == 'box_start_without_recheck']
    assert len(starts) == 1 and starts[0]['result'] == 'PASS' and starts[0]['recheck'] == J.NO_RECHECK
    assert starts[0]['items']['cycle']['grip_failed_target_kept'] == 'carton-2'
    assert starts[0]['items']['start']['action'] == 'NONE'
    assert m.promoted == ['carton-1']
    rounds = j.status()['rounds']
    assert rounds[1]['recheck'] == J.NO_RECHECK and rounds[1]['plan_source'] == 'BATCH_PREPLAN_AFTER_GRIP_FAILURE'


def test_a_start_beyond_the_hard_cap_ends_the_batch_with_its_reason(tmp_path, monkeypatch):
    m = GripFailManager([(_two(), [], 2), ([_two()[1]], [], 1)], fail={1})
    m.service = Service(lambda t: 0.8)
    j = _batch_job(tmp_path, m, monkeypatch, grip_failed_target=RETRY, max_cartons=2)
    j.start(); j.thread.join(5)
    ended = [e for e in events(j) if e['kind'] == 'batch_ended']
    assert ended[0]['reason'] == 'START_OFFSET_HARD_CAP' and m.discarded[-1] == ('pre-1', 'RECHECK_FAILED')


# -- resident_pool_after_no_plan ------------------------------------------------------------------

def test_pool_policy_is_explicit_and_validated():
    assert L.pool_after_no_plan({}) is None
    policy = dict(mode=L.POOL_AFTER_NO_PLAN_MODE, basis=BASIS)
    assert L.pool_after_no_plan(dict(resident_pool_after_no_plan=policy)) == policy
    for bad in (dict(policy, mode='KEEP'), dict(policy, basis=''), dict(policy, extra=1), 'KEPT_FOR_THE_NEXT_TASK'):
        with pytest.raises(ValueError, match='RESIDENT_POOL_AFTER_NO_PLAN_INVALID'):
            L.pool_after_no_plan(dict(resident_pool_after_no_plan=bad))


def test_only_a_planning_result_keeps_the_pool():
    from unloading_sim.workbench.single_carton.planner import PlanningBudgetExhausted
    assert L.no_plan_error(ValueError('NO_COMPLETE_PLAN')) and L.no_plan_error(PlanningBudgetExhausted('SEARCH'))
    assert not L.no_plan_error(RuntimeError('CANCELLED')) and not L.no_plan_error(RuntimeError('PLANNER_CLOSED'))
    assert not L.no_plan_error(None)


class Worker:
    def __init__(self):
        self.closed = False
    def alive(self):
        return not self.closed
    def close(self):
        self.closed = True


class Pool:
    def __init__(self):
        self.lock = threading.Lock(); self.closed = False; self.thread = None; self.background = None
        self.main = Worker()
    def all(self):
        return [self.main]
    def close(self):
        self.closed = True; self.main.close()


class Owner:
    def __init__(self, site, error):
        from unloading_sim.workbench.controlled.trajectory import Authority
        self.authority = Authority('eco65_single_carton_segment_v1')
        self.task_lock = threading.RLock(); self.record_commit_lock = threading.Lock()
        self.task_generation = 0; self.closed = False; self.site = site; self.error = error
        self.files = {}; self.hash_cache = {}; self.evidence = None; self.resident = Pool(); self.closed_by_task = 0
    def _plan_cycle(self, *a):
        raise self.error
    def close_check_pool(self):
        pass
    def close(self):
        self.closed_by_task += 1
        if self.resident is not None:
            self.resident.close()


def _run(tmp_path, site, error):
    owner = Owner(site, error); pool = owner.resident
    folder = tmp_path / 'task'; folder.mkdir()
    with pytest.raises(type(error)):
        L.run_task(owner, None, [], folder, lambda _: None, None, lambda: False, None, None, None)
    for _ in range(500):
        if owner.last_task.get('cleanup_completed_s'):
            break
        time.sleep(.01)
    return owner, pool


def test_without_the_switch_a_no_plan_closes_the_pool(tmp_path):
    owner, pool = _run(tmp_path, {}, ValueError('NO_COMPLETE_PLAN'))
    assert pool.closed and owner.resident is None and 'resident_pool_after_no_plan' not in owner.last_task


def test_with_the_switch_a_no_plan_hands_the_pool_back(tmp_path):
    site = dict(resident_pool_after_no_plan=dict(mode=L.POOL_AFTER_NO_PLAN_MODE, basis=BASIS))
    owner, pool = _run(tmp_path, site, ValueError('NO_COMPLETE_PLAN'))
    assert not pool.closed and owner.resident is pool and owner.last_task['pool_returned_to_owner']
    assert owner.last_task['resident_pool_after_no_plan']['kept'] and owner.resident_handback.is_set()


def test_with_the_switch_a_cancellation_still_closes_the_pool(tmp_path):
    site = dict(resident_pool_after_no_plan=dict(mode=L.POOL_AFTER_NO_PLAN_MODE, basis=BASIS))
    owner, pool = _run(tmp_path, site, RuntimeError('CANCELLED'))
    assert pool.closed and owner.resident is None and not owner.last_task['resident_pool_after_no_plan']['kept']


# -- no_depth_detection_policy --------------------------------------------------------------------

POLICY = dict(mode=P.NO_DEPTH_RING_MODE, ring_px=8, min_ring_points=20, basis=BASIS)
WORKSPACE = [[-1.0, -0.8, -0.15], [0.8, 0.8, 1.3]]


def _frame(ring_depth):
    """Camera at the base origin looking along base -X (camera z = base -x); a 20x20 px mask with no depth."""
    h = w = 80
    points = np.full((h, w, 3), np.nan)
    v, u = np.mgrid[0:h, 0:w]
    z = np.full((h, w), float(ring_depth))
    points[..., 0] = (u - 40) * z / 600.; points[..., 1] = (v - 40) * z / 600.; points[..., 2] = z
    mask = np.zeros((h, w), bool); mask[30:50, 30:50] = True
    points[mask] = np.nan
    world_camera = np.array([[0, 0, -1, 0], [1, 0, 0, 0], [0, -1, 0, 0.3], [0, 0, 0, 1]], float)
    return points, world_camera, mask


def test_policy_is_explicit_and_validated():
    assert P.no_depth_detection_policy({}) is None
    assert P.no_depth_detection_policy(dict(no_depth_detection_policy=dict(mode=P.NO_DEPTH_RING_MODE, basis=BASIS)))['ring_px'] == 8
    for bad in (dict(POLICY, mode='OUTSIDE'), dict(POLICY, ring_px=1), dict(POLICY, ring_px=8.0), dict(POLICY, min_ring_points=4),
                dict(POLICY, basis=' '), dict(POLICY, extra=1)):
        with pytest.raises(ValueError, match='NO_DEPTH_DETECTION_POLICY_INVALID'):
            P.no_depth_detection_policy(dict(no_depth_detection_policy=bad))


def test_a_ring_wholly_beyond_the_workspace_is_outside():
    points, world_camera, mask = _frame(1.77)                    # frame 930c593e det 4: the ring from 1.77 m
    evidence = P.no_depth_ring_outside(points, world_camera, mask, WORKSPACE, POLICY)
    assert evidence is not None and evidence['ring_points_inside_workspace'] == 0 and evidence['ring_valid_points'] >= 20
    assert evidence['rule'] == P.NO_DEPTH_RING_MODE and evidence['ring_base_x_m'][1] < -1.0


def test_a_ring_inside_the_workspace_or_too_few_returns_keeps_the_detection():
    points, world_camera, mask = _frame(0.7)
    assert P.no_depth_ring_outside(points, world_camera, mask, WORKSPACE, POLICY) is None
    points, world_camera, mask = _frame(1.77)
    ring = ~mask & (np.abs(np.mgrid[0:80, 0:80][0] - 40) < 20) & (np.abs(np.mgrid[0:80, 0:80][1] - 40) < 20)
    keep = np.zeros_like(mask); keep[29, 30:40] = True              # 10 valid ring returns only
    points[ring & ~keep] = np.nan
    assert P.no_depth_ring_outside(points, world_camera, mask, WORKSPACE, POLICY) is None


# -- stationary_rule ------------------------------------------------------------------------------

def _history(range_deg):
    t = np.arange(0, .5, .005)
    return [dict(q=[np.deg2rad(range_deg) * (k % 2), 0, 0, 0, 0, 0], received_s=float(s), velocity=[0.] * 6,
                 velocity_source='MEASURED_UDP_SPEED') for k, s in enumerate(t)]


def test_stationary_rule_is_explicit_and_validated():
    assert P.stationary_rule({}) is None
    rule = dict(mode=P.STATIONARY_RULE_MODE, range_deg=0.1, basis=BASIS)
    assert P.stationary_rule(dict(stationary_rule=rule)) == rule
    for bad in (dict(rule, range_deg=0.02), dict(rule, range_deg=0.25), dict(rule, range_deg='0.1'), dict(rule, mode='LOOSE'),
                dict(rule, basis=''), dict(rule, extra=1)):
        with pytest.raises(ValueError, match='STATIONARY_RULE_INVALID'):
            P.stationary_rule(dict(stationary_rule=bad))


def test_relaxed_range_applies_only_while_configured():
    assert not P.stationary_checks(_history(0.05))['stationary'] and 'range_limit_deg' not in P.stationary_checks(_history(0.05))
    try:
        P.configure_stationary(dict(stationary_rule=dict(mode=P.STATIONARY_RULE_MODE, range_deg=0.1, basis=BASIS)))
        d = P.stationary_checks(_history(0.05))
        assert d['stationary'] and d['range_limit_deg'] == 0.1
        assert not P.stationary_checks(_history(0.12))['stationary']
    finally:
        P.configure_stationary({})
    assert P.stationary_range_deg() == P.STATIONARY_RANGE_DEG and not P.stationary_checks(_history(0.05))['stationary']


def test_the_field_variant_writes_the_code_modes():
    import importlib.util, json
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location('mv', root / 'docs/evidence/20261213_eight_carton/make_variants.py')
    mv = importlib.util.module_from_spec(spec); spec.loader.exec_module(mv)
    c = mv.norecheck(dict(geometry={}, continuous_job=dict(receiver_clearing=dict(mode='OPERATOR_CONFIRM_EACH', basis='b'),
                                                           batch=dict(mode='SINGLE_VIEW_BATCH', basis='b'))))
    assert J.settings(dict(c, record_root='/tmp'))['batch']['between_carton_recheck']['mode'] == J.RECHECK_OFF_MODE
    assert L.pool_after_no_plan(c)['mode'] == L.POOL_AFTER_NO_PLAN_MODE
    assert P.no_depth_detection_policy(c['geometry'])['ring_px'] == 8
    assert P.stationary_rule(c)['range_deg'] == 0.1
