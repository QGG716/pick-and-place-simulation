"""User decisions 2026-12-09 after field job 86949658:

- "先解决问题一，前箱释放完，直接去下一箱" -> continuous_job.batch.next_carton_start RELEASE_POSE_DIRECT:
  the next carton of the batch is planned from this carton's release pose, the arm waits empty at
  the release pose until that plan is ready and the next approach starts there (no return to the
  observation start, no 6d recheck in between); a grip-failed round returns as before.
- "释放时要求箱子的边要平行于x轴或y轴，这样才能被纵带很好的运走" -> release_pose.edge_alignment
  CARTON_EDGES_PARALLEL_TO_BASE_XY.

Both switches are explicit; absent = unchanged. Fakes only; physical acceptance NOT_RUN.
"""
from __future__ import annotations

import json
import subprocess
import sys
import threading
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.single_carton import cycle as C
from unloading_sim.workbench.single_carton import cycle_structure as cs
from unloading_sim.workbench.single_carton import release_pose as rp
from unloading_sim.workbench.single_carton.planner import SinglePlanner as Planner

DIRECT = dict(mode='RELEASE_POSE_DIRECT', basis='user decision 2026-12-09 "前箱释放完，直接去下一箱"')
EDGES = dict(mode=rp.EDGE_MODE, basis='user decision 2026-12-09 "释放时要求箱子的边要平行于x轴或y轴"')


def _settings(**batch):
    return J.settings(dict(continuous_job=dict(receiver_clearing=dict(mode='OPERATOR_CONFIRM_EACH', basis='b'),
                                               batch=dict(mode='SINGLE_VIEW_BATCH', basis='B1-B6', **batch))))


# -- settings ------------------------------------------------------------------------

def test_next_carton_start_is_explicit_and_absent_or_observation_start_is_unchanged():
    assert 'next_carton_start' not in _settings()['batch']
    assert 'next_carton_start' not in _settings(next_carton_start=dict(mode='OBSERVATION_START', basis='b'))['batch']
    assert _settings(next_carton_start=DIRECT)['batch']['next_carton_start'] == DIRECT
    for bad in (dict(mode='RELEASE_POSE_DIRECT'), dict(mode='SOMEWHERE', basis='b'), 'RELEASE_POSE_DIRECT'):
        with pytest.raises(ValueError, match='NEXT_CARTON_START_INVALID'):
            _settings(next_carton_start=bad)


def _direct_config(**over):
    cycle = dict(mode='OBSERVATION_RELEASE_SEPARATE', basis='b', withdraw='NONE', withdraw_basis='b',
                 return_to='OBSERVATION_START_KEEP_J1', return_to_basis='b')
    c = dict(cycle_structure=cycle, pre_execute_visual_recheck='DISABLED_BY_USER', pre_execute_visual_recheck_basis='b')
    c.update(over)
    return c


def test_direct_next_needs_the_return_to_the_observation_start_and_no_pre_execute_recheck():
    assert J.direct_next_issues(_direct_config()) == []
    cycle = dict(_direct_config()['cycle_structure']); cycle.pop('return_to'); cycle.pop('return_to_basis')
    assert any('RETURN_TO_OBSERVATION_START' in e for e in J.direct_next_issues(_direct_config(cycle_structure=cycle)))
    assert any('PRE_EXECUTE_VISUAL_RECHECK' in e for e in J.direct_next_issues(_direct_config(pre_execute_visual_recheck='ENABLED')))
    withdraw = dict(_direct_config()['cycle_structure'], withdraw='LIN_OFF_RELEASED_CARTON')
    assert J.direct_next_issues(_direct_config(cycle_structure=withdraw))


# -- the release-pose decision (job side, called by the cycle's tick) --------------------

def _decider(tmp_path, plan_age=1., frame_age=1., offset_deg=0., via=None, handle=True, alive=False, grip_failed=False, pre=True):
    config = dict(record_root=str(tmp_path), start_joint_check='ENABLED', continuous_job=dict(
        receiver_clearing=dict(mode='OPERATOR_CONFIRM_EACH', basis='b'),
        batch=dict(mode='SINGLE_VIEW_BATCH', basis='b', frame_validity_s=300., next_carton_start=DIRECT)))
    now = [1000.]
    j = J.ContinuousJob(NS(), config, clock=lambda: now[0])
    q0 = np.zeros(6)
    plan = dict(target=dict(id='carton-2'), q_start=q0.tolist(),
                segments=[dict(package=dict(evidence=dict(planner=dict(approach_via=via))))])
    thread = threading.Thread(target=lambda: None); thread.start()
    if alive:
        thread = NS(is_alive=lambda: True)
    else:
        thread.join()
    state = dict(direct=True, thread=thread, error=None,
                 handle=dict(task_id='pre', plan_ready_s=now[0] - plan_age, preplan=NS(plan=plan)) if handle else None)
    holder = dict(set=True, pre=state if pre else None)
    head = dict(frame_s=now[0] - frame_age)
    cycle = NS(grip_failed=grip_failed, clock=lambda: now[0], entered=now[0] - 1.)
    q = q0.copy(); q[3] = np.deg2rad(offset_deg)
    return j._next_start_decision(holder, head, cycle, q)


def test_direct_when_the_next_plan_is_ready_and_the_arm_is_at_its_start(tmp_path):
    d = _decider(tmp_path)
    assert d['action'] == 'DIRECT' and d['start_action'] == 'NONE' and d['next_target'] == 'carton-2'
    d = _decider(tmp_path, offset_deg=0.2)
    assert d['action'] == 'DIRECT' and d['start_action'] == 'REPLAN_FROM_ACTUAL_JOINTS'


@pytest.mark.parametrize('kw,action,reason', [
    (dict(grip_failed=True), 'RETURN', 'GRIP_FAILED_BACK_TO_OBSERVATION_START'),
    (dict(pre=False), 'RETURN', 'NO_NEXT_CARTON_IN_THIS_BATCH'),
    (dict(alive=True), 'WAIT', 'NEXT_CARTON_STILL_PLANNING'),
    (dict(handle=False), 'RETURN', 'NEXT_NOT_PLANNED'),
    (dict(frame_age=301.), 'RETURN', 'FRAME_EXPIRED'),
    (dict(plan_age=121.), 'RETURN', 'PLAN_EXPIRED'),
    (dict(offset_deg=0.6), 'RETURN', 'START_OFFSET_HARD_CAP'),
    (dict(offset_deg=0.2, via=[0.] * 6), 'RETURN', 'START_OFFSET_APPROACH_HAS_VIA'),
])
def test_anything_else_waits_or_takes_the_planned_return(tmp_path, kw, action, reason):
    d = _decider(tmp_path, **kw)
    assert (d['action'], d['reason']) == (action, reason)


# -- the cycle at the release pose ---------------------------------------------------------

class _Robot:
    def __init__(self, q):
        self.q = np.asarray(q, float); self.submitted = []

    def feedback(self):
        return dict(task_id='m', state='SUCCEEDED', arrival_confirmed=True)

    def snapshot(self):
        import time
        return dict(source='LIVE', q=list(self.q), velocity=[0.] * 6, received_s=time.monotonic(), alarm=False, enabled=True)

    def submission_ticket(self):
        return 0

    def submit(self, package, cancel_ticket=None):
        self.submitted.append(package['stage']); return 'm'

    def request_stop(self):
        pass


def _waiting_cycle(decide, grip_failed=False, q=None):
    import time
    records = []
    vacuum = NS(holding=False, monitor_holding=False, inhibit=lambda: None,
                pressure=lambda: dict(source='LIVE', channel='gripper', integrity='CHECKED_BINARY', kpa=-1., received_s=time.monotonic()))
    c = C.Cycle(_Robot(np.zeros(6) if q is None else q), vacuum, dict(max_age_s=1., hold_below_kpa=-30.), lambda **r: records.append(r),
                None, None)
    c.plan = dict(segments=[dict(package=dict(stage=s)) for s in ('approach', 'contact', 'detach_transfer', 'return_empty')])
    c.movements = ('APPROACH', 'CONTACT', 'DETACH_TRANSFER_LOADED', 'RETURN_EMPTY'); c.release_segment = 2
    c.q_release = np.zeros(6); c.release_confirmed = True; c.grip_failed = grip_failed; c.task_id = 't'
    c.after_release = decide; c.state = C.WAIT_NEXT; c.motion_id = 'm'
    return c, records


def test_direct_completes_at_the_release_pose_without_the_return():
    c, records = _waiting_cycle(lambda cyc, q: dict(action='DIRECT', reason='NEXT_PLAN_READY'))
    c.tick()
    assert c.state == 'COMPLETE' and c.robot.submitted == [] and c.status()['ended_at'] == C.DIRECT_END
    assert np.allclose(c.end_q(), c.q_release)


def test_wait_keeps_the_arm_and_return_runs_the_planned_return():
    answers = [dict(action='WAIT', reason='NEXT_CARTON_STILL_PLANNING'), dict(action='RETURN', reason='NEXT_NOT_PLANNED')]
    c, records = _waiting_cycle(lambda cyc, q: answers.pop(0))
    c.tick()
    assert c.state == C.WAIT_NEXT and c.robot.submitted == []
    c.tick()
    assert c.state == 'RETURN_EMPTY' and c.robot.submitted == ['return_empty']
    assert any(r.get('kind') == 'next_carton_start_decision' and r['reason'] == 'NEXT_NOT_PLANNED' for r in records)


def test_a_grip_failed_round_or_a_bad_decider_always_returns():
    c, _ = _waiting_cycle(lambda cyc, q: dict(action='DIRECT'), grip_failed=True)
    c.tick()
    assert c.state == 'RETURN_EMPTY' and c.next_decision['reason'] == 'GRIP_FAILED_ALWAYS_RETURNS'
    def broken(cyc, q):
        raise RuntimeError('boom')
    c, _ = _waiting_cycle(broken)
    c.tick()
    assert c.state == 'RETURN_EMPTY' and c.next_decision['reason'].startswith('DECISION_ERROR')


def test_the_arm_must_stay_at_the_release_pose_while_waiting():
    q = np.zeros(6); q[0] = np.deg2rad(1.)
    c, _ = _waiting_cycle(lambda cyc, q: dict(action='WAIT'), q=q)
    c.tick()
    assert c.state == 'STOPPING' and 'ROBOT_MOVED_WHILE_WAITING_AT_RELEASE' in c.reason


# -- the return J1 of a carton planned from the release pose ----------------------------------

def test_the_return_keeps_the_batch_head_j1():
    deg = [92.4, 60.0, -110.0, 30.0, 90.0, -87.3]
    q_release = np.deg2rad([60.8, 28.3, -110.9, -7.4, 90., -97.8])
    planner = NS(cycle_policy=dict(return_to='OBSERVATION_START_KEEP_J1'), site=dict(observation_start=dict(q_deg=deg, basis='b')),
                 limits=NS(arrays=lambda: (np.full(6, -7.), np.full(6, 7.), None, None)), return_j1_rad=None)
    assert np.isclose(Planner.return_goal(planner, q_release)[0], q_release[0])        # unchanged without it
    planner.return_j1_rad = np.deg2rad(99.04)
    goal = Planner.return_goal(planner, q_release)
    assert np.allclose(goal, np.deg2rad([99.04] + deg[1:]))


# -- the end-to-end fake-IO job (real TaskManager / ContinuousJob / Cycle) -------------------

def _fake_job(tmp_path, *extra):
    root = Path(__file__).resolve().parents[1]
    out = tmp_path / 'fake'
    done = subprocess.run([sys.executable, str(root / 'tools/software_gap_fake_job.py'), '--output', str(out), '--boxes', '3',
                           '--wait-position', 'BEFORE_TRANSFER', '--after-cycle', 'RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE',
                           '--batch', '--direct-next', '--timeout-s', '100', *extra], capture_output=True, text=True, timeout=240)
    assert done.returncode == 0, done.stderr[-2000:]
    ev = [json.loads(line) for f in (out / 'records' / 'jobs').glob('*/events.jsonl') for line in f.read_text().splitlines()]
    log = json.loads((out / 'fake-job-log.json').read_text())
    return json.loads((out / 'fake-job-result.json').read_text()), ev, log


def test_fake_io_batch_goes_from_each_release_straight_to_the_next_approach(tmp_path):
    result, ev, log = _fake_job(tmp_path)
    assert result['end']['reason'] == 'CARTON_COUNT_REACHED' and result['completed'] == 3
    assert [e['plan_source'] for e in ev if e['kind'] == 'round_plan_ready'] == [
        'BATCH_HEAD', 'BATCH_PREPLAN_DIRECT_FROM_RELEASE', 'BATCH_PREPLAN_DIRECT_FROM_RELEASE']
    # Only the batch's last carton goes back to the observation start; no recheck frame inside the batch.
    assert [e['stage'] for e in log if e['kind'] == 'submit'] == ['approach', 'contact', 'detach_transfer'] * 3 + ['return_empty']
    assert not [e for e in ev if e['kind'] == 'box_recheck']
    direct = [e for e in ev if e['kind'] == 'next_carton_direct']
    assert len(direct) == 2 and all(e['recheck'] == J.DIRECT_RECHECK for e in direct)
    assert all(e.get('q_start_rule') == 'PREVIOUS_CARTON_Q_RELEASE_DIRECT' for e in ev if e['kind'] == 'batch_preplan_started')


def test_fake_io_grip_failure_returns_and_the_batch_goes_on_from_the_observation_start(tmp_path):
    result, ev, log = _fake_job(tmp_path, '--grip-fail-at', '1', '--grip-failed-target', 'SKIP_REST_OF_JOB')
    assert result['completed'] == 3 and result['grip_failed_rounds'] == 1
    assert [e['plan_source'] for e in ev if e['kind'] == 'round_plan_ready'] == [
        'BATCH_HEAD', 'BATCH_PREPLAN_AFTER_GRIP_FAILURE', 'BATCH_PREPLAN_DIRECT_FROM_RELEASE', 'BATCH_PREPLAN_DIRECT_FROM_RELEASE']
    stages = [e['stage'] for e in log if e['kind'] == 'submit']
    assert stages[:4] == ['approach', 'contact', 'detach_transfer', 'return_empty'] and stages.count('return_empty') == 2
    assert [e['result'] for e in ev if e['kind'] == 'box_recheck'] == ['PASS']        # the S flow after the failed grip only


# -- release edge alignment -----------------------------------------------------------------

def _rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def test_edge_alignment_is_explicit_and_needs_the_separated_cycle():
    base = dict(mode=rp.MODE, basis='b', position_xy_m=[-0.1, -0.3], start_height_m=0.2, position_basis='b')
    cycle = dict(mode='OBSERVATION_RELEASE_SEPARATE')
    assert rp.edge_alignment(base) is None
    assert rp.policy(dict(release_pose=dict(base, edge_alignment=EDGES), cycle_structure=cycle))['edge_alignment'] == EDGES
    with pytest.raises(ValueError, match='EDGE_ALIGNMENT_REQUIRES'):
        rp.policy(dict(release_pose=dict(base, edge_alignment=EDGES)))
    with pytest.raises(ValueError, match='EDGE_ALIGNMENT_INVALID'):
        rp.policy(dict(release_pose=dict(base, edge_alignment=dict(mode=rp.EDGE_MODE)), cycle_structure=cycle))


@pytest.mark.parametrize('yaw_deg', [0., 7.43, 30., 44.9, 45.1, -12., 90., 133.])
def test_the_smallest_turn_puts_the_carton_edges_on_base_x_and_y(yaw_deg):
    # Tool down; the gripped face on top: the carton in the TCP frame keeps its face normal along TCP Z.
    R_goal = _rz(np.deg2rad(yaw_deg)) @ np.diag([1., -1., -1.])
    R_rel = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]]) @ _rz(np.deg2rad(3.))[:3, :3].T
    turns = rp.edge_turns(R_goal, R_rel)
    assert abs(np.degrees(turns[0])) <= 45. + 1e-9 and len(turns) == 4
    for t in turns:
        G = np.eye(4); G[:3, :3] = R_goal; G[:3, 3] = [-.1, -.3, .2]
        T = rp.turned(G, t)
        assert np.allclose(T[:3, 3], G[:3, 3]) and np.allclose(T[:3, 2], G[:3, 2])     # same point, tool still down
        check = rp.edge_check(T, R_rel)
        assert check['valid'] and abs(check['edge_from_base_xy_deg']) < 1e-9 and check['carton_vertical_axis_tilt_deg'] < 1e-6


def test_region_release_option_turns_the_release_and_proves_the_edges_by_fk():
    yaw = np.deg2rad(23.)
    T_contact = np.eye(4); T_contact[:3, :3] = _rz(yaw) @ np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]]); T_contact[:3, 3] = [-.65, -.02, .36]
    box_pose = np.eye(4); box_pose[:3, :3] = _rz(yaw); box_pose[:3, 3] = [-.70, -.02, .36]
    asked = []

    def endpoint_ik(goal, seeds, sub, name, cancelled, ref, client=None):
        asked.append((name, np.asarray(goal, float))); return [np.full(6, len(asked), float)], None
    planner = NS(release_policy=dict(start_height_m=.2, edge_alignment=EDGES), endpoint_ik=endpoint_ik,
                 coordinate_model=NS(tcp=lambda q: asked[int(q[0]) - 1][1]))
    q, goal, check = Planner.region_release_option(planner, (-.10, -.30), np.zeros(6), [], T_contact, 0., None, 'p0',
                                                   box=dict(pose=box_pose.tolist()))
    assert check['valid'] and abs(check['edge_alignment']['edge_from_base_xy_deg']) < 1e-9
    assert len(asked) == 1 and asked[0][0].endswith('-edge0') and abs(check['edge_alignment']['turn_deg']) <= 45.
    assert np.allclose(goal[:3, 2], [0, 0, -1.]) and np.allclose(goal[:3, 3], [-.10, -.30, .2])
    # Without the switch: the unchanged rule, one IK request and no edge evidence.
    asked.clear(); planner.release_policy = dict(start_height_m=.2)
    q, goal, check = Planner.region_release_option(planner, (-.10, -.30), np.zeros(6), [], T_contact, 0., None, 'p0',
                                                   box=dict(pose=box_pose.tolist()))
    assert 'edge_alignment' not in check and len(asked) == 1 and not asked[0][0].endswith('-edge0')
