"""cycle_structure.loaded_motion DETACH_TRANSFER_ONE_SEGMENT (user decision 2026-12-02 "合成一段",
after "持箱转运还是分了两段" on two field cycles): the straight detach and the direct
loaded transfer as one sent segment. Offline only: fake native replies, no device."""
from types import SimpleNamespace

import numpy as np
import pytest

from test_single_carton_cycle import Clock, Robot, Vacuum
from test_observation_release_separate_20261202 import POLICY, NO_WITHDRAW, RELEASE, FakeRegionPlanner, transfer
from unloading_sim.workbench.controlled.trajectory import Limits, prepare
from unloading_sim.workbench.single_carton import cycle_structure as cs
from unloading_sim.workbench.single_carton import holding_capacity as hc
from unloading_sim.workbench.single_carton import loaded_merge as lm
from unloading_sim.workbench.single_carton import scene_motion as M
from unloading_sim.workbench.single_carton.cycle import Cycle
from unloading_sim.workbench.single_carton.planner import SinglePlanner, SegmentRejected

BASIS = 'USER_DECISION_2026_12_02 "合成一段" test'
MERGED = dict(NO_WITHDRAW, loaded_motion='DETACH_TRANSFER_ONE_SEGMENT', loaded_motion_basis=BASIS)

# Synthetic arm: TCP position linear in q (a straight TCP line is a straight joint line).
A = np.array([[.5, .3, 0, 0, 0, 0], [0, .4, .6, 0, 0, 0], [0, 0, .2, .1, 0, 0]], float)


def tcp(q):
    T = np.eye(4); T[:3, 3] = A@np.asarray(q, float); return T


LIN = [np.array([0, 1, -1, 0, 0, 0])*.96*k/60 for k in range(61)]       # 0.40 m straight pull
QR = LIN[-1]+np.array([.54, 0, 0, 2.1, .1, .2])                          # transfer: J4 120 deg, J1 31 deg
VMAX, AMAX = np.full(6, .1), np.full(6, .2)
CART = dict(velocity_m_s=.25, acceleration_m_s2=2., rotation_rad_s=1.)
LIMITS = Limits((-6.,)*6, (6.,)*6, (.1,)*6, (.2,)*6)


def test_loaded_motion_is_validated_and_makes_detach_and_transfer_one_stage():
    s = cs.settings(dict(cycle_structure=MERGED))
    assert cs.merged_loaded(s) and cs.stages(s) == ('approach', 'contact', 'detach_transfer', 'return_empty')
    assert cs.movements(s) == ('APPROACH', 'CONTACT', 'DETACH_TRANSFER_LOADED', 'RETURN_EMPTY')
    assert cs.release_index(cs.stages(s)) == 2 and cs.from_plan(s) == s
    six = cs.settings(dict(cycle_structure=dict(POLICY, loaded_motion='DETACH_TRANSFER_ONE_SEGMENT', loaded_motion_basis=BASIS)))
    assert cs.stages(six) == ('approach', 'contact', 'detach_transfer', 'withdraw', 'return_empty')
    plain = cs.settings(dict(cycle_structure=NO_WITHDRAW))
    assert not cs.merged_loaded(plain) and cs.stages(plain) == cs.NO_WITHDRAW_STAGES and cs.release_index(cs.stages(plain)) == 3
    with pytest.raises(ValueError, match='LOADED_MOTION_BASIS'):
        cs.settings(dict(cycle_structure=dict(NO_WITHDRAW, loaded_motion='DETACH_TRANSFER_ONE_SEGMENT')))
    with pytest.raises(ValueError, match='LOADED_MOTION'):
        cs.settings(dict(cycle_structure=dict(NO_WITHDRAW, loaded_motion='BLEND', loaded_motion_basis='b')))
    legacy = dict(mode=cs.MODE, release_j1_offset_deg=-180., transfer_j1='CLOCKWISE', return_j1='COUNTERCLOCKWISE', basis='b',
                  loaded_motion='DETACH_TRANSFER_ONE_SEGMENT')
    with pytest.raises(ValueError, match='UNKNOWN_FIELDS'):
        cs.settings(dict(cycle_structure=legacy))


def test_turn_leaves_the_straight_pull_late_and_the_segment_never_stops():
    path = lm.blended_path(LIN, tcp, QR, .02, .25)
    pull = np.linalg.norm(tcp(LIN[-1])[:3, 3]-tcp(LIN[0])[:3, 3])
    assert np.isclose(path['pull_m'], pull) and np.isclose(path['straight_m'], pull-.02)
    straight = path['samples'][:path['split']+1]
    start, end = tcp(LIN[0])[:3, 3], tcp(LIN[-1])[:3, 3]; axis = (end-start)/np.linalg.norm(end-start)
    off = [np.linalg.norm((tcp(q)[:3, 3]-start)-((tcp(q)[:3, 3]-start)@axis)*axis) for q in straight]
    assert max(off) < 1e-9                                                            # the straight part is the LIN
    assert np.allclose(path['samples'][-1], QR) and np.allclose(path['samples'][0], LIN[0])
    points, info = lm.retime(path, tcp, VMAX, AMAX, CART)
    assert info['speed_at_turn_rad_s'] > .05 and points[info['split_knot']]['q'] == pytest.approx(list(straight[-1]))
    sent = prepare(points, LIMITS, 1., .005, .5)                                       # no send slowdown needed
    assert sent['time_scale'] == 1.
    assert info['acceleration_fraction'] < .95 and info['velocity_fraction'] == .95
    k = lm.split_state(sent['collision_path'], points[info['split_knot']]['q'])
    assert 0 < k < len(sent['collision_path'])-1
    joined, at_rest = lm.joined_at_rest(LIN, tcp, QR, VMAX, AMAX, CART)
    assert at_rest['speed_at_turn_rad_s'] == 0. and np.allclose(joined[at_rest['split_knot']]['v'], 0.)
    assert np.allclose(joined[at_rest['split_knot']]['q'], LIN[-1])
    assert info['duration_s'] < at_rest['duration_s']


def test_straight_part_keeps_the_lin_cartesian_limits():
    slow = dict(CART, velocity_m_s=.02)
    points, info = lm.retime(lm.blended_path(LIN, tcp, QR, .02, .25), tcp, VMAX, AMAX, slow)
    straight = [p for p in points if p['t'] <= info['split_time_s']+1e-12]
    assert max(np.linalg.norm(A@np.asarray(p['v'])) for p in straight) <= .02*(1+1e-6)
    after = [p for p in points if p['t'] > info['split_time_s']]
    assert max(np.linalg.norm(A@np.asarray(p['v'])) for p in after) > .02             # the transfer has no TCP limit


def test_turn_never_starts_before_the_carton_is_pulled_out():
    with pytest.raises(lm.MergeUnavailable, match='PULLED_OUT'):
        lm.blended_path(LIN, tcp, QR, .02, .39)
    with pytest.raises(lm.MergeUnavailable, match='THIRD'):
        lm.blended_path(LIN, tcp, QR, .2, .1)


def planner_double(tmp_path, rejected_turns=()):
    p = SinglePlanner.__new__(SinglePlanner)
    p.site = dict(time_scale=1., lin_time_parametrization=dict(mode='PATH_TOPP', joint_limit_fraction=.95))
    p.limits = LIMITS; p.config = dict(period_s=.005); p.reach_bound = .3
    p.coordinate_model = SimpleNamespace(tcp=tcp)
    key = 'robot_description_planning.cartesian_limits.'
    p.init = dict(parameters={key+'max_trans_vel': .25, key+'max_trans_acc': 2., key+'max_rot_vel': 1.})
    p.cycle_policy = cs.settings(dict(cycle_structure=MERGED))
    p.wrist_limits = None; p.wrist_reference = None; p.posture_policy = None
    p.calls = []

    def native_call(request, folder, name, timeout, cancelled=None, client=None, **extra):
        p.calls.append((name, request))
        bad = any(name.endswith(f'turn-{mm:02d}mm') for mm in rejected_turns)
        return dict(native_valid=not bad, legacy_intersection_valid=True, path_failure=dict(pair=['b', 'stack'], edge=1) if bad else None)
    p.native_call = native_call
    p.context = lambda q, world, box, candidate, stage, attachment=None, supports=(): dict(
        stage=stage, q_start=list(map(float, q)), single_carton_contact=dict(allow_contact=False, supports=[]),
        attachment=dict(pose=np.eye(4).tolist(), size=[.1, .1, .1]))
    p.write_evidence = lambda *a, **k: None
    detach_context = dict(stage='detach', q_start=[0.]*6, attachment=dict(pose=np.eye(4).tolist(), size=[.1, .1, .1]),
                          single_carton_contact=dict(allow_contact=True, supports=['lower']))
    knots = [dict(t=.2*k, q=list(map(float, q)), v=[0.]*6, a=[0.]*6) for k, q in enumerate(LIN)]
    extraction = dict(record='detach', context=detach_context, planner=dict(native_output_check='PASS'),
                      native_result=dict(status='SUCCESS', native_output_status='PASS', points=knots),
                      prepared=dict(points=[dict(q=list(map(float, LIN[-1])))]))
    return p, extraction


def plan_merged(tmp_path, rejected_turns=()):
    p, extraction = planner_double(tmp_path, rejected_turns)
    box = dict(id='b', size_m=[.1, .1, .25])
    seg = SinglePlanner.plan_detach_transfer(p, extraction, dict(attachment=np.eye(4)), QR, [], box, {}, [], tmp_path, lambda t: None)
    return p, extraction, seg


def test_one_segment_turns_without_stopping_and_is_audited_in_two_parts(tmp_path):
    p, extraction, seg = plan_merged(tmp_path)
    assert seg['stage'] == 'detach_transfer' and seg['prepared']['time_scale'] == 1.
    motion = seg['planner']['loaded_motion']
    assert motion['turn']['back_m'] == .02 and not motion['joined_at_rest'] and motion['timing']['speed_at_turn_rad_s'] > 0
    points = seg['prepared']['points']
    assert np.allclose(points[0]['q'], LIN[0]) and np.allclose(points[-1]['q'], QR)
    turn = [r for n, r in p.calls if n.endswith('turn-20mm')]
    assert len(turn) == 1 and turn[0]['stage'] == 'transfer' and turn[0]['op'] == 'validate'
    detach, rest = seg['audit_parts']
    k = detach['end_state']; path = seg['prepared']['collision_path']
    assert detach['context'] is extraction['context'] and rest['context']['stage'] == 'transfer'
    assert detach['start_state'] == 0 and rest['start_state'] == k and rest['end_state'] == len(path)-1
    assert np.allclose(rest['context']['q_start'], path[k])
    # Every chunk in its part's context; the chunks cover the probe path once, sharing boundaries.
    for count in (1, 3, 6):
        _, chunks = SinglePlanner.sent_check_chunks(p, seg, tmp_path, count)
        assert len(chunks) == max(count, 2)
        assert chunks[0][0] == 0 and chunks[-1][1] == len(path)-1
        assert all(chunks[j][1] == chunks[j+1][0] for j in range(len(chunks)-1))
        for a, b, name, check, _ in chunks:
            assert check['stage'] == ('detach' if b <= k else 'transfer') and (b <= k or a >= k)
            assert check['probe_path'] == path[a:b+1]


@pytest.mark.parametrize('failing, stage', [('detach', 'detach'), ('transfer', 'transfer')])
def test_an_audit_failure_is_owned_by_its_part(tmp_path, failing, stage):
    p, _, seg = plan_merged(tmp_path)
    _, chunks = SinglePlanner.sent_check_chunks(p, seg, tmp_path, 3)
    replies = [(a, b, dict(native_valid=check['stage'] != failing, legacy_intersection_valid=True,
                           path_failure=dict(pair=['b', 'x'], edge=0) if check['stage'] == failing else None))
               for a, b, _, check, _ in chunks]
    with pytest.raises(SegmentRejected) as error:
        SinglePlanner.sent_check_finish(p, dict(seg), tmp_path, 'SAMPLED', replies, 0.)
    assert error.value.stage == stage
    ok = [(a, b, dict(native_valid=True, legacy_intersection_valid=True, path_failure=None)) for a, b, *_ in chunks]
    done = SinglePlanner.sent_check_finish(p, seg, tmp_path, 'SAMPLED', ok, 0.)
    assert done['evidence']['sent_path_collision'] == 'PASS' and [x['stage'] for x in done['audit_parts_checked']] == ['detach', 'transfer']


def test_more_chunks_than_workers_run_one_at_a_time_per_worker(tmp_path):
    p, _, seg = plan_merged(tmp_path)
    _, chunks = SinglePlanner.sent_check_chunks(p, seg, tmp_path, 1)
    busy = []

    class Worker:
        def __init__(self):
            self.active = 0

        def __call__(self, request):
            self.active += 1; busy.append(self.active); self.active -= 1
            return dict(native_valid=True)
    worker = Worker()
    p.native_call = lambda request, folder, name, timeout, cancelled=None, client=None, **k: client(request)
    parts = SinglePlanner.run_chunks(p, chunks, tmp_path, 10, None, [worker])
    assert [x[:2] for x in parts] == [c[:2] for c in chunks] and max(busy) == 1 and len(parts) == 2


def test_a_rejected_turn_tries_a_shorter_one_and_none_joins_at_rest(tmp_path):
    _, _, seg = plan_merged(tmp_path, rejected_turns=(20,))
    assert seg['planner']['loaded_motion']['turn']['back_m'] == .01
    _, _, seg = plan_merged(tmp_path, rejected_turns=(20, 10, 5))
    motion = seg['planner']['loaded_motion']
    assert motion['joined_at_rest'] and motion['turn'] is None and len(motion['tries']) == 3
    k = seg['audit_parts'][0]['end_state']
    assert np.allclose(seg['prepared']['collision_path'][k], LIN[-1])                    # split at the detach end


def test_region_search_plans_the_one_segment_instead_of_the_transfer(tmp_path):
    fake = FakeRegionPlanner(blocked={(-0.1, -0.3)}); fake.cycle_policy = cs.settings(dict(cycle_structure=MERGED))
    merged = []

    def plan_detach_transfer(extraction, r, qR, world, box, candidate, release_supports, sub, progress, cancelled=None,
                             client=None, record='detach-transfer'):
        merged.append((fake.point_of(qR), record))
        return dict(stage='detach_transfer', planner=dict(loaded_payload_layout_clearance=dict(status='PREFERRED')),
                    prepared=dict(points=[dict(q=list(qR))]))
    fake.plan_detach_transfer = plan_detach_transfer
    seg, r = transfer(fake, tmp_path)
    assert seg['stage'] == 'detach_transfer' and fake.planned == [] and len(merged) == 1
    assert merged[0][1].startswith('detach-transfer-region-') and merged[0][0] == fake.point_of(r['q_release'])


def merged_plan():
    s = cs.settings(dict(cycle_structure=MERGED)); q0 = [0.]*6; qr = [.5, .1, .1, .1, .1, .1]
    ends = [[.01]*6, [.02]*6, qr, q0]; segments, start = [], q0
    for stage, end in zip(cs.stages(s), ends):
        segments.append(dict(stage=stage, package=dict(prepared=dict(points=[dict(q=list(start)), dict(q=list(end))]))))
        start = end
    release = dict(RELEASE, q_release=qr, evidence=dict(check=dict(valid=True)))
    return dict(full_path_validated=True, segments=segments, q_start=q0, q_release=qr, cycle_structure=s, release_pose=release)


CONFIG = dict(grip_below_kpa=-60., hold_below_kpa=-30., release_above_kpa=-10., grip_dwell_s=1., release_dwell_s=1.,
              grip_timeout_s=3., release_timeout_s=3., max_age_s=3.)


def grip(c, clock, robot, vacuum):
    c.start(); robot.finish(); c.tick(); robot.finish(); c.tick()
    vacuum.kpa = -65; clock.step(); vacuum.stamp = clock(); c.tick(); clock.step(1.1); c.tick(); vacuum.stamp = clock(); c.tick()


def test_cycle_runs_detach_and_transfer_as_one_movement_then_releases():
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock)
    c = Cycle(robot, vacuum, CONFIG, lambda **e: None, lambda *a: None, lambda *a: None, clock)
    c.ready('t', merged_plan()); grip(c, clock, robot, vacuum)
    assert c.state == 'DETACH_TRANSFER_LOADED' and len(robot.calls) == 3
    robot.finish(); vacuum.stamp = None; c.tick(); assert c.state == 'RELEASE'
    vacuum.kpa = 0; clock.step(); c.tick(); clock.step(1.01); c.tick()
    assert c.state == 'RETURN_EMPTY' and c.release_confirmed
    robot.finish(); c.tick()
    assert c.state == 'COMPLETE' and len(robot.calls) == 4
    bad = merged_plan(); bad['segments'][2]['package']['prepared']['points'][-1]['q'] = [.4]*6
    with pytest.raises(ValueError, match='TRANSFER_NOT_AT_Q_RELEASE'):
        Cycle(Robot(clock), Vacuum(clock), {}, lambda **e: None, lambda *a: None, lambda *a: None, clock).ready('t', bad)


def test_pressure_loss_during_the_one_loaded_segment_stops_it():
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock)
    c = Cycle(robot, vacuum, CONFIG, lambda **e: None, lambda *a: None, lambda *a: None, clock)
    c.ready('t', merged_plan()); grip(c, clock, robot, vacuum)
    assert c.state == 'DETACH_TRANSFER_LOADED'
    vacuum.kpa = -20.; clock.step(); vacuum.stamp = clock(); c.tick()
    assert c.state == 'STOPPING' and 'GRIPPER_PRESSURE_LOST' in c.reason


def test_holding_capacity_uses_the_executed_loaded_segment_only(monkeypatch):
    monkeypatch.setattr(hc, 'tcp_batch', lambda model, states: np.asarray(states, float))
    seg = lambda stage, n: dict(stage=stage, prepared=dict(points=[dict(t=.1*k, q=[float(k)]*6) for k in range(n)]))
    poses, times = hc.sent_poses(dict(extraction=seg('detach', 5), returning=seg('detach_transfer', 9)), None)
    assert len(poses) == 9 and np.isclose(times[-1], .8)
    poses, times = hc.sent_poses(dict(extraction=seg('detach', 5), returning=seg('transfer', 9)), None)
    assert len(poses) == 13


def test_playback_carries_the_carton_through_the_one_segment():
    from test_single_carton_scene_motion import Model, segment, Q0, QP, QC, QD, QR as R
    attachment = np.eye(4); attachment[:3, 3] = [0, 0, -.2]; rest = np.eye(4); rest[:3, 3] = [.5, 0, -.2]
    plan = dict(segments=[segment('approach', Q0, QP, 4.), segment('contact', QP, QC, 1.), segment('detach_transfer', QC, R, 6.),
                          segment('return_empty', R, Q0, 5.)], q_start=Q0,
                target=dict(id='box-7', detection_index=7, pose=rest.tolist(), size_m=[.2, .15, .1]),
                binding=dict(physical_cycle=dict(attachment=attachment.tolist())))
    t = M.PlanTimeline(plan, Model())
    assert [e['kind'] for e in t.entries] == ['move', 'move', 'vacuum', 'move', 'release', 'move']
    assert t.carton_pose(8.)[0] == 'carried' and t.carton_pose(t.total)[0] == 'released'
    assert M.MOVEMENT_STAGE['DETACH_TRANSFER_LOADED'] == 'detach_transfer' and 'DETACH_TRANSFER_LOADED' in M.CARRY_STATES
