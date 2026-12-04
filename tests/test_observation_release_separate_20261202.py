"""OBSERVATION_RELEASE_SEPARATE, the release region, the two straight detach
profiles, via blending and approach vias off (user decisions 2026-12-02:
"观测位和释放位分开 ... 回观测位", "释放点沿皮带前移", "同意脱垛直线多拉出 6–10 cm",
"关掉圆角过渡", "释放位置可以不固定，在当前区域内就行"). Offline only."""
from types import SimpleNamespace

import numpy as np
import pytest

from test_single_carton_cycle import Clock, Robot, Vacuum
from test_continuous_job import FakeManager, frame, config as job_config, run
from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.single_carton import cycle_structure as cs
from unloading_sim.workbench.single_carton import release_pose as rp
from unloading_sim.workbench.single_carton.cycle import Cycle
from unloading_sim.workbench.single_carton.planner import (SinglePlanner, SegmentRejected, detach_outward_clearances,
                                                           observation_cycle)
from unloading_sim.workbench.single_carton import optimization_defaults as od
from unloading_sim.workbench.single_carton import via_blend

POLICY = dict(mode=cs.OBSERVATION_MODE, basis='USER_DECISION_2026_12_02 test')
REGION = dict(x_m=[-0.16, -0.04], y_m=[-0.32, -0.28], step_m=0.02, basis='test region')
RELEASE = dict(mode=rp.MODE, basis='test', position_xy_m=[-0.10, -0.30], start_height_m=0.20, position_basis='test',
               position_region=REGION)


def test_observation_mode_settings_and_plan_round_trip():
    s = cs.settings(dict(cycle_structure=POLICY))
    assert s['mode'] == cs.OBSERVATION_MODE and s['transfer_j1'] is None and s['return_j1'] is None
    assert s['stages'] == list(cs.SEPARATE_STAGES) and cs.release_from_pose(s) and not cs.release_from_pose(None)
    assert cs.from_plan(s) == s
    with pytest.raises(ValueError, match='UNKNOWN_FIELDS'):
        cs.settings(dict(cycle_structure=dict(POLICY, release_j1_offset_deg=-180)))
    with pytest.raises(ValueError, match='BASIS'):
        cs.settings(dict(cycle_structure=dict(mode=cs.OBSERVATION_MODE)))
    with pytest.raises(ValueError, match='TRANSFER_J1'):
        cs.settings(dict(cycle_structure=dict(POLICY, transfer_j1='LEFT')))
    with pytest.raises(ValueError, match='RELEASE_POSE_POLICY'):
        cs.release_q(s, [0.] * 6)
    # No direction configured: no J1 check (a direct PTP is monotone anyway).
    assert cs.goal_violation(s, 'transfer_j1', [1.] + [0.] * 5, [0.] * 6) is None
    assert cs.path_violation(s, 'return_j1', [[0.] * 6, [1.] + [0.] * 5, [0.] * 6]) is None
    ccw = cs.settings(dict(cycle_structure=dict(POLICY, return_j1='COUNTERCLOCKWISE')))
    assert cs.goal_violation(ccw, 'return_j1', [1.] + [0.] * 5, [0.] * 6)['reason'] == 'J1_GOAL_AGAINST_DIRECTION'
    assert cs.from_plan(ccw) == ccw


def test_release_region_policy_and_point_order():
    c = dict(cycle_structure=POLICY, release_pose=RELEASE)
    assert rp.policy(c)['position_region'] == REGION
    points = rp.region_points(RELEASE)
    assert points[0] == (-0.10, -0.30) and len(points) == 21 and len(set(points)) == 21
    d = [round(float(np.hypot(x + .10, y + .30)), 9) for x, y in points]
    assert d == sorted(d)                                              # nearest the configured point first
    assert all(-0.16 - 1e-9 <= x <= -0.04 + 1e-9 and -0.32 - 1e-9 <= y <= -0.28 + 1e-9 for x, y in points)
    assert rp.region_points({k: v for k, v in RELEASE.items() if k != 'position_region'}) == [(-0.10, -0.30)]
    for bad, error in ((dict(RELEASE, position_xy_m=[0.07, -0.30]), 'CONTAIN'),
                       (dict(RELEASE, position_region=dict(REGION, step_m=0.5)), 'STEP'),
                       (dict(RELEASE, position_region=dict(REGION, x_m=[0.1, -0.1])), 'X_M'),
                       (dict(RELEASE, position_region=dict(REGION, basis='')), 'REGION_INVALID'),
                       (dict(RELEASE, j1='SAME_AS_START', j1_basis='b'), 'J1_FROM_THE_POINT')):
        with pytest.raises(ValueError, match=error):
            rp.policy(dict(cycle_structure=POLICY, release_pose=bad))
    # The region needs the separated cycle; START_RELEASE_SEPARATE still refuses release_pose.
    with pytest.raises(ValueError, match='REGION_REQUIRES'):
        rp.policy(dict(release_pose=RELEASE))
    legacy = dict(mode=cs.MODE, release_j1_offset_deg=-180., transfer_j1='CLOCKWISE', return_j1='COUNTERCLOCKWISE', basis='b')
    with pytest.raises(ValueError, match='FOUR_SEGMENT'):
        rp.policy(dict(cycle_structure=legacy, release_pose={k: v for k, v in RELEASE.items() if k != 'position_region'}))


def test_detach_profiles_ten_then_six_centimetres_and_defaults_off():
    assert od.CANDIDATES['detach_outward_clearance_m'] == [.06, .10]
    assert detach_outward_clearances(dict(detach_outward_clearance_m=od.CANDIDATES['detach_outward_clearance_m'])) == [.06, .10]
    assert detach_outward_clearances(dict(detach_outward_clearance_m=.02)) == [.02]
    P = np.eye(4); P[:3, 3] = [-.7, 0, .35]
    box = dict(size_m=[.2, .13, .11], pose=P.tolist(), corners_m=[[-.8, -.065, .295], [-.6, .065, .405]])
    goals = dict(SinglePlanner.detach_goals(np.eye(4), box, dict(face=dict(normal=[1., 0, 0])), .10, [.06]))
    assert abs(goals['OUTWARD'][0, 3] - .30) < 1e-12 and abs(goals['OUTWARD_060MM'][0, 3] - .26) < 1e-12
    fake = SimpleNamespace(site=dict(detach_profile_policy=od.CANDIDATES['detach_profile_policy'], detach_outward_clearance_m=[.10, .06]),
                           detach_goals=SinglePlanner.detach_goals)
    names = [n for n, _ in SinglePlanner.allowed_detach_goals(fake, np.eye(4), box, dict(face=dict(normal=[1., 0, 0])))]
    assert names == ['OUTWARD', 'OUTWARD_060MM']                      # front face: straight lines only, 10 cm first
    # "关掉圆角过渡" and no two-leg approach unless configured.
    assert via_blend.policy({}) is None and od.CANDIDATES['approach_via_point']['mode'] == 'DISABLED'


class FakeRegionPlanner:
    """The collaborators region_transfer calls, scripted per release point."""

    def __init__(self, blocked=(), minimum=(), plan_fails=()):
        self.release_policy = dict(RELEASE)
        self.release_evidence = dict(lowered_by_m=0., branch_options=[])
        self.q_release = [1., 0, 0, 0, 0, 0]
        self.cycle_policy = cs.settings(dict(cycle_structure=POLICY))
        self.posture_policy = None
        self.coordinate_model = SimpleNamespace(tcp=lambda q: np.eye(4))
        self.blocked, self.minimum, self.plan_fails = set(blocked), set(minimum), set(plan_fails)
        self.lines, self.planned, self.evidence = [], [], {}

    def point_of(self, q):
        return (round(float(q[1]), 6), round(float(q[2]), 6))

    def return_goal(self, q):
        return np.asarray(q, float).copy()

    def region_release_option(self, point, qe, seeds, T, drop, sub, tag, cancelled=None, client=None):
        return np.array([1., point[0], point[1], 0, 0, 0]), np.eye(4), dict(valid=True, lowered_by_m=0.)

    def release_check(self, q, attachment, box, world):
        return dict(pose=np.eye(4).tolist())

    def context(self, q, world, box, candidate, stage, attachment=None, supports=()):
        return dict(stage=stage, q_start=list(q), world=world)

    def native_call(self, request, folder, name, timeout, cancelled=None, client=None):
        return dict(native_valid=True, legacy_intersection_valid=True)

    def loaded_return_record_only(self, stage):
        return False

    def joint_line_check(self, context, a, b, folder, name, cancelled=None, client=None):
        self.lines.append(name)
        bad = context['stage'] == 'transfer' and self.point_of(b) in self.blocked
        return dict(clear=not bad, conclusion='PASS' if not bad else 'REJECTED',
                    failure=None if not bad else dict(pair=['carton', 'site_layout_layout_part_072']))

    def payload_layout_verdict(self, prepared, context):
        return None

    def endpoint_ik(self, pose, seeds, folder, name, cancelled=None, q_reference=None, client=None):
        return [list(seeds[0])], []

    def check_j1_direction(self, segment, key):
        pass

    def plan(self, context, goal, stage, scale, sub, progress, linear=False, cancelled=None, record=None, client=None):
        point = self.point_of(goal)
        self.planned.append(point)
        if point in self.plan_fails:
            raise SegmentRejected(stage, stage + ':PLANNING_FAILED_TEST')
        layout = dict(status='MINIMUM_ONLY' if point in self.minimum else 'PREFERRED')
        return dict(stage=stage, planner=dict(loaded_payload_layout_clearance=layout), prepared=dict(points=[dict(q=list(goal))]))

    def plan_empty_return(self, q, world, box, candidate, r, sub, progress, cancelled, plan, scale):
        return dict(withdrawal='W', empty_return='E', point=r['q_release'])

    def write_evidence(self, path, value, name, **options):
        self.evidence[path.name] = value


def transfer(fake, tmp_path, tried=(), clients=None):
    pre = np.eye(4); pre[0, 3] = .06
    candidate = dict(tcp_pose=np.eye(4).tolist(), precontact_pose=pre.tolist(),
                     face=dict(normal=[1., 0, 0], center_m=[0., 0, 0], u=[0., 1, 0], v=[0., 0, 1]))
    box = dict(id='b', pose=np.eye(4).tolist(), size_m=[.1, .1, .1], corners_m=[[0., 0, 0]] * 8)
    floor = np.eye(4); floor[2, 3] = -1.
    world = [dict(id='b', pose=np.eye(4).tolist(), size=[.1, .1, .1], category='carton'),
             dict(id='floor', pose=floor.tolist(), size=[4., 4., .02], category='workspace_boundary')]
    r = dict(attachment=np.eye(4), actual=np.eye(4), rejected=[], region_tried=list(tried))
    seg = SinglePlanner.region_transfer(fake, [0.] * 6, [0.] * 6, r, 'OUTWARD', world, box, candidate, tmp_path,
                                        lambda text: None, None, fake.plan, 1., None, [], clients=clients)
    return seg, r


def test_region_transfer_takes_the_first_point_whose_direct_lines_pass(tmp_path):
    fake = FakeRegionPlanner(blocked={(-0.10, -0.30)})
    seg, r = transfer(fake, tmp_path)
    second = rp.region_points(RELEASE)[1]
    assert seg is not None and r['release_region']['chosen']['point'] == list(second)
    assert fake.planned == [second]                                     # the blocked point was never planned
    assert r['region_tried'][0]['point'] == [-0.10, -0.30] and 'TRANSFER_LINE' in r['region_tried'][0]['reason']
    assert r['q_release'][1:3] == list(second) and r['empty']['withdrawal'] == 'W'
    assert fake.evidence['release-region-outward.json']['result'] == 'CHOSEN'
    assert seg['planner']['release_region']['order'] == 1


def test_region_transfer_prefers_a_preferred_clearance_and_skips_tried_points(tmp_path):
    first, second = rp.region_points(RELEASE)[:2]
    fake = FakeRegionPlanner(minimum={first})
    seg, r = transfer(fake, tmp_path)
    assert r['release_region']['chosen']['point'] == list(second) and fake.planned == [first, second]
    # After an audit rejection of the chosen point (replan_after) the next one is tried.
    fake = FakeRegionPlanner()
    seg, r = transfer(fake, tmp_path, tried=[dict(profile='OUTWARD', point=list(first), reason='AUDIT')])
    assert r['release_region']['chosen']['point'] == list(second)


def test_region_transfer_uses_the_minimum_fallback_only_when_no_point_reaches_preferred(tmp_path):
    points = rp.region_points(RELEASE)
    fake = FakeRegionPlanner(minimum={points[0]}, plan_fails=set(points[1:]))
    seg, r = transfer(fake, tmp_path)
    assert r['release_region']['chosen']['point'] == list(points[0])
    assert seg['planner']['loaded_payload_layout_clearance']['used_as'] == 'MINIMUM_FALLBACK_AFTER_ALL_POINTS_FAILED_PREFERRED'
    fake = FakeRegionPlanner(blocked=set(points))
    seg, r = transfer(fake, tmp_path)
    assert seg is None and 'NO_RELEASE_REGION_POINT_PASSED' in r['rejected'][0]['reason'] and len(r['region_tried']) == 21


def test_audit_rejection_of_transfer_or_empty_return_moves_to_the_next_point():
    fake = SimpleNamespace(site={}, cycle_policy=cs.settings(dict(cycle_structure=POLICY)))
    assert observation_cycle(fake)
    planned = dict(profile='OUTWARD', rejected=[], empty='E', region_tried=[],
                   release_region=dict(chosen=dict(point=[-0.1, -0.3])))
    for stage in ('transfer', 'withdraw', 'return_empty'):
        out = SinglePlanner.replan_after(fake, planned, SegmentRejected(stage, stage + ':SENT_PATH_REJECTED:x'))
        assert out['region_tried'] == [dict(profile='OUTWARD', point=[-0.1, -0.3], reason='AUDIT:' + stage + ':SENT_PATH_REJECTED:x')]
        assert 'empty' not in out and 'release_region' not in out
    with pytest.raises(SegmentRejected):
        SinglePlanner.replan_after(fake, planned, SegmentRejected('contact', 'contact:SENT_PATH_REJECTED'))


def observation_plan():
    s = cs.settings(dict(cycle_structure=POLICY)); q0 = [0.] * 6; qr = [.5, .1, .1, .1, .1, .1]
    ends = [[.01] * 6, [.02] * 6, [.03] * 6, qr, [qr[0]] + [.2] * 5, q0]
    segments, start = [], q0
    for stage, end in zip(cs.SEPARATE_STAGES, ends):
        segments.append(dict(stage=stage, package=dict(prepared=dict(points=[dict(q=list(start)), dict(q=list(end))]))))
        start = end
    release = dict(RELEASE, q_release=qr, evidence=dict(check=dict(valid=True)))
    return dict(full_path_validated=True, segments=segments, q_start=q0, q_release=qr, cycle_structure=s, release_pose=release)


def make_cycle():
    clock = Clock()
    return Cycle(Robot(clock), Vacuum(clock), {}, lambda **e: None, lambda *a: None, lambda *a: None, clock)


def test_cycle_ready_takes_the_planned_release_and_returns_to_q_start():
    c = make_cycle(); plan = observation_plan(); c.ready('t', plan)
    assert c.movements == cs.SEPARATE_MOVEMENTS and np.allclose(c.release_q(), plan['q_release'])
    for mutate, error in ((lambda p: p['release_pose'].update(q_release=[0.] * 6), 'Q_RELEASE_MISMATCH'),
                          (lambda p: p['release_pose']['evidence'].update(check=dict(valid=False)), 'FK_NOT_VERIFIED'),
                          (lambda p: p['segments'][3]['package']['prepared']['points'][-1].update(q=[.4] * 6), 'TRANSFER_NOT_AT_Q_RELEASE'),
                          (lambda p: p['segments'][5]['package']['prepared']['points'][-1].update(q=[.3] * 6), 'RETURN_NOT_Q_START')):
        plan = observation_plan(); mutate(plan); c = make_cycle()
        with pytest.raises(ValueError, match=error):
            c.ready('t', plan)


def test_job_expects_the_next_round_back_at_the_observation_start(tmp_path):
    """A separated cycle ends at its q_start: round 2 must start there, not at q_release."""
    import test_continuous_job as T
    m = FakeManager([frame(0, 1), frame(1)], q_offsets={2: 0.5})
    T.FakeCycle.release_q = lambda self: np.array([0.5, 0, 0, 0, 0, 0])
    T.FakeCycle.q_release = np.array([0.5, 0, 0, 0, 0, 0])
    try:
        status = run(J.ContinuousJob(m, job_config(tmp_path)))
    finally:
        del T.FakeCycle.release_q, T.FakeCycle.q_release
    assert status['end']['reason'] == 'START_MOVED'


def test_batched_fk_of_the_payload_clearance_equals_the_coordinate_model():
    from unloading_sim.workbench.single_carton import posture
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.ui import ROOT, URDF, URDF_SHA
    c = load(ROOT / 'configs/workbench/single_carton.example.json', code_defaults=False)
    i = Installation.load(c['execution']['installation']); model = CoordinateModel(URDF, URDF_SHA, i.world_from_base, i.tool)
    policy = posture.bind(dict(c, posture_preference=c.get('posture_preference') or dict(
        mode='SOFT_LINK_DIRECTIONS', upper_up_weight=1., forearm_horizontal_weight=1., joint_travel_weight=.05, basis='test')), model)
    rng = np.random.default_rng(1)
    Q = rng.uniform(-1.5, 1.5, (20, 6))
    batched = posture._batch_transforms(policy, Q)['link_6']
    for q, B in zip(Q, batched):
        assert np.allclose(B, model.frames(q)['link_6'], atol=1e-12)


def test_parallel_screen_on_lane_clients_gives_the_sequential_choice(tmp_path):
    points = rp.region_points(RELEASE)
    blocked = set(points[:4]) | {points[5]}
    seq = transfer(FakeRegionPlanner(blocked=blocked), tmp_path)[1]
    par_fake = FakeRegionPlanner(blocked=blocked)
    par = transfer(par_fake, tmp_path, clients=['a', 'b', 'c'])[1]
    assert par['release_region']['chosen']['point'] == seq['release_region']['chosen']['point'] == list(points[4])
    assert par['release_region']['workers'] == 3 and len(par['release_region']['screened']) == 5   # 1 alone, then 3 + 1 up to the chosen one
    assert [t['point'] for t in par['region_tried']] == [list(p) for p in points[:4]] and par_fake.planned == [points[4]]


def test_a_failed_detach_audit_ends_the_profile_before_any_point_is_planned(tmp_path):
    from unloading_sim.workbench.single_carton.planner import DetachAuditRejected
    fake = FakeRegionPlanner(blocked=set(rp.region_points(RELEASE)[:2]))
    extraction = dict(stage='detach')
    failed = SegmentRejected('detach', 'detach:SENT_PATH_REJECTED:support')
    fake.segment_audit_rejection = lambda segment: failed if segment is extraction else None
    candidate = dict(tcp_pose=np.eye(4).tolist(), precontact_pose=np.eye(4).tolist(),
                     face=dict(normal=[1., 0, 0], center_m=[0., 0, 0], u=[0., 1, 0], v=[0., 0, 1]))
    r = dict(attachment=np.eye(4), actual=np.eye(4), rejected=[], region_tried=[])
    with pytest.raises(DetachAuditRejected) as raised:
        SinglePlanner.region_transfer(fake, [0.] * 6, [0.] * 6, r, 'OUTWARD', [], dict(id='b'), candidate, tmp_path,
                                      lambda text: None, None, fake.plan, 1., None, [], extraction=extraction)
    assert raised.value.error is failed and fake.planned == [] and fake.lines == []
    # Audit still running (None): the screen goes on as before.
    fake.segment_audit_rejection = lambda segment: None
    seg, r = transfer(fake, tmp_path)
    assert seg is not None


PRECHECK = dict(mode='BEFORE_RELEASE_REGION', basis='task 2026-12-03 step 5f test')


def test_detach_end_precheck_rejects_the_profile_before_any_point_and_a_pass_changes_nothing(tmp_path):
    """5f: off by default; on, a failing last detach edge ends the profile before the region screen."""
    from unloading_sim.workbench.single_carton.planner import DetachAuditRejected, detach_end_precheck
    assert detach_end_precheck({}) is None and detach_end_precheck(dict(detach_end_precheck=dict(mode='OFF'))) is None
    for bad in (dict(mode='BEFORE_RELEASE_REGION'), dict(mode='EARLY', basis='b'), dict(PRECHECK, extra=1)):
        with pytest.raises(ValueError, match='DETACH_END_PRECHECK'):
            detach_end_precheck(dict(detach_end_precheck=bad))
    extraction = dict(stage='detach', record='detach')
    candidate = dict(tcp_pose=np.eye(4).tolist(), precontact_pose=np.eye(4).tolist(),
                     face=dict(normal=[1., 0, 0], center_m=[0., 0, 0], u=[0., 1, 0], v=[0., 0, 1]))
    failed = SegmentRejected('detach', 'detach:SENT_PATH_REJECTED:support')
    calls = []

    def run(site, verdict):
        fake = FakeRegionPlanner(); fake.site = site
        fake.detach_end_check = lambda seg, folder, cancelled, client: (calls.append(seg), verdict)[1]
        fake.segment_audit_rejection = lambda segment: None
        r = dict(attachment=np.eye(4), actual=np.eye(4), rejected=[], region_tried=[])
        box = dict(id='b', pose=np.eye(4).tolist(), size_m=[.1, .1, .1], corners_m=[[0., 0, 0]] * 8)
        floor = np.eye(4); floor[2, 3] = -1.
        world = [dict(id='b', pose=np.eye(4).tolist(), size=[.1, .1, .1], category='carton'),
                 dict(id='floor', pose=floor.tolist(), size=[4., 4., .02], category='workspace_boundary')]
        return fake, (lambda: SinglePlanner.region_transfer(fake, [0.] * 6, [0.] * 6, r, 'OUTWARD', world, box,
                                                            candidate, tmp_path, lambda text: None, None, fake.plan, 1., None, [],
                                                            extraction=extraction))
    fake, go = run(dict(detach_end_precheck=PRECHECK), failed)
    with pytest.raises(DetachAuditRejected) as raised:
        go()
    assert raised.value.error is failed and calls == [extraction] and fake.planned == [] and fake.lines == []
    fake, go = run(dict(detach_end_precheck=PRECHECK), None)                  # pass: the screen goes on as before
    assert go() is not None and fake.planned
    calls.clear(); fake, go = run({}, failed)                                  # off: never called
    assert go() is not None and calls == []


def test_detach_end_check_is_the_last_chunk_of_the_same_audit(tmp_path):
    """The request is sent_check_chunks' own request for the final edge (same context and audit options)."""
    path = [[0.] * 6, [.1] * 6, [.2] * 6, [.3] * 6]
    context = dict(stage='detach', world=[], single_carton_contact=dict(supports=[dict(id='s')]))
    segment = dict(stage='detach', record='detach', context=context, prepared=dict(collision_path=path, points=[]))
    sent = []
    fake = SimpleNamespace(site=dict(detach_end_precheck=PRECHECK), audit_method=lambda c: 'SAMPLED',
                           enabled=lambda name: False, evidence={})
    fake.sent_check_chunks = lambda seg, folder, count: SinglePlanner.sent_check_chunks(fake, seg, folder, count)
    fake.write_evidence = lambda path, data, kind: fake.evidence.__setitem__(path.name, data)

    def native(reply):
        def call(request, folder, name, timeout, cancelled=None, client=None, **extra):
            sent.append((name, request)); return reply
        return call
    fake.native_call = native(dict(native_valid=True, legacy_intersection_valid=True, path_failure=None))
    assert SinglePlanner.detach_end_check(fake, segment, tmp_path, None, 'w') is None
    _, full = SinglePlanner.sent_check_chunks(fake, segment, tmp_path, 3)
    name, request = sent[0]
    assert request == dict(full[-1][3], probe_path=path[-2:]) and request['probe_path'] == full[-1][3]['probe_path'][-2:]
    assert name == 'detach-end-precheck-sent' and fake.evidence['detach-end-precheck.json']['result'] == 'PASS'
    fake.native_call = native(dict(native_valid=True, legacy_intersection_valid=True,
                                   path_failure=dict(edge=0, reason='SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION', support='s')))
    error = SinglePlanner.detach_end_check(fake, segment, tmp_path, None, 'w')
    assert error.stage == 'detach' and 'SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION' in str(error)
    assert "'edge_in_path': 2" in str(error) and fake.evidence['detach-end-precheck.json']['result'] == 'REJECTED'


NO_WITHDRAW = dict(POLICY, withdraw='NONE', withdraw_basis='USER_DECISION_2026_12_02 "去掉退离6cm" test')


def test_no_withdraw_is_a_five_segment_cycle_validated_and_round_tripped():
    s = cs.settings(dict(cycle_structure=NO_WITHDRAW))
    assert cs.stages(s) == cs.NO_WITHDRAW_STAGES and not cs.withdraws(s) and cs.withdraws(cs.settings(dict(cycle_structure=POLICY)))
    assert cs.movements(s) == ('APPROACH', 'CONTACT', 'DETACH', 'TRANSFER_LOADED', 'RETURN_EMPTY')
    assert cs.from_plan(s) == s
    with pytest.raises(ValueError, match='WITHDRAW_BASIS'):
        cs.settings(dict(cycle_structure=dict(POLICY, withdraw='NONE')))
    with pytest.raises(ValueError, match='WITHDRAW'):
        cs.settings(dict(cycle_structure=dict(POLICY, withdraw='SOMETIMES', withdraw_basis='b')))
    # START_RELEASE_SEPARATE keeps its six segments.
    legacy = dict(mode=cs.MODE, release_j1_offset_deg=-180., transfer_j1='CLOCKWISE', return_j1='COUNTERCLOCKWISE', basis='b')
    assert cs.stages(cs.settings(dict(cycle_structure=legacy))) == cs.SEPARATE_STAGES


def no_withdraw_plan():
    plan = observation_plan(); s = cs.settings(dict(cycle_structure=NO_WITHDRAW))
    segments = [x for x in plan['segments'] if x['stage'] != 'withdraw']
    segments[4]['package']['prepared']['points'][0]['q'] = list(plan['q_release'])
    return dict(plan, segments=segments, cycle_structure=s)


def test_cycle_releases_then_returns_empty_without_a_withdraw():
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock); records = []
    config = dict(grip_below_kpa=-60., hold_below_kpa=-30., release_above_kpa=-10., grip_dwell_s=1., release_dwell_s=1.,
                  grip_timeout_s=3., release_timeout_s=3., max_age_s=3.)
    c = Cycle(robot, vacuum, config, lambda **e: records.append(e), lambda *a: None, lambda *a: None, clock)
    plan = no_withdraw_plan(); c.ready('t', plan)
    c.start(); robot.finish(); c.tick(); robot.finish(); c.tick()
    vacuum.kpa = -65; clock.step(); vacuum.stamp = clock(); c.tick(); clock.step(1.1); c.tick(); vacuum.stamp = clock(); c.tick()
    robot.finish(); c.tick(); assert c.state == 'TRANSFER_LOADED'
    robot.finish(); vacuum.stamp = None; c.tick(); assert c.state == 'RELEASE'
    vacuum.kpa = 0; clock.step(); c.tick(); clock.step(1.01); c.tick()
    assert c.state == 'RETURN_EMPTY' and c.release_confirmed                 # no WITHDRAW_EMPTY in between
    robot.finish(); c.tick()
    assert c.state == 'COMPLETE' and len(robot.calls) == 5
    bad = no_withdraw_plan(); bad['segments'][4]['package']['prepared']['points'][0]['q'] = [.9] * 6
    with pytest.raises(ValueError, match='DISCONTINUOUS'):
        make_cycle().ready('t', bad)


def test_region_screen_without_withdraw_checks_the_return_from_the_release_pose(tmp_path):
    fake = FakeRegionPlanner(); fake.cycle_policy = cs.settings(dict(cycle_structure=NO_WITHDRAW))
    called = []
    fake.endpoint_ik = lambda *a, **k: called.append(a[3]) or ([], [])         # a withdraw IK would fail the point
    seg, r = transfer(fake, tmp_path)
    assert seg is not None and called == [] and r['release_region']['chosen']['order'] == 0
    assert any('release-region-return-line' in name for name in fake.lines)


def test_released_carton_lands_straight_down_on_the_highest_surface_below():
    P = np.eye(4); P[:3, 3] = [0., 0., 0.5]
    tilt = np.eye(4); c, s = np.cos(np.radians(20)), np.sin(np.radians(20))
    tilt[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]; tilt[:3, 3] = [0., 0., 0.]       # inclined plate under the carton
    world = [dict(id='floor', pose=np.eye(4).tolist(), size=[4., 4., .02]),
             dict(id='belt', pose=tilt.tolist(), size=[1., 1., .1]),
             dict(id='beside', pose=(np.eye(4) + np.diag([0, 0, 0, 0])).tolist(), size=[.01, .01, .01]),
             dict(id='target', pose=P.tolist(), size=[.2, .2, .2])]
    world[2]['pose'][0][3] = 2.0                                                         # far away: not under the footprint
    Q, e = cs.landing_pose(P, [.2, .2, .2], world, exclude={'target'})
    # highest point of the inclined plate under the footprint: the +x... corner rises by x*tan(20) + its half thickness
    expected_top = max(cs._vertical_line_top(world[1], x, y) for x in (-.1, .1) for y in (-.1, .1))
    assert e['support_id'] == 'belt' and abs((Q[2, 3] - .1) - expected_top) < 1e-9 and np.allclose(Q[:3, :3], P[:3, :3])
    assert e['drop_m'] > 0 and np.allclose(Q[:2, 3], P[:2, 3])


RETURN_OBS = dict(NO_WITHDRAW, return_to='OBSERVATION_START_KEEP_J1',
                  return_to_basis='USER_DECISION_2026_12_02 "启动时的姿态以及J1的角度，都是我手动的" test')
OBS_DEG = [92.4, 60.0, -110.0, 30.0, 90.0, -87.3]


def test_return_to_observation_arm_keeps_the_start_j1():
    s = cs.settings(dict(cycle_structure=RETURN_OBS))
    assert cs.returns_to_observation(s) and not cs.returns_to_observation(cs.settings(dict(cycle_structure=POLICY)))
    assert cs.from_plan(s) == s
    with pytest.raises(ValueError, match='RETURN_TO_BASIS'):
        cs.settings(dict(cycle_structure=dict(POLICY, return_to='OBSERVATION_START_KEEP_J1')))
    with pytest.raises(ValueError, match='RETURN_TO'):
        cs.settings(dict(cycle_structure=dict(POLICY, return_to='HOME', return_to_basis='b')))
    rough = np.radians([88.7, 41.3, -122.0, 51.0, 84.0, -95.0])          # hand-placed: every joint off
    goal = cs.observation_return(rough, OBS_DEG)
    assert goal[0] == rough[0] and np.allclose(np.degrees(goal[1:]), OBS_DEG[1:])
    with pytest.raises(ValueError, match='OUTSIDE_JOINT_LIMITS'):
        cs.observation_return(rough, OBS_DEG, [-1.] * 6, [1.] * 6)


def observation_return_plan(rough_deg=(88.7, 41.3, -122.0, 51.0, 84.0, -95.0)):
    s = cs.settings(dict(cycle_structure=RETURN_OBS)); q0 = np.radians(rough_deg).tolist()
    goal = cs.observation_return(q0, OBS_DEG).tolist(); qr = [.5, .1, .1, .1, .1, .1]
    ends = [[.01] * 6, [.02] * 6, [.03] * 6, qr, goal]
    segments, start = [], q0
    for stage, end in zip(cs.NO_WITHDRAW_STAGES, ends):
        segments.append(dict(stage=stage, package=dict(prepared=dict(points=[dict(q=list(start)), dict(q=list(end))]))))
        start = end
    release = dict(RELEASE, q_release=qr, evidence=dict(check=dict(valid=True)))
    return dict(full_path_validated=True, segments=segments, q_start=q0, q_release=qr, cycle_structure=s, release_pose=release,
                q_return=goal, observation_return=dict(rule='OBSERVATION_START_ARM_WITH_Q_START_J1', observation_start_q_deg=OBS_DEG))


def test_cycle_from_a_rough_start_ends_at_the_observation_arm():
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock)
    config = dict(grip_below_kpa=-60., hold_below_kpa=-30., release_above_kpa=-10., grip_dwell_s=1., release_dwell_s=1.,
                  grip_timeout_s=3., release_timeout_s=3., max_age_s=3.)
    c = Cycle(robot, vacuum, config, lambda **e: None, lambda *a: None, lambda *a: None, clock)
    plan = observation_return_plan(); c.ready('t', plan); robot.q = list(plan['q_start'])
    assert np.allclose(c.end_q(), plan['q_return'])
    c.start(); robot.finish(); c.tick(); robot.finish(); c.tick()
    vacuum.kpa = -65; clock.step(); vacuum.stamp = clock(); c.tick(); clock.step(1.1); c.tick(); vacuum.stamp = clock(); c.tick()
    robot.finish(); c.tick(); robot.finish(); vacuum.stamp = None; c.tick()
    vacuum.kpa = 0; clock.step(); c.tick(); clock.step(1.01); c.tick(); assert c.state == 'RETURN_EMPTY'
    robot.finish(); c.tick(); assert c.state == 'COMPLETE'                    # arrival judged at q_return, not the rough start
    for mutate, error in ((lambda p: p.update(q_return=p['q_start']), 'Q_RETURN_NOT_OBSERVATION_ARM'),
                          (lambda p: p.pop('observation_return'), 'OBSERVATION_RETURN_NOT_RECORDED'),
                          (lambda p: p['segments'][4]['package']['prepared']['points'][-1].update(q=p['q_start']), 'RETURN_NOT_Q_RETURN')):
        bad = observation_return_plan(); mutate(bad)
        with pytest.raises(ValueError, match=error):
            make_cycle().ready('t', bad)


def test_job_expects_round_two_at_the_observation_arm_not_the_rough_start(tmp_path):
    import test_continuous_job as T
    m = FakeManager([frame(0, 1), frame(1)], q_offsets={2: 0.3})          # round 2 observed elsewhere than round 1
    T.FakeCycle.end_q = lambda self: np.array([0.3, 0, 0, 0, 0, 0])      # where round 1 planned to end
    try:
        status = run(J.ContinuousJob(m, job_config(tmp_path)))
    finally:
        del T.FakeCycle.end_q
    assert status['end']['reason'] != 'START_MOVED' and m.executed == 2


def test_return_goal_and_region_screen_use_the_observation_arm(tmp_path):
    from unloading_sim.workbench.controlled.trajectory import Limits
    fake = FakeRegionPlanner(); fake.cycle_policy = cs.settings(dict(cycle_structure=RETURN_OBS))
    fake.site = dict(observation_start=dict(q_deg=OBS_DEG, basis='test'))
    fake.limits = Limits((-4.,) * 6, (4.,) * 6, (.1,) * 6, (.2,) * 6)
    fake.return_goal = lambda q: SinglePlanner.return_goal(fake, q)
    goals = []
    orig = fake.joint_line_check
    fake.joint_line_check = lambda ctx, a, b, *x, **k: (goals.append((ctx['stage'], np.asarray(b, float))), orig(ctx, a, b, *x, **k))[1]
    seg, r = transfer(fake, tmp_path)
    back = [g for stage, g in goals if stage == 'return_empty']
    assert back and np.allclose(np.degrees(back[0][1:]), OBS_DEG[1:]) and back[0][0] == 0.
