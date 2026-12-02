"""User review of the face-unloading simulation, 2026-11-28: standing cup array with
one sideways placement toward the robot, no reach-over posture on any segment
(also not through a pose-goal approach), straight front-face detach only, and
the wrist-cluster option. Literal geometry, fake planner stubs; no feasibility
or timing claim."""
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import posture
from unloading_sim.workbench.single_carton import optimization_defaults as D
from unloading_sim.workbench.single_carton.config import load, issues
from unloading_sim.workbench.single_carton.geometry import contact_candidates, contact_search_settings, transform

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT/'configs/workbench/single_carton.example.json'
BASIS = 'USER_DECISION_2026_11_28_TEST'
# Simulated carton front face: 130 mm wide (base Y) x 110 mm high, centre of column C5.
FACE_C5 = (-0.5076, 0.1355, 0.476)
GAP = 0.0095


def tool():
    return json.loads((ROOT/'configs/local/eco65_desktop/tool.json').read_text())


def face(centre, half=(0.065, 0.055)):
    uu, vv = np.meshgrid(np.arange(-half[0]+.001, half[0], .002), np.arange(-half[1]+.001, half[1], .002))
    return dict(observed=True, center_m=list(centre), normal=[1., 0., 0.], u=[0., 1., 0.], v=[0., 0., 1.],
                size_m=[2*half[0], 2*half[1]], support_radius_m=.002, support_points_uv_m=np.c_[uu.ravel(), vv.ravel()].tolist())


def search(mode='FACE_CENTER_LONG_SIDE_ALONG_BASE_Z', side='+Z', shift='LATERAL_TOWARD_ROBOT_MAX'):
    single = dict(mode=mode, long_side_toward=side, basis=BASIS, vertical_placement='LOWER_TWO_ROWS_ON_FACE',
                  vertical_placement_basis=BASIS, in_face_shift=shift, in_face_shift_basis=BASIS)
    return dict(reference_face_roll_deg=90, j6_rotation_deg=180, lift_offsets_m=[0.0], max_candidates=1, precontact_m=.06,
                basis=BASIS, single_contact=single)


def topology():
    return load(EXAMPLE, code_defaults=False)['topology']


def full_rings(cand, which):
    T = np.asarray(cand['tcp_pose'])
    return {k: transform(T, np.asarray(v)) for k, v in cand['target_lip_rings_tcp'].items() if k in which}


def on_face(points, centre, half, margin=.003):
    d = np.asarray(points)-np.asarray(centre)
    return bool(np.all(abs(d[:, 1]) <= half[0]-margin+1e-9) and np.all(abs(d[:, 2]) <= half[1]-margin+1e-9))


def test_standing_array_one_contact_lower_two_rows_toward_the_robot():
    """"把吸具竖起来吸一箱（即吸具的长边平行于z轴）" + "吸取点太靠右，可以适当往左挪一点"."""
    box = dict(id='c5', faces=[face(FACE_C5)])
    grid, = contact_candidates(box, tool(), topology(), search(shift='LATERAL_TOWARD_ROBOT'))
    far, = contact_candidates(box, tool(), topology(), search())
    for cand in (grid, far):
        info = cand['contact_search']['single_contact']
        assert np.allclose(info['long_side_world'], [0., 0., 1.]) and info['long_side_from_base_z_deg'] == pytest.approx(0., abs=1e-9)
        assert len(cand['active_ids']) == 4                           # two columns x the two lowest rows
        assert info['up_shift_in_face_m'] == pytest.approx(0.045)      # lower two of four 45 mm rows centred on the face
        T = np.asarray(cand['tcp_pose']); assert np.allclose(T[:3, 2], [-1., 0., 0.])
        assert T[2, 3] == pytest.approx(FACE_C5[2]+0.045)
        rings = np.concatenate(list(full_rings(cand, cand['target_lip_rings_tcp']).values()))
        assert np.ptp(rings[:, 2]) > 0.17 and np.ptp(rings[:, 1]) < 0.132   # long side vertical, 131 mm across
    # Symmetric two-column placement 22.5 mm toward the J1 axis (base -Y here) ...
    assert grid['contact_search']['single_contact']['lateral_shift']['chosen_shift_m'] == pytest.approx(-0.0225)
    # ... and the 1 mm search keeps four seals up to 41 mm toward it (C5: link_3 cleared the side panel only there).
    shift = far['contact_search']['single_contact']['lateral_shift']['chosen_shift_m']
    assert shift == pytest.approx(-0.041)
    assert np.linalg.norm(np.asarray(far['tcp_pose'])[:2, 3]) < np.linalg.norm(np.asarray(grid['tcp_pose'])[:2, 3])


def test_standing_array_never_seals_the_neighbour_but_the_lying_grid_does():
    """"吸具没有对吸盘进行分区 ... 要么一次吸两箱": a passive cup whose whole ring lies on the
    next carton would hold it too (common valve). Neighbours 9.5 mm apart on both sides."""
    half = (0.065, 0.055)
    neighbours = [(FACE_C5[0], FACE_C5[1]+s*(2*half[0]+GAP), FACE_C5[2]) for s in (-1, 1)]
    box = dict(id='c5', faces=[face(FACE_C5)])
    for shift in ('LATERAL_TOWARD_ROBOT', 'LATERAL_TOWARD_ROBOT_MAX'):
        cand, = contact_candidates(box, tool(), topology(), search(shift=shift))
        passive = full_rings(cand, cand['expected_passively_closed_ids'])
        assert not [k for k, r in passive.items() for n in neighbours if on_face(r, n, half)]
    lying = contact_candidates(box, tool(), topology(), search('FACE_CENTER_LONG_SIDE_ALONG_BASE_Y', '+Y', 'CUP_GRID'))
    assert len(lying) > 20                                             # the 2026-11-26 cup-grid shifts
    two_box = [c for c in lying for r in full_rings(c, c['expected_passively_closed_ids']).values()
               for n in neighbours if on_face(r, n, half)]
    assert two_box                                                     # some lying placements hold the neighbour as well


def test_single_contact_settings_accept_the_standing_array():
    ok = search()
    assert contact_search_settings(ok)['single_contact']['mode'] == 'FACE_CENTER_LONG_SIDE_ALONG_BASE_Z'
    assert contact_search_settings(search(shift='LATERAL_TOWARD_ROBOT'))
    assert contact_search_settings(search('FACE_CENTER_LONG_SIDE_ALONG_BASE_Y', '-Y', 'LATERAL_TOWARD_ROBOT_MAX'))
    for bad in (dict(long_side_toward='+Y'), dict(mode='FACE_CENTER_LONG_SIDE_ALONG_BASE_Y'), dict(in_face_shift='LATERAL'),
                dict(in_face_shift_basis=' ')):
        with pytest.raises(ValueError):
            contact_search_settings(dict(ok, single_contact=dict(ok['single_contact'], **bad)))


def test_code_defaults_stand_the_array_up_and_detach_front_faces_straight():
    c = load(EXAMPLE)
    single = c['contact_search']['single_contact']
    assert (single['mode'], single['long_side_toward'], single['vertical_placement'], single['in_face_shift']) == (
        'FACE_CENTER_LONG_SIDE_ALONG_BASE_Z', '+Z', 'MOST_CUPS_ON_FACE', 'LATERAL_TOWARD_ROBOT_MAX')
    assert c['detach_profile_policy']['mode'] == 'FRONT_FACE_STRAIGHT_OUTWARD_ONLY'
    assert '正吸的脱离方案只能是走直线' in c['detach_profile_policy']['basis']
    assert issues(c) == []
    native = json.loads(EXAMPLE.read_text()); native['planning_module'] = 'NATIVE'; D.apply(native)
    assert 'detach_profile_policy' not in native
    # An explicit lying array in a file still wins.
    raw = json.loads(EXAMPLE.read_text())
    raw['contact_search'] = dict(search('FACE_CENTER_LONG_SIDE_ALONG_BASE_Y', '+Y', 'CUP_GRID'))
    D.apply(raw)
    assert raw['contact_search']['single_contact']['mode'] == 'FACE_CENTER_LONG_SIDE_ALONG_BASE_Y'


def test_detach_policy_validation_and_filter():
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    c = load(EXAMPLE)
    for bad in (dict(mode='STRAIGHT', basis=BASIS), dict(mode='FRONT_FACE_STRAIGHT_OUTWARD_ONLY'),
                dict(mode='FRONT_FACE_STRAIGHT_OUTWARD_ONLY', basis=BASIS, max_normal_from_horizontal_deg=90)):
        assert [e for e in issues(dict(c, detach_profile_policy=bad)) if 'detach_profile_policy' in e]
    assert [e for e in issues(dict(c, planning_module='NATIVE')) if 'detach_profile_policy' in e]

    def goals(normal, policy):
        n = np.asarray(normal, float); R = np.eye(3)
        if abs(n[2]) > .5: R = np.array([[1., 0, 0], [0, 1, 0], [0, 0, 1]])
        else: R = np.column_stack(([0., 1, 0], [0., 0, 1], n))
        pose = np.eye(4); pose[:3, :3] = R; pose[:3, 3] = [-.6, 0., .4]
        size = [.13, .11, .18] if abs(n[2]) < .5 else [.18, .13, .11]
        box = dict(pose=pose.tolist(), size_m=size, corners_m=(np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])*np.abs(R@np.array(size))/2+[-.6, 0, .4]).tolist())
        actual = np.eye(4); actual[:3, 3] = [-.5, 0., .45]
        stub = SimpleNamespace(site=dict(detach_profile_policy=policy) if policy else {}, detach_goals=SinglePlanner.detach_goals)
        return [name for name, _ in SinglePlanner.allowed_detach_goals(stub, actual, box, dict(face=dict(normal=list(normal))))]

    straight = dict(mode='FRONT_FACE_STRAIGHT_OUTWARD_ONLY', basis=BASIS, max_normal_from_horizontal_deg=45.)
    assert goals([1., 0., 0.], None)[0] == 'OUTWARD' and len(goals([1., 0., 0.], None)) > 1
    assert goals([1., 0., 0.], straight) == ['OUTWARD']
    assert goals([.8, 0., .6], straight) == ['OUTWARD']                      # 37 deg above horizontal: still a front grip
    assert len(goals([0., 0., 1.], straight)) > 1                            # top grip keeps its profiles
    assert goals([1., 0., 0.], dict(mode='ALL_PROFILES')) == goals([1., 0., 0.], None)


def bound():
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.ui import URDF, URDF_SHA
    c = load(EXAMPLE)
    inst = Installation.load(c['execution']['installation'])
    return c, posture.bind(c, CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool))


# Literal configurations of the 2026-11-28 layer-12 simulation (degrees).
C5_BACKSTROKE = np.radians([166.9, 100.4, -82.1, -18.3, -76.9, 0.1])      # accepted C5 approach end ("仰泳")
C3_FRONT = np.radians([14.9, 17.0, -101.7, 84.6, 75.1, 0.1])              # C3 approach end, wrist link straight up
RELEASE = np.radians([71.8, 29.2, -111.3, -7.8, 90.0, 5.1])               # tool down at the belt


def test_reach_over_path_check_matches_the_facing_metric_and_catches_the_c5_plan():
    c, policy = bound()
    rng = np.random.default_rng(7)
    Q = rng.uniform(-3.0, 3.0, (400, 6))
    batch = posture._batch_transforms(policy, Q)
    for q, k in zip(Q[:40], range(40)):
        m = posture.metrics(policy, q, q)
        chain = policy['chain']; link1 = batch[chain[0]['child']][k]
        wrist = batch[chain[4]['child']][k][:2, 3]-link1[:2, 3]
        if np.linalg.norm(wrist) < posture.FACING_MIN_RADIUS_M: continue
        shoulder = (link1@np.asarray(chain[1]['origin']))[:2, 3]-link1[:2, 3]
        angle = np.degrees(np.arccos(np.clip(shoulder@wrist/np.linalg.norm(shoulder)/np.linalg.norm(wrist), -1, 1)))
        assert angle == pytest.approx(m['arm_facing_deg'], abs=1e-6)
    assert posture.reach_over_violation(policy, [C3_FRONT, RELEASE]) is None
    path = np.linspace(RELEASE, C5_BACKSTROKE, 50)
    bad = posture.reach_over_violation(policy, path)
    assert bad['reason'] == 'ARM_FACING_REACH_OVER_STATE' and bad['max_arm_facing_deg'] > 160 and 0 < bad['index'] < 50
    assert posture.reach_over_violation(dict(policy, arm_facing='FRONT_FIRST'), path) is None


def test_wrist_cluster_setting_gate_and_goal_check():
    c, policy = bound()
    base = dict(c['posture_preference'])
    assert posture.settings(dict(posture_preference=dict(base, wrist_cluster='UP')))
    with pytest.raises(ValueError):
        posture.settings(dict(posture_preference=dict(base, wrist_cluster='SIDE')))
    assert [e for e in issues(dict(c, planning_module='NATIVE', posture_preference=dict(base, wrist_cluster='DOWN'))) if 'wrist_cluster' in e]
    m = posture.metrics(policy, C3_FRONT, C3_FRONT)
    assert m['wrist_cluster'] == 'UP' and m['wrist_link_z'] == pytest.approx(1., abs=1e-3)
    assert posture.metrics(policy, RELEASE, RELEASE)['wrist_cluster'] == 'NEUTRAL'   # tool down: wrist link horizontal
    up, down = dict(policy, wrist_cluster='UP'), dict(policy, wrist_cluster='DOWN')
    assert posture.wrist_gate(up, [list(C3_FRONT), list(RELEASE)], C3_FRONT) == ([list(C3_FRONT), list(RELEASE)], [])
    kept, removed = posture.wrist_gate(down, [list(C3_FRONT), list(RELEASE)], C3_FRONT)
    assert kept == [list(RELEASE)] and removed[0]['wrist_cluster'] == 'UP'
    assert posture.goal_violation(policy, C3_FRONT, C3_FRONT) is None
    assert posture.goal_violation(down, C3_FRONT, C3_FRONT)['gate'] == 'WRIST_CLUSTER_GATE'
    assert posture.goal_violation(policy, C5_BACKSTROKE, RELEASE)['gate'] == 'UPPER_ARM_GATE'
    loose = {k: v for k, v in policy.items() if k != 'upper_arm_max_from_vertical_deg'}
    assert posture.goal_violation(loose, C5_BACKSTROKE, RELEASE)['gate'] == 'ARM_FACING_GATE'


def test_pose_goal_approach_goes_through_the_branch_gates():
    """C5 2026-11-28: the only screened front branch hit the side panel, the
    screen was NOT_CONCLUSIVE and the pose-goal approach chose the reach-over
    branch; it is now rejected like a screened branch."""
    from unloading_sim.workbench.single_carton.planner import SinglePlanner, SegmentRejected
    c, policy = bound()
    calls = []

    def plan(context, goal, stage, *a, **k):
        calls.append(stage)
        return dict(prepared=dict(points=[dict(q=list(RELEASE)), dict(q=list(C5_BACKSTROKE))]))
    stub = SimpleNamespace(posture_policy=policy, context=lambda *a, **k: {})
    candidate = dict(precontact_pose=np.eye(4).tolist())
    with pytest.raises(SegmentRejected) as e:
        SinglePlanner._plan_candidate_chain(stub, RELEASE, [], {}, candidate, None, dict(screen=dict(conclusion='NOT_CONCLUSIVE')),
                                            lambda *_: None, None, [None], None, False, None, None, plan, None, 1.0, np.eye(4), [], None)
    assert e.value.stage == 'approach' and 'POSE_GOAL_POSTURE_GATE_REJECTED' in str(e.value) and calls == ['approach']


# The 2026-11-28 loaded-return retry (direct first, then vias / OMPL); the code
# default is VIA_THEN_DIRECT_THEN_OMPL since 2026-12-01 ("按建议改").
LEGACY_RETRY = dict(mode='VIA_THEN_OMPL_AFTER_PILZ_SENT_PATH_REJECTED', basis='2026-11-28 retry kept selectable')
CENTRE_ON = dict(mode='FREE_LANE_CENTRE_THEN_TURN', basis='2026-11-29 lane centre kept selectable')
ABOVE_ON = dict(mode='ABOVE_RELEASE_THEN_DOWN', basis='2026-11-30 above release kept selectable')


def test_loaded_return_retry_retries_the_same_profile_once():
    from unloading_sim.workbench.single_carton.planner import SinglePlanner, SegmentRejected
    c = load(EXAMPLE)
    assert c['loaded_return_retry']['mode'] == 'VIA_THEN_DIRECT_THEN_OMPL'
    assert issues(dict(c, loaded_return_retry=LEGACY_RETRY)) == []
    c = dict(c, loaded_return_retry=LEGACY_RETRY)
    assert c['release_branch']['mode'] == 'NEAREST_GRASP_BRANCH' and issues(c) == []
    for key, bad in (('loaded_return_retry', dict(mode='OMPL')), ('release_branch', dict(mode='NEAREST_GRASP_BRANCH'))):
        assert [e for e in issues(dict(c, **{key: bad})) if key in e]
        assert [e for e in issues(dict(c, planning_module='NATIVE')) if key in e]
    stub = SimpleNamespace(site=dict(loaded_return_retry=c['loaded_return_retry']))
    pilz = dict(rejected=[], profile='OUTWARD', returning=dict(planner=dict(pipeline_id='pilz_industrial_motion_planner')))
    error = SegmentRejected('return', "return:SENT_PATH_REJECTED:{'pair': ['box', 'site_layout_layout_part_072']}")
    retry = SinglePlanner.replan_after(stub, pilz, error)
    assert retry['return_retry'] == 'OUTWARD' and retry['rejected'] == []          # same profile, retried return
    ompl = dict(retry, returning=dict(planner=dict(pipeline_id='ompl')))
    assert [x['profile'] for x in SinglePlanner.replan_after(stub, ompl, error)['rejected']] == ['OUTWARD']
    off = SimpleNamespace(site={})
    assert [x['profile'] for x in SinglePlanner.replan_after(off, pilz, error)['rejected']] == ['OUTWARD']
    planning = SegmentRejected('return', 'return:NATIVE_REJECTED:NATIVE_PLANNING_FAILED')
    assert [x['profile'] for x in SinglePlanner.replan_after(stub, pilz, planning)['rejected']] == ['OUTWARD']


def test_ik_winding_nearest_reference_literal_l11_c2():
    """L11_C2 2026-11-28: the wrist-up branch came back with J6 +270.1 deg for a
    -90.5 deg start, which ranked it behind a wrist flip; the same configuration
    one turn back is -89.9 deg."""
    from unloading_sim.workbench.single_carton.planner import nearest_windings
    c = load(EXAMPLE)
    assert c['ik_winding']['mode'] == 'NEAREST_TO_REFERENCE' and issues(c) == []
    assert [e for e in issues(dict(c, ik_winding=dict(mode='NEAREST'))) if 'ik_winding' in e]
    assert [e for e in issues(dict(c, planning_module='NATIVE')) if 'ik_winding' in e]
    d = np.radians
    lower = d([-178., -178., -160., -178., -178., -359.8]); upper = d([178., 135., 145., 178., 178., 359.8])
    start = d([71.8, 29.2, -111.3, -7.8, 90.0, -90.5])
    up = list(d([31.2, -15.8, -101.9, 117.7, 58.8, 270.1])); down = list(d([31.2, -15.4, -47.9, -116.7, -58.8, 90.1]))
    out, changed = nearest_windings([down, up, list(d([31.2, -15.8, -101.9, 117.7, 58.8, -89.9]))], start, lower, upper)
    assert len(out) == 2 and np.degrees(out[1][5]) == pytest.approx(-89.9) and [x['index'] for x in changed] == [0, 1]
    assert np.degrees(out[0][5]) == pytest.approx(-269.9)        # 179.4 deg from the start, nearer than +90.1 (180.6 deg)
    _, policy = bound()
    ranked = posture.order(policy, out, start)
    assert posture.metrics(policy, ranked[0], start)['wrist_cluster'] == 'UP'   # no wrist flip once J6 is unwound


# Second review of the face-unloading paths, 2026-11-28: "一是按A、B、C三条建议执行，
# 二是取消落箱姿态固定是腕上构型，三是取消大臂向后倒的档位，改为大臂向后倒不受限制".
ECO65_LIMITS = (np.radians([-178., -178., -160., -178., -178., -359.8]),
                np.radians([178., 135., 145., 178., 178., 359.8]))
L10_C2_START = np.radians([71.8, 29.2, -111.3, -7.8, 90.0, -90.5])           # release pose of the round before (wrist up)
L10_C2_DOWN = list(np.radians([31.2, -9.7, -82.2, -88.1, -58.8, 90.1]))       # best arm score, wrist flipped
L10_C2_UP = list(np.radians([31.2, -32.2, -110.7, 142.9, 58.8, -89.9]))       # forearm 50.8 deg from horizontal, no flip


def test_no_flip_first_orders_the_same_wrist_configuration_first_literal_l10_c2():
    c, policy = bound()
    assert c['posture_preference']['wrist_flip'] == 'NO_FLIP_FIRST' and issues(c) == []
    with pytest.raises(ValueError):
        posture.settings(dict(posture_preference=dict(c['posture_preference'], wrist_flip='NEVER')))
    assert [e for e in issues(dict(c, planning_module='NATIVE')) if 'wrist_flip' in e]
    free = dict(policy, wrist_flip='ANY')
    assert posture.order(free, [L10_C2_UP, L10_C2_DOWN], L10_C2_START)[0] == L10_C2_DOWN   # arm score alone flips the wrist
    assert posture.order(policy, [L10_C2_DOWN, L10_C2_UP], L10_C2_START)[0] == L10_C2_UP
    assert posture.metrics(policy, L10_C2_DOWN, L10_C2_START)['wrist_flip'] is True
    assert posture.metrics(policy, L10_C2_UP, L10_C2_START)['wrist_flip'] is False
    # A wrist-down start keeps the wrist down; a start at J5 = 0 orders nothing.
    down_start = np.radians([71.8, 29.2, -111.3, -7.8, -90.0, -90.5])
    assert posture.order(policy, [L10_C2_UP, L10_C2_DOWN], down_start)[0] == L10_C2_DOWN
    singular = np.radians([71.8, 29.2, -111.3, -7.8, 0.0, -90.5])
    assert posture.wrist_flipped(L10_C2_UP, singular) is None
    assert posture.order(policy, [L10_C2_UP, L10_C2_DOWN], singular) == posture.order(free, [L10_C2_UP, L10_C2_DOWN], singular)
    assert posture.key(policy, L10_C2_UP, L10_C2_START) < posture.key(policy, L10_C2_DOWN, L10_C2_START)


def test_return_vias_keep_the_carried_carton_attitude_any_back_tilt():
    """B ("中间点同步补偿 J4") and the unrestricted back tilt, checked by source-URDF FK."""
    from unloading_sim.robot import URDFRobot
    from unloading_sim.workbench.ui import URDF
    from unloading_sim.workbench.single_carton.planner import approach_vias, APPROACH_VIA_STEP_DEG
    robot = URDFRobot.from_urdf(URDF, active_joint_names=[f'joint_{i}' for i in range(1, 7)], base_link='base_link',
                                tip_link='link_6', tool_length=0.)
    d = np.radians
    qe = d([18.4, -12.0, -88.0, 10.5, -112.0, 90.0])         # detach end (wrist down, L10_C4-like)
    goal = d([71.8, 29.2, -111.3, -7.8, -90.0, 88.0])        # release, same wrist configuration
    vias = approach_vias(goal, qe, *ECO65_LIMITS, keep_attitude_of=qe)
    assert APPROACH_VIA_STEP_DEG == 5. and [b for b, _ in vias][:4] == [0., 5., 10., 15.]
    assert max(b for b, _ in vias) > 30.                     # no 30 deg cap; J2 bound 135 deg
    R = robot.named_link_frames(qe)['link_6'][:3, :3]
    for back, v in vias:
        v = np.asarray(v)
        assert v[0] == qe[0] and np.all(v[4:] == qe[4:])                       # J1 and J5/J6 of the detach end
        assert v[1] == pytest.approx(goal[1]+d(back))                          # upper arm tilted back
        assert v[2] == pytest.approx(max(goal[2]-d(back), d(-160.)))           # forearm kept until J3's bound
        assert np.allclose(robot.named_link_frames(v)['link_6'][:3, :3], R, atol=1e-12)   # carton attitude kept
    # Without compensation (the approach) the wrist keeps the endpoint J4: the attitude changes.
    plain = approach_vias(goal, qe, *ECO65_LIMITS)
    assert plain[0][1][3] == qe[3] and not np.allclose(robot.named_link_frames(np.asarray(plain[0][1]))['link_6'][:3, :3], R)


def _chain_stub(site, calls, fail_first_return=True):
    def plan(context, goal, stage, *a, via=None, **k):
        calls.append((stage, via, k.get('record'), k.get('ompl_only', False)))
        if stage == 'return' and fail_first_return and sum(1 for c in calls if c[0] == 'return') == 1:
            from unloading_sim.workbench.single_carton.planner import SegmentRejected
            raise SegmentRejected('return', 'return:NATIVE_REJECTED:NATIVE_PLANNING_FAILED')
        end = list(QE) if stage == 'detach' else list(goal)
        return dict(prepared=dict(points=[dict(q=list(QE)), dict(q=end)]), planner=dict(pipeline_id='pilz_industrial_motion_planner'))
    retried = []
    stub = SimpleNamespace(site=site, cycle_policy=None, release_policy=dict(mode='TOOL_DOWN_SAME_POSITION'), posture_policy=None,
                           context=lambda *a, **k: {}, allowed_detach_goals=lambda *a: [('OUTWARD', np.eye(4))],
                           check_payload_layout_clearance=lambda *a: None,
                           release_pose=lambda q: np.asarray(RELEASE), detach_supports=lambda *a: [],
                           return_via=lambda *a, **k: calls.append(('MIRROR_UPFRONT',)) or [list(RELEASE)],
                           return_retry_via=lambda *a, **k: retried.append(a) or [list(np.radians([30., 20., -100., 0., 90., 0.]))])
    reuse = dict(approach=dict(done=True), known=None, qpre=[0.]*6, contact={}, qc=[0.]*6, actual=np.eye(4), seal={},
                 attachment=np.eye(4), release={}, original=[], rejected=[], q_release=list(RELEASE))
    return stub, plan, reuse, retried


QE = np.radians([18.4, -12.0, -88.0, 10.5, 75.0, 90.0])


def test_loaded_return_tries_the_direct_path_first_then_the_vias():
    """A ("回程一律先试直连，过不了才用中间点"): an approach planned through a via no
    longer forces the mirrored return; a direct return rejected in planning is
    retried through the via points of the same profile."""
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    c = dict(load(EXAMPLE), loaded_return_retry=LEGACY_RETRY)
    calls = []
    stub, plan, reuse, retried = _chain_stub(dict(loaded_return_retry=c['loaded_return_retry']), calls)
    screened = dict(screen=dict(approach_via=list(np.radians([30., 10., -90., 0., 90., 0.]))))
    out = SinglePlanner._plan_candidate_chain(stub, RELEASE, [], {}, {}, None, screened, lambda *_: None, None, [None], reuse,
                                              False, None, None, plan, None, 1.0, np.eye(4), [], None)
    returns = [x for x in calls if x[0] == 'return']
    assert ('MIRROR_UPFRONT',) not in calls and returns[0][1] is None            # direct first
    assert returns[1][1] is not None and returns[1][2] == 'return-retry-via' and len(retried) == 1
    assert out['returning']['planner']['loaded_return_retry']['planner'] == 'MIRRORED_VIA_POINTS'
    assert 'NATIVE_PLANNING_FAILED' in out['return_retry_after']
    # Retry switched off: the 2026-11-26 mirrored return after a via approach stays.
    calls.clear()
    stub, plan, reuse, retried = _chain_stub({}, calls, fail_first_return=False)
    SinglePlanner._plan_candidate_chain(stub, RELEASE, [], {}, {}, None, screened, lambda *_: None, None, [None], reuse,
                                        False, None, None, plan, None, 1.0, np.eye(4), [], None)
    assert ('MIRROR_UPFRONT',) in calls and not retried


def test_release_follows_the_actual_grasp_wrist_configuration():
    """C and "取消落箱姿态固定是腕上构型": the release solution nearest the actual
    grasp; a rejected loaded endpoint keeps the target-level release."""
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    c = load(EXAMPLE)
    up = list(np.radians([71.8, 29.2, -111.3, -7.8, 90.0, -90.5]))
    down = list(np.radians([71.8, 29.2, -111.3, 172.2, -90.0, 89.5]))
    written = []

    def stub(valid=True, record_only=False):
        ns = make(valid, record_only)
        ns.release_queue = lambda qc: SinglePlanner.release_queue(ns, qc)
        ns.validate_release = lambda *a, **k: SinglePlanner.validate_release(ns, *a, **k)
        return ns

    def make(valid, record_only):
        return SimpleNamespace(q_release=list(up), cycle_policy=None, release_policy=dict(mode='TOOL_DOWN_SAME_POSITION'),
                               site=dict(release_branch=c['release_branch']),
                               release_evidence=dict(q_release=list(up), check=dict(valid=True, which='up'),
                                                     branch_options=[dict(q=up, check=dict(valid=True, which='up')),
                                                                     dict(q=down, check=dict(valid=True, which='down'))]),
                               context=lambda *a, **k: {}, loaded_return_record_only=lambda stage: record_only,
                               native_call=lambda *a, **k: dict(native_valid=valid, legacy_intersection_valid=valid),
                               write_evidence=lambda path, data, *a, **k: written.append(data))
    grasp_down = np.radians([31.2, -9.7, -82.2, -88.1, -58.8, 90.1])
    grasp_up = np.radians([31.2, -32.2, -110.7, 142.9, 58.8, -89.9])
    args = ([], {}, {}, np.eye(4), [], Path('.'))
    s = stub()
    q, ev, queue = SinglePlanner.release_for_grasp(s, grasp_down, *args)
    assert np.allclose(q, down) and ev['result'] == 'GRASP_BRANCH_RELEASE' and ev['check']['which'] == 'down'
    assert [o['check']['which'] for o in queue] == ['up']                       # the flip stays as the fallback
    q, ev, queue = SinglePlanner.release_for_grasp(s, grasp_up, *args)
    assert np.allclose(q, up) and ev is None and [o['check']['which'] for o in queue] == ['down']   # already the nearest
    q, ev, queue = SinglePlanner.release_for_grasp(stub(valid=False), grasp_down, *args)
    assert np.allclose(q, up) and ev['result'] == 'TARGET_LEVEL_RELEASE_IS_NEAREST' and len(ev['rejected_before']) == 1
    q, ev, queue = SinglePlanner.release_for_grasp(SimpleNamespace(**dict(vars(stub()), site={})), grasp_down, *args)
    assert np.allclose(q, up) and ev is None and queue == []                    # POSTURE_ORDER: unchanged
    # The accepted candidate's release becomes the task's q_release and evidence.
    s = stub();_, ev, _ = SinglePlanner.release_for_grasp(s, grasp_down, *args)
    SinglePlanner.apply_candidate_release(s, dict(q_release=list(down), release_grasp_branch=ev))
    assert np.allclose(s.q_release, down) and s.release_evidence['q_release'] == list(map(float, down))
    assert s.release_evidence['check']['which'] == 'down' and np.allclose(s.release_evidence['target_level_q_release'], up)
    # "不行再翻腕": when the loaded return to the same-side release fails, the next option.
    s = stub();_, _, queue = SinglePlanner.release_for_grasp(s, grasp_down, *args)
    s.release_check = lambda q, *a: dict(pose='released at', q=list(q))
    r = dict(qc=list(grasp_down), attachment=np.eye(4), q_release=list(down), release_queue=list(queue))
    assert SinglePlanner.next_release(s, r, [], {}, {}, [], Path('.'), after='return:SENT_PATH_REJECTED')
    assert np.allclose(r['q_release'], up) and r['release_queue'] == [] and r['release_grasp_branch']['fallback_after'].startswith('return:')
    assert np.allclose(r['release']['q'], up) and not SinglePlanner.next_release(s, r, [], {}, {}, [], Path('.'))
    # replan_after hands the next release to the same profile once the retry is spent.
    from unloading_sim.workbench.single_carton.planner import SegmentRejected
    error = SegmentRejected('return', 'return:SENT_PATH_REJECTED:x')
    planned = dict(rejected=[], profile='OUTWARD', return_retry='OUTWARD', release_queue=list(queue),
                   returning=dict(planner=dict(pipeline_id='pilz_industrial_motion_planner')))
    out = SinglePlanner.replan_after(SimpleNamespace(site=dict(loaded_return_retry=LEGACY_RETRY)), planned, error)
    assert out['switch_release'].startswith('return:') and 'return_retry' not in out and out['rejected'] == []

def test_detach_failure_moves_on_to_the_next_ik_branch():
    """L10_C4 2026-11-28: the no-flip branch (J3 -134 deg) had no straight detach
    LIN; with NO_FLIP_FIRST the flipped branch must still be tried after it."""
    from unloading_sim.workbench.single_carton.planner import SinglePlanner, SegmentRejected, detach_next_branch
    c = load(EXAMPLE)
    assert detach_next_branch(c) and issues(c) == []
    assert [e for e in issues(dict(c, detach_failure_next_branch=dict(mode='NEXT_IK_BRANCH'))) if 'detach_failure_next_branch' in e]
    assert [e for e in issues(dict(c, planning_module='NATIVE')) if 'detach_failure_next_branch' in e]
    planned_with = []

    def plan(self_, q, world, box, candidate, sub, attempt, *a):
        planned_with.append(list(attempt['screen']['approach_q']))
        if len(planned_with) == 1:
            raise SegmentRejected('detach', 'detach:ALL_PROFILES_REJECTED:[{"profile": "OUTWARD", "reason": "detach:NATIVE_REJECTED:NATIVE_PLANNING_FAILED"}]')
        return dict(done=True)
    checked = []
    stub = SimpleNamespace(site=dict(detach_failure_next_branch=c['detach_failure_next_branch']),
                           coordinate_model=SimpleNamespace(tool=SimpleNamespace(matrix=np.eye(4))),
                           endpoint_precheck=lambda *a: checked.append(a[8]) or dict(conclusion='CLEAR', approach_q=list(a[8][0]),
                                                                                       contact_q=list(a[8][0])))
    stub._plan_candidate_segments = lambda *a: plan(stub, *a)
    screened = dict(screen=dict(approach_q=L10_C2_UP, contact_q=L10_C2_UP, pending_branches=[L10_C2_DOWN]))
    out = SinglePlanner.plan_candidate_segments(stub, L10_C2_START, [], dict(pose=np.eye(4).tolist()), dict(tcp_pose=np.eye(4).tolist()),
                                                None, screened)
    assert planned_with == [L10_C2_UP, L10_C2_DOWN] and checked == [[L10_C2_DOWN]]
    assert out['ik_branch']['fallback_index'] == 1 and out['ik_branch']['earlier_failures'][0]['stage'] == 'detach'
    # Switched off: the detach failure ends the candidate as before.
    planned_with.clear()
    stub.site = {}
    with pytest.raises(SegmentRejected):
        SinglePlanner.plan_candidate_segments(stub, L10_C2_START, [], dict(pose=np.eye(4).tolist()), dict(tcp_pose=np.eye(4).tolist()),
                                              None, screened)


# 2026-11-29, user "试通道中线中间点": the side panels of the registered layout
# (layout 20261127, base_link AABBs) and the carried L10_C1 after the 10 mm detach.
PANEL_072 = ((-0.8071, -0.5053, -0.7001), (0.193, -0.4968, 0.8079))
PANEL_341 = ((-0.8072, 0.2097, -0.7), (0.1929, 0.2182, 0.8081))


def _box(oid, lo, hi):
    T = np.eye(4); T[:3, 3] = (np.asarray(lo)+np.asarray(hi))/2
    return dict(id=oid, pose=T.tolist(), size=(np.asarray(hi)-np.asarray(lo)).tolist())


def _lane_world():
    stack = [_box(f'sim_L10_C{c}', (-0.7476, y-0.065, 0.201), (-0.5676, y+0.065, 0.311))
             for c, y in ((1, -0.4225), (2, -0.283), (4, -0.004))]
    return [_box('site_layout_layout_part_072', *PANEL_072), _box('site_layout_layout_part_341', *PANEL_341)]+stack


def test_free_lane_is_bounded_by_the_side_panels_literal_l10():
    from unloading_sim.workbench.single_carton.planner import free_lane
    world = _lane_world()
    # L10_C1 pulled out 10 mm and retreated 60 mm: x -0.4976 .. -0.3176, no overlap with the stack behind it.
    lo, hi = np.array([-0.4976, -0.4875, 0.201]), np.array([-0.3176, -0.3575, 0.311])
    assert free_lane(world, lo, hi, exclude={'sim_L10_C1'}) == pytest.approx((-0.4968, 0.2097))
    # Still inside the stack mouth: the neighbour C2 bounds the lane on the right.
    inside = (np.array([-0.7476, -0.4875, 0.201]), np.array([-0.5676, -0.3575, 0.311]))
    assert free_lane(world, *inside, exclude={'sim_L10_C1'}) == pytest.approx((-0.4968, -0.348))
    # The carried carton itself is excluded; any other overlapping box means no lane.
    assert free_lane(world, *inside) is None
    # One open side: nothing to centre in.
    assert free_lane(world[:1], lo, hi) is None
    # Boxes beside the lane only in height (above the carton) do not bound it.
    assert free_lane(world+[_box('beam', (-0.6, -0.3, 0.5), (-0.2, 0.1, 0.6))], lo, hi, exclude={'sim_L10_C1'}) == pytest.approx((-0.4968, 0.2097))


def test_centre_via_points_retreat_then_sideways_in_short_steps():
    from unloading_sim.workbench.single_carton.planner import centre_via_points, CENTRE_VIA_STEP_M
    tcp = np.array([-0.3776, -0.4225, 0.256]); out = np.array([1., 0., 0.]); shift = np.array([0., 0.27895, 0.])
    pts = centre_via_points(tcp, out, shift, 0.06)
    assert CENTRE_VIA_STEP_M == 0.08 and len(pts) == 1+4
    assert pts[0] == pytest.approx([-0.3176, -0.4225, 0.256])
    assert pts[-1] == pytest.approx([-0.3176, -0.14355, 0.256])
    steps = np.linalg.norm(np.diff(np.vstack([tcp]+pts), axis=0), axis=1)
    assert np.all(steps <= CENTRE_VIA_STEP_M+1e-12) and steps.sum() == pytest.approx(0.06+0.27895)
    assert all(p[0] == pytest.approx(-0.3176) for p in pts[1:])          # sideways at the retreated distance


def _centre_stub(site, clear_after=0):
    # TCP of the detach end: z axis into the gripped face (-X), carried carton 180 mm behind it.
    T = np.eye(4); T[:3, :3] = np.column_stack(([0., 1., 0.], [0., 0., -1.], [-1., 0., 0.])); T[:3, 3] = (-0.3776, -0.4225, 0.256)
    box = np.eye(4); box[:3, 3] = (-0.4676, -0.4225, 0.256)
    poses, paths, written = [], [], []

    def ik(pose, seeds, *a):
        poses.append(np.asarray(pose)); return [list(np.asarray(seeds[0])+np.radians(1.))], None

    def legs(context, path, *a):
        paths.append([list(map(float, p)) for p in path])
        ok = len(paths) > clear_after
        return [dict(clear=ok)], ok
    stub = SimpleNamespace(site=site, limits=SimpleNamespace(arrays=lambda: (*ECO65_LIMITS, None, None)),
                           coordinate_model=SimpleNamespace(tcp=lambda q: T, tool=SimpleNamespace(matrix=np.eye(4))),
                           endpoint_ik=ik, via_legs=legs, CENTRE_VIA_MAX_KNOT_STEP_DEG=30.,
                           write_evidence=lambda path, rows, *a, **k: written.append(rows))
    context = dict(attachment=dict(id='sim_L10_C1', size=[0.18, 0.13, 0.11], pose=(np.linalg.inv(T)@box).tolist()))
    return stub, context, T, poses, paths, written


def test_return_centre_via_moves_the_carried_carton_to_the_lane_centre_then_turns():
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    qe = list(np.radians([59.6, -18.4, -68.8, -92.8, -30.4, 90.1])); goal = list(RELEASE)
    stub, context, T, poses, paths, written = _centre_stub({})
    vias = SinglePlanner.return_centre_via(stub, context, qe, goal, _lane_world(), Path('.'))
    # Five IK knots: 6 cm straight out, then 279 mm sideways in 4 steps; TCP orientation kept.
    assert len(poses) == 5 and len(vias) == 5
    assert [p[:3, 3] for p in poses][0] == pytest.approx([-0.3176, -0.4225, 0.256])
    assert poses[-1][:3, 3] == pytest.approx([-0.3176, -0.14355, 0.256])
    assert all(np.allclose(p[:3, :3], T[:3, :3]) for p in poses)
    # The first option is the release goal straight from the lane centre.
    assert paths[0][0] == pytest.approx(qe) and paths[0][-1] == pytest.approx(goal) and len(paths[0]) == 7
    assert written[0][-1]['conclusion'] == 'PASS' and written[0][-1]['shift_y_m'] == pytest.approx(0.27895)
    # Direct from the centre blocked: the mirrored attitude-keeping vias follow (two legs first).
    stub, context, T, poses, paths, written = _centre_stub({}, clear_after=1)
    vias = SinglePlanner.return_centre_via(stub, context, qe, goal, _lane_world(), Path('.'))
    assert len(vias) == 6 and written[0][-1]['arm_back_deg'] == 0.
    assert np.asarray(vias[-1])[0] == pytest.approx(vias[4][0])                  # J1 still that of the centre knot
    # Nothing passes: None, every option recorded.
    stub, context, T, poses, paths, written = _centre_stub({}, clear_after=10**6)
    assert SinglePlanner.return_centre_via(stub, context, qe, goal, _lane_world(), Path('.')) is None
    assert {r['retreat_m'] for r in written[0]} == {0.06, 0.12} and all(r['conclusion'] != 'PASS' for r in written[0])


def test_centre_via_sits_between_the_mirrored_and_the_lift_vias_and_is_off_by_default():
    from unloading_sim.workbench.single_carton.planner import SinglePlanner, return_centre_via_enabled
    c = load(EXAMPLE)
    assert not return_centre_via_enabled(c) and issues(c) == []
    assert c['loaded_return_centre_via']['mode'] == 'DISABLED'                  # 2026-12-01 "按建议改"
    c = dict(c, loaded_return_centre_via=CENTRE_ON, loaded_return_above_release=ABOVE_ON, loaded_return_retry=LEGACY_RETRY)
    assert return_centre_via_enabled(c) and issues(c) == []
    assert [e for e in issues(dict(c, loaded_return_centre_via=dict(mode='FREE_LANE_CENTRE_THEN_TURN'))) if 'loaded_return_centre_via' in e]
    assert [e for e in issues(dict(c, loaded_return_centre_via=dict(mode='SOMEWHERE', basis='x'))) if 'loaded_return_centre_via' in e]
    assert [e for e in issues(dict(c, planning_module='NATIVE')) if 'loaded_return_centre_via' in e]
    assert issues(dict(c, loaded_return_centre_via=dict(mode='DISABLED'))) == []
    order = []
    stub = SimpleNamespace(site=c, RETURN_RETRY_MOVES_M=(), limits=SimpleNamespace(arrays=lambda: (*ECO65_LIMITS, None, None)),
                           coordinate_model=SimpleNamespace(tcp=lambda q: np.eye(4)),
                           return_above_release=lambda *a, **k: order.append('ABOVE') or None,
                           return_via=lambda *a, **k: order.append('MIRRORED') or None,
                           return_centre_via=lambda *a, **k: order.append(('CENTRE', a[3])) or [[0.]*6],
                           write_evidence=lambda *a, **k: order.append('LIFT'))
    assert SinglePlanner.return_retry_via(stub, {}, [0.]*6, [0.]*6, Path('.'), world=['W']) == [[0.]*6]
    assert order == ['MIRRORED', 'ABOVE', ('CENTRE', ['W'])]
    order.clear(); stub.return_centre_via = lambda *a, **k: order.append('CENTRE') or None
    assert SinglePlanner.return_retry_via(stub, {}, [0.]*6, [0.]*6, Path('.'), world=['W']) is None
    assert order == ['MIRRORED', 'ABOVE', 'CENTRE', 'LIFT']
    # Switched off, or no scene passed: straight to the lift vias.
    order.clear(); stub.site = dict(c, loaded_return_centre_via=dict(mode='DISABLED'))
    SinglePlanner.return_retry_via(stub, {}, [0.]*6, [0.]*6, Path('.'), world=['W'])
    assert order == ['MIRRORED', 'ABOVE', 'LIFT']


def test_above_release_follows_the_mirrored_vias_and_is_a_code_default():
    # User decisions 2026-11-30 "加上方落箱并重放" (field d4e03cad), then "把中间点放回最前";
    # kept on 2026-12-01 (release at the start J1 needs it).
    from unloading_sim.workbench.single_carton.planner import SinglePlanner, return_above_release_enabled
    c = load(EXAMPLE)
    assert return_above_release_enabled(c) and issues(c) == []
    assert c['loaded_return_above_release']['mode'] == 'ABOVE_RELEASE_THEN_DOWN'
    c = dict(c, loaded_return_centre_via=CENTRE_ON, loaded_return_above_release=ABOVE_ON, loaded_return_retry=LEGACY_RETRY)
    assert return_above_release_enabled(c) and issues(c) == []
    assert [e for e in issues(dict(c, loaded_return_above_release=dict(mode='ABOVE_RELEASE_THEN_DOWN'))) if 'loaded_return_above_release' in e]
    assert [e for e in issues(dict(c, loaded_return_above_release=dict(mode='HIGHER', basis='x'))) if 'loaded_return_above_release' in e]
    assert [e for e in issues(dict(c, planning_module='NATIVE')) if 'loaded_return_above_release' in e]
    assert issues(dict(c, loaded_return_above_release=dict(mode='DISABLED'))) == []
    order = []
    stub = SimpleNamespace(site=c, RETURN_RETRY_MOVES_M=(), limits=SimpleNamespace(arrays=lambda: (*ECO65_LIMITS, None, None)),
                           coordinate_model=SimpleNamespace(tcp=lambda q: np.eye(4)),
                           return_above_release=lambda *a, **k: order.append('ABOVE') or [[1.]*6],
                           return_via=lambda *a, **k: order.append('MIRRORED') or None,
                           return_centre_via=lambda *a, **k: order.append('CENTRE') or None,
                           write_evidence=lambda *a, **k: order.append('LIFT'))
    assert SinglePlanner.return_retry_via(stub, {}, [0.]*6, [0.]*6, Path('.'), world=['W']) == [[1.]*6]
    assert order == ['MIRRORED', 'ABOVE']
    order.clear(); stub.return_via = lambda *a, **k: order.append('MIRRORED') or [[2.]*6]
    assert SinglePlanner.return_retry_via(stub, {}, [0.]*6, [0.]*6, Path('.'), world=['W']) == [[2.]*6]
    assert order == ['MIRRORED']
    stub.return_via = lambda *a, **k: order.append('MIRRORED') or None
    order.clear(); stub.site = dict(c, loaded_return_above_release=dict(mode='DISABLED'))
    SinglePlanner.return_retry_via(stub, {}, [0.]*6, [0.]*6, Path('.'), world=['W'])
    assert order == ['MIRRORED', 'CENTRE', 'LIFT']


def test_return_above_release_goes_straight_above_the_release_then_down():
    from unloading_sim.workbench.single_carton.planner import SinglePlanner, ABOVE_RELEASE_HEIGHTS_M
    goal = list(RELEASE); qe = list(np.radians([-25.6, 41.0, -145.0, 109.0, 112.9, -88.0]))
    Tr = np.eye(4); Tr[:3, :3] = np.diag([1., -1., -1.]); Tr[:3, 3] = (-0.04, -0.31, 0.13)
    poses, paths, written = [], [], []

    def ik(pose, seeds, *a):
        poses.append(np.asarray(pose)); return [list(np.asarray(seeds[0])+np.radians(2.)), list(np.asarray(seeds[0])+np.radians(90.))], None

    def legs(context, path, *a, clear_after=1):
        paths.append([list(map(float, p)) for p in path]); ok = len(paths) > clear_after
        return [dict(clear=ok)], ok
    stub = SimpleNamespace(site={}, limits=SimpleNamespace(arrays=lambda: (*ECO65_LIMITS, None, None)),
                           coordinate_model=SimpleNamespace(tcp=lambda q: Tr), endpoint_ik=ik, via_legs=legs,
                           write_evidence=lambda path, rows, *a, **k: written.append(rows))
    stub.first_clear_option = lambda *a, **k: SinglePlanner.first_clear_option(stub, *a, **k)
    vias = SinglePlanner.return_above_release(stub, {}, qe, goal, Path('.'))
    # One IK per height, TCP straight above the release, orientation kept; nearest solution (same branch).
    assert [p[2, 3] for p in poses] == pytest.approx([0.13+h for h in ABOVE_RELEASE_HEIGHTS_M])
    assert all(np.allclose(p[:3, :3], Tr[:3, :3]) and p[:2, 3] == pytest.approx([-0.04, -0.31]) for p in poses)
    # Every height directly first (2 cm blocked here, 5 cm passes): detach end -> above -> release.
    assert len(paths) == 2 and paths[1][0] == pytest.approx(qe) and paths[1][-1] == pytest.approx(goal) and len(paths[1]) == 3
    assert vias == [paths[1][1]] and written[0][-1]['height_m'] == 0.05 and written[0][-1]['conclusion'] == 'PASS'
    assert written[0][0]['conclusion'] == 'RETURN_ABOVE_RELEASE_REJECTED'
    # Nothing passes: None, every option recorded.
    paths.clear(); written.clear(); stub.via_legs = lambda c, path, *a: (paths.append(path) or [dict(clear=False)], False)
    assert SinglePlanner.return_above_release(stub, {}, qe, goal, Path('.')) is None
    assert len(written[0]) == len(paths) and len(paths) > 3 and all(r['conclusion'] != 'PASS' for r in written[0])
