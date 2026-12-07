"""Task 2026-12-07 放箱改到横带（升降同步 + 保持抓取姿态）: pure geometry and configuration of plan A."""
import copy
import json
from pathlib import Path

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import transverse_sync as ts

ROOT = Path(__file__).resolve().parents[1]


def policy_config():
    return dict(release_strategy=dict(
        order=[dict(mode=ts.PLAN_A, basis='user decision 3'), dict(mode=ts.PLAN_B, basis='user decision 3')],
        transverse=dict(
            receiver_part_pattern='BAS01-B200-L300.*_pdd', receiver_basis='STEP BAS01-B200-L300',
            direction_base=[0, -1, 0], direction_basis='user decision 4',
            exit_y_m=-0.1605, exit_basis='STEP -Y end', edge_reserve_m=0.010, edge_reserve_basis='v0.5',
            sync_drop_m=0.05, sync_drop_basis='user decision 2', belt_speed_m_s=0.2, belt_speed_basis='user decision 9',
            turning_part_pattern='BAS01-B200-L250.*_pdd', turning_speed_m_s=0.2, turning_speed_basis='assumed',
            clearing_margin_s=0.5, clearing_margin_basis='implementer',
            lift_range=dict(measure=ts.LIFT_MEASURE, top_plate_above_ground_mm=[400, 1000], ground_cad_y_m=0.0,
                            basis='user decisions 1/6/10', ground_basis='task U1')),
        home_lift=dict(h_m=-0.046, basis='current field h'),
        lift_interface=dict(status='NOT_AVAILABLE', basis='protocol pending'),
        attitude_tolerance_rad=2e-4, attitude_tolerance_basis='native FK tolerance'))


def frame(cx=-0.3416, cy=0.0105, wx=0.200, ly=0.342, top=0.2):
    T = np.eye(4); T[:3, 3] = [cx, cy, top - 0.021]
    return ts.receiver_frame(dict(id='site_layout_layout_part_356', pose=T.tolist(), size=[wx, ly, 0.042]))


def box_pose(x, y, z):
    T = np.eye(4); T[:3, 3] = [x, y, z]
    return T


def test_absent_is_the_current_rule():
    assert ts.settings({}) is None


def test_full_policy_validates():
    p = ts.settings(policy_config())
    assert p['transverse']['sync_drop_m'] == 0.05 and p['home_lift']['h_m'] == -0.046
    assert p['lift_interface']['status'] == 'NOT_AVAILABLE'


@pytest.mark.parametrize('path', [('transverse', 'sync_drop_basis'), ('transverse', 'edge_reserve_basis'),
                                  ('transverse', 'clearing_margin_basis'), ('transverse', 'turning_speed_basis'),
                                  ('home_lift', 'basis')])
def test_every_threshold_needs_a_basis(path):
    c = policy_config(); c['release_strategy'][path[0]][path[1]] = ''
    with pytest.raises(ValueError, match='BASIS_REQUIRED|HOME_LIFT'):
        ts.settings(c)


def test_missing_value_is_an_error_not_a_default():
    c = policy_config(); del c['release_strategy']['transverse']['clearing_margin_s']
    with pytest.raises(ValueError, match='TRANSVERSE_MISSING:clearing_margin_s'):
        ts.settings(c)


def test_order_and_direction_are_fixed():
    c = policy_config(); c['release_strategy']['order'].reverse()
    with pytest.raises(ValueError, match='ORDER'):
        ts.settings(c)
    c = policy_config(); c['release_strategy']['transverse']['direction_base'] = [0, 1, 0]
    with pytest.raises(ValueError, match='DIRECTION'):
        ts.settings(c)


def test_h_range_from_the_ground_premise():
    p = ts.settings(policy_config())
    lo, hi = ts.h_range(p, 0.3768049185)
    assert lo == pytest.approx(0.0231950815) and hi == pytest.approx(0.6231950815)


def test_sync_height_out_of_range_is_not_clamped():
    p = ts.settings(policy_config())
    h, H = ts.sync_height(0.30, p, -0.2201, (0.0232, 0.6232))
    assert H == pytest.approx(0.25) and h == pytest.approx(0.4701)
    with pytest.raises(ValueError, match=ts.LIFT_OUT_OF_RANGE):
        ts.sync_height(0.50, p, -0.2201, (0.0232, 0.6232))     # h 0.6701 > 0.6232
    with pytest.raises(ValueError, match=ts.LIFT_OUT_OF_RANGE):
        ts.sync_height(-0.20, p, -0.2201, (0.0232, 0.6232))    # h -0.0299 < 0.0232


def test_eight_corner_containment_with_edge_reserve():
    f = frame()
    size = [0.113, 0.133, 0.175]
    # x extent 113 mm centred at the belt centre: inside; reserve 10 mm each side of a 200 mm belt leaves 180 mm.
    c = ts.containment(ts.corners(box_pose(-0.3416, 0.0105, 0.3), size), f, 0.010)
    assert c['inside'] and c['usable_m']['x'] == pytest.approx(0.180)
    # one corner 1 mm beyond the reserve line on -X
    x = -0.3416 - 0.090 + 0.113 / 2 - 0.001
    c = ts.containment(ts.corners(box_pose(x, 0.0105, 0.3), size), f, 0.010)
    assert not c['inside'] and c['shortfall_m']['x_minus'] == pytest.approx(0.001)
    # a carton turned 30 deg about Z: its corners, not its centre, decide
    R = np.eye(4); a = np.deg2rad(30); R[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    T = box_pose(-0.3416, 0.0105, 0.3) @ R
    c = ts.containment(ts.corners(T, size), f, 0.010)
    ext = 0.113 * np.cos(a) + 0.133 * np.sin(a)
    assert c['extent_m']['x'] == pytest.approx(ext)


def test_fit_release_pulls_further_then_shifts_along_the_belt():
    f = frame()
    size = [0.119, 0.142, 0.189]
    n = np.array([1., 0., 0.])
    # pull end: back face 0.10 m outside on -X, carton 0.05 m beyond the -Y reserve line
    x = -0.4316 - 0.10 + 0.119 / 2
    y = -0.1505 + 0.142 / 2 - 0.05
    fit = ts.fit_release(box_pose(x, y, 0.3), size, n, f, 0.010)
    assert fit['kind'] == 'EXTRA_PULL_THEN_SHIFT'
    assert fit['extra_pull_m'] == pytest.approx(0.10, abs=1e-5) and fit['shift_y_m'] == pytest.approx(0.05, abs=1e-5)
    assert fit['containment']['inside']
    # already inside: released at the pull end
    fit = ts.fit_release(box_pose(-0.34, 0.0, 0.3), size, n, f, 0.010)
    assert fit['kind'] == 'AT_PULL_END' and fit['extra_pull_m'] == 0 and fit['shift_y_m'] == 0


def test_fit_release_fails_when_wider_than_the_usable_belt():
    f = frame()
    with pytest.raises(ValueError, match=ts.RECEIVER_FIT_FAILED + ':FOOTPRINT_WIDER'):
        ts.fit_release(box_pose(-0.34, 0.0, 0.3), [0.181, 0.146, 0.123], [1, 0, 0], f, 0.010)   # 181 + 20 > 200


def test_fit_release_fails_when_the_normal_does_not_enter():
    f = frame()
    x = -0.4316 - 0.10 + 0.119 / 2
    with pytest.raises(ValueError, match='PULL_DIRECTION_DOES_NOT_ENTER'):
        ts.fit_release(box_pose(x, 0.0, 0.3), [0.119, 0.142, 0.189], [-1, 0, 0], f, 0.010)


def test_release_record_checks_the_support_and_the_attitude():
    p = ts.settings(policy_config()); f = frame()
    pose = box_pose(-0.34, 0.0, 0.3)
    landing = dict(support_id='site_layout_layout_part_356', drop_m=0.05, landing_top_z_m=0.2)
    rec = ts.release_record(pose, [0.119, 0.142, 0.189], f, landing, ['site_layout_layout_part_356'], pose, pose, p,
                            measured_size=[0.113, 0.133, 0.175])
    assert rec['projection_inside'] and rec['drop_envelope_m'] == 0.05
    assert rec['drop_measured_m'] == pytest.approx(0.3 - 0.0875 - 0.2)
    with pytest.raises(ValueError, match=ts.RECEIVER_SUPPORT_MISMATCH):
        ts.release_record(pose, [0.119, 0.142, 0.189], f, dict(landing, support_id='site_layout_layout_part_387'),
                          ['site_layout_layout_part_356'], pose, pose, p)
    R = pose.copy(); a = 1e-3; R[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    with pytest.raises(ValueError, match='ATTITUDE_CHANGED'):
        ts.release_record(pose, [0.119, 0.142, 0.189], f, landing, ['site_layout_layout_part_356'], pose, R, p)


def turning():
    T = np.eye(4); T[:3, 3] = [-0.3415, -0.2930, 0.2 - 0.021]
    return ts.receiver_frame(dict(id='site_layout_layout_part_387', pose=T.tolist(), size=[0.292, 0.200, 0.042]))


def test_clearing_time_per_carton():
    p = ts.settings(policy_config())
    near = ts.clearing_time(box_pose(-0.34, -0.05, 0.29), [0.119, 0.142, 0.189], p, turning())
    far = ts.clearing_time(box_pose(-0.34, 0.09, 0.29), [0.119, 0.142, 0.189], p, turning())
    assert near['to_exit_s'] == pytest.approx((-0.05 + 0.071 + 0.1605) / 0.2)
    assert far['clearing_time_s'] - near['clearing_time_s'] == pytest.approx(0.14 / 0.2)
    assert near['margin_s'] == 0.5 and near['turning_s'] > 0


def test_outfeed_corridor_reaches_the_exit_and_covers_the_turning_belt():
    p = ts.settings(policy_config())
    landing = box_pose(-0.34, 0.05, 0.2 + 0.0945)
    clear = ts.clearing_time(landing, [0.119, 0.142, 0.189], p, turning())
    a, b = ts.outfeed_corridor(landing, [0.119, 0.142, 0.189], p, frame(), turning(), 10.0, clear)
    ca = ts.corners(a['pose'], a['size'])
    assert ca[:, 1].min() == pytest.approx(-0.1605 - 0.142) and ca[:, 1].max() == pytest.approx(0.05 + 0.071)
    cb = ts.corners(b['pose'], b['size'])
    assert cb[:, 2].max() == pytest.approx(0.2 + 0.189) and cb[:, 1].min() == pytest.approx(-0.393)
    assert a['valid_until_s'] == pytest.approx(10.0 + clear['clearing_time_s'])


def test_wait_only_when_blocked_by_the_corridor_alone():
    assert ts.blocked_only_by_corridor([['link_6', 'outfeed_corridor_transverse']])
    assert not ts.blocked_only_by_corridor([['link_6', 'outfeed_corridor_transverse'], ['carton', 'observed_3']])
    assert not ts.blocked_only_by_corridor([])
    assert ts.failure_cause(['link_3', 'site_layout_layout_part_155'], ['site_layout_layout_part_155']) == ts.RAISED_TRANSVERSE_BELT


def test_world_at_lift_moves_only_the_lift_and_keeps_the_rest():
    manifest = ROOT / 'assets/layout/derived/0b5be70827083977/site-layout.json'
    if not manifest.exists():
        pytest.skip('private site layout assets not present')
    from unloading_sim.eco65.site_mechanism import load_roles, LiftMechanism, cad_robot_base
    m = json.loads(manifest.read_text()); roles = load_roles(ROOT / 'configs/workcells/eco65_site_layout_roles_20261127.yaml')
    mech = LiftMechanism(m, roles); T = cad_robot_base(roles)
    home = ts.world_at_lift([], mech, T, -0.046)
    world = [dict(id='observed_1', pose=np.eye(4).tolist(), size=[.1, .1, .1], category='observed')] + home
    raised = ts.world_at_lift(world, mech, T, 0.44)
    assert raised[0] == world[0]
    by = {o['id']: o for o in raised}; old = {o['id']: o for o in world}
    belt = 'site_layout_layout_part_356'
    dz = np.asarray(by[belt]['pose'])[2, 3] - np.asarray(old[belt]['pose'])[2, 3]
    assert dz == pytest.approx(0.44 + 0.046, abs=1e-6) and by[belt]['lift_h_m'] == 0.44
    assert set(by) == set(old)


def mechanism_or_skip():
    manifest = ROOT / 'assets/layout/derived/0b5be70827083977/site-layout.json'
    if not manifest.exists():
        pytest.skip('private site layout assets not present')
    from unloading_sim.eco65.site_mechanism import load_roles, LiftMechanism, cad_robot_base
    m = json.loads(manifest.read_text()); roles = load_roles(ROOT / 'configs/workcells/eco65_site_layout_roles_20261127.yaml')
    return LiftMechanism(m, roles), cad_robot_base(roles)


def test_plan_a_cycle_structure_has_its_own_transfer_and_withdraw():
    from unloading_sim.workbench.single_carton import cycle_structure as cs
    configured = cs.settings(dict(cycle_structure=dict(mode=cs.OBSERVATION_MODE, basis='b', withdraw='NONE', withdraw_basis='w',
                                                       return_to='OBSERVATION_START_KEEP_J1', return_to_basis='r',
                                                       loaded_motion='DETACH_TRANSFER_ONE_SEGMENT', loaded_motion_basis='l')))
    a = ts.plan_a_policy(configured)
    assert a['stages'] == ['approach', 'contact', 'detach', 'transfer', 'withdraw', 'return_empty']
    assert configured['stages'] == ['approach', 'contact', 'detach_transfer', 'return_empty']
    assert cs.from_plan(a) == a and cs.returns_to_observation(a)
    with pytest.raises(ValueError):
        ts.plan_a_policy(None)


def test_receiver_from_the_lift_model_matches_the_phase0_report():
    mech, T = mechanism_or_skip()
    p = ts.settings(policy_config())
    f0 = ts.mechanism_part_frame(mech, T, p['transverse']['receiver_part_pattern'], 0.)
    assert f0['id'] == 'site_layout_layout_part_356' and f0['top_z'] == pytest.approx(-0.2201, abs=1e-4)
    assert 2 * f0['half_x'] == pytest.approx(0.200, abs=1e-3) and 2 * f0['half_y'] == pytest.approx(0.342, abs=1e-3)
    f1 = ts.mechanism_part_frame(mech, T, p['transverse']['receiver_part_pattern'], 0.44)
    assert f1['top_z'] - f0['top_z'] == pytest.approx(0.44, abs=1e-6)
    # The CAD lift axis (CAD +Y) is tilted 1.8e-4 rad in base (T_base_cad ICP fit): 0.44 m moves the centre 0.08 mm.
    assert np.allclose(f1['center'][:2], f0['center'][:2], atol=1e-4)
    turning = ts.mechanism_part_frame(mech, T, p['transverse']['turning_part_pattern'], 0.)
    assert turning['id'] == 'site_layout_layout_part_387'


def test_world_at_lift_restores_parts_pruned_below_the_workspace():
    mech, T = mechanism_or_skip()
    bounds = [[-1.0, -0.8, -0.15], [0.8, 0.8, 1.3]]          # the field workspace: belts at home are below z -0.15
    home = ts.world_at_lift([], mech, T, -0.046, workspace_bounds=bounds)
    ids = {o['id'] for o in home}
    assert 'site_layout_layout_part_356' not in ids and 'site_layout_layout_part_155' not in ids
    raised = ts.world_at_lift(home, mech, T, 0.437, workspace_bounds=bounds)
    by = {o['id']: o for o in raised}
    assert 'site_layout_layout_part_356' in by and 'site_layout_layout_part_155' in by
    assert all(o['lift_h_m'] == 0.437 for o in raised if o.get('role') in ('LIFT_TOP', 'BELT_INCLINED', 'BELT_SLIDER', 'LIFT_INTERIOR'))


def test_receiver_volumes_and_occupants():
    mech, T = mechanism_or_skip()
    c = policy_config(); c['release_strategy']['receiver_vision'] = dict(mode=ts.RECEIVER_VISION_MODE, height_m=0.2, basis='4.6')
    p = ts.settings(c)
    vols = ts.receiver_volumes(p, mech, T, -0.046)
    assert [v['id'] for v in vols] == ['receiver_volume_site_layout_layout_part_356', 'receiver_volume_site_layout_layout_part_387']
    on_belt = np.array([-0.34, 0.0, -0.266 + 0.06])
    assert ts.inside_volume(on_belt, vols[0]) and not ts.inside_volume(on_belt + [0, 0, 0.3], vols[0])
    obj = dict(pose=box_pose(-0.34, 0.0, -0.266 + 0.25).tolist(), size=[0.1, 0.1, 0.12])     # reaches 0.19 above the belt
    assert ts.touches_volume(obj, vols[0])
    obj = dict(pose=box_pose(-0.34, 0.0, -0.266 + 0.30).tolist(), size=[0.1, 0.1, 0.12])
    assert not ts.touches_volume(obj, vols[0])
    assert ts.receiver_volumes(ts.settings(policy_config()), mech, T, -0.046) == []


def test_debug_front_corridor_keeps_receiver_volume_objects():
    from unloading_sim.workbench.single_carton import debug_obstacles
    site = dict(debug_near_target_obstacles=dict(mode='REMOVE_RGBD_OBSTACLES_NEAR_TARGET_DEBUG', near_m=0.01, front_corridor_m=0.25, basis='b'))
    T = box_pose(-0.7, 0., 0.3); T[:3, :3] = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]     # local +Z (gripped face) = base +X
    box = dict(id='t', pose=T.tolist(), size_m=[0.189, 0.142, 0.119])
    obs = dict(id='observed_1', category='observed', pose=box_pose(-0.54, 0., 0.3).tolist(), size=[0.05, 0.05, 0.05])
    kept, ev = debug_obstacles.apply(site, [obs], [box], lambda w, b: [])
    assert ev['removed_count'] == 1 and ev['removed'][0]['near_targets'][0]['rule'] == 'FRONT_CORRIDOR'
    kept2, ev2 = debug_obstacles.apply(site, [obs], [box], lambda w, b: [], lambda o: o['id'] == 'observed_1')
    assert ev2['removed_count'] == 0 and kept2 == [obs]


def test_execution_cycle_refuses_a_plan_a_result():
    from unloading_sim.workbench.single_carton.cycle import Cycle

    class Vacuum:
        holding = False
    cycle = Cycle(None, Vacuum(), {}, lambda **e: None, None, None)
    with pytest.raises(ValueError, match='LIFT_INTERFACE_NOT_AVAILABLE'):
        cycle.ready('t', dict(release_strategy=dict(plan=ts.PLAN_A), segments=[]))


def test_config_check_of_the_release_strategy():
    from unloading_sim.workbench.single_carton.config import issues
    base = json.loads((ROOT / 'docs/evidence/20261207_transverse_sync/single_carton.field_obsR_transverse_sync_20261208.json').read_text())
    assert not [e for e in issues(copy.deepcopy(base)) if e.startswith('release_strategy')]
    c = copy.deepcopy(base); c['release_strategy']['home_lift']['h_m'] = 0.0
    assert 'release_strategy: HOME_LIFT_DIFFERS_FROM_SITE_LAYOUT_LIFT_H' in issues(c)
    c = copy.deepcopy(base); c['release_strategy']['lift_interface']['status'] = 'AVAILABLE'
    assert any('LIFT_INTERFACE_AVAILABLE_NOT_IMPLEMENTED' in e for e in issues(c))
    c = copy.deepcopy(base); c['release_strategy']['lift_interface']['status'] = 'OFFLINE_PLAN_A_NOT_EXECUTABLE'
    assert any('PLAN_A_OFFLINE_NOT_FOR_A_FIELD_VARIANT' in e for e in issues(c))
    c = copy.deepcopy(base); c['planning_module'] = 'NATIVE'
    assert 'release_strategy: REQUIRES_PLANNING_MODULE_PYTHON' in issues(c)
