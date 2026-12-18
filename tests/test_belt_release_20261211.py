"""release_pose.transverse_belts (user 2026-12-11 on round 4 of job 51dcb764: "二是0号和1号可以放横带，两条短的，平行于y轴的
传送带，都是横带"): belt points after the longitudinal region, footprint inside the belt."""
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import release_pose as rp
from unloading_sim.workbench.single_carton.planner import SinglePlanner

BELT_A = dict(id='layout_part_356', x_m=[-0.4416, -0.2416], y_m=[-0.1605, 0.1815], top_z_m=-0.2661, geometry_basis='STEP 356')
BELT_B = dict(id='layout_part_387', x_m=[-0.4876, -0.1955], y_m=[-0.393, -0.193], top_z_m=-0.2661, geometry_basis='STEP 387')


def policy(**belts):
    value = dict(mode=rp.MODE, basis='b', position_xy_m=[-0.1, -0.3], start_height_m=0.2, position_basis='p',
                 position_region=dict(x_m=[-0.16, -0.04], y_m=[-0.32, -0.28], step_m=0.02, basis='r'))
    if belts:
        value['transverse_belts'] = dict(mode=rp.BELTS_MODE, belts=belts.get('belts', [BELT_A, BELT_B]), step_m=0.02, reserve_m=0.01,
                                         basis='user 2026-12-11')
    return value


def test_absent_is_unchanged():
    value = policy()
    assert rp.belts(value) is None and rp.belt_points(value) == []
    points, receivers = rp.release_points(value)
    assert points == rp.region_points(value) and receivers == {}


def test_belt_points_after_the_region_centre_first():
    value = policy(belts=[BELT_A, BELT_B])
    points, receivers = rp.release_points(value)
    region = rp.region_points(value)
    assert points[:len(region)] == region and len(region) == 21
    first = points[len(region)]
    assert first == pytest.approx(((-0.4416 - 0.2416) / 2, (-0.1605 + 0.1815) / 2))
    ids = [receivers[(round(p[0], 6), round(p[1], 6))]['id'] for p in points[len(region):]]
    assert ids == sorted(ids) and set(ids) == {'layout_part_356', 'layout_part_387'}     # belt after belt, in the listed order
    for p in points[len(region):]:
        b = receivers[(round(p[0], 6), round(p[1], 6))]
        assert b['x_m'][0] + 0.01 - 1e-9 <= p[0] <= b['x_m'][1] - 0.01 + 1e-9
        assert b['y_m'][0] + 0.01 - 1e-9 <= p[1] <= b['y_m'][1] - 0.01 + 1e-9
        assert b['reserve_m'] == 0.01


@pytest.mark.parametrize('bad', [dict(mode='X'), dict(belts=[]), dict(step_m=0.5), dict(reserve_m=0.2),
                                 dict(belts=[dict(BELT_A, x_m=[0, 0.01])]), dict(belts=[BELT_A, BELT_A]),
                                 dict(belts=[{k: v for k, v in BELT_A.items() if k != 'geometry_basis'}])])
def test_invalid_settings_refused(bad):
    value = policy(belts=[BELT_A])
    value['transverse_belts'].update(bad)
    with pytest.raises(ValueError):
        rp.belts(value)


def test_needs_the_separated_cycle():
    value = policy(belts=[BELT_A])
    without_region = {k: v for k, v in value.items() if k != 'position_region'}
    with pytest.raises(ValueError, match='TRANSVERSE_BELTS_REQUIRE'):
        rp.policy(dict(release_pose=without_region))
    ok = rp.policy(dict(release_pose=value, cycle_structure=dict(mode=rp.OBSERVATION_CYCLE_MODE)))
    assert ok['transverse_belts']['belts'][0]['id'] == 'layout_part_356'


def tool_down(x, y, z, yaw=0.):
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.eye(4); T[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]]) @ np.diag([1., -1., -1.]); T[:3, 3] = [x, y, z]
    return T


def test_footprint_inside_and_outside():
    belt = dict(BELT_A, reserve_m=0.01)
    hang = np.eye(4); hang[2, 3] = 0.062                       # carton centre 62 mm along the tool axis (below the TCP)
    inside = rp.footprint_on_belt(tool_down(-0.3416, 0.0105, 0.2), hang, [0.156, 0.229, 0.124], belt)
    assert inside['inside'] and inside['drop_to_belt_m'] == pytest.approx(0.2 - 0.124 + 0.2661)
    turned = rp.footprint_on_belt(tool_down(-0.3416, 0.0105, 0.2, np.pi / 2), hang, [0.156, 0.229, 0.124], belt)
    assert not turned['inside'] and turned['shortfall_m']['x_plus'] > 0 and turned['shortfall_m']['x_minus'] > 0
    edge = rp.footprint_on_belt(tool_down(-0.30, 0.0105, 0.2), hang, [0.156, 0.229, 0.124], belt)
    assert not edge['inside'] and edge['shortfall_m']['x_plus'] == pytest.approx(-0.30 + 0.078 - (-0.2416 - 0.01))


def fake_planner(value, solutions):
    calls = []

    def endpoint_ik(goal, seeds, sub, name, cancelled, ref, client=None):
        calls.append(name); return solutions(goal), None
    model = SimpleNamespace(tcp=lambda q: np.asarray(q['T']) if isinstance(q, dict) else np.asarray(q))
    return SimpleNamespace(release_policy=value, endpoint_ik=endpoint_ik, coordinate_model=model, belt_at_lift=lambda receiver: receiver), calls


def test_option_refuses_a_point_whose_footprint_does_not_fit_before_any_ik():
    value = dict(policy(belts=[BELT_A]), edge_alignment=dict(mode=rp.EDGE_MODE, basis='user 2026-12-09'))
    C = np.eye(4); C[:3, :3] = np.array([[0, 0, -1.], [0, -1., 0], [-1., 0, 0]]); C[:3, 3] = [-0.66, -0.17, 0.2]   # front grip, tool along -X
    box = dict(pose=(C @ np.array([[1., 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0.062], [0, 0, 0, 1]])).tolist(), size_m=[0.156, 0.229, 0.124])
    planner, calls = fake_planner(value, lambda g: [])
    note = {}
    out = SinglePlanner.region_release_option(planner, (-0.27, 0.0105), np.zeros(6), [np.zeros(6)], C, 0., None, 't', box=box,
                                              receiver=dict(BELT_A, reserve_m=0.01), note=note)
    assert out is None and note['reason'] == 'CARRIED_CARTON_FOOTPRINT_NOT_INSIDE_THE_TRANSVERSE_BELT' and calls == []
    note = {}
    out = SinglePlanner.region_release_option(planner, (-0.3416, 0.0105), np.zeros(6), [np.zeros(6)], C, 0., None, 't', box=box,
                                              receiver=dict(BELT_A, reserve_m=0.01), note=note)
    # the smallest edge turn fits (the carton square to the belt), the turned-by-90 deg ones do not; only the fitting
    # turns reach the IK
    assert out is None and 'reason' not in note and calls
    fits = [f['inside'] for f in note['footprint']]
    assert fits[0] and len(calls) == sum(fits)
