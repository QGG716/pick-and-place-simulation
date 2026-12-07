"""Task 2026-12-07 support_front_pull (user decisions 2026-12-07):
1. "支撑体去掉倾斜外凸（正面竖直），让顶面前棱和上箱正面对齐" -> geometry.support_front_policy;
2. "外拉 = 厚度 + 6 cm，对高箱是ok的", "矮箱的余量定 6 cm" -> detach_pull_extent ALONG_PULL_DIRECTION;
3. the answer to "如果厚度测得不准，要怎么办" -> missing_boundary_policy.thickness_check GROW_TO_TYPE_EDGE.
Synthetic data only; no device, nothing executable."""
from copy import deepcopy
from types import SimpleNamespace

import numpy as np
import pytest

from test_single_carton_candidate_strategy import example
from test_single_carton_variable_geometry import measured_box
from unloading_sim.workbench.single_carton.config import issues
from unloading_sim.workbench.single_carton.geometry import corners, recover
from unloading_sim.workbench.single_carton.measured_envelope import (checked_axis_extents, default_axis_extents,
                                                                     missing_boundary_policy)
from unloading_sim.workbench.single_carton.payload_clearance import carried_box, checked_size_index
from unloading_sim.workbench.single_carton.planner import (SinglePlanner, detach_pull_extent, own_resting_support_id,
                                                           pull_extent)
from unloading_sim.workbench.single_carton.stack_support import (infer_supports, support_front_policy, support_solids)

THETA = np.deg2rad(3.)                    # support plane tilt (falls toward the robot, +X here)
N = np.array([np.sin(THETA), 0., np.cos(THETA)])
FACE = np.array([np.cos(THETA), 0., -np.sin(THETA)])    # upper measured front-face normal (+X, toward the robot)
XU, ZB = .40, .30                         # upper bottom-front edge
SIZE_UP = [.175, .113, .10]               # measured box: lateral, height, depth
FRONT = dict(mode='VERTICAL_ALIGNED_TO_UPPER_FACE', alignment_tolerance_m=.05, basis='SYNTHETIC')
STACK = dict(mode='USER_CONFIRMED_TWO_CARTON_STACK', basis='SYNTHETIC')
RESTING = dict(mode='GENERAL_RESTING_CONTACT', basis='SYNTHETIC')


def stack(offset_m, kind='FRONT_FACE', front=True, entry='confirmed'):
    """An upper carton on a 3 deg tilted support, a lower whose vertical front lies ``offset_m``
    behind (+ in front of) the upper's face; kind FRONT_FACE (upright lower face) or TOP_FACE
    (the lower seen from above: the frontmost-return bound)."""
    R = np.column_stack((np.cross(N, FACE), N, FACE))
    Pb = np.array([XU, 0., ZB])
    C = Pb - FACE*SIZE_UP[2]/2 + N*SIZE_UP[1]/2
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = C
    box = dict(id='upper', detection_index=0, pose=T.tolist(), size_m=list(SIZE_UP), corners_m=corners(T, SIZE_UP).tolist(),
               measured_box=dict(pose=T.tolist(), size_m=list(SIZE_UP), corners_m=corners(T, SIZE_UP).tolist(), faces=[]), faces=[],
               quality=dict(all_dimensions_source='RGBD_VISIBLE_BOUNDARIES'))
    H, W = 60, 80
    y, x = np.indices((H, W)); lat = (x-40)*.003
    upper = y < 30; lower = ~upper
    pts = np.zeros((H, W, 3))
    s = (29-y[upper])*.003+.005                              # up the upper face
    pts[upper] = Pb + np.outer(lat[upper], [0, 1., 0]) + np.outer(s, N)
    plane = N@Pb-.003                                         # support plane (measured bottom - 3 mm face pad)
    xl = XU-offset_m
    if kind == 'FRONT_FACE':
        top = (plane-N[0]*xl)/N[2]
        depth = (y[lower]-30)*.004+.001                       # below the plane
        pts[lower] = np.stack([np.full(depth.shape, xl), lat[lower], top-depth], -1)
        face = dict(center_m=[xl, 0., top-.06], normal=[1., 0., 0.], u=[0., 1., 0.], v=[0., 0., 1.])
        uv = np.stack([pts[lower][:, 1], pts[lower][:, 2]-face['center_m'][2]], -1)
    else:
        back = (y[lower]-30)*.003                             # across the lower top, from its front edge inward
        xx = xl-back
        zz = (plane-.002-N[0]*xx)/N[2]
        pts[lower] = np.stack([xx, lat[lower], zz], -1)
        c = np.array([xl-.04, 0., (plane-.002-N[0]*(xl-.04))/N[2]])
        u = np.array([0., 1., 0.]); v = np.cross(N, u)
        face = dict(center_m=c.tolist(), normal=N.tolist(), u=u.tolist(), v=v.tolist())
        uv = np.stack([(pts[lower]-c)@u, (pts[lower]-c)@v], -1)
    face['support_points_uv_m'] = uv.tolist()
    obs = SimpleNamespace(frame=SimpleNamespace(observation_id='synthetic-support-front'))
    result = SimpleNamespace(masks=[upper, lower])
    rejected = [dict(detection_index=1, evidence=dict(observed_face=face))]
    site = dict(workspace_bounds_m=[[-.8, -.8, -.15], [.8, .8, 1.3]])
    geometry = dict(size_policy='MEASURED_PER_INSTANCE', size_policy_basis='SYNTHETIC')
    if entry == 'confirmed':geometry['confirmed_stack_support'] = STACK
    else:geometry['resting_contact_policy'] = RESTING
    if front is True:geometry['support_front_policy'] = FRONT
    elif front is not None:geometry['support_front_policy'] = front
    valid = np.ones((H, W), bool)
    return obs, result, [box], rejected, site, geometry, pts, valid


def solid_corners(o):
    return corners(o['pose'], o['size'])


def check_parts(body, record, aligned_expected):
    f = record['support_front']; plane = body['support_plane']
    n = np.asarray(plane['normal_world']); d = plane['offset_m']
    parts = support_solids(body)
    assert [p['support_front_part'] for p in parts] == ['TOP_SLAB', 'BODY'] and f['applied']
    assert [p['id'] for p in parts] == [body['id']+'_top', body['id']+'_body']
    for p in parts:   # same category, binding and support plane as the body
        for k in ('category', 'supports_target_id', 'detection_index', 'support_plane', 'support_basis'):
            assert p[k] == body[k]
    slab, main = parts
    fw = np.asarray(f['front_normal_world']); h = f['front_plane_offset_m']
    # vertical front: the body's x is the horizontal f, its z world vertical
    B = np.asarray(main['pose'])[:3, :3]
    np.testing.assert_allclose(B[:, 0], fw, atol=1e-12); np.testing.assert_allclose(B[:, 2], [0, 0, 1.], atol=1e-12)
    assert abs(fw[2]) < 1e-12
    # nothing above the support plane
    for p in parts:assert np.max(solid_corners(p)@n) <= d+1e-9
    # slab top exactly on the plane
    S = np.asarray(slab['pose']); top = S[:3, 3]+S[:3, 2]*np.asarray(slab['size'])[2]/2
    assert n@top == pytest.approx(d, abs=1e-9)
    # no part beyond the front plane; the slab's top-front edge at the target within 2 mm of the plane
    for p in parts:assert np.max(solid_corners(p)@fw) <= h+1e-9
    assert f['top_front_edge_residual_m'] <= .002
    P = np.asarray(f['upper_front_point_m'])
    if aligned_expected:
        assert f['aligned'] and abs(fw@P-h) < 1e-12 and abs(f['top_front_edge_minus_upper_m']) <= .002
    # no gap between the body top and the slab: on the body top inside the slab footprint, the slab reaches down to it
    hs = np.asarray(slab['size'])/2; hb = np.asarray(main['size'])/2; M = np.asarray(main['pose'])
    rng = np.random.default_rng(1)
    for a, bb in rng.uniform(-1, 1, (400, 2)):
        q = M[:3, 3]+M[:3, :3]@np.array([a*hb[0], bb*hb[1], hb[2]])        # a point of the body top
        local = (q-S[:3, 3])@S[:3, :3]
        if np.all(abs(local[:2]) <= hs[:2]):assert local[2] >= -hs[2]-1e-9   # at or above the slab bottom
    # the body top is the lowest plane point over its footprint
    foot = [M[:3, 3]+M[:3, :3]@np.array([i*hb[0], j*hb[1], hb[2]]) for i in (-1, 1) for j in (-1, 1)]
    assert min(d-n@q for q in foot) == pytest.approx(0., abs=1e-9)
    return f


@pytest.mark.parametrize('entry', ['confirmed', 'general'])
@pytest.mark.parametrize('offset', [0., .02])
def test_aligned_vertical_front_on_both_entries(entry, offset):
    bodies, records = infer_supports(*stack(offset, entry=entry))
    (body, record), = bodies.values()
    assert record['support_front']['front_bound_kind'] == 'LOWER_OBSERVED_FRONT_FACE_PLANE'
    f = check_parts(body, record, True)
    # the lower's own front bound (its face + 4 mm band) is offset - 4 mm behind P_upper
    assert f['lower_front_bound_minus_upper_m'] == pytest.approx(-offset+.004, abs=.002)
    # the tilted cuboid leaned out past the lower's own front bound by height x tan(3 deg)
    assert f['original_top_front_overhang_m'] > f['lower_front_bound_minus_upper_m']+.02 and f['applied_shift_m'] == pytest.approx(
        f['original_top_front_overhang_m']-f['top_front_edge_minus_upper_m'], abs=1e-12)


@pytest.mark.parametrize('entry', ['confirmed', 'general'])
def test_lower_front_beyond_the_tolerance_is_vertical_at_its_own_bound_and_recorded(entry):
    bodies, records = infer_supports(*stack(.06, entry=entry))
    (body, record), = bodies.values()
    f = check_parts(body, record, False)
    assert f['status'] == 'LOWER_FRONT_NOT_ALIGNED' and not f['aligned']
    assert f['lower_front_bound_minus_upper_m'] == pytest.approx(-.056, abs=.002)
    assert f['front_plane_offset_m'] == pytest.approx(np.asarray(f['front_normal_world'])@np.asarray(f['lower_front_bound_point_m']), abs=1e-12)


def test_frontmost_return_bound_of_a_lower_seen_from_above():
    bodies, records = infer_supports(*stack(0., kind='TOP_FACE', entry='general'))
    (body, record), = bodies.values()
    assert record['front_bound']['kind'] == 'FRONTMOST_OBSERVED_LOWER_RETURN_ALONG_UPPER_FACE_DIRECTION'
    assert record['support_front']['front_bound_kind'] == 'FRONTMOST_OBSERVED_LOWER_RETURN_ALONG_UPPER_FACE_DIRECTION'
    check_parts(body, record, True)


@pytest.mark.parametrize('entry', ['confirmed', 'general'])
def test_off_or_absent_keeps_the_single_cuboid_bit_for_bit(entry):
    ref = infer_supports(*stack(.02, front=None, entry=entry))
    off = infer_supports(*stack(.02, front=dict(mode='OFF', basis='X'), entry=entry))
    assert repr(ref) == repr(off)
    (body, record), = ref[0].values()
    assert 'support_parts' not in body and 'support_front' not in record and support_solids(body) == [body]


def test_support_front_policy_is_validated():
    assert support_front_policy({}) is None and support_front_policy(dict(support_front_policy=dict(mode='OFF'))) is None
    assert support_front_policy(dict(support_front_policy=FRONT))['alignment_tolerance_m'] == .05
    for bad in (dict(FRONT, basis=' '), dict(FRONT, mode='X'), dict(FRONT, alignment_tolerance_m=.2), dict(FRONT, extra=1)):
        with pytest.raises(ValueError):support_front_policy(dict(support_front_policy=bad))


def test_scene_uses_the_two_parts_everywhere(monkeypatch):
    from unloading_sim.workbench.single_carton import site_scene
    obs, result, boxes, rejected, site, geometry, points, valid = stack(0.)
    shape = valid.shape
    obs.frame.rgb = np.zeros((*shape, 3), np.uint8); obs.frame.depth = np.full(shape, 500, np.uint16)
    obs.frame.depth_scale_m = .001; obs.frame.intrinsics = dict(width=shape[1], height=shape[0], fx=200, fy=200, ppx=40, ppy=30,
                                                                coeffs=[0]*5, model='SYNTHETIC_PINHOLE')
    obs.world_camera = np.eye(4); obs.q_capture = np.zeros(6); result.observation_id = obs.frame.observation_id
    site.update(voxel_m=.08, unknown_policy='USER_CONFIRMED_CLEAR', unknown_clearance_basis='SYNTHETIC', fixed_obstacles=[])
    monkeypatch.setattr(site_scene, 'metric_points', lambda frame: points)
    scene = site_scene.build_scene(obs, result, boxes, site, unresolved_cartons=rejected, geometry=geometry)
    ids = [o['id'] for o in scene['world'] if o.get('support_front_of')]
    base = scene['confirmed_stack_support'][0]['object_id']
    assert ids == [base+'_top', base+'_body'] and base not in [o['id'] for o in scene['world']]
    assert base+'_top' in scene['observed_supports'] and base+'_body' in scene['observed_supports']
    lean = scene['confirmed_stack_support'][0]['support_front']['lower_returns_in_removed_front_lean']
    assert lean['treatment'].startswith('REPRESENTED_BY_THE_ALIGNED_SUPPORT')


def test_own_support_ids_include_the_two_parts():
    assert own_resting_support_id('rgbd_resting_support_2_for_c-1', 'c-1')
    assert own_resting_support_id('rgbd_resting_support_2_for_c-1_top', 'c-1')
    assert own_resting_support_id('rgbd_resting_support_2_for_c-1_body', 'c-1')
    assert not own_resting_support_id('rgbd_resting_support_2_for_c-11_top', 'c-1')
    assert not own_resting_support_id('rgbd_resting_support_2_for_c-1_beside_0', 'c-1')


# -- 2. detach pull ----------------------------------------------------------------------------------
PULL = dict(mode='ALONG_PULL_DIRECTION', basis='SYNTHETIC')


def planner_stub(site):
    return SimpleNamespace(site=site, detach_goals=SinglePlanner.detach_goals)


def pull_case(yaw_deg=0.):
    R = np.eye(3)
    c, s = np.cos(np.deg2rad(yaw_deg)), np.sin(np.deg2rad(yaw_deg))
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])@np.array([[0, 0, 1.], [1., 0, 0], [0, 1., 0]])   # +Z of the box along +X
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [.6, 0, .4]
    box = dict(id='c', pose=T.tolist(), size_m=[.185, .151, .119], corners_m=corners(T, [.185, .151, .119]).tolist())
    actual = np.eye(4); actual[:3, 3] = [.7, 0, .4]
    candidate = dict(face=dict(normal=[-1., 0., 0.]))
    return actual, box, candidate


def test_outward_goal_is_the_extent_along_the_pull_plus_the_clearance_plus_the_rise():
    actual, box, candidate = pull_case()
    site = dict(detach_pull_extent=PULL, detach_outward_clearance_m=[.06],
                detach_outward_rise=dict(mode='ALONG_NEAR_VERTICAL_EDGE', basis='SYNTHETIC'))
    goals = dict(SinglePlanner.allowed_detach_goals(planner_stub(site), actual, box, candidate))
    move = goals['OUTWARD'][:3, 3]-actual[:3, 3]
    assert pull_extent(box, candidate, 'ALONG_PULL_DIRECTION')[0] == pytest.approx(.119, abs=1e-12)
    assert -move[0] == pytest.approx(.119+.06, abs=1e-12) and move[2] == pytest.approx(.01, abs=1e-12)
    assert 'OUTWARD_100MM' not in goals


def test_a_turned_envelope_uses_its_projected_extent():
    actual, box, candidate = pull_case(yaw_deg=30.)
    R = np.asarray(box['pose'])[:3, :3]; n = np.array([-1., 0, 0])
    expected = sum(abs(n@R[:, i])*box['size_m'][i] for i in range(3))
    assert pull_extent(box, candidate, 'ALONG_PULL_DIRECTION')[0] == pytest.approx(expected, abs=1e-12)
    assert expected > .119                                # a turned envelope reaches farther along the pull
    goals = dict(SinglePlanner.allowed_detach_goals(planner_stub(dict(detach_pull_extent=PULL, detach_outward_clearance_m=[.06])),
                                                    actual, box, candidate))
    assert -(goals['OUTWARD'][0, 3]-actual[0, 3]) == pytest.approx(expected+.06, abs=1e-12)


def test_merged_segment_straight_minimum_follows_the_pull():
    actual, box, candidate = pull_case()
    on = SimpleNamespace(site=dict(detach_pull_extent=PULL))
    assert SinglePlanner.detach_transfer_straight_min(on, box, candidate, 'OUTWARD') == pytest.approx(.119, abs=1e-12)
    assert SinglePlanner.detach_transfer_straight_min(on, box, candidate, 'OUTWARD_100MM') == pytest.approx(.119, abs=1e-12)
    assert SinglePlanner.detach_transfer_straight_min(on, box, candidate, 'VERTICAL_CLEARANCE') == .185
    off = SimpleNamespace(site={})
    assert SinglePlanner.detach_transfer_straight_min(off, box, candidate, 'OUTWARD') == float(max(box['size_m']))
    # the straight minimum equals the OUTWARD goal's pull (both the extent along the face normal)
    goals = dict(SinglePlanner.allowed_detach_goals(planner_stub(dict(detach_pull_extent=PULL, detach_outward_clearance_m=[.06])),
                                                    actual, box, candidate))
    assert -(goals['OUTWARD'][0, 3]-actual[0, 3])-.06 == pytest.approx(
        SinglePlanner.detach_transfer_straight_min(on, box, candidate, 'OUTWARD'), abs=1e-12)


@pytest.mark.parametrize('rise', [None, dict(mode='ALONG_NEAR_VERTICAL_EDGE', basis='X')])
def test_pull_off_keeps_every_goal_bit_for_bit(rise):
    actual, box, candidate = pull_case(yaw_deg=7.)
    site = dict(detach_outward_clearance_m=[.06, .10]); old = SinglePlanner.detach_goals
    if rise:site['detach_outward_rise'] = rise
    for s in (site, dict(site, detach_pull_extent=dict(mode='LARGEST_EXTENT'))):
        got = SinglePlanner.allowed_detach_goals(planner_stub(s), actual, box, candidate)
        ref = (old(actual, box, candidate, .06, [.10]) if rise is None else old(actual, box, candidate, .06, [.10], rise='ALONG_NEAR_VERTICAL_EDGE'))
        assert [n for n, _ in got] == [n for n, _ in ref]
        assert all(np.array_equal(a, b) for (_, a), (_, b) in zip(got, ref))


def test_a_carton_size_mismatch_keeps_the_largest_extent():
    actual, box, candidate = pull_case()
    box['uncertainty'] = dict(thickness_check=dict(result='CARTON_SIZE_MISMATCH'))
    assert pull_extent(box, candidate, 'ALONG_PULL_DIRECTION') == (.185, 'LARGEST_EXTENT_CARTON_SIZE_MISMATCH')


# -- 3. thickness check ------------------------------------------------------------------------------
TYPE = [.175, .133, .113]
LW = 'LENGTH_WIDTH_FACE_TOWARD_ROBOT'


def test_short_carton_own_thickness_grows_to_the_type_edge():
    ext, order, rec = checked_axis_extents(TYPE, [.105, .130, .155], [True, True], .155, LW, .012)
    assert ext == [.113, .133, .175] and order == [2, 1, 0] and rec['result'] == 'THICKNESS_GREW_TO_TYPE_EDGE'
    assert rec['reason'] == 'OWN_MEASURED_THICKNESS_ABOVE_DEFAULT_PLUS_TOLERANCE'


def test_tall_carton_keeps_the_default_thickness():
    ext, order, rec = checked_axis_extents(TYPE, [.168, .133, .060], [True, True], .060, LW, .012)
    assert ext == [.175, .133, .113] and rec['result'] == 'DEFAULT_ASSIGNMENT'
    assert ext == default_axis_extents(TYPE, [.168, .133, .060], LW)[0]


def test_lone_face_takes_113():
    ext, _, rec = checked_axis_extents(TYPE, [.131, .173, .001], [True, True], None, LW, .012)
    assert ext == [.133, .175, .113] and rec['result'] == 'DEFAULT_ASSIGNMENT'


def test_an_edge_without_boundary_evidence_is_a_lower_bound_and_takes_the_largest_consistent_edge():
    # LENGTH_WIDTH: the evidenced 0.140 can only be the 133, so the occluded 0.120 is the 175 (closest would give 133)
    assert checked_axis_extents(TYPE, [.120, .140, .001], [False, True], None, LW, .012)[0] == [.175, .133, .113]
    assert default_axis_extents(TYPE, [.120, .140, .001], LW)[0] == [.133, .175, .113]
    # CLOSEST_SPANS: an occluded edge measured 0.120 takes the 133 (both 113 and 133 satisfy the bound)
    assert checked_axis_extents(TYPE, [.168, .120, .001], [True, False], None, 'CLOSEST_SPANS', .012)[0] == [.175, .133, .113]
    assert default_axis_extents(TYPE, [.168, .120, .001], None)[0] == [.175, .113, .133]


def test_a_span_midway_between_two_edges_takes_the_larger_thickness():
    ext, _, rec = checked_axis_extents(TYPE, [.123, .175, .001], [True, True], None, 'CLOSEST_SPANS', .012)
    assert ext == [.113, .175, .133] and ext[2] == .133


def test_an_evidenced_edge_matching_no_type_edge_is_a_size_mismatch():
    ext, order, rec = checked_axis_extents(TYPE, [.220, .133, .001], [True, True], None, LW, .012)
    assert ext is None and order is None and rec['result'] == 'CARTON_SIZE_MISMATCH'
    # an unevidenced 0.220 is only a lower bound above every type edge: no consistent assignment either
    assert checked_axis_extents(TYPE, [.220, .133, .001], [False, True], None, LW, .012)[2]['result'] == 'CARTON_SIZE_MISMATCH'


def test_thickness_check_in_the_envelope_and_the_mismatch_fallback():
    DEFAULT = dict(mode='DEFAULT_SIZE', size_m=TYPE, facing=LW, basis='SYNTHETIC')
    CHECK = dict(mode='GROW_TO_TYPE_EDGE', tolerance_m=.012, basis='SYNTHETIC')
    single = dict(mode='BOUND_BY_MAX_CARTON_EXTENT', basis='SYNTHETIC')
    p, m, c, R = measured_box((.133, .113, .001), angles=(0, 0, 0))     # a lone face 133 x 113: no type face... (113 x 133 of a short carton)
    on = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.2, single_face=single,
                 missing_policy=dict(DEFAULT, thickness_check=CHECK))
    tc = on['uncertainty']['thickness_check']
    assert tc['face_edges_evidenced'] == [True, True]                 # an isolated carton: every face edge is a depth edge
    # face 133 x 113 under LENGTH_WIDTH (the 113 would be the thickness) is inconsistent: the type turns to 113 x 133 face
    assert tc['result'] == 'THICKNESS_GREW_TO_TYPE_EDGE' and tc['thickness_m'] == .175
    back = next(i for i in on['uncertainty']['intervals'] if (i['axis'], i['side']) == (2, -1))
    assert back['default_size']['default_m'] == .175 and .175 <= on['size_m'][2] <= .175+.012
    p, m, _, _ = measured_box((.22, .133, .001), angles=(0, 0, 0))
    bad = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.3, single_face=single,
                  missing_policy=dict(DEFAULT, thickness_check=CHECK))
    assert bad['uncertainty']['thickness_check']['result'] == 'CARTON_SIZE_MISMATCH'
    assert 'missing_boundary_policy' not in bad['uncertainty']
    assert next(i for i in bad['uncertainty']['intervals'] if (i['axis'], i['side']) == (2, -1))['method'] in (
        'MISSING_BOUNDARY_MAXIMUM_EXTENT', 'SENSOR_FREE_RECTANGLE_SPAN_BOUND')


def test_thickness_check_off_keeps_the_envelope_bit_for_bit():
    DEFAULT = dict(mode='DEFAULT_SIZE', size_m=TYPE, facing=LW, basis='SYNTHETIC')
    single = dict(mode='BOUND_BY_MAX_CARTON_EXTENT', basis='SYNTHETIC')
    p, m, _, _ = measured_box((.173, .131, .001), angles=(0, 0, 0))
    a = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.2, single_face=single, missing_policy=DEFAULT)
    b = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.2, single_face=single, missing_policy=dict(DEFAULT))
    assert repr(a) == repr(b) and 'thickness_check' not in a['uncertainty']
    # with the check on, a tall carton's envelope geometry is unchanged (only the record is added)
    c = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.2, single_face=single,
                missing_policy=dict(DEFAULT, thickness_check=dict(mode='GROW_TO_TYPE_EDGE', tolerance_m=.012, basis='S')))
    for k in ('pose', 'size_m', 'corners_m'):assert c[k] == a[k]
    assert c['uncertainty']['intervals'] == a['uncertainty']['intervals']


def test_carried_box_follows_the_per_axis_assignment():
    carton = [.177, .134, .113]
    T = np.eye(4); size = [.124, .148, .182]                 # a short carton's envelope: face 124 x 148, thickness 182
    face = [0., 0., 1.]
    unc = dict(thickness_check=dict(result='THICKNESS_GREW_TO_TYPE_EDGE', size_index_per_axis=[2, 1, 0]))
    A, real = carried_box(np.eye(4), size, face, T, carton, size_index=checked_size_index(unc))
    np.testing.assert_allclose(real, [.113, .134, .177])
    assert A[2, 3] == pytest.approx((size[2]-.177)/2)       # front faces coincide
    A0, real0 = carried_box(np.eye(4), size, face, T, carton)  # without the check: the depth is always 113
    np.testing.assert_allclose(real0, [.134, .177, .113])
    assert checked_size_index(dict(thickness_check=dict(result='CARTON_SIZE_MISMATCH'))) is None
    assert checked_size_index({}) is None


# -- configuration -----------------------------------------------------------------------------------
def test_switches_need_a_basis_and_the_native_flow_refuses_them():
    c = example()
    g = dict(c['geometry'], max_carton_extent_m=.2, max_carton_extent_basis='X')
    DEFAULT = dict(mode='DEFAULT_SIZE', size_m=TYPE, facing=LW, basis='S')
    CHECK = dict(mode='GROW_TO_TYPE_EDGE', tolerance_m=.012, basis='S')
    good = dict(c, geometry=dict(g, support_front_policy=FRONT, missing_boundary_policy=dict(DEFAULT, thickness_check=CHECK)),
                detach_pull_extent=PULL)
    assert not any(k in e for e in issues(good) for k in ('support_front', 'thickness_check', 'detach_pull_extent'))
    assert any('support_front_policy' in e for e in issues(dict(good, geometry=dict(good['geometry'], support_front_policy=dict(FRONT, basis='')))))
    assert any('missing_boundary_policy' in e for e in issues(dict(good, geometry=dict(good['geometry'],
               missing_boundary_policy=dict(DEFAULT, thickness_check=dict(CHECK, basis=' '))))))
    assert any('detach_pull_extent' in e for e in issues(dict(good, detach_pull_extent=dict(PULL, basis=''))))
    with pytest.raises(ValueError):detach_pull_extent(dict(detach_pull_extent=dict(mode='X', basis='S')))
    with pytest.raises(ValueError):missing_boundary_policy(dict(g, missing_boundary_policy=dict(DEFAULT, thickness_check=dict(CHECK, tolerance_m=.05))))
    native = issues(dict(good, planning_module='NATIVE'))
    for k in ('support_front_policy', 'thickness_check', 'detach_pull_extent'):
        assert any(k in e and 'PYTHON' in e for e in native), k


# -- 1.2 other support objects under the target --------------------------------------------------------
def test_box_front_cut_keeps_the_back_and_puts_the_front_on_the_plane():
    from unloading_sim.workbench.single_carton.stack_support import cut_box_front
    T = np.eye(4); T[:3, 3] = [.50, 0, .25]
    o = dict(id='rgbd_support_x', pose=T.tolist(), size=[.20, .30, .02], category='observed_support')
    f = np.array([1., 0, 0])
    cut, amount = cut_box_front(o, f, .58)                 # front was at 0.60
    assert amount == pytest.approx(.02) and np.max(solid_corners(cut)@f) == pytest.approx(.58)
    assert np.min(solid_corners(cut)@f) == pytest.approx(.40) and cut['size'][1:] == [.30, .02]
    assert cut_box_front(o, f, .62) == (o, 0.)             # already behind the plane
    assert cut_box_front(o, f, .30)[0] is None              # entirely in front: the caller keeps it


def test_rest_overlap_support_piece_ends_at_the_front_plane():
    from unloading_sim.workbench.single_carton.rest_overlap import target_world, RULE
    R = np.column_stack(([0, 1., 0], [0, 0, 1.], [1., 0, 0]))  # measured +Z = world +X (toward the robot)
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [.40, 0, .30]
    size = [.175, .113, .10]
    target = dict(id='t', pose=T.tolist(), size_m=size, corners_m=corners(T, size).tolist(),
                  measured_box=dict(pose=T.tolist(), size_m=size))
    V = np.eye(4); V[:3, 3] = [.44, 0, .30-.0565-.01]        # an observed box under the bottom, 9 mm past the face (x .45)
    world = [dict(id='rgbd_observed_1', pose=V.tolist(), size=[.04, .05, .03], category='observed')]
    setting = dict(mode='UNRESOLVED_REST_OVERLAP_IGNORED', basis='S')
    _, ref = target_world(world, target, setting)
    out, rec = target_world(world, target, setting, front_setting=dict(FRONT))
    piece = next(o for o in out if o.get('rule') == RULE and o['category'] == 'confirmed_stack_support')
    v = np.asarray(piece['convex_mesh']['vertices'])
    assert piece['support_front']['applied'] and piece['support_front']['original_front_beyond_upper_m'] == pytest.approx(.01, abs=1e-9)
    assert v[:, 0].max() == pytest.approx(.45, abs=1e-9)    # the measured face plane x = .40 + .05
    ref_piece = next(o for o in target_world(world, target, setting)[0] if o.get('rule') == RULE and o['category'] == 'confirmed_stack_support')
    assert np.asarray(ref_piece['convex_mesh']['vertices'])[:, 0].max() == pytest.approx(.46, abs=1e-9) and 'support_front' not in ref_piece


def test_detach_profile_switch_needs_a_further_straight_profile():
    # 2026-12-07 (peer session on the 20261208 variant): with one straight clearance the switch would end the only
    # profile and fail the candidate; the configuration refuses it. Two clearances keep the round 3 report switch.
    import json
    from pathlib import Path
    switch = dict(mode='AFTER_K_OWN_SUPPORT_TRANSFER_LINE_REJECTS', k=1, basis='6.1 report')
    offline = dict(offline_configuration=dict(basis='test'), detach_profile_switch=switch)
    code = 'detach_profile_switch: DETACH_PROFILE_SWITCH_NEEDS_A_FURTHER_STRAIGHT_PROFILE'
    assert code in issues(dict(offline, detach_outward_clearance_m=[.06]))
    assert code in issues(dict(offline, detach_outward_clearance_m=.06))
    assert not [e for e in issues(dict(offline, detach_outward_clearance_m=[.06, .10])) if e.startswith('detach_profile_switch')]
    # The 20261208 variant (evidence copy) has one clearance and no switch; adding it is refused twice over.
    variant = json.loads((Path(__file__).resolve().parents[1] / 'docs/evidence/20261207_support_front_pull/'
                          'single_carton.field_obsR_20261208_support_front_pull.json').read_text())
    assert variant['detach_outward_clearance_m'] == [.06] and 'detach_profile_switch' not in variant
    errors = issues(dict(variant, detach_profile_switch=switch))
    assert code in errors and 'detach_profile_switch: REPORT_ONLY_NOT_FOR_A_FIELD_VARIANT' in errors
