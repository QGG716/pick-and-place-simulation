"""User decisions 2026-12-08 after field jobs 18:12-18:23 (tree 20261208-a86f6eb):
1. "一是要做多箱型，大箱子的尺寸是长213mm*宽140mm*高113mm" - missing_boundary_policy.carton_types;
2. "'任何物体只要顶面贴着箱底（0.4 mm 以内）就算支撑'，这个条件是不合理的" - own_support_binding;
and the record-only list keeping only the support bodies the native worker accepts (jobs 78431916 /
7fddb62b: SINGLE_CARTON_PAYLOAD_SUPPORT_OBJECT_INVALID)."""
from copy import deepcopy

import numpy as np
import pytest

from test_single_carton_variable_geometry import measured_box
from unloading_sim.workbench.single_carton.config import issues
from unloading_sim.workbench.single_carton.geometry import corners, recover
from unloading_sim.workbench.single_carton.measured_envelope import (checked_axis_extents, checked_type_extents,
                                                                     missing_boundary_policy)
from unloading_sim.workbench.single_carton.planner import SinglePlanner
from test_single_carton_candidate_strategy import example

SMALL = [.175, .133, .113]
LARGE = [.213, .140, .113]
LW = 'LENGTH_WIDTH_FACE_TOWARD_ROBOT'
CHECK = dict(mode='GROW_TO_TYPE_EDGE', tolerance_m=.012, basis='SYNTHETIC')
TYPES = dict(types=[dict(name='SMALL_175', size_m=SMALL), dict(name='LARGE_213', size_m=LARGE)], basis='SYNTHETIC')


def policy(**extra):
    g = dict(max_carton_extent_m=.23, max_carton_extent_basis='SYNTHETIC',
             missing_boundary_policy=dict(mode='DEFAULT_SIZE', size_m=SMALL, facing=LW, basis='SYNTHETIC',
                                          thickness_check=CHECK, carton_types=TYPES, **extra))
    return missing_boundary_policy(g)


# -- 1. carton types ---------------------------------------------------------------------------------
def test_carton_types_are_validated():
    assert policy()['carton_types']['types'][1] == dict(name='LARGE_213', size_m=LARGE)
    g = dict(max_carton_extent_m=.23, max_carton_extent_basis='SYNTHETIC',
             missing_boundary_policy=dict(mode='DEFAULT_SIZE', size_m=SMALL, facing=LW, basis='SYNTHETIC', carton_types=TYPES))
    with pytest.raises(ValueError, match='NEED_THICKNESS_CHECK'):
        missing_boundary_policy(g)
    bad = deepcopy(g); bad['missing_boundary_policy']['thickness_check'] = CHECK
    bad['missing_boundary_policy']['carton_types'] = dict(types=[TYPES['types'][1], TYPES['types'][0]], basis='S')
    with pytest.raises(ValueError, match='FIRST_MUST_BE_SIZE_M'):
        missing_boundary_policy(bad)
    bad['missing_boundary_policy']['carton_types'] = dict(types=[TYPES['types'][0]], basis='S')
    with pytest.raises(ValueError, match='CARTON_TYPES_INVALID'):
        missing_boundary_policy(bad)
    bad['missing_boundary_policy']['carton_types'] = dict(types=[TYPES['types'][0], dict(name='SMALL_175', size_m=LARGE)], basis='S')
    with pytest.raises(ValueError, match='CARTON_TYPE_INVALID'):
        missing_boundary_policy(bad)
    # every type must fit the maximum carton extent (0.20 m refuses the 213 mm type)
    small_max = deepcopy(g); small_max['max_carton_extent_m'] = .20; small_max['missing_boundary_policy']['thickness_check'] = CHECK
    with pytest.raises(ValueError, match='CARTON_TYPE_INVALID'):
        missing_boundary_policy(small_max)


def test_one_type_is_the_unchanged_check():
    one = dict(mode='DEFAULT_SIZE', size_m=SMALL, facing=LW, basis='S', thickness_check=CHECK)
    for span, ev, th in (([.168, .130, .06], [True, True], .06), ([.120, .140, .001], [False, True], None),
                         ([.220, .133, .001], [True, True], None)):
        assert checked_type_extents(one, span, ev, th) == checked_axis_extents(SMALL, span, ev, th, LW, .012)


def test_evidenced_large_face_takes_the_large_type():
    ext, order, rec = checked_type_extents(policy(), [.211, .140, .001], [True, True], None)
    assert ext == LARGE and rec['carton_type']['name'] == 'LARGE_213'
    assert rec['carton_type']['selection'] == 'EVIDENCED_FACE_EDGES_CLOSEST'
    assert [t['result'] for t in rec['carton_types']] == ['CARTON_SIZE_MISMATCH', 'DEFAULT_ASSIGNMENT']
    # the standing large carton of the field frames: face 140 wide x 210 high
    ext, _, rec = checked_type_extents(policy(), [.140, .210, .001], [True, True], None)
    assert ext == [.140, .213, .113] and rec['carton_type']['name'] == 'LARGE_213'


def test_evidenced_small_face_takes_the_small_type():
    ext, _, rec = checked_type_extents(policy(), [.168, .130, .081], [True, True], .081)
    assert ext == SMALL and rec['carton_type']['name'] == 'SMALL_175'
    assert rec['carton_type']['selection'] == 'EVIDENCED_FACE_EDGES_CLOSEST'


def test_an_unevidenced_length_is_a_tie_that_takes_the_largest_type():
    # width 136 evidenced (3 mm from 133, 4 mm from 140), length seen 150 without a boundary: both fit
    ext, _, rec = checked_type_extents(policy(), [.150, .136, .001], [False, True], None)
    assert rec['carton_type']['name'] == 'LARGE_213' and rec['carton_type']['selection'] == 'TIE_TAKES_THE_LARGEST_CARTON_TYPE'
    assert rec['carton_type']['tied'] == ['SMALL_175', 'LARGE_213'] and ext == LARGE


def test_no_type_fits_is_a_size_mismatch():
    ext, order, rec = checked_type_extents(policy(), [.300, .140, .001], [True, True], None)
    assert ext is None and order is None
    assert rec['result'] == 'CARTON_SIZE_MISMATCH' and rec['reason'] == 'NO_CARTON_TYPE_MATCHES'
    assert len(rec['carton_types']) == 2


def test_the_envelope_takes_the_matched_type():
    single = dict(mode='BOUND_BY_MAX_CARTON_EXTENT', basis='SYNTHETIC')
    p, m, _, _ = measured_box((.211, .140, .001), angles=(0, 0, 0))
    out = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.23, single_face=single,
                  missing_policy=policy())
    tc = out['uncertainty']['thickness_check']
    assert tc['carton_type']['name'] == 'LARGE_213' and tc['thickness_m'] == .113
    back = next(i for i in out['uncertainty']['intervals'] if (i['axis'], i['side']) == (2, -1))
    assert back['default_size']['default_m'] == .113
    # the same face at the old field maximum 0.20 m is refused (field jobs 18:17-18:18)
    with pytest.raises(Exception, match='MAXIMUM_EXTENT'):
        recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.20, single_face=single,
                missing_policy=dict(mode='DEFAULT_SIZE', size_m=SMALL, facing=LW, basis='S', thickness_check=CHECK))


def span_policy():
    p = policy()
    p['carton_types'] = dict(p['carton_types'], face_match='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION')
    return p


@pytest.mark.parametrize('span, thickness, name, extents', [
    # face spans measured on the field frames of 2026-12-08 (no face edge had a direct depth boundary)
    ([.1679, .1302], .081, 'SMALL_175', [.175, .133, .113]),     # old carton standing, length x width face
    ([.2117, .1401], .082, 'LARGE_213', [.213, .140, .113]),     # large carton, length x width face
    ([.1351, .1988], None, 'LARGE_213', [.140, .213, .113]),     # large carton standing, width x length face
    ([.1132, .1343], None, 'LARGE_213', [.113, .140, .213]),     # 113 high face, width 134: 133 / 140 within 5 mm -> larger
    ([.1395, .1134], None, 'LARGE_213', [.140, .113, .213]),     # 113 high face, width 140
    ([.1130, .1290], None, 'SMALL_175', [.113, .133, .175]),     # 113 high face, width 129: clearly the small one
])
def test_span_matching_reads_the_face_in_any_orientation(span, thickness, name, extents):
    ext, order, rec = checked_type_extents(span_policy(), span+[.001 if thickness is None else thickness], [False, False], thickness)
    assert rec['carton_type']['name'] == name and ext == extents and rec['result'] == 'SPAN_MATCHED_TYPE'
    assert [LARGE if name == 'LARGE_213' else SMALL][0][order[2]] == ext[2]


def test_span_matching_keeps_an_unmatched_span_a_lower_bound_and_refuses_no_fit():
    # a 43 mm sliver matches no edge: the largest type and thickness among the ties
    ext, _, rec = checked_type_extents(span_policy(), [.1356, .0433, .001], [False, False], None)
    assert rec['matched_face_axes'] == [0] and rec['carton_type']['name'] == 'LARGE_213' and ext[2] == .213
    ext, _, rec = checked_type_extents(span_policy(), [.221, .2095, .130], [False, False], .130)
    assert ext is None and rec['result'] == 'CARTON_SIZE_MISMATCH'


# -- 2. own supports ---------------------------------------------------------------------------------
def planner(site):
    p = SinglePlanner.__new__(SinglePlanner)
    p.site = site
    return p


def cube(oid, centre, size, category):
    T = np.eye(4); T[:3, 3] = centre
    return dict(id=oid, pose=T.tolist(), size=list(size), category=category)


def support_world():
    T = np.eye(4); T[:3, 3] = [.6, 0, .4]
    size = [.119, .175, .133]
    box = dict(id='c-0', pose=T.tolist(), size_m=size, corners_m=corners(T, size).tolist())
    bottom = .4-.133/2
    world = [cube('c-0', [.6, 0, .4], size, 'carton'),
             cube('rgbd_support_c-0', [.5, 0, bottom-.01], [.08, .2, .02], 'observed_support'),     # own, in front
             cube('rgbd_support_c-1', [.6, .12, bottom-.01], [.1, .1, .02], 'observed_support'),    # neighbour's, 3 cm beside
             cube('rgbd_support_c-2', [.6, .30, bottom-.01], [.1, .1, .02], 'observed_support'),    # neighbour's, 16 cm beside
             cube('rgbd_observed_7_12_10_s0', [.6, .28, bottom-.004], [.012, .013, .008], 'observed'),  # capped return 19 cm beside
             cube('box_far', [.6, -.4, bottom-.05], [.1, .1, .1], 'carton')]
    return box, world


def test_any_object_rule_is_unchanged_without_the_switch():
    box, world = support_world()
    ids = [s['id'] for s in planner({}).detach_supports(world, box)]
    assert ids == ['rgbd_support_c-0', 'rgbd_support_c-1', 'rgbd_support_c-2', 'rgbd_observed_7_12_10_s0', 'box_far']


def test_bound_supports_only_keeps_the_own_and_the_near_measured_support():
    box, world = support_world()
    site = dict(own_support_binding=dict(mode='BOUND_SUPPORTS_ONLY', basis='SYNTHETIC'))
    ids = [s['id'] for s in planner(site).detach_supports(world, box)]
    assert ids == ['rgbd_support_c-0', 'rgbd_support_c-1']


def test_record_only_list_keeps_only_worker_categories():
    box, world = support_world()
    site = dict(payload_support_contact=dict(mode='PAYLOAD_SUPPORT_CONTACT_RECORD_ONLY', basis='SYNTHETIC'))
    p = planner(site)
    ids = p.payload_support_ids(world, box)
    assert 'rgbd_observed_7_12_10_s0' not in ids and 'box_far' not in ids
    assert {'rgbd_support_c-0', 'rgbd_support_c-1', 'rgbd_support_c-2'} <= set(ids)
    # the excluded ones stay in the request's supports (their unchanged support-plane rule)
    own = [s['id'] for s in p.detach_supports(world, box)]
    kept = [i for i in own if i not in set(ids)]
    assert kept == ['rgbd_observed_7_12_10_s0', 'box_far']


def test_own_support_binding_is_validated():
    c = example()
    c['own_support_binding'] = dict(mode='BOUND_SUPPORTS_ONLY', basis='SYNTHETIC')
    assert not [e for e in issues(c) if 'own_support_binding' in e]
    c['own_support_binding'] = dict(mode='BOUND_SUPPORTS_ONLY')
    assert any('own_support_binding' in e for e in issues(c))
    c['own_support_binding'] = dict(mode='SOMETHING', basis='x')
    assert any('own_support_binding' in e for e in issues(c))


# -- 3. face beyond the common edge, image border ----------------------------------------------------
EDGE = dict(mode='SAMPLES_BEYOND_ADJACENT_FACE_NOT_THIS_CARTON', basis='SYNTHETIC')
BORDER = dict(mode='CLIPPED_EDGE_AT_CARTON_TYPE', basis='SYNTHETIC')


def stacked_with_leak(tilt_deg=30., size=(.20, .12, .15)):
    """Two equal cartons stacked with aligned fronts, seen from above-front; the lower mask leaks onto
    the upper front at its left end (field frame d3568bd4 det 3)."""
    shape = (350, 400); f = 450.; y, x = np.indices(shape)
    ray = np.stack(((x-200)/f, (y-175)/f, np.ones(shape)), -1)
    t = np.deg2rad(tilt_deg); ex = np.array([1., 0, 0]); up = np.array([0, -np.cos(t), -np.sin(t)]); back = np.array([0, -np.sin(t), np.cos(t)])
    R = np.column_stack((ex, up, back)); half = np.asarray(size)/2
    lower = np.array([0., .07, .75]); upper = lower+up*size[1]+ex*.04
    upper_half = half*np.array([.6, 1., 1.])                           # narrower upper, shifted right: lower top seen on the left
    def cast(c, h=half):
        o = -c@R; d = ray@R
        with np.errstate(divide='ignore', invalid='ignore'):
            a = (-h-o)/d; b = (h-o)/d
            near = np.minimum(a, b).max(-1); far = np.maximum(a, b).min(-1)
        return np.where((near < far) & (near > .1), near, np.inf)
    da, db = cast(lower), cast(upper, upper_half)
    depth = np.minimum(np.minimum(da, db), 1.4)
    a_mask = da <= db
    a_mask &= np.isfinite(da)
    b_pix = (db < da) & np.isfinite(db)
    rows = np.nonzero(a_mask.any(1))[0]; ucols = np.nonzero(b_pix.any(0))[0]
    leak = b_pix & (y >= rows.min()-24) & (x <= ucols.min()+12)        # a strip of the upper front, its left end
    return ray*depth[..., None], a_mask | leak, size


def test_common_edge_cuts_the_coplanar_leak_from_the_face():
    p, m, size = stacked_with_leak()
    single = dict(mode='BOUND_BY_MAX_CARTON_EXTENT', basis='SYNTHETIC')
    # as in the field: the aligned upper front continues the plane past the mask (no RGB edge in a flat image)
    field = dict(single_face=single, rgb=np.zeros((*m.shape, 3), np.uint8),
                 continuation_policy=dict(mode='EXTEND_ENVELOPE_TO_NEXT_BOUNDARY', basis='SYNTHETIC'))
    try:                                                                # without the rule: refused or a stretched front
        off = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.3, **field)
        assert sorted(off['measured_size_m'][:2])[0] > size[1]+.01
    except ValueError as e:
        assert 'COVERAGE' in str(e)
    on = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.3, edge_policy=EDGE, **field)
    tall_on = sorted(on['measured_size_m'][:2])
    np.testing.assert_allclose(tall_on, sorted(size[:2]), atol=.006)
    np.testing.assert_allclose(on['quality']['measured_thickness_m'], size[2], atol=.006)
    assert on['quality']['face_common_edge']['samples_beyond_adjacent_face'] > 0
    assert on['quality']['face_common_edge_envelope']['mask_samples_beyond_adjacent_face'] > 0
    # the envelope does not take the leaked strip back
    assert sorted(on['size_m'][:2])[0] < size[1]+.03


def test_without_leak_the_common_edge_rule_changes_nothing():
    p, m, c, R = measured_box((.24, .18, .12))
    a = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.3)
    b = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.3, edge_policy=EDGE)
    assert np.allclose(a['size_m'], b['size_m']) and np.allclose(a['pose'], b['pose'])
    assert b['quality']['face_common_edge']['samples_beyond_adjacent_face'] == 0


def test_image_border_carton_is_completed_at_its_type():
    p, m, c, R = measured_box((.175, .133, .113), angles=(0, 25, 0))
    rows = np.nonzero(m.any(1))[0]; cut = (rows.min()+rows.max())//2+20
    p, m = p[:cut], m[:cut]                                              # the lower part outside the image
    assert m[-2:].any()
    single = dict(mode='BOUND_BY_MAX_CARTON_EXTENT', basis='SYNTHETIC')
    with pytest.raises(Exception, match='CLIPPED_BY_IMAGE'):
        recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.23, single_face=single, missing_policy=span_policy())
    b = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.23, single_face=single,
                missing_policy=span_policy(), border_policy=BORDER)
    assert b['quality']['image_border']['clipped_image_sides'] == ['bottom']
    tc = b['uncertainty']['thickness_check']
    cut = tc['face_axes_cut_by_image_border']
    assert sum(cut) == 1 and not set(tc['matched_face_axes']) & {a for a in (0, 1) if cut[a]}
    assert b['uncertainty']['thickness_check']['carton_type']['name'] in ('SMALL_175', 'LARGE_213')
    # the clipped extent is completed at least to the matched type's edge, never left at the visible part
    visible = max(b['measured_size_m'][:2])
    assert max(b['size_m']) >= visible


def test_border_policy_needs_carton_types():
    from unloading_sim.workbench.single_carton.measured_envelope import image_border_policy
    g = dict(max_carton_extent_m=.23, max_carton_extent_basis='S', image_border_policy=BORDER,
             missing_boundary_policy=dict(mode='DEFAULT_SIZE', size_m=SMALL, facing=LW, basis='S', thickness_check=CHECK))
    with pytest.raises(ValueError, match='NEEDS_MISSING_BOUNDARY_CARTON_TYPES'):
        image_border_policy(g)
    g['missing_boundary_policy']['carton_types'] = TYPES
    assert image_border_policy(g)['mode'] == 'CLIPPED_EDGE_AT_CARTON_TYPE'


def test_lone_face_counts_the_neighbour_front_in_its_face_band():
    """Frame 75149a21: a lone-face large carton 7.5 mm from its neighbour, whose aligned front is a few mm off the lone
    face's plane: with the 1 mm placeholder thickness no neighbour return counted; FRONT_FACE_BAND counts them."""
    from test_single_carton_vision_policies import ADJ, adjacent_box
    from unloading_sim.workbench.single_carton import adjacent_contact as ac
    def lone():
        b = adjacent_box(); b['measured_box']['size_m'] = [.17, .11, .001]; b['quality'] = dict(depth_measured=False)
        return b
    pts = np.zeros((20, 20, 3)); pts[:, :] = [-.6015, .089, .35]             # 2 mm behind the lone face, 4 mm beyond its +y side
    cand = np.ones((20, 20), bool)
    off = ac.contact_planes(lone(), pts, cand, ac.policy(dict(adjacent_contact_policy=ADJ)))[0]
    assert off == []
    on_policy = ac.policy(dict(adjacent_contact_policy=dict(ADJ, lone_face_depth='FRONT_FACE_BAND', lone_face_basis='SYNTHETIC')))
    box = lone(); planes, record = ac.contact_planes(box, pts, cand, on_policy)
    assert len(planes) == 1 and planes[0]['side'] == 1 and planes[0]['gap_to_measured_m'] == pytest.approx(.004, abs=1e-9)
    assert next(s for s in record['sides'] if s['side'] == 1)['depth_window'] == 'FRONT_FACE_BAND'
    # returns 6 mm behind the face plane stay outside the band; a measured side keeps the unchanged window
    far = pts.copy(); far[..., 0] = -.6055
    assert ac.contact_planes(lone(), far, cand, on_policy)[0] == []
    assert len(ac.contact_planes(adjacent_box(), pts, cand, on_policy)[0]) == 1
    with pytest.raises(ValueError, match='LONE_FACE_DEPTH_INVALID'):
        ac.policy(dict(adjacent_contact_policy=dict(ADJ, lone_face_depth='FRONT_FACE_BAND')))


def test_a_span_cut_by_the_image_border_never_matches():
    # visible 113.5 x 128 with the 113.5 axis cut by the border: without the cut it would read as the 113 edge
    # (thickness 175); cut, it is a lower bound and the 128 edge alone decides (the small type's 133, thickness 113)
    free = checked_type_extents(span_policy(), [.1135, .128, .001], [False, False], None)
    cut = checked_type_extents(span_policy(), [.1135, .128, .001], [False, False], None, truncated=(True, False))
    assert free[2]['matched_face_axes'] == [0, 1] and free[0][2] in (.175, .213)
    assert cut[2]['matched_face_axes'] == [1] and 0 not in cut[2]['matched_face_axes']


SIDE_CUT = dict(mode='CARTON_BEHIND_BEYOND_THE_TYPE_THICKNESS', basis='SYNTHETIC')


def front_and_back(tilt_deg=35.):
    """Two large cartons one behind the other (213 wide x 140 high front, 113 deep each), seen from above-front: the
    mask covers the front carton's face and both coplanar tops (frame d3568bd4 det 3)."""
    shape = (350, 400); f = 450.; y, x = np.indices(shape)
    ray = np.stack(((x-200)/f, (y-175)/f, np.ones(shape)), -1)
    t = np.deg2rad(tilt_deg); ex = np.array([1., 0, 0]); up = np.array([0, -np.cos(t), -np.sin(t)]); back = np.array([0, -np.sin(t), np.cos(t)])
    R = np.column_stack((ex, up, back)); size = np.array([.213, .140, .113]); half = size/2
    front = np.array([0., .04, .62]); behind = front+back*(size[2]+.001)
    def cast(c):
        o = -c@R; d = ray@R
        with np.errstate(divide='ignore', invalid='ignore'):
            a = (-half-o)/d; b = (half-o)/d
            near = np.minimum(a, b).max(-1); far = np.maximum(a, b).min(-1)
        return np.where((near < far) & (near > .1), near, np.inf)
    da, db = cast(front), cast(behind)
    depth = np.minimum(np.minimum(da, db), 1.4)
    mask = np.isfinite(np.minimum(da, db))
    return ray*depth[..., None], mask, size


def test_side_beyond_the_type_thickness_is_the_carton_behind():
    p, m, size = front_and_back()
    single = dict(mode='BOUND_BY_MAX_CARTON_EXTENT', basis='SYNTHETIC')
    field = dict(single_face=single, rgb=np.zeros((*m.shape, 3), np.uint8), missing_policy=span_policy(),
                 continuation_policy=dict(mode='EXTEND_ENVELOPE_TO_NEXT_BOUNDARY', basis='SYNTHETIC'))
    off = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.23, **field)
    on = recover(p, m, np.eye(4), conservative_measured=True, max_carton_extent_m=.23, side_cut_policy=SIDE_CUT, **field)
    assert off['quality']['measured_thickness_m'] > .113+.012                     # the top read through into the carton behind
    cut = on['quality']['thickness_evidence']['side_beyond_type_thickness']
    assert cut['carton_type'] == 'LARGE_213' and cut['cut_m'] == pytest.approx(.118)
    assert on['quality']['measured_thickness_m'] == pytest.approx(.118)
    assert on['size_m'][2] < off['size_m'][2] and on['size_m'][2] < .113+.02     # the envelope stops at the front carton
    assert on['quality']['side_beyond_type_thickness_envelope']['mask_samples_behind'] > 0


def test_side_cut_policy_needs_the_span_face_match():
    from unloading_sim.workbench.single_carton.measured_envelope import side_cut_policy
    g = dict(max_carton_extent_m=.23, max_carton_extent_basis='S', side_beyond_type_thickness_policy=SIDE_CUT,
             missing_boundary_policy=dict(mode='DEFAULT_SIZE', size_m=SMALL, facing=LW, basis='S', thickness_check=CHECK,
                                          carton_types=TYPES))
    with pytest.raises(ValueError, match='NEEDS_SPAN_FACE_MATCH'):
        side_cut_policy(g)
    g['missing_boundary_policy']['carton_types'] = dict(TYPES, face_match='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION')
    assert side_cut_policy(g)['mode'] == SIDE_CUT['mode']
