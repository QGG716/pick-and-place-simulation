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
