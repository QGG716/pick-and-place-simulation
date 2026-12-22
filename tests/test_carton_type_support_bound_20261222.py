"""carton_types.support_bound_match (field job e6d6f041, 2026-12-22)."""
import copy

import numpy as np
import pytest

from unloading_sim.workbench.single_carton.measured_envelope import (SUPPORT_BOUND_MODE, checked_type_extents,
                                                                      match_type_to_support, missing_boundary_policy,
                                                                      support_reach_toward_camera)

TYPES = [dict(name='SMALL_175', size_m=[.175, .133, .113]), dict(name='LARGE_213', size_m=[.213, .140, .113]),
         dict(name='LARGE_233', size_m=[.233, .160, .133])]


def geometry(on=True, **extra):
    carton = dict(types=TYPES, face_match='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION', basis='T', **extra)
    if on: carton['support_bound_match'] = dict(mode=SUPPORT_BOUND_MODE, basis='T')
    return dict(max_carton_extent_m=.25, max_carton_extent_basis='T', missing_boundary_policy=dict(
        mode='DEFAULT_SIZE', size_m=[.175, .133, .113], facing='LENGTH_WIDTH_FACE_TOWARD_ROBOT', basis='T',
        thickness_check=dict(mode='GROW_TO_TYPE_EDGE', tolerance_m=.012, basis='T'), carton_types=carton))


def carton(span, thickness, envelope, far='CONFIRMED_STACK_SUPPORT_PLANE', near='DIRECT_DEPTH_BOUNDARY'):
    g = geometry()
    _, _, check = checked_type_extents(missing_boundary_policy(g), [*span, thickness or .001], [False, False], thickness)
    half = np.asarray(envelope, float)/2; method = {(2, -1): far, (2, 1): near}
    intervals = [dict(axis=a, side=s, outer_m=float(s*half[a]), measured_m=0., method=method.get((a, s), 'MISSING_BOUNDARY_DEFAULT_SIZE'))
                 for a in range(3) for s in (-1, 1)]
    return dict(size_m=list(envelope), pose=np.eye(4).tolist(), uncertainty=dict(
        kind='MEASURED_BOUNDARY_INTERVALS', thickness_check=check, intervals=intervals, lower_m=(-half).tolist(), upper_m=half.tolist()))


FIELD = [([.16807, .13161], .10693, [.1970, .1508, .1161]), ([.16756, .12852], .10876, [.1934, .1411, .1179])]


@pytest.mark.parametrize('span, thickness, envelope', FIELD)
def test_the_field_cartons_are_the_small_type(span, thickness, envelope):
    box = carton(span, thickness, envelope); before = copy.deepcopy(box)
    assert box['uncertainty']['thickness_check']['carton_type']['name'] == 'LARGE_233'
    assert match_type_to_support(box, geometry(), .03)['result'] == 'TYPE_CHANGED'
    check = box['uncertainty']['thickness_check']
    assert check['carton_type']['name'] == 'SMALL_175' and check['axis_extents_m'] == [.175, .133, .113]
    for k in ('size_m', 'pose'): assert box[k] == before[k]
    for k in ('intervals', 'lower_m', 'upper_m'): assert box['uncertainty'][k] == before['uncertainty'][k]


@pytest.mark.parametrize('reach', [None, .101, .113])
def test_a_support_that_may_stand_in_front_changes_no_type(reach):
    box = carton(*FIELD[0]); before = copy.deepcopy(box)
    record = match_type_to_support(box, geometry(), reach)
    assert record['result'] == 'PREVIOUS_TYPE_KEPT' and record['reason'].startswith('THE_SUPPORT_MAY_STAND_IN_FRONT')
    assert box['uncertainty']['thickness_check'].pop('support_bound_match') is record and box == before


def ray_cast(boxes, camera):
    """First-hit points and box index of rays toward the scene (axis-aligned boxes: low, high)."""
    u, v = np.meshgrid(np.linspace(-.35, .35, 351), np.linspace(-.35, .35, 351))
    forward = np.array([0, 0, .1])-camera; forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1.]); right /= np.linalg.norm(right); up = np.cross(right, forward)
    rays = forward+u[..., None]*right+v[..., None]*up; best = np.full(u.shape, np.inf); hit = np.full(u.shape, -1)
    for k, (low, high) in enumerate(boxes):
        with np.errstate(divide='ignore', invalid='ignore'): a, b = (np.array(low)-camera)/rays, (np.array(high)-camera)/rays
        near, far = np.minimum(a, b).max(-1), np.maximum(a, b).min(-1)
        ok = (near <= far) & (near > 0) & (near < best); best[ok] = near[ok]; hit[ok] = k
    return camera+rays*np.where(np.isfinite(best), best, 0.)[..., None], hit


@pytest.mark.parametrize('camera', [[.6, 0, .45], [.6, .05, .45], [.7, 0, .16]])
@pytest.mark.parametrize('front, expected', [(True, 'PREVIOUS_TYPE_KEPT'), (False, 'TYPE_CHANGED')])
def test_a_small_carton_touching_a_standing_large_one_is_no_support(camera, front, expected):
    # x toward the camera. front: a 160 x 133 x 233 mm carton whose lower 113 mm are hidden by a carton touching it;
    # otherwise a 113 mm high carton lying on another one. Both show the same faces above z = .113.
    top = .233 if front else .226
    upper = ([-.08, -.0665, 0. if front else .113], [.08, .0665, top])
    lower = ([.08, -.0875, 0.], [.213, .0875, .113]) if front else ([-.08, -.0875, 0.], [.10, .0875, .113])
    points, hit = ray_cast([upper, lower], np.array(camera, float))
    assert points[hit == 0][:, 2].min() > .111                                      # the hidden part really is hidden
    height = top-.113; box = carton(*FIELD[0]); pose = np.eye(4); pose[:3, 3] = [0, 0, .113+height/2]
    box['measured_box'] = dict(pose=pose.tolist(), size_m=[.16, .133, height])
    next(i for i in box['uncertainty']['intervals'] if (i['axis'], i['side']) == (2, -1))['outer_m'] = -height/2
    next(i for i in box['uncertainty']['intervals'] if (i['axis'], i['side']) == (2, 1))['outer_m'] = height/2
    reach = support_reach_toward_camera(box, [hit == 1], points, hit >= 0, camera)
    assert reach > .12 if front else abs(reach-.02) < .005
    assert match_type_to_support(box, geometry(), reach)['result'] == expected


@pytest.mark.parametrize('off', [None, 'DISABLED'])
def test_absent_or_disabled_changes_nothing(off):
    box = carton(*FIELD[0]); before = copy.deepcopy(box); g = geometry(on=False)
    if off: g['missing_boundary_policy']['carton_types']['support_bound_match'] = dict(mode=off, basis='T')
    assert match_type_to_support(box, g, .03) is None and box == before
    assert 'support_bound_match' not in missing_boundary_policy(g)['carton_types']


@pytest.mark.parametrize('far, near', [('MISSING_BOUNDARY_DEFAULT_SIZE', 'DIRECT_DEPTH_BOUNDARY'),
                                       ('NON_INTERPENETRATION_OTHER_INSTANCE_SURFACE', 'DIRECT_DEPTH_BOUNDARY'),
                                       ('CONFIRMED_STACK_SUPPORT_PLANE', 'MISSING_BOUNDARY_DEFAULT_SIZE')])
def test_a_thin_measurement_alone_excludes_no_type(far, near):
    box = carton(*FIELD[0], far=far, near=near); before = copy.deepcopy(box)
    assert match_type_to_support(box, geometry(), .03) is None and box == before


def test_a_lone_face_excludes_no_type():
    box = carton(FIELD[0][0], None, FIELD[0][2]); before = copy.deepcopy(box)
    assert match_type_to_support(box, geometry(), .03) is None and box == before


def test_a_large_carton_on_its_support_stays_large():
    for span, thickness, envelope in (([.158, .131], .228, [.18, .15, .24]), ([.228, .158], .128, [.25, .18, .14])):
        box = carton(span, thickness, envelope); before = copy.deepcopy(box)
        assert before['uncertainty']['thickness_check']['carton_type']['name'] == 'LARGE_233'
        assert match_type_to_support(box, geometry(), .03) is None and box == before


def test_the_type_is_kept_when_the_other_one_does_not_fit_the_envelope():
    box = carton(FIELD[0][0], FIELD[0][1], [.170, .1508, .1161])
    assert match_type_to_support(box, geometry(), .03)['result'] == 'PREVIOUS_TYPE_KEPT'
    assert box['uncertainty']['thickness_check']['carton_type']['name'] == 'LARGE_233'


def test_invalid_settings_are_refused():
    for bad in (dict(mode='X', basis='T'), dict(mode=SUPPORT_BOUND_MODE), dict(mode=SUPPORT_BOUND_MODE, basis=' ')):
        g = geometry(); g['missing_boundary_policy']['carton_types']['support_bound_match'] = bad
        with pytest.raises(ValueError): missing_boundary_policy(g)
    g = geometry(); g['missing_boundary_policy']['carton_types'].pop('face_match')
    with pytest.raises(ValueError): missing_boundary_policy(g)
