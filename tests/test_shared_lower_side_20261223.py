"""adjacent_contact_policy.shared_lower_side (user 2026-12-23, field job cd34177f)."""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton.adjacent_contact import policy, separating_side
from unloading_sim.workbench.single_carton.geometry import corners
from unloading_sim.workbench.single_carton.stack_support import shared_lower_world

ON = dict(mode='LATERAL_CONTACT_PLANES', max_gap_m=.01, basis='test', shared_lower_side='SIDE_THAT_SEPARATES',
          shared_lower_side_basis='test')
OFF = {k: v for k, v in ON.items() if not k.startswith('shared')}


def turn(yaw=0., tilt=(0., 0.)):
    c, s = np.cos(yaw), np.sin(yaw); z = np.array([-tilt[0], -tilt[1], 1.]); z /= np.linalg.norm(z)
    x = np.array([c, s, 0.]); x -= z*(x@z); x /= np.linalg.norm(x)
    return np.c_[x, np.cross(z, x), z]


def upper(ident, centre, size=(.195, .150, .115), R=None):
    T = np.eye(4); T[:3, :3] = turn() if R is None else R; T[:3, 3] = centre
    return dict(id=ident, detection_index='ab'.index(ident), pose=T.tolist(), size_m=list(size), corners_m=corners(T, size).tolist())


def body(ident, top=.12):
    T = np.eye(4); T[:3, 3] = [-.60, 0., top-.2]
    return dict(id='s_'+ident, category='confirmed_stack_support', pose=T.tolist(), size=[1.2, 1.6, .4], supports_target_id=ident,
                detection_index=3, support_plane=dict(normal_world=[0., 0., 1.], offset_m=top))


def clip(a, b, setting, planes=(), top=.12):
    out, records = shared_lower_world([body('a', top), body('b', top)], a, [a, b], list(planes), setting)
    got = [o for o in out if o.get('shared_lower_clip')]
    return records[0], (got[0]['support_plane'] if got else None), got


@pytest.mark.parametrize('ahead', [-.004, -.0004, -.0001, .0001, .0019, .004])
@pytest.mark.parametrize('tilt', [(-.005, -.0071), (-.0071, -.005), (.003, -.001)])
def test_side_by_side_top_bound_cartons_get_the_side_plane(ahead, tilt):
    R = turn(np.radians(2.55), tilt); a = upper('a', [-.566, -.181, .178], R=R)
    b = upper('b', np.array([-.566, -.181, .178])+R@[ahead, .1464, .002], (.192, .141, .118), R)
    record, plane, got = clip(a, b, ON)
    n = np.asarray(plane['normal_world'])
    assert record['boundary'] == 'TARGET_ENVELOPE_SIDE_FACING_THE_OTHER_UPPER' and np.allclose(n, -R[:, 1])
    C = np.asarray(a['corners_m'])
    assert (C@n).min() == pytest.approx(plane['offset_m'], abs=1e-9)             # the target rests on its own side of it
    front = R[:, 0]*[1, 1, 0]; front /= np.linalg.norm(front)
    assert ((C+.32*front)@n).min() > plane['offset_m']-.0004                     # pulled out along its front: not refused
    assert ((C+.01*R[:, 1])@n).min() < plane['offset_m']-.0004                   # moved 10 mm into the neighbour: refused
    v = np.asarray(got[0]['convex_mesh']['vertices'])
    assert (v@n).max() == pytest.approx(plane['offset_m'], abs=1e-9)


def test_without_the_option_the_sign_of_a_tenth_of_a_millimetre_decides():
    R = turn(0., (-.005, -.0071)); p = np.array([-.566, -.181, .178]); a = upper('a', p, R=R)
    normals = [np.asarray(clip(a, upper('b', p+R@[d, .1464, 0.], R=R), OFF)[1]['normal_world']) for d in (-.0004, .0001)]
    assert np.allclose(normals[0], R[:, 0]) and np.allclose(normals[1], -R[:, 0])


def test_carton_in_front_or_behind_keeps_the_front_or_back_plane():
    p = np.array([-.566, 0., .178]); a = upper('a', p)
    for d in (-.2, .2):
        _, plane, _ = clip(a, upper('b', p+[d, .01, 0.]), ON)
        assert np.allclose(plane['normal_world'], [-np.sign(d), 0., 0.])


def test_measured_contact_plane_is_used_only_on_the_facing_side():
    p = np.array([-.566, 0., .178]); a = upper('a', p); b = upper('b', p+[.001, .152, 0.])
    side = dict(target_id='a', axis=1, side=1, normal_world=[0., -1., 0.], offset_m=-.076)
    front = dict(target_id='a', axis=0, side=1, normal_world=[-1., 0., 0.], offset_m=.566)
    record, plane, _ = clip(a, b, ON, [front, side])
    assert record['boundary'] == 'ADJACENT_CONTACT_PLANE' and plane['normal_world'] == [0., -1., 0.]


def test_front_bound_boxes_are_unchanged():
    R = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
    a = upper('a', [-.5, .07, .3], (.13, .1, .2), R); b = upper('b', [-.5, -.07, .3], (.13, .1, .2), R)
    assert separating_side(np.asarray(a['pose']), np.array([.065, .05, .1]), b['corners_m']) is None
    assert clip(a, b, ON, top=.25)[1] == clip(a, b, OFF, top=.25)[1] is not None
    assert clip(a, b, ON, top=.25)[0]['boundary'] == 'TARGET_ENVELOPE_LATERAL_SIDE'


def test_option_needs_its_exact_mode_and_a_basis():
    assert policy(dict(adjacent_contact_policy=ON))['shared_lower_side'] == 'SIDE_THAT_SEPARATES'
    assert 'shared_lower_side' not in policy(dict(adjacent_contact_policy=OFF))
    for bad in (dict(ON, shared_lower_side='NEAREST'), dict(ON, shared_lower_side=True), dict(ON, shared_lower_side_basis=' ')):
        with pytest.raises(ValueError, match='SHARED_LOWER_SIDE'):
            policy(dict(adjacent_contact_policy=bad))
