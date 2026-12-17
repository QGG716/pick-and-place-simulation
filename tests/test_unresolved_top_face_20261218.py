"""target_order.unresolved_top_face: an unmeasured carton seen by its top face is not extruded horizontally.

Scheduled 2026-12-18 on the user's request of 2026-12-17 ("开始改…2、3、5"): the "carton resting on top" test extruded a
top-only face 0.40 m along the horizontal part of its near-vertical normal (fit noise), job 75f00297 round 2.
"""
import numpy as np
import pytest

from unloading_sim.workbench.continuous import job as J

ORDER = dict(mode='TOP_LAYER_FIRST_CENTRE_OUT', layer_tolerance_m=0.05, basis='test')
TOP = dict(mode=J.UNRESOLVED_TOP_FACE_MODE, basis='test', max_from_vertical_deg=45.0)
CAMERA = np.array([-0.140, -0.027, 0.546])  # job 75f00297 round 2 (stop frame 02644182)


def box(index, lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    corners = [[(lo, hi)[i][0], (lo, hi)[j][1], (lo, hi)[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)]
    return dict(detection_index=index, id=f'carton-{index}', corners_m=corners, measured_box=dict(corners_m=corners))


def face(index, centre, normal, u, v, size):
    return dict(detection_index=index, reason='HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD',
                evidence=dict(observed_face=dict(center_m=list(centre), normal=list(normal), u=list(u), v=list(v), size_m=list(size))))


def field_top_face(index=0):
    # Stop frame 02644182 detection 0 (the layer-5 right carton): top face, normal (0.0206, 0.0063, 0.9998).
    n = np.array([0.0206, 0.0063, 0.9998]); n /= np.linalg.norm(n)
    u = np.cross([0., 1., 0.], n); u /= np.linalg.norm(u)
    v = np.cross(n, u)
    return face(index, (-0.612, 0.026, -0.039), n, u, v, (0.205, 0.138))


def settings(**order):
    value = dict(max_cartons=3, receiver_clearing=dict(mode='USER_CONFIRMED_SELF_CLEARING', clearing_time_s=0, basis='test'),
                 target_order=dict(ORDER, **order))
    return J.settings(dict(record_root='/tmp', start_joint_check='ENABLED', continuous_job=value))['target_order']


def test_setting_absent_valid_and_invalid():
    assert 'unresolved_top_face' not in settings()
    on = settings(unresolved_top_face=dict(mode=J.UNRESOLVED_TOP_FACE_MODE, basis='user'))['unresolved_top_face']
    assert on == dict(mode=J.UNRESOLVED_TOP_FACE_MODE, basis='user', max_from_vertical_deg=45.0)
    for bad in (dict(mode='OTHER', basis='x'), dict(mode=J.UNRESOLVED_TOP_FACE_MODE), dict(mode=J.UNRESOLVED_TOP_FACE_MODE, basis=' '),
                dict(mode=J.UNRESOLVED_TOP_FACE_MODE, basis='x', max_from_vertical_deg=30), 'on'):
        with pytest.raises(ValueError, match='TARGET_ORDER_UNRESOLVED_TOP_FACE_INVALID'):
            settings(unresolved_top_face=bad)


def test_field_top_face_extruded_along_noise_without_the_switch_footprint_only_with_it():
    off = J._item_from_rejected(field_top_face(), CAMERA, J.DEFAULT_HIDDEN_EXTENT_M)
    span = off['xy'].max(axis=0) - off['xy'].min(axis=0)
    assert off['extruded_m'] == 0.40 and span[0] > 0.5  # 0.38 m along -X from a 1.2 deg tilt
    on = J._item_from_rejected(field_top_face(), CAMERA, J.DEFAULT_HIDDEN_EXTENT_M, TOP)
    assert on['extruded_m'] == 0 and on['face_from_vertical_deg'] < 2 and len(on['xy']) == 4
    np.testing.assert_array_equal(on['xy'], off['xy'][:4])
    for key in ('top', 'bottom'):
        assert on[key] == off[key]
    np.testing.assert_array_equal(on['centre'], off['centre'])


def test_front_and_steep_faces_keep_their_extrusion():
    front = face(1, (-0.6, 0., -0.1), (1., 0., 0.), (0., 1., 0.), (0., 0., 1.), (0.2, 0.12))
    steep = face(2, (-0.76, -0.29, -0.1), (0.3316, 0.8657, 0.375), (0.93, -0.36, 0.), (-0.13, -0.34, 0.93), (0.2, 0.11))
    for item in (front, steep):
        off = J._item_from_rejected(item, CAMERA, 0.4)
        on = J._item_from_rejected(item, CAMERA, 0.4, TOP)
        np.testing.assert_array_equal(on['xy'], off['xy'])
        assert on['extruded_m'] == off['extruded_m'] == 0.4


def test_lower_carton_beside_the_noise_direction_is_no_longer_under_the_top_face():
    # A lower carton 7 cm to the -Y side of the top face: the noise extrusion (mostly -X, partly -Y) reached over it.
    lower = box(2, (-0.72, -0.20, -0.27), (-0.51, -0.06, -0.152))
    off = J.target_order([lower], [field_top_face()], ORDER, camera_position=CAMERA)
    assert off['skipped'] == [dict(detection_index=2, reason='CARTON_RESTING_ON_TOP', above=[0])] and 'unresolved_footprint' not in off
    on = J.target_order([lower], [field_top_face()], dict(ORDER, unresolved_top_face=TOP), camera_position=CAMERA)
    assert on['order'] == [2] and on['skipped'] == []
    faces = on['unresolved_footprint']['faces']
    assert on['unresolved_footprint']['rule'] == J.UNRESOLVED_TOP_FACE_MODE and faces[0]['extruded_m'] == 0
    # A lower carton really under the visible top face stays under it.
    under = box(3, (-0.70, -0.03, -0.27), (-0.52, 0.08, -0.152))
    assert J.target_order([under], [field_top_face()], dict(ORDER, unresolved_top_face=TOP),
                          camera_position=CAMERA)['skipped'][0]['above'] == [0]
