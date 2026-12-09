"""User decision 2026-12-09 "修这两处包络（下层顶边、并排侧边）" (field job 9bfd2c65, frames 49d029d7 / 7fae1edd):

- geometry.resting_lower_policy LONE_FACE_ENVELOPE_FOOTPRINT_HEIGHTS_AT_UPPER_CENTRE: a lone face's resting footprint is its
  collision envelope's, and the faces are compared at the upper's centre (tilt);
- geometry.measured_neighbour_seam_policy MISSING_EDGE_AT_SEAM_BETWEEN_MEASURED_FACES: side-by-side measured cartons end at
  the seam between their measured faces.

Both explicit; absent = unchanged. Synthetic boxes only; physical acceptance NOT_RUN.
"""
from __future__ import annotations

import copy

import numpy as np
import pytest

from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.single_carton import neighbour_seam as NS
from unloading_sim.workbench.single_carton import stack_support as SS
from unloading_sim.workbench.single_carton.geometry import corners, obb_overlap_depth

RESTING = dict(resting_contact_policy=dict(mode='GENERAL_RESTING_CONTACT', basis='b'))
LOWER = dict(mode=SS.RESTING_LOWER_MODE, basis='user decision 2026-12-09')
SEAM = dict(mode=NS.MODE, max_gap_m=0.02, basis='user decision 2026-12-09')


def _rot(roll_deg=0.):
    """Measured frame (columns in world): x = world -Z (vertical face axis), y = world +Y (horizontal face axis),
    z = world +X (face normal toward the robot); an optional roll about the face normal."""
    R = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])
    a = np.deg2rad(roll_deg)
    roll = np.array([[np.cos(a), -np.sin(a), 0.], [np.sin(a), np.cos(a), 0.], [0., 0., 1.]])
    return R @ roll


def box(i, centre, size, *, lone=False, outer=None, methods=None, roll_deg=0., pad=0.0046):
    """A measured box with MEASURED_BOUNDARY_INTERVALS: outer = per (axis, side) absolute outer offset (default measured +
    pad), methods = per (axis, side) method (default DIRECT_DEPTH_BOUNDARY)."""
    T = np.eye(4); T[:3, :3] = _rot(roll_deg); T[:3, 3] = centre
    size = np.asarray(size, float); h = size / 2
    outer = dict(outer or {}); methods = dict(methods or {})
    intervals = []; lo = -h.copy(); hi = h.copy()
    for a in range(3):
        for s in (-1, 1):
            o = outer.get((a, s), h[a] + pad)
            intervals.append(dict(axis=a, side=s, measured_m=float(s * h[a]), outer_m=float(s * o), interval_m=sorted([s * h[a], s * o]),
                                  method=methods.get((a, s), 'DIRECT_DEPTH_BOUNDARY'), pixel_footprint_m=.0016))
            if s < 0:
                lo[a] = -o
            else:
                hi[a] = o
    pose = T.copy(); pose[:3, 3] += T[:3, :3] @ ((lo + hi) / 2); esize = hi - lo
    b = dict(id=f'carton-{i}', detection_index=i, pose=pose.tolist(), size_m=esize.tolist(), corners_m=corners(pose, esize).tolist(),
             measured_box=dict(pose=T.tolist(), size_m=size.tolist(), corners_m=corners(T, size).tolist()),
             faces=[dict(center_m=list(centre), normal=[1., 0., 0.])],
             uncertainty=dict(kind='MEASURED_BOUNDARY_INTERVALS', intervals=intervals, lower_m=lo.tolist(), upper_m=hi.tolist()),
             quality=dict(depth_measured=not lone))
    b['collision_envelope'] = {k: b[k] for k in ('pose', 'size_m', 'corners_m')}
    return b


def overlap(a, b):
    return obb_overlap_depth(a['pose'], np.asarray(a['size_m']) / 2, b['pose'], np.asarray(b['size_m']) / 2)


# -- measured_neighbour_seam_policy ------------------------------------------------------------

def _pair(gap=0.005, left_method='MISSING_BOUNDARY_DEFAULT_SIZE', right_method='MISSING_BOUNDARY_DEFAULT_SIZE', grow=0.015, dz=0.):
    # Two 175 (vertical) x 133 (horizontal) faces side by side along base Y, 113 mm deep; the sides toward each other grew
    # by ``grow`` past the measured face (missing boundary at the type + pad, as frame 49d029d7 cartons 2 / 4).
    size = [0.175, 0.133, 0.113]; h = 0.0665
    left = box(1, [-0.70, -(h + gap / 2), 0.36], size, outer={(1, 1): h + grow}, methods={(1, 1): left_method})
    right = box(2, [-0.70, h + gap / 2, 0.36 + dz], size, outer={(1, -1): h + grow}, methods={(1, -1): right_method})
    return left, right


def test_policy_is_explicit_and_validated():
    assert NS.policy({}) is None and NS.policy(dict(measured_neighbour_seam_policy=dict(mode='DISABLED'))) is None
    assert NS.policy(dict(measured_neighbour_seam_policy=SEAM)) == SEAM
    for bad in (dict(mode=NS.MODE), dict(SEAM, max_gap_m=0.2), dict(SEAM, mode='X')):
        with pytest.raises(ValueError, match='SEAM_POLICY_INVALID'):
            NS.policy(dict(measured_neighbour_seam_policy=bad))


def test_both_missing_sides_end_at_the_seam_and_no_longer_overlap():
    left, right = _pair()
    assert overlap(left, right) > 0.02
    records = NS.bound_at_seams([left, right], SEAM)
    assert {(r['target_id'], r['neighbour_id']) for r in records} == {('carton-1', 'carton-2'), ('carton-2', 'carton-1')}
    assert overlap(left, right) < 1e-6
    side = [i for i in left['uncertainty']['intervals'] if i['axis'] == 1 and i['side'] == 1][0]
    assert side['method'] == 'MEASURED_NEIGHBOUR_SEAM' and side['measured_neighbour_seam']['previous_method'] == 'MISSING_BOUNDARY_DEFAULT_SIZE'
    assert abs(side['outer_m'] - (0.0665 + 0.0025)) < 1e-9                  # the middle of the 5 mm gap
    np.testing.assert_allclose(left['measured_box']['size_m'], [0.175, 0.133, 0.113])   # measured box never changed


def test_a_non_interpenetration_side_is_not_evidence_and_ends_at_the_seam_too():
    left, right = _pair(gap=0.001, left_method='NON_INTERPENETRATION_OTHER_INSTANCE_SURFACE',
                        right_method='NON_INTERPENETRATION_OTHER_INSTANCE_SURFACE', grow=0.0046)
    assert overlap(left, right) > 0.005                                     # the two pads alone (frame 7fae1edd 1 / 2)
    NS.bound_at_seams([left, right], SEAM)
    assert overlap(left, right) < 1e-6


def test_a_direct_side_is_kept_and_the_other_ends_where_its_envelope_begins():
    left, right = _pair(right_method='DIRECT_DEPTH_BOUNDARY', grow=0.015)
    right_side = copy.deepcopy([i for i in right['uncertainty']['intervals'] if i['axis'] == 1 and i['side'] == -1][0])
    NS.bound_at_seams([left, right], SEAM)
    assert [i for i in right['uncertainty']['intervals'] if i['axis'] == 1 and i['side'] == -1][0] == right_side
    side = [i for i in left['uncertainty']['intervals'] if i['axis'] == 1 and i['side'] == 1][0]
    assert side['outer_m'] == pytest.approx(0.0665)                         # never inside its measured box
    assert overlap(left, right) <= 0.015 - 0.005 + 1e-6                     # only the neighbour's own evidence pad remains


@pytest.mark.parametrize('kw', [dict(gap=0.03), dict(dz=0.20)])
def test_too_far_apart_or_another_layer_is_unchanged(kw):
    left, right = _pair(**kw)
    before = copy.deepcopy((left, right))
    assert NS.bound_at_seams([left, right], SEAM) == []
    assert (left, right) == before


# -- resting_lower_policy ------------------------------------------------------------------------

def _stack(roll_lower=0., roll_upper=0., lone=True):
    # A large lower carton (213 wide along Y, 140 high) seen only by its front face at x = -0.645 (lone face, 1 mm), its
    # envelope 113 mm deep behind the face; an upper carton (175 high) resting on it 50 mm further back (frame 7fae1edd).
    lower = box(0, [-0.645, -0.19, 0.19], [0.140, 0.213, 0.001 if lone else 0.08], lone=lone, roll_deg=roll_lower,
                outer={(2, -1): 0.113 if lone else 0.0446, (0, -1): 0.105}, methods={(0, -1): 'MISSING_BOUNDARY_DEFAULT_SIZE'})
    upper = box(1, [-0.70, -0.20, 0.26 + 0.0875 + 0.004], [0.175, 0.133, 0.075], roll_deg=roll_upper)
    return lower, upper


def test_resting_lower_policy_is_explicit_and_validated():
    assert SS.resting_lower_policy({}) is None
    assert SS.resting_lower_policy(dict(resting_lower_policy=LOWER))['mode'] == SS.RESTING_LOWER_MODE
    with pytest.raises(ValueError, match='RESTING_LOWER_POLICY_INVALID'):
        SS.resting_lower_policy(dict(resting_lower_policy=dict(mode=SS.RESTING_LOWER_MODE)))


def test_a_lone_face_under_a_carton_behind_its_front_is_a_resting_lower_only_with_the_switch():
    lower, upper = _stack()
    assert overlap(lower, upper) > 0.02                                     # its default-size top reaches into the upper
    kept, rejected = SS.demote_resting_lowers([copy.deepcopy(lower), copy.deepcopy(upper)], [], RESTING)
    assert [b['detection_index'] for b in kept] == [0, 1] and rejected == []    # 1 mm deep footprint: unchanged rule misses it
    kept, rejected = SS.demote_resting_lowers([lower, upper], [], dict(RESTING, resting_lower_policy=LOWER))
    assert [b['detection_index'] for b in kept] == [1]
    assert rejected[0]['reason'] == 'RESTING_UNDER_RESOLVED_UPPER' and rejected[0]['evidence']['resting_lower']['footprint'] == 'COLLISION_ENVELOPE'


def test_tilted_faces_are_compared_at_the_upper_centre():
    lower, upper = _stack(roll_lower=5.4, roll_upper=3.1, lone=False)
    # opposite corners: the lower's highest corner stands above the upper's lowest one by more than 4 mm
    assert np.asarray(lower['measured_box']['corners_m'])[:, 2].max() > np.asarray(upper['measured_box']['corners_m'])[:, 2].min() + 0.004
    lower['quality']['depth_measured'] = True
    kept, _ = SS.demote_resting_lowers([copy.deepcopy(lower), copy.deepcopy(upper)], [], RESTING)
    assert len(kept) == 2
    kept, rejected = SS.demote_resting_lowers([lower, upper], [], dict(RESTING, resting_lower_policy=LOWER))
    assert [b['detection_index'] for b in kept] == [1] and rejected[0]['evidence']['resting_lower']['footprint'] == 'MEASURED_BOX'


def test_target_order_skips_a_lone_face_with_a_carton_on_it_only_with_the_switch():
    lower, upper = _stack()
    base = dict(continuous_job=dict(receiver_clearing=dict(mode='OPERATOR_CONFIRM_EACH', basis='b')))
    off = J.settings(base)['target_order']
    on = J.settings(dict(base, geometry=dict(resting_lower_policy=LOWER)))['target_order']
    assert 'lone_face_footprint' not in off and on['lone_face_footprint']['mode'] == SS.RESTING_LOWER_MODE
    assert J.target_order([lower, upper], [], off)['order'] == [1, 0]       # the lower was searched (bottom-row bug)
    result = J.target_order([lower, upper], [], on)
    assert result['order'] == [1] and result['skipped'] == [dict(detection_index=0, reason='CARTON_RESTING_ON_TOP', above=[1])]


# -- convex mesh of a clipped piece (replay of frame 7fae1edd: "Not all vertices are connected") ------------------------

def test_a_vertex_on_no_hull_facet_is_dropped_and_the_solid_is_unchanged():
    from itertools import product
    from scipy.spatial import ConvexHull
    from unloading_sim.workbench.single_carton.convex_clip import mesh
    cube = np.array(list(product((0., 1.), repeat=3)))
    m = mesh(cube)
    assert m['vertices'] == cube.tolist()                                    # unchanged when every vertex is on a facet
    extra = np.r_[cube[:4], [[0., .5, .5]], cube[4:]]                        # a point inside a face: on no facet
    m = mesh(extra)
    v = np.asarray(m['vertices'])
    assert len(v) == 8 and sorted(set(np.ravel(m['triangles']))) == list(range(8))
    assert ConvexHull(v).volume == pytest.approx(1.)
