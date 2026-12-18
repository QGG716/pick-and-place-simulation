"""User 2026-12-18 "按这个改" (field job d2897573 round 9, tree 20261218-f09c4b1): three bottom cartons seen by their top
faces only, tops at the same height, side by side along Y, were chained as resting on each other (a lone top face's
measured bottom is its top) and the layer stopped. resting_lower_policy.side_by_side_top_difference_m: tops within it are
one layer. Absent = unchanged. Synthetic boxes from the field frame's numbers; physical acceptance NOT_RUN."""
from __future__ import annotations

import copy

import numpy as np
import pytest

from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.single_carton import stack_support as SS
from unloading_sim.workbench.single_carton.geometry import corners

RESTING = dict(resting_contact_policy=dict(mode='GENERAL_RESTING_CONTACT', basis='b'))
LOWER = dict(mode=SS.RESTING_LOWER_MODE, basis='user decision 2026-12-09')
SIDE = dict(LOWER, side_by_side_top_difference_m=0.03, side_by_side_basis='user 2026-12-18')


def top_face(i, x, y, top, *, width=0.14, length=0.20, envelope=(0.25, 0.155, 0.167)):
    """A carton seen by its top face only: measured box 1 mm thick at the top, envelope the type below it."""
    T = np.eye(4); T[:3, 3] = [x, y, top - 0.0005]
    E = np.eye(4); E[:3, 3] = [x, y, top - envelope[2] / 2]
    b = dict(id=f'carton-{i}', detection_index=i, pose=E.tolist(), size_m=list(envelope), corners_m=corners(E, envelope).tolist(),
             measured_box=dict(pose=T.tolist(), size_m=[length, width, 0.001], corners_m=corners(T, [length, width, 0.001]).tolist()),
             faces=[dict(center_m=[x, y, top], normal=[0., 0., 1.])], quality=dict(depth_measured=False))
    b['collision_envelope'] = {k: b[k] for k in ('pose', 'size_m', 'corners_m')}
    return b


def row():
    # Field frame c1e0cfe7: tops -0.1562 / -0.1543 / -0.1508 m, y -0.273 / -0.131 / +0.018 m (spacing 0.14-0.15 m).
    return [top_face(0, -0.621, -0.273, -0.1562), top_face(1, -0.622, -0.131, -0.1543), top_face(2, -0.614, 0.018, -0.1508)]


def test_setting_is_validated():
    assert SS.resting_lower_policy(dict(resting_lower_policy=SIDE))['side_by_side_top_difference_m'] == 0.03
    for bad in (dict(SIDE, side_by_side_basis=''), dict(SIDE, side_by_side_top_difference_m=0), dict(SIDE, side_by_side_top_difference_m=0.2),
                dict(SIDE, side_by_side_top_difference_m=True)):
        with pytest.raises(ValueError):
            SS.resting_lower_policy(dict(resting_lower_policy=bad))


def test_equal_tops_were_chained_without_the_setting():
    kept, rejected = SS.demote_resting_lowers(row(), [], dict(RESTING, resting_lower_policy=LOWER))
    assert rejected and {r['reason'] for r in rejected} == {'RESTING_UNDER_RESOLVED_UPPER'}   # the field bug


def test_equal_tops_are_side_by_side_with_the_setting():
    kept, rejected = SS.demote_resting_lowers(row(), [], dict(RESTING, resting_lower_policy=SIDE))
    assert [b['detection_index'] for b in kept] == [0, 1, 2] and rejected == []


def test_a_carton_on_top_is_still_found():
    lower = top_face(0, -0.62, -0.13, -0.155)
    upper = top_face(1, -0.62, -0.13, -0.155 + 0.167)
    T = np.eye(4); T[:3, 3] = [-0.62, -0.13, -0.155 + 0.167 / 2]        # the upper measured as a whole carton
    upper['measured_box'] = dict(pose=T.tolist(), size_m=[0.20, 0.14, 0.167], corners_m=corners(T, [0.20, 0.14, 0.167]).tolist())
    upper['quality'] = dict(depth_measured=True)
    kept, rejected = SS.demote_resting_lowers([lower, upper], [], dict(RESTING, resting_lower_policy=SIDE))
    assert [r['detection_index'] for r in rejected] == [0]


def test_target_order_takes_the_whole_row_with_the_setting():
    base = dict(continuous_job=dict(receiver_clearing=dict(mode='OPERATOR_CONFIRM_EACH', basis='b')))
    on = J.settings(dict(base, geometry=dict(resting_lower_policy=SIDE)))['target_order']
    off = J.settings(dict(base, geometry=dict(resting_lower_policy=LOWER)))['target_order']
    assert sorted(J.target_order(row(), [], on)['order']) == [0, 1, 2]
    assert len(J.target_order(row(), [], off)['order']) < 3
