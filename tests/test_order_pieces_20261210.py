"""User decisions 2026-12-10 "一是删掉已取箱的残块，二是若一层只有两箱，那就先左后右，三是接近段大臂往后倒按你说的来":
continuous_job.batch.taken_carton_pieces, target_order.two_carton_layer, approach_via_point.back_tilts_deg."""
from copy import deepcopy

import numpy as np
import pytest

from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.single_carton import batch as B
from unloading_sim.workbench.single_carton.config import issues
from unloading_sim.workbench.single_carton.planner import (APPROACH_VIA_STEP_DEG, approach_via_tilts, approach_via_tilts_issue,
                                                            approach_vias, select_via_tilts)

PIECES = dict(mode='REMOVED_WITH_TAKEN_CARTON', max_distance_m=.01, basis='SYNTHETIC')


def _box(i, y, size=(.1, .15, .12)):
    """A measured carton envelope, front face toward +X at x -0.65, lateral y (half width 75 mm)."""
    T = np.eye(4); T[:3, 3] = [-.7, y, .36]
    return dict(id=f'f-carton-{i}', detection_index=i, pose=T.tolist(), size_m=list(size),
                corners_m=B._obb_corners(T, size).tolist())


def _piece(ident, xyz, bound, original='observed', half=.003):
    v = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float) * half + np.asarray(xyz, float)
    return dict(id=ident, pose=np.eye(4).tolist(), convex_mesh=dict(vertices=v.tolist(), faces=[]), category='adjacent_contact',
                supports_target_id=bound, original_id=ident.split('_adj')[0], original_category=original)


def _scene():
    """Cartons 2 (y -0.165..-0.015), 4 (y -0.015..0.135) and 5 (y 0.135..0.285) side by side, fronts at x -0.65."""
    boxes = [_box(2, -.09), _box(4, .06), _box(5, .21)]
    world = [_piece('seam_adj4', [-.645, -.019, .39], 'f-carton-4'),           # 2 mm in front of carton 2, bound to 4
             _piece('seam_adj2', [-.645, -.011, .39], 'f-carton-2'),           # bound to the taken carton: kept
             _piece('shadow_adj4', [-.645, -.019, .37], 'f-carton-4', original='neighbor_shadow'),
             _piece('by5_adj4', [-.645, .139, .39], 'f-carton-4'),             # nearest other carton: 5, still there
             _piece('far_adj4', [-.5, .06, .39], 'f-carton-4')]                # 0.14 m in front of everything
    return dict(world=world, observation_id='o'), boxes
def test_taken_carton_pieces_settings():
    assert B.taken_pieces_settings(None) is None and B.taken_pieces_settings(dict(mode='KEPT')) is None
    assert B.taken_pieces_settings(dict(mode='REMOVED_WITH_TAKEN_CARTON', basis='B')) == dict(mode='REMOVED_WITH_TAKEN_CARTON',
                                                                                             max_distance_m=.01, basis='B')
    for bad in (dict(PIECES, basis=''), dict(PIECES, mode='X'), dict(PIECES, max_distance_m=.03), dict(PIECES, extra=1),
                dict(PIECES, max_distance_m=True)):
        with pytest.raises(ValueError, match='TAKEN_CARTON_PIECES_INVALID'):
            B.taken_pieces_settings(bad)


def test_pieces_of_a_taken_carton_leave_with_it_only_under_the_switch():
    scene, boxes = _scene()
    before, _, pred0 = B.predicted_scene(scene, boxes, ['f-carton-2'], [0, 0, 1], hidden_behind=dict(mode='NOT_ADDED', basis='x'))
    assert [o['id'] for o in before['world']] == [o['id'] for o in scene['world']] and 'taken_carton_pieces' not in pred0
    after, left, pred = B.predicted_scene(scene, boxes, ['f-carton-2'], [0, 0, 1], hidden_behind=dict(mode='NOT_ADDED', basis='x'),
                                          taken_pieces=PIECES)
    removed = pred['taken_carton_pieces']['removed']
    assert [r['id'] for r in removed] == ['seam_adj4'] and removed[0]['taken_carton'] == 'f-carton-2'
    assert abs(removed[0]['distance_m'] - .002) < 1e-9
    kept = [o['id'] for o in after['world']]
    # bound to the taken carton, cut from a shadow, nearest a carton still on the stack, far from every carton: kept
    assert kept == ['seam_adj2', 'shadow_adj4', 'by5_adj4', 'far_adj4'] and [b['id'] for b in left] == ['f-carton-4', 'f-carton-5']
    # the other way round: carton 4 taken, the piece bound to carton 2 at their seam leaves with carton 4; the pieces
    # bound to the taken carton 4 stay
    _, _, other = B.predicted_scene(scene, boxes, ['f-carton-4'], [0, 0, 1], hidden_behind=dict(mode='NOT_ADDED', basis='x'), taken_pieces=PIECES)
    assert [r['id'] for r in other['taken_carton_pieces']['removed']] == ['seam_adj2']
    # distance beyond the limit: kept
    _, _, tight = B.predicted_scene(scene, boxes, ['f-carton-2'], [0, 0, 1], hidden_behind=dict(mode='NOT_ADDED', basis='x'),
                                    taken_pieces=dict(PIECES, max_distance_m=.001))
    assert tight['taken_carton_pieces']['removed'] == []
    assert scene == _scene()[0]                     # the batch-head scene itself is never changed


def _items(offsets):
    return [dict(detection_index=i, lateral=o) for i, o in enumerate(offsets)]


def test_two_carton_layer_left_then_right():
    two = dict(order='LEFT_THEN_RIGHT', basis='SYNTHETIC')
    tie = dict(prefer='RIGHT', tolerance_m=.02)
    offset = lambda x: x['lateral']
    pair = _items([-.14, .142])                     # the right one nearer the middle by 2 mm (102f3c75)
    assert [x['detection_index'] for x in J.middle_left_right_order(pair, offset, tie)] == [0, 1]
    record = {}
    assert [x['detection_index'] for x in J.middle_left_right_order(pair, offset, tie, record=record, two=two)] == [1, 0]
    assert record['rule'] == J.TWO_CARTON_RULE and record['left_first'] == 1
    both_right = _items([-.30, -.05])               # both right of the middle line: the more left one first
    assert [x['detection_index'] for x in J.middle_left_right_order(both_right, offset, tie, two=two)] == [1, 0]
    three = _items([-.14, 0.01, .15])               # three cartons: unchanged (middle, left, right)
    assert ([x['detection_index'] for x in J.middle_left_right_order(three, offset, tie, two=two)]
            == [x['detection_index'] for x in J.middle_left_right_order(three, offset, tie)] == [1, 2, 0])
    # two measured cartons in a layer of three detections (the third cut off): unchanged
    assert [x['detection_index'] for x in J.middle_left_right_order(pair, offset, tie, two=two, layer_count=3)] == [0, 1]


def test_two_carton_layer_setting_is_validated_and_kept(tmp_path):
    from test_continuous_job import config
    c = config(tmp_path)
    c['continuous_job']['target_order'] = dict(mode='TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT', layer_tolerance_m=.05,
                                               two_carton_layer=dict(order='LEFT_THEN_RIGHT', basis='B'))
    assert J.settings(c)['target_order']['two_carton_layer'] == dict(order='LEFT_THEN_RIGHT', basis='B')
    for bad in (dict(order='RIGHT_THEN_LEFT', basis='B'), dict(order='LEFT_THEN_RIGHT', basis=''), dict(order='LEFT_THEN_RIGHT', basis='B', x=1)):
        c2 = deepcopy(c); c2['continuous_job']['target_order']['two_carton_layer'] = bad
        with pytest.raises(ValueError, match='TWO_CARTON_LAYER_INVALID'):
            J.settings(c2)
    c3 = deepcopy(c); c3['continuous_job']['target_order']['mode'] = 'TOP_LAYER_FIRST_CENTRE_OUT'
    with pytest.raises(ValueError, match='TWO_CARTON_LAYER_INVALID'):
        J.settings(c3)
    c4 = deepcopy(c); c4['continuous_job']['batch'] = dict(mode='SINGLE_VIEW_BATCH', basis='B', taken_carton_pieces=PIECES)
    assert J.settings(c4)['batch']['taken_carton_pieces'] == PIECES


def test_approach_via_back_tilts():
    assert approach_via_tilts({}) is None and approach_via_tilts(dict(approach_via_point=dict(mode='J1_AND_WRIST_FIRST'))) is None
    assert approach_via_tilts(dict(approach_via_point=dict(back_tilts_deg=[5, 10, 15]))) == [5., 10., 15.]
    assert approach_via_tilts_issue([5, 10, 15]) == ''
    for bad in ([], [7], [5, 5], [-5], [95], [True], 'x'):
        assert approach_via_tilts_issue(bad), bad
    lower, upper = np.deg2rad([-178, -130, -160, -178, -130, -360]), np.deg2rad([178, 130, 135, 178, 130, 360])
    q = np.deg2rad([92.4, 60, -110, 30, 90, -87.3]); qa = np.deg2rad([24, 10, -60, 120, 60, -80])
    vias = approach_vias(q, qa, lower, upper, keep_attitude_of=qa)
    assert [b for b, _ in vias][:4] == [0, 5, 10, 15]
    chosen = select_via_tilts(vias, [5, 10, 15])
    assert [b for b, _ in chosen] == [5, 10, 15]
    for back, v in chosen:                          # upper arm tilted back (J2 +), forearm direction kept (J3 -)
        assert abs(np.rad2deg(v[1] - q[1]) - back) < 1e-9 and abs(np.rad2deg(v[2] - q[2]) + back) < 1e-9
        assert abs(v[0] - qa[0]) < 1e-12 and np.allclose(v[4:], qa[4:])
    assert select_via_tilts(vias, None) == vias
    assert [b for b, _ in select_via_tilts(vias, [15, 5])] == [15, 5]
    near_bound = approach_vias(np.deg2rad([92.4, 120, -110, 30, 90, -87.3]), qa, lower, upper)
    assert [b for b, _ in select_via_tilts(near_bound, [5, 10, 15])] == [5, 10]      # 15 deg would pass the J2 bound


def test_variant_keys_are_validated():
    from test_single_carton_candidate_strategy import example
    c = example()
    ok = dict(mode='J1_AND_WRIST_FIRST', back_tilts_deg=[5, 10, 15], basis='B')
    assert not any('approach_via_point' in e for e in issues(dict(c, approach_via_point=ok)))
    assert any('back_tilts_deg' in e for e in issues(dict(c, approach_via_point=dict(ok, back_tilts_deg=[7]))))
    assert any('approach_via_point' in e for e in issues(dict(c, approach_via_point=dict(ok, other=1))))
    assert APPROACH_VIA_STEP_DEG == 5.
