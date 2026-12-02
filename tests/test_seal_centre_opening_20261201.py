"""User decision 2026-12-01 "让吸盘中间真正通气的地方能附着到箱面，吸盘唇边可超出箱面".

The seal rules judge the CAD central air opening (radius 3 mm) in the lip contact
plane; lips may overhang. Literal face 171 x 130 mm (field measurement of the
177 x 134 x 113 mm carton stood on its 177 x 134 face)."""
import numpy as np
import pytest

from test_single_carton_candidate_strategy import BASIS, front_box, single, tool
from unloading_sim.workbench.single_carton.geometry import (contact_candidates, contact_search_settings, opening_ring,
                                                          seal_contour_policy)

OPENING = dict(mode='CENTRE_OPENING', opening_radius_m=0.003, basis=BASIS)


def candidate(opening=True, height=.171, width=.130):
    c, search = single(side='+Z', vertical_placement='MOST_CUPS_ON_FACE', vertical_placement_basis=BASIS,
                       in_face_shift='LATERAL_TOWARD_ROBOT_MAX', in_face_shift_basis=BASIS)
    search['single_contact']['mode'] = 'FACE_CENTER_LONG_SIDE_ALONG_BASE_Z'
    if opening: search['seal_contour'] = OPENING
    return contact_candidates(front_box(half=(width/2, height/2)), tool(), c['topology'], search)[0]


def radius(points):
    p = np.asarray(points, float); return float(np.linalg.norm(p - p.mean(0), axis=1).mean())


def test_all_twelve_openings_on_the_171_x_130_face_while_lips_overhang():
    cand = candidate()
    assert len(cand['active_ids']) == 12
    assert all(radius(r) == pytest.approx(.003, abs=1e-9) for r in cand['rings_tcp'].values())
    assert all(radius(r) == pytest.approx(.02055, abs=2e-4) for r in cand['target_lip_rings_tcp'].values())
    assert len(candidate(opening=False)['active_ids']) == 6          # the CAD lip ring rule on the same face


def test_opening_ring_keeps_centre_plane_and_count():
    a = np.linspace(0, 2*np.pi, 40, endpoint=False)
    ring = np.c_[.0205*np.cos(a)+.1, .0205*np.sin(a)-.2, np.full(40, .05)]
    o = opening_ring(ring, .003)
    assert o.shape == ring.shape and np.allclose(o.mean(0), ring.mean(0)) and np.allclose(o[:, 2], .05)
    assert radius(o) == pytest.approx(.003)


@pytest.mark.parametrize('bad', [dict(mode='HOLE', basis=BASIS), dict(mode='CENTRE_OPENING'),
                                 dict(mode='CENTRE_OPENING', opening_radius_m=.03, basis=BASIS)])
def test_policy_validation(bad):
    c, search = single()
    with pytest.raises(ValueError):
        contact_search_settings(dict(search, seal_contour=bad))
    assert seal_contour_policy(dict(search, seal_contour=dict(mode='CAD_LIP_RING', basis=BASIS))) is None


def test_equal_seals_prefer_the_least_lip_overhang():
    cand = candidate()
    face = front_box(half=(.065, .0855))['faces'][0]
    T = np.asarray(cand['tcp_pose']); c = np.asarray(face['center_m']); u, v = np.asarray(face['u']), np.asarray(face['v'])
    lips = np.concatenate([np.asarray(r) for r in cand['target_lip_rings_tcp'].values()])
    w = (T[:3, :3] @ lips.T).T + T[:3, 3] - c
    over = max(np.max(np.abs(w @ u)) - .065, np.max(np.abs(w @ v)) - .0855)
    assert over < .005                                   # centred: about 3.5 / 4.5 mm on each side, not 14 mm on one
    assert cand['contact_search']['single_contact']['lateral_shift']['rule'] == 'MOST_SEALS_THEN_LEAST_LIP_OVERHANG_THEN_TCP_NEAREST_J1_AXIS'


def test_suction_layout_for_the_3d_view():
    from unloading_sim.workbench.single_carton.scene_motion import suction_layout
    cand = candidate()
    layout = suction_layout(dict(candidate=cand, target=dict(id='box')))
    assert layout['rule'] == 'CENTRE_OPENING' and len(layout['cups']) == 12
    assert all(c['sealing'] and c['judged_radius_m'] == pytest.approx(.003, abs=1e-9) for c in layout['cups'])
    assert max(c['lip_overhang_m'] for c in layout['cups']) < .005
    assert min(c['judged_edge_margin_m'] for c in layout['cups']) > .003 - 1e-9
    lip_rule = suction_layout(dict(candidate=candidate(opening=False), target=dict(id='box')))
    assert lip_rule['rule'] == 'CAD_LIP_RING' and sum(c['sealing'] for c in lip_rule['cups']) == 6
    assert suction_layout(dict(target=dict(id='box'))) is None
