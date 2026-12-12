"""User 2026-12-12 "如果可以移动机械臂的底座，其沿-x移动多少可以保证对0和1箱的顶吸…成功（一是吸具的长边沿x轴还是y轴，可以根据
能否够得着和碰撞情况灵活选择，二是不要求吸盘全都附着到箱面，先保证吸具能碰到箱子）": contact_search.top_contact.placement
(offline what-if). Literal geometry; no feasibility or timing claim."""
import numpy as np
import pytest

from test_stack_closer_top_grip_20261211 import BASIS, front_box, search, tool, top_samples, topology
from unloading_sim.workbench.single_carton import top_grip as TG
from unloading_sim.workbench.single_carton.geometry import contact_candidates, contact_search_settings, top_placement_settings, transform

PLACE = dict(mode='IN_FACE_GRID_NEAREST_THE_J1_AXIS_PER_SEALING_COUNT', grid_step_m=.01, min_sealing_cups=1, basis=BASIS)


def touch_search(**place):
    s = search(); s['top_contact']['placement'] = dict(PLACE, **place)
    return s


def rebound():
    box = front_box(); pts, valid = top_samples(box)
    return TG.rebind_to_top_face(box, pts, valid, np.ones(valid.shape, bool))[0]


def test_placement_setting_validation():
    assert top_placement_settings(PLACE)['grid_step_m'] == .01
    assert contact_search_settings(touch_search())['top_contact']['placement'] == PLACE
    for bad in (dict(PLACE, mode='CENTRE'), dict(PLACE, grid_step_m=.001), dict(PLACE, grid_step_m=.1), dict(PLACE, min_sealing_cups=0),
                dict(PLACE, min_sealing_cups=13), dict(PLACE, min_sealing_cups=1.), dict(PLACE, basis=' '), dict(PLACE, extra=1)):
        with pytest.raises(ValueError, match='CONTACT_TOP_CONTACT_PLACEMENT_INVALID'):
            contact_search_settings(dict(search(), top_contact=dict(search()['top_contact'], placement=bad)))


def test_long_side_along_each_listed_base_axis_nearest_the_j1_axis_per_sealing_count():
    out = rebound(); top = out['faces'][0]; centre = np.asarray(top['center_m'])
    fu, fv = np.asarray(top['u']), np.asarray(top['v'])
    cands = contact_candidates(out, tool(), topology(), touch_search())
    tops = [c['contact_search']['top_contact'] for c in cands]
    # Every listed direction gives candidates (the 229 mm face along Y no longer skips +X / -X).
    assert {t['long_side_toward'] for t in tops} == {'+Y', '-Y', '+X', '-X'}
    for c, t in zip(cands, tops):
        T = np.asarray(c['tcp_pose']); p = t['placement']
        assert np.allclose(T[:3, :3] @ np.asarray(c['suction_normal_tcp']), [0, 0, -1], atol=1e-9)
        assert abs(np.asarray(t['long_side_world'])['XY'.index(t['long_side_toward'][1])]) > 1-1e-9   # long side along that axis
        centres = np.array([transform(T, np.asarray(v)).mean(0) for v in c['target_lip_rings_tcp'].values()])
        moved = centres.mean(0)-centre
        assert np.allclose([moved@fu, moved@fv], p['in_face_offset_m'], atol=1e-9)          # the array moved on the grid
        assert np.allclose(np.asarray(p['in_face_offset_m'])/.01, np.round(np.asarray(p['in_face_offset_m'])/.01), atol=1e-9)
        assert p['sealing_cups'] == len(c['active_ids']) >= 1 and t['array_centre_at_face_centre'] == (p['moved_from_face_centre_m'] == 0)
        assert np.isclose(p['tcp_from_j1_axis_m'], np.linalg.norm(T[:2, 3]))
        assert np.allclose(np.asarray(c['precontact_pose'])[:3, 3]-T[:3, 3], [0, 0, .06])
    # One candidate per (direction, sealing count), ordered by sealing cups (most first), then the TCP nearest the J1 axis.
    pairs = [(t['long_side_toward'], t['placement']['sealing_cups']) for t in tops]
    assert len(pairs) == len(set(pairs))
    keys = [(-t['placement']['sealing_cups'], round(t['placement']['tcp_from_j1_axis_m'], 12)) for t in tops]
    assert keys == sorted(keys)
    # Giving up sealing cups lets the TCP come nearer the J1 axis than with the most cups (the nearest may seal 1-3).
    for d in '+X', '-X', '+Y', '-Y':
        mine = sorted((t['placement']['tcp_from_j1_axis_m'], t['placement']['sealing_cups']) for t in tops if t['long_side_toward'] == d)
        most = max(mine, key=lambda r: r[1])
        assert mine[0][0] < most[0] - .05 and mine[0][1] < most[1] and min(n for _, n in mine) == 1
    # Long side along X gets nearer than along Y (its cups stick out 67.5 mm, not 45 mm, toward the robot).
    near = {d: min(t['placement']['tcp_from_j1_axis_m'] for t in tops if t['long_side_toward'][1] == d) for d in 'XY'}
    assert near['X'] < near['Y']


def test_min_sealing_cups_limits_the_shift():
    out = rebound()
    few = contact_candidates(out, tool(), topology(), touch_search(min_sealing_cups=6))
    assert min(c['contact_search']['top_contact']['placement']['sealing_cups'] for c in few) >= 6
    many = contact_candidates(out, tool(), topology(), touch_search())
    assert len(many) > len(few)
