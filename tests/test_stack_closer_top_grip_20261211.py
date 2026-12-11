"""User 2026-12-11 "一是加入233×160×133mm 的箱，二是尝试把箱堆拉近后，再测试第二层的顶吸和第一层的正吸" (第一层 = the top
layer, 第二层 = "顶层下面的那一层"): the third carton type, contact_search.top_contact ported from the transverse branch,
a measured carton rebound to its measured top face (top_grip.rebind_to_top_face) and the offline stack shift of the
replay tool. Literal geometry; no feasibility or timing claim."""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import top_grip as TG
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.geometry import (bound_top_face, contact_candidates, contact_search_settings, corners,
                                                            top_detach_settings,
                                                            top_contact_settings, transform)
from unloading_sim.workbench.single_carton.measured_envelope import carton_types_policy

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / 'configs/workbench/single_carton.example.json'
BASIS = 'USER_2026_12_11_TEST'


def tool():
    return json.loads((ROOT / 'configs/local/eco65_desktop/tool.json').read_text())


def topology():
    return load(EXAMPLE, code_defaults=False)['topology']


def search(top=True):
    s = dict(reference_face_roll_deg=90, j6_rotation_deg=180, lift_offsets_m=[0.0], max_candidates=1, precontact_m=.06, basis=BASIS,
             single_contact=dict(mode='FACE_CENTER_LONG_SIDE_ALONG_BASE_Y', long_side_toward='+Y', basis=BASIS),
             seal_contour=dict(mode='CENTRE_OPENING', opening_radius_m=.003, basis=BASIS))
    if top:
        s['top_contact'] = dict(mode='TOP_FACE_CENTER_LONG_SIDE_ALONG_FACE_LENGTH', long_side_toward=['+Y', '-Y', '+X', '-X'],
                                max_normal_from_z_deg=20, basis=BASIS)
    return s


# A front-bound measured carton as box recovery makes it (round 4 of job 51dcb764, carton 0, rounded): local X = up
# (the top plane's normal), local Y = -base Y, local Z = the front normal (+base X, towards the robot).
R_FRONT = np.array([[0., 0., 1.], [0., -1., 0.], [1., 0., 0.]])
MEASURED = np.array([.156, .229, .124])          # [vertical, along Y, depth] = the face spans and the side depth
LO = np.array([-.085, -.125, -.074]); HI = np.array([.090, .118, .066])   # envelope bounds in the measured box frame
CENTRE = np.array([-.716, .063, .208])
PLANE_ABOVE = .002                               # the measured top plane above the front-measured top (field: 1.8 / 3.0 mm)


def pose(R, t):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t
    return T


def front_box():
    M = pose(R_FRONT, CENTRE); h = MEASURED/2
    Te = M.copy(); Te[:3, 3] = M[:3, :3] @ ((LO+HI)/2) + CENTRE; size = HI-LO
    front = dict(center_m=(CENTRE+R_FRONT[:, 2]*h[2]).tolist(), normal=R_FRONT[:, 2].tolist(), u=R_FRONT[:, 0].tolist(),
                 v=R_FRONT[:, 1].tolist(), size_m=MEASURED[:2].tolist(), observed=True, face='visible_positive_z',
                 support_points_uv_m=[[0., 0.]], support_radius_m=.004)
    intervals = []
    for a in range(3):
        for s, outer in ((-1, LO[a]), (1, HI[a])):
            intervals.append(dict(axis=a, side=s, measured_m=float(s*h[a]), outer_m=float(outer),
                                  interval_m=sorted([float(s*h[a]), float(outer)]), method='TEST'))
    top_centre = CENTRE+R_FRONT[:, 0]*(h[0]+PLANE_ABOVE)
    return dict(id='c0', detection_index=0, pose=Te.tolist(), size_m=size.tolist(), corners_m=corners(Te, size).tolist(),
                faces=[front], measured_box=dict(pose=M.tolist(), size_m=MEASURED.tolist(), corners_m=corners(M, MEASURED).tolist(),
                                                 faces=[front]),
                observed_side_geometry=dict(pose=M.tolist(), size_m=MEASURED.tolist(), corners_m=corners(M, MEASURED).tolist(),
                                            faces=[front], source='ALL_ACCEPTED_SIDE_PLANE_SAMPLES_NO_SIZE_PRIOR'),
                observed_plane_models=[dict(center_m=front['center_m'], normal=front['normal']),
                                       dict(center_m=top_centre.tolist(), normal=[0., 0., 1.])],
                uncertainty=dict(kind='MEASURED_BOUNDARY_INTERVALS', frame='MEASURED_BOX', intervals=intervals,
                                 lower_m=LO.tolist(), upper_m=HI.tolist(),
                                 thickness_check=dict(result='SPAN_MATCHED_TYPE', size_index_per_axis=[1, 0, 2],
                                                      axis_extents_m=[.16, .233, .133], matched_face_axes=[0, 1],
                                                      carton_type=dict(index=2, name='LARGE_233', size_m=[.233, .16, .133]))),
                quality={})


def top_samples(box, n=60):
    """A grid of world points on the measured top plane, and one point in front of the carton."""
    M = np.asarray(box['measured_box']['pose']); h = MEASURED/2
    ys = np.linspace(-h[1]+.001, h[1]-.001, n); zs = np.linspace(-h[2]+.001, h[2]-.001, n)
    pts = np.array([M[:3, 3]+M[:3, 0]*(h[0]+PLANE_ABOVE)+M[:3, 1]*y+M[:3, 2]*z for y in ys for z in zs])
    pts = np.vstack([pts, M[:3, 3]+M[:3, 2]*(h[2]+.05)])
    return pts.reshape(1, -1, 3), np.ones((1, len(pts)), bool)


def native_binding_ok(b):
    """The checks of SingleCartonPolicy (eco65_single_carton.h) for a MEASURED_BOUNDARY_INTERVALS target."""
    T = np.asarray(b['pose']); f = b['faces'][0]; half = np.asarray(b['size_m'])/2
    Mm = np.linalg.inv(T) @ np.asarray(b['measured_box']['pose']); h = np.asarray(b['measured_box']['size_m'])/2
    patch = (np.linalg.inv(T) @ np.r_[f['center_m'], 1.])[:3]
    return (np.linalg.norm(Mm[:3, :3]-np.eye(3)) < 1e-7 and (abs(Mm[:3, 3])+h-half).max() < 1e-7
            and np.linalg.norm(patch-(Mm[:3, :3] @ [0, 0, h[2]]+Mm[:3, 3])) < 1e-7
            and np.linalg.norm(np.asarray(f['size_m'])/2-h[:2]) < 1e-9
            and np.linalg.norm(np.asarray(f['normal'])-T[:3, 2]) < 1e-7 and np.linalg.norm(np.asarray(f['u'])-T[:3, 0]) < 1e-7
            and np.linalg.norm(np.asarray(f['v'])-T[:3, 1]) < 1e-7)


def same_corners(a, b):
    a = np.round(np.asarray(a), 9); b = np.round(np.asarray(b), 9)
    return sorted(map(tuple, a)) == sorted(map(tuple, b))


def test_third_carton_type_233_is_valid_within_the_raised_extent():
    geometry = dict(max_carton_extent_m=.25, max_carton_extent_basis=BASIS)
    types = dict(types=[dict(name='SMALL_175', size_m=[.175, .133, .113]), dict(name='LARGE_213', size_m=[.213, .14, .113]),
                        dict(name='LARGE_233', size_m=[.233, .16, .133])], face_match='SPANS_WITHIN_TOLERANCE_ANY_ORIENTATION',
                 basis=BASIS)
    assert [t['name'] for t in carton_types_policy(types, [.175, .133, .113], geometry)['types']][-1] == 'LARGE_233'
    with pytest.raises(ValueError, match='MISSING_BOUNDARY_CARTON_TYPE_INVALID'):
        carton_types_policy(types, [.175, .133, .113], dict(max_carton_extent_m=.23, max_carton_extent_basis=BASIS))


def world_bounds(corners_m):
    c = np.asarray(corners_m)
    return np.round(c.min(0), 9), np.round(c.max(0), 9)


def test_rebound_carton_is_bound_to_its_top_with_the_gripped_face_rule():
    box = front_box(); pts, valid = top_samples(box)
    out, rec = TG.rebind_to_top_face(box, pts, valid, np.ones(valid.shape, bool))
    assert out is not None and rec['top_samples'] == 60*60
    T = np.asarray(out['pose'])
    assert np.allclose(T[:3, :3], np.eye(3), atol=1e-12)                        # new X = +X, Y = +Y, Z = +Z (up)
    # The measured box's top is the measured top plane (2 mm higher); its other five sides are unchanged.
    assert np.allclose(out['measured_box']['size_m'], [.124, .229, .158])
    lo0, hi0 = world_bounds(box['measured_box']['corners_m']); lo1, hi1 = world_bounds(out['measured_box']['corners_m'])
    assert np.allclose(lo1, lo0) and np.allclose(hi1[:2], hi0[:2]) and np.isclose(hi1[2], CENTRE[2]+.080)
    # The envelope's top is that plane + 3 mm (it was the front face's upper edge grown to the type edge, +12 mm);
    # its other five sides are unchanged.
    lo0, hi0 = world_bounds(box['corners_m']); lo1, hi1 = world_bounds(out['corners_m'])
    assert np.isclose(hi0[2], CENTRE[2]+.090) and np.isclose(hi1[2], CENTRE[2]+.083)
    assert np.allclose(lo1, lo0) and np.allclose(hi1[:2], hi0[:2])
    f = out['faces'][0]
    assert np.allclose(f['center_m'], CENTRE+[0, 0, .080]) and np.allclose(f['size_m'], [.124, .229])
    assert native_binding_ok(out)
    q = out['quality']['top_grip_rebinding']
    assert abs(q['samples_above_face_m']['median']) < 1e-9 and np.isclose(q['top_moved_to_the_plane_m'], .002)
    assert np.isclose(q['envelope_top_above_face_m'], .003) and np.isclose(q['previous_envelope_top_above_face_m'], .010)
    # The envelope bounds and every interval describe the same box in the new frame.
    u = out['uncertainty']; lo = np.asarray(u['lower_m']); hi = np.asarray(u['upper_m'])
    M = np.asarray(out['measured_box']['pose'])
    assert same_corners(corners(pose(M[:3, :3], M[:3, :3] @ ((lo+hi)/2)+M[:3, 3]), hi-lo), out['corners_m'])
    for i in u['intervals']:
        assert (i['side'] < 0 and np.isclose(i['outer_m'], lo[i['axis']])) or (i['side'] > 0 and np.isclose(i['outer_m'], hi[i['axis']]))
        assert np.isclose(i['measured_m'], i['side']*np.asarray(out['measured_box']['size_m'])[i['axis']]/2)
    top_edge = next(i for i in u['intervals'] if (i['axis'], i['side']) == (2, 1))
    assert top_edge['method'] == 'GRIPPED_TOP_FACE_PLANE_BOUND' and top_edge['gripped_face_rule']['previous_method'] == 'TEST'
    # The carton type's per-axis fields follow the axes: the pull (new Z) is the 160 mm vertical edge.
    assert u['thickness_check']['size_index_per_axis'] == [2, 0, 1]
    assert u['thickness_check']['axis_extents_m'] == [.133, .233, .16]
    assert u['thickness_check']['matched_face_axes'] == [2, 1]
    assert box['faces'][0]['face'] == 'visible_positive_z'                      # the input is not changed


def test_rebinding_keeps_the_envelope_over_every_accepted_top_sample():
    box = front_box(); pts, valid = top_samples(box)
    pts = pts.copy(); pts[0, 0, :] += [0, 0, .0038]                             # one sample 3.8 mm above the plane
    out, _ = TG.rebind_to_top_face(box, pts, valid, np.ones(valid.shape, bool))
    assert np.isclose(out['quality']['top_grip_rebinding']['envelope_top_above_face_m'], .0038)


def test_rebinding_refuses_without_a_measured_top():
    box = front_box(); pts, valid = top_samples(box)
    side = dict(box, observed_plane_models=[box['observed_plane_models'][0], dict(center_m=[0, 0, 0], normal=[0., 1., 0.])])
    assert TG.rebind_to_top_face(side, pts, valid, np.ones(valid.shape, bool))[1]['reason'] == 'NO_MEASURED_TOP_PLANE'
    far = dict(box, observed_plane_models=[box['observed_plane_models'][0],
                                           dict(center_m=(CENTRE+[0, 0, .078+.02]).tolist(), normal=[0., 0., 1.])])
    assert TG.rebind_to_top_face(far, pts, valid, np.ones(valid.shape, bool))[1]['reason'] == 'TOO_FEW_TOP_SAMPLES'
    few = np.zeros(valid.shape, bool); few[0, :50] = True
    assert TG.rebind_to_top_face(box, pts, valid, few)[1]['reason'] == 'TOO_FEW_TOP_SAMPLES'
    assert TG.rebind_to_top_face(dict(box, uncertainty={}), pts, valid, few)[1]['reason'] == 'NOT_A_MEASURED_BOX'


def test_top_contact_settings_port():
    ok = search()['top_contact']
    assert top_contact_settings(ok)['max_normal_from_z_deg'] == 20.
    assert contact_search_settings(search())['top_contact'] == ok
    for bad in (dict(ok, mode='TOP'), dict(ok, long_side_toward=['+Z']), dict(ok, max_normal_from_z_deg=60), dict(ok, basis=' ')):
        with pytest.raises(ValueError, match='CONTACT_TOP_CONTACT_INVALID'):
            contact_search_settings(dict(search(), top_contact=bad))


def test_rebound_carton_gets_top_grips_and_a_front_bound_one_keeps_the_front_rule():
    box = front_box(); pts, valid = top_samples(box)
    out, _ = TG.rebind_to_top_face(box, pts, valid, np.ones(valid.shape, bool))
    cands = contact_candidates(out, tool(), topology(), search())
    # The top face is 229 mm along base Y: the long side of the array goes +Y or -Y; +X / -X are skipped.
    assert [c['contact_search']['top_contact']['long_side_toward'] for c in cands] == ['+Y', '-Y']
    top = np.asarray(out['faces'][0]['center_m'])
    for c in cands:
        T = np.asarray(c['tcp_pose'])
        assert np.allclose(T[:3, :3] @ np.asarray(c['suction_normal_tcp']), [0, 0, -1], atol=1e-9)
        centres = np.array([transform(T, np.asarray(v)).mean(0) for v in c['target_lip_rings_tcp'].values()])
        assert np.allclose(centres.mean(0)[:2], top[:2], atol=1e-9) and np.ptp(centres[:, 1]) > np.ptp(centres[:, 0])
        assert np.allclose(np.asarray(c['precontact_pose'])[:3, 3]-T[:3, 3], [0, 0, .06])
        assert c['active_ids']
    # Without the switch the rebound carton goes to the unchanged front rule, which refuses a top face; a front-bound
    # carton is never a top-grip carton with the switch on.
    with pytest.raises(ValueError, match='SINGLE_CONTACT_NO_FACE_SPANNING_BASE_Y_Z'):
        contact_candidates(out, tool(), topology(), search(top=False))
    assert bound_top_face(front_box(), search()) is None and bound_top_face(out, search()) is out['faces'][0]


def test_replay_tool_offers_the_offline_stack_shift_and_top_grip():
    text = subprocess.run([sys.executable, str(ROOT/'tools/replay_single_carton_record.py'), '--help'], capture_output=True,
                          text=True, cwd=ROOT, env=dict(__import__('os').environ, PYTHONPATH=str(ROOT/'src'))).stdout
    assert '--stack-closer-m' in text and '--top-grip' in text


def test_top_detach_setting_validation():
    ok = dict(mode='HORIZONTAL_ALONG_THE_MEASURED_FRONT_FIRST', rise_m=.01, basis=BASIS)
    assert top_detach_settings(ok)['rise_m'] == .01
    assert contact_search_settings(dict(search(), top_contact=dict(search()['top_contact'], detach=ok)))
    for bad in (dict(ok, mode='UP'), dict(ok, rise_m=.08), dict(ok, basis=''), dict(ok, extra=1), dict(mode=ok['mode'], basis=BASIS)):
        with pytest.raises(ValueError, match='CONTACT_TOP_CONTACT_DETACH_INVALID'):
            contact_search_settings(dict(search(), top_contact=dict(search()['top_contact'], detach=bad)))


def test_top_grip_front_pull_comes_first_and_follows_the_measured_front():
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    box = front_box(); pts, valid = top_samples(box)
    out, _ = TG.rebind_to_top_face(box, pts, valid, np.ones(valid.shape, bool))
    site = dict(detach_outward_clearance_m=[.06], detach_pull_extent=dict(mode='ALONG_PULL_DIRECTION', basis=BASIS))
    fake = SimpleNamespace(site=site, detach_goals=SinglePlanner.detach_goals)
    detach = dict(mode='HORIZONTAL_ALONG_THE_MEASURED_FRONT_FIRST', rise_m=.01, basis=BASIS)
    with_pull = contact_candidates(out, tool(), topology(), dict(search(), top_contact=dict(search()['top_contact'], detach=detach)))[0]
    T = np.asarray(with_pull['tcp_pose'])
    goals = SinglePlanner.allowed_detach_goals(fake, T, out, with_pull)
    assert goals[0][0] == 'TOP_GRIP_FRONT_PULL' and goals[1][0] == 'OUTWARD'
    # Along the measured front (base +X here): the envelope's extent along it (0.140 m) + 0.06 m, rising 1 cm.
    assert np.allclose(goals[0][1][:3, 3]-T[:3, 3], [.140+.06, 0, .01]) and np.allclose(goals[0][1][:3, :3], T[:3, :3])
    # OUTWARD of a top grip is straight up by the envelope's vertical extent + 0.06 m.
    assert np.allclose(goals[1][1][:3, 3]-T[:3, 3], [0, 0, np.asarray(out['size_m'])[2]+.06])
    plain = contact_candidates(out, tool(), topology(), search())[0]
    assert SinglePlanner.allowed_detach_goals(fake, T, out, plain)[0][0] == 'OUTWARD'
