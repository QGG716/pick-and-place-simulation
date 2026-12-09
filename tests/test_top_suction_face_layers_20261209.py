"""User 2026-12-09 "一是加入顶吸，二是按'改正后的分层大致是这样'，看能否把一面箱子都卸完" with the decisions "CAD 底脚底面"
(ground) and "夹到行程内" (top grips onto the transverse belt): top-face contact, plan A for a top grip, the plan
selector of the full-face simulation. Literal geometry and stubs; no feasibility or timing claim."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import transverse_plan as tp
from unloading_sim.workbench.single_carton import transverse_sync as ts
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.geometry import (contact_candidates, contact_search_settings, top_contact_settings,
                                                            transform)

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import simulate_eco65_face_unloading as face  # noqa: E402
import simulate_eco65_face_release_layers as layers  # noqa: E402

EXAMPLE = ROOT / 'configs/workbench/single_carton.example.json'
BASIS = 'USER_DECISION_2026_12_09_TEST'


def tool():
    return json.loads((ROOT / 'configs/local/eco65_desktop/tool.json').read_text())


def topology():
    return load(EXAMPLE, code_defaults=False)['topology']


def search(top=True, toward=('+Y', '-Y', '+X', '-X')):
    single = dict(mode='FACE_CENTER_LONG_SIDE_ALONG_BASE_Z', long_side_toward='+Z', basis=BASIS, vertical_placement='MOST_CUPS_ON_FACE',
                  vertical_placement_basis=BASIS, in_face_shift='LATERAL_TOWARD_ROBOT_MAX', in_face_shift_basis=BASIS)
    s = dict(reference_face_roll_deg=90, j6_rotation_deg=180, lift_offsets_m=[0.0], max_candidates=1, precontact_m=.06,
             basis=BASIS, single_contact=single)
    if top:
        s['top_contact'] = dict(mode='TOP_FACE_CENTER_LONG_SIDE_ALONG_FACE_LENGTH', long_side_toward=list(toward),
                                max_normal_from_z_deg=20., basis=BASIS)
    return s


def spec():
    """Middle column, layer 8 of the 2026-12-09 face (175 x 133 x 113 mm, length-width face toward the robot)."""
    e = face.carton_extent(face.CARTON_SIZE_LWH, 'LONG_HORIZONTAL')
    return dict(id='sim_L08_C2', layer=8, column=2, centre=[-0.5640, -0.1435, face.FLOOR_Z + e[2] * 7.5], extent_m=e.tolist(),
                orientation='LONG_HORIZONTAL', column_layers=11)


def test_top_contact_settings_validation():
    ok = search()['top_contact']
    assert top_contact_settings(ok)['max_normal_from_z_deg'] == 20.
    assert contact_search_settings(search())['top_contact'] == ok
    for bad in (dict(ok, mode='TOP'), dict(ok, long_side_toward=[]), dict(ok, long_side_toward=['+Z']),
                dict(ok, long_side_toward=['+Y', '+Y']), dict(ok, max_normal_from_z_deg=60.), dict(ok, basis=' '),
                dict(ok, extra=1)):
        with pytest.raises(ValueError, match='CONTACT_TOP_CONTACT_INVALID'):
            contact_search_settings(dict(search(), top_contact=bad))


def test_top_grip_centres_the_array_on_the_top_face_long_side_along_the_carton():
    box = face.sim_box(spec(), 'TOP', 0)
    cands = contact_candidates(box, tool(), topology(), search())
    # The top face is 113 mm along base X and 175 mm along base Y: +Y / -Y are the two directions of the long side,
    # +X / -X are skipped.
    assert [c['contact_search']['top_contact']['long_side_toward'] for c in cands] == ['+Y', '-Y']
    top = np.asarray(box['faces'][0]['center_m'])
    for c in cands:
        T = np.asarray(c['tcp_pose'])
        assert np.allclose(T[:3, :3] @ np.asarray(c['suction_normal_tcp']), [0, 0, -1], atol=1e-9)   # cups face down
        rings = {k: transform(T, np.asarray(v)) for k, v in c['target_lip_rings_tcp'].items()}
        centres = np.array([r.mean(0) for r in rings.values()])
        assert np.allclose(centres.mean(0)[:2], top[:2], atol=1e-9)                                  # array centred
        assert np.ptp(centres[:, 1]) > np.ptp(centres[:, 0])                                          # long side along Y
        assert abs(np.ptp(centres[:, 2])) < 1e-9 and abs(centres[0, 2] - top[2]) < 0.01
        assert c['active_ids'] and 'single_contact' not in c['contact_search']
        assert np.allclose(np.asarray(c['precontact_pose'])[:3, 3] - T[:3, 3], [0, 0, .06])           # approach from above
    a, b = (np.asarray(c['tcp_pose'])[:3, :3] for c in cands)
    assert np.allclose(a.T @ b, np.diag([-1., -1., 1.]), atol=1e-9) or np.allclose(np.abs(np.trace(a.T @ b)), 1., atol=1e-9)


def test_front_bound_box_keeps_the_front_rules_and_absent_switch_keeps_the_top_box_out():
    front = face.sim_box(spec(), 'FRONT', 0)
    with_top, = contact_candidates(front, tool(), topology(), search())
    without, = contact_candidates(front, tool(), topology(), search(top=False))
    assert with_top['tcp_pose'] == without['tcp_pose'] and with_top['active_ids'] == without['active_ids']
    assert 'single_contact' in with_top['contact_search']
    with pytest.raises(ValueError, match='SINGLE_CONTACT_NO_FACE_SPANNING_BASE_Y_Z'):
        contact_candidates(face.sim_box(spec(), 'TOP', 0), tool(), topology(), search(top=False))


def policy(top='CLAMP_TO_RANGE'):
    p = dict(transverse=dict(sync_drop_m=0.05))
    if top is not None:
        p['transverse']['top_suction'] = dict(lift=top, basis=BASIS)
    return p


def test_top_sync_height_clamps_only_under_clamp_to_range():
    lo_hi = [-0.0878, 0.5122]; top0 = -0.2201
    h, H, lift = ts.top_sync_height(0.142, policy(), top0, lo_hi)          # layer 8 bottom: inside the range
    assert np.isclose(H, 0.092) and np.isclose(h, 0.092 - top0) and lift['clamped'] is None
    assert (h, H) == ts.sync_height(0.142, dict(transverse=dict(sync_drop_m=0.05)), top0, lo_hi)
    h, H, lift = ts.top_sync_height(-0.789, policy(), top0, lo_hi)         # floor layer: lift at its lowest
    assert h == lo_hi[0] and np.isclose(H, top0 + lo_hi[0]) and lift['clamped'] == 'LOWER_LIMIT'
    h, H, lift = ts.top_sync_height(0.541, policy(), top0, lo_hi)          # top layer: lift at its highest
    assert h == lo_hi[1] and lift['clamped'] == 'UPPER_LIMIT'
    with pytest.raises(ValueError, match=ts.LIFT_OUT_OF_RANGE):
        ts.top_sync_height(0.541, policy('SYNC_NOT_CLAMPED'), top0, lo_hi)
    with pytest.raises(ValueError, match=ts.PLAN_A_TOP_SUCTION_NOT_CONFIGURED):
        ts.top_sync_height(0.142, policy(None), top0, lo_hi)


def test_top_suction_setting_is_validated():
    sys.path.insert(0, str(ROOT / 'tests'))
    from test_transverse_sync_20261207 import policy_config
    c = policy_config()
    assert 'top_suction' not in ts.settings(c)['transverse']
    c['release_strategy']['transverse']['top_suction'] = dict(lift='CLAMP_TO_RANGE', basis=BASIS)
    assert ts.settings(c)['transverse']['top_suction'] == dict(lift='CLAMP_TO_RANGE', basis=BASIS)
    for bad in (dict(lift='CLAMP'), dict(lift='CLAMP_TO_RANGE'), dict(lift='CLAMP_TO_RANGE', basis=BASIS, x=1)):
        c['release_strategy']['transverse']['top_suction'] = bad
        with pytest.raises(ValueError):
            ts.settings(c)


def tilted_frame(top=0.092):
    """The transverse belt of the phase 0 report, its axes tilted 0.2 mrad out of level (as the STEP belt)."""
    a = 2e-4; R = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]]) @ \
        np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [-0.3416, 0.0105, top - 0.021]
    return ts.receiver_frame(dict(id='site_layout_layout_part_356', pose=T.tolist(), size=[0.200, 0.342, 0.042]))


def test_fit_top_release_moves_least_onto_the_belt_at_the_sync_drop():
    fr = tilted_frame(); size = [0.113, 0.175, 0.133]
    P = np.eye(4); P[:3, 3] = [-0.5640, -0.3640, 0.2085]                    # left column, layer 8
    fit = ts.fit_top_release(P, size, fr, 0.01, fr['top_z'] + 0.05)
    Q = fit['pose']
    assert np.allclose(Q[:3, :3], P[:3, :3]) and fit['containment']['inside']
    assert np.isclose(ts.corners(Q, size)[:, 2].min(), fr['top_z'] + 0.05, atol=1e-12)
    s = fit['containment']['shortfall_m']; c = ts.containment(ts.corners(Q, size), fr, 0.01)
    # least move: the carton ends just inside the reserve on the stack side (x -) and on the -Y side (y -)
    u = (ts.corners(Q, size) - fr['center']) @ fr['ax']; v = (ts.corners(Q, size) - fr['center']) @ fr['ay']
    assert np.isclose(u.min(), -(fr['half_x'] - 0.01) + ts.ENTER_SLACK_M, atol=1e-9)
    assert np.isclose(v.min(), -(fr['half_y'] - 0.01) + ts.ENTER_SLACK_M, atol=1e-9)
    assert all(x == 0 for x in s.values()) and c['inside']
    with pytest.raises(ValueError, match='FOOTPRINT_WIDER_THAN_USABLE_BELT'):
        ts.fit_top_release(P, [0.195, 0.175, 0.133], fr, 0.01, fr['top_z'] + 0.05)


def test_is_top_grip_splits_at_45_degrees():
    assert ts.is_top_grip([0, 0, 1]) and ts.is_top_grip([0.6, 0, 0.8])
    assert not ts.is_top_grip([1, 0, 0]) and not ts.is_top_grip([0.8, 0, 0.6]) and not ts.is_top_grip([0, 0, -1])


@pytest.mark.parametrize('rest_bottom, belt_top, lifted', [(0.142, 0.092, False), (-0.789, -0.308, True)])
def test_top_fit_for_lifts_straight_up_then_carries_onto_the_belt(monkeypatch, rest_bottom, belt_top, lifted):
    size = [0.113, 0.175, 0.133]
    box = dict(pose=np.eye(4), size_m=size); box['pose'][:3, 3] = [-0.5640, -0.1435, rest_bottom + 0.0665]
    T0 = np.eye(4); T0[:3, :3] = np.diag([1., -1., -1.]); T0[:3, 3] = box['pose'][:3, 3] + [0, 0, 0.0665]
    pull = T0.copy(); pull[2, 3] += 0.133 + 0.06                             # the configured pull: extent + 6 cm
    planner = SimpleNamespace(allowed_detach_goals=lambda *a, **k: [('OUTWARD', pull)])
    fr = tilted_frame(belt_top)
    monkeypatch.setattr(tp, 'receiver_frame_at', lambda planner, h: fr)
    pol = dict(transverse=dict(sync_drop_m=0.05, edge_reserve_m=0.01))
    cand = dict(face=dict(normal=[0., 0., 1.]))
    fit, detach, release, n, frame = tp.top_fit_for(planner, pol, 0.3, box, cand, T0)
    bottom = fr['top_z'] + 0.05                                              # the tilted belt's own top + sync drop
    carton_at = lambda T: ts.corners(T @ np.linalg.inv(T0) @ box['pose'], size)
    assert np.isclose(carton_at(release)[:, 2].min(), bottom, atol=1e-12)
    assert np.allclose(release[:3, :3], T0[:3, :3]) and np.allclose(detach[:3, :3], T0[:3, :3])
    assert ts.containment(carton_at(release), fr, 0.01)['inside']
    if lifted:   # the release is higher than the pull end: the straight lift goes on to the release height
        assert fit['extra_pull_m'] > 0 and np.isclose(carton_at(detach)[:, 2].min(), bottom, atol=2e-6)
    else:
        assert fit['extra_pull_m'] == 0 and np.allclose(detach, pull)
    assert np.allclose(detach[:2, 3], T0[:2, 3])                              # the lift is straight up


def stub_planner(calls):
    def search_box(q, world, box, folder, progress, cancelled, failures, candidate_filter):
        calls.append(('B', planner._strategy_inner)); return None
    planner = SimpleNamespace(release_strategy=dict(order=[dict(mode=ts.PLAN_A, basis='a'), dict(mode=ts.PLAN_B, basis='b')],
                                                    lift_interface=dict(status='OFFLINE_PLAN_A_NOT_EXECUTABLE', basis='x'),
                                                    home_lift=dict(h_m=-0.046, basis='h')),
                              enabled=lambda name: False, write_evidence=lambda *a, **k: None, search_box=search_box,
                              _strategy_inner=False)
    return planner


def test_plan_selector_searches_only_the_named_plans(monkeypatch, tmp_path):
    calls = []
    def plan_a(*a):
        a[8]['plan_a'] = dict(status='NO_PLAN'); calls.append(('A',))
    monkeypatch.setattr(tp, '_plan_a', plan_a)
    pl = stub_planner(calls)
    assert tp.search(pl, None, [], dict(id='b'), tmp_path, print, None, None, None, plans=('A',)) is None
    assert calls == [('A',)]
    calls.clear()
    assert tp.search(pl, None, [], dict(id='b'), tmp_path, print, None, None, None, plans=('B',)) is None
    assert calls == [('B', True)]
    calls.clear()
    tp.search(pl, None, [], dict(id='b'), tmp_path, print, None, None, None)
    assert calls == [('A',), ('B', True)]


def test_simulation_configuration_carries_the_two_decisions(tmp_path):
    a = SimpleNamespace(config='outputs/workbench/single_carton.offline_transverse_sync_plan_a_20261208.json', ompl_budget_s=5.)
    if not (ROOT / a.config).exists():
        pytest.skip('offline plan A variant not present')
    out = ROOT / 'outputs' / ('pytest-face-layers-' + tmp_path.name); out.mkdir(parents=True)
    try:
        path, bounds, cfg = layers.site_config(a, out)
        rs = cfg['release_strategy']['transverse']
        assert rs['lift_range']['ground_cad_y_m'] == -0.111 and rs['top_suction']['lift'] == 'CLAMP_TO_RANGE'
        assert bounds[0][2] == face.FLOOR_Z - 0.001 and cfg['contact_search']['top_contact']['mode'] == 'TOP_FACE_CENTER_LONG_SIDE_ALONG_FACE_LENGTH'
        conf = load(path)                                                    # code defaults filled, every setting validated
        assert ts.settings(conf)['transverse']['top_suction']['lift'] == 'CLAMP_TO_RANGE'
        assert contact_search_settings(conf['contact_search'])['top_contact']['max_normal_from_z_deg'] == 20.
    finally:
        import shutil
        shutil.rmtree(out)
    # ground at the CAD feet bottom: the stack floor and the lift range use the same ground
    assert np.isclose(face.FLOOR_Z, -0.678 + layers.GROUND_CAD_Y_M, atol=5e-4)
    specs, grid = face.stack_specs(-0.5076, 0, 'LONG_HORIZONTAL', face.CARTON_SIZE_LWH, face.MIN_COLUMN_GAP_M)
    assert (grid['columns'], grid['layers']) == (3, 11)
    assert layers.preference(specs[-1], 11) == ['FRONT', 'TOP'] and layers.preference(specs[0], 11) == ['TOP', 'FRONT']
