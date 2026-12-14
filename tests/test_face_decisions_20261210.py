"""User decisions 2026-12-10 on the full-face simulation (ten items): two-leg detach profiles (lateral away from the
side panel or a small lift, then out of the stack), side-face grips, plan A free release on both transverse belts with
the lift clamped, the simulation driver's side framing. Offline geometry only."""
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import planner as P
from unloading_sim.workbench.single_carton import transverse_sync as ts
from unloading_sim.workbench.single_carton.geometry import contact_candidates, side_contact_settings

ROOT = Path(__file__).resolve().parents[1]
TWO = dict(mode='LATERAL_OR_LIFT_THEN_OUT_OF_STACK', out_of_stack_base_xy=[1.0, 0.0], side_walls_y_m=[-0.497, 0.210], near_wall_m=0.06,
           lateral_shift_m=[0.06, 0.12], lateral_rise_m=0.01, top_lift_m=[0.02], pull_clearance_m=0.06, basis='test')


def load_tool(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / f'tools/{name}.py')
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


def box(centre, size_xyz, n):
    """A known cuboid bound to its face with outward normal ``n`` (one of +-X, +-Y, +Z), base-aligned."""
    c = np.asarray(centre, float); ext = np.asarray(size_xyz, float); n = np.asarray(n, float)
    k = int(np.argmax(np.abs(n))); u = np.eye(3)[(k + 1) % 3]; v = np.cross(n, u)
    R = np.column_stack((u, v, n)); T = np.eye(4); T[:3, :3] = R; T[:3, 3] = c
    corners = [(c + np.array([sx, sy, sz]) * ext / 2).tolist() for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    return dict(pose=T.tolist(), size_m=np.abs(R.T @ ext).tolist(), corners_m=corners)


def test_two_leg_policy_is_validated():
    assert P.detach_two_leg_policy({}) is None and P.detach_two_leg_policy(dict(detach_two_leg_profiles=dict(mode='OFF'))) is None
    assert P.detach_two_leg_policy(dict(detach_two_leg_profiles=TWO))['lateral_shift_m'] == [0.06, 0.12]
    for bad in (dict(TWO, basis=''), dict(TWO, lateral_shift_m=[0.5]), dict(TWO, extra=1), dict(TWO, side_walls_y_m=[0.1]),
                dict(TWO, out_of_stack_base_xy=[0, 0]), dict(TWO, lateral_rise_m=0.05)):
        with pytest.raises(ValueError):
            P.detach_two_leg_policy(dict(detach_two_leg_profiles=bad))


def test_front_grip_beside_the_left_panel_moves_plus_y_then_out():
    b = box([-0.5641, -0.364, 0.6], [0.113, 0.175, 0.133], [1, 0, 0])          # L11 C1: 45.5 mm from the -Y panel
    T0 = np.eye(4); T0[:3, 3] = [-0.5, -0.364, 0.6]
    goals = P.two_leg_detach_goals(T0, b, dict(face=dict(normal=[1, 0, 0])), TWO)
    assert [n for n, _ in goals] == ['LATERAL_060MM_THEN_OUT', 'LATERAL_120MM_THEN_OUT']
    g = goals[0][1]; G1, G2 = g['legs']
    assert np.allclose(G1[:3, 3] - T0[:3, 3], [0, 0.06, 0.01]) and np.allclose(G2[:3, 3] - G1[:3, 3], [0.113 + 0.06, 0, 0])
    assert np.allclose(G1[:3, :3], T0[:3, :3]) and g['straight_min_m'] == pytest.approx(0.113) and g['wall']['side'] == 'LOW'
    assert P.is_two_leg_profile('LATERAL_060MM_THEN_OUT') and not P.is_two_leg_profile('OUTWARD_160MM')
    # The right panel: -Y first; the middle column (more than 6 cm from both panels) has none.
    right = box([-0.5641, 0.077, 0.6], [0.113, 0.175, 0.133], [1, 0, 0])
    assert np.allclose(P.two_leg_detach_goals(T0, right, dict(face=dict(normal=[1, 0, 0])), TWO)[0][1]['first_leg_m'], [0, -0.06, 0.01])
    middle = box([-0.5641, -0.1435, 0.6], [0.113, 0.175, 0.133], [1, 0, 0])
    assert P.two_leg_detach_goals(T0, middle, dict(face=dict(normal=[1, 0, 0])), TWO) == []


def test_side_and_top_grips():
    side = box([-0.5641, -0.364, 0.6], [0.113, 0.175, 0.133], [0, 1, 0])
    T0 = np.eye(4)
    goals = P.two_leg_detach_goals(T0, side, dict(face=dict(normal=[0, 1, 0])), TWO)
    assert P.grip_kind(dict(face=dict(normal=[0, 1, 0]))) == 'SIDE'
    assert np.allclose(goals[1][1]['first_leg_m'], [0, 0.12, 0.01]) and goals[1][1]['rule'].startswith('SIDE_GRIP')
    assert np.allclose(goals[1][1]['legs'][1][:3, 3] - goals[1][1]['legs'][0][:3, 3], [0.173, 0, 0])
    top = box([-0.5641, -0.1435, 0.07], [0.113, 0.175, 0.133], [0, 0, 1])
    (name, g), = P.two_leg_detach_goals(T0, top, dict(face=dict(normal=[0, 0, 1])), TWO)
    assert name == 'LIFT_020MM_THEN_OUT' and np.allclose(g['first_leg_m'], [0, 0, 0.02]) and P.grip_kind(dict(face=dict(normal=[0, 0, 1]))) == 'TOP'


def test_free_release_settings_and_heights():
    policy = dict(transverse=dict(sync_drop_m=0.05, free_release=dict(mode=ts.FREE_RELEASE_MODE, lift_offsets_m=[0.0, -0.15, -0.30, -0.45],
                                                                         receiver_part_patterns=['a'], basis='test')))
    # L11 bottom z 0.541: the synchronised h 0.711 is above the range: the top, then 15 / 30 / 45 cm below it.
    rows = ts.free_heights(0.541, policy, -0.2201, [-0.0878, 0.5122])
    assert [round(h, 4) for h, _, _ in rows] == [0.5122, 0.3622, 0.2122, 0.0622] and rows[0][2]['clamped'] == 'UPPER_LIMIT'
    assert rows[1][2]['clamped'] is None and rows[0][2]['sync_h_m'] == pytest.approx(0.7111)
    low = ts.free_heights(-0.39, policy, -0.2201, [-0.0878, 0.5122])        # L4: everything below the range -> one height
    assert [round(h, 4) for h, _, _ in low] == [-0.0878] and low[0][1] == pytest.approx(-0.2201 - 0.0878)
    mid = ts.free_heights(0.20, policy, -0.2201, [-0.0878, 0.5122])         # in range: 15 / 30 / 45 cm lower
    hs = [round(h, 4) for h, _, _ in mid]
    assert hs == [0.3701, 0.2201, 0.0701, -0.0799] and mid[0][2]['clamped'] is None


def _sim_config(tmp_path):
    """The simulation's configuration with --decisions-20261210, loaded with the code defaults (skipped without the
    offline plan A variant, like test_top_suction_face_layers_20261209)."""
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton.config import load
    sim = load_tool('simulate_eco65_face_release_layers')
    a = SimpleNamespace(config='outputs/workbench/single_carton.offline_transverse_sync_plan_a_20261208.json', ompl_budget_s=5.,
                        decisions_20261210=True)
    if not (ROOT / a.config).exists():
        pytest.skip('offline plan A variant not present')
    out = ROOT / 'outputs' / ('pytest-face-decisions-' + tmp_path.name); out.mkdir(parents=True)
    try:
        path, _, cfg = sim.site_config(a, out)
        return sim, cfg, load(path)
    finally:
        import shutil
        shutil.rmtree(out)


def test_free_release_config_validation(tmp_path):
    sim, cfg, conf = _sim_config(tmp_path)
    assert ts.settings(conf)['transverse']['free_release']['lift_offsets_m'] == [0.0, -0.15, -0.30, -0.45]
    assert P.detach_two_leg_policy(conf)['near_wall_m'] == 0.06 and P.detach_outward_clearances(conf) == [0.06, 0.16, 0.26]
    assert conf['release_pose']['position_region']['x_m'] == [-0.18, -0.02]
    cfg['release_strategy']['transverse']['free_release'] = dict(sim.FREE_RELEASE, lift_offsets_m=[])
    with pytest.raises(ValueError):
        ts.settings(cfg)


def test_side_contact_seals_six_cups_on_the_inner_side_face(tmp_path):
    sim, _, conf = _sim_config(tmp_path)
    face = load_tool('simulate_eco65_face_unloading')
    spec = lambda cid, y: dict(id=cid, layer=11, column=1, centre=[-0.5641, y, 0.6], extent_m=[0.113, 0.175, 0.133],
                               size_lwh=list(face.CARTON_SIZE_LWH), orientation='LONG_HORIZONTAL')
    c1, c2, c3 = spec('c1', -0.364), spec('c2', -0.1435), spec('c3', 0.077)
    assert (sim.inner_side(c1), sim.inner_side(c2), sim.inner_side(c3)) == (1, 0, -1)
    for s, ny in ((c1, 1.), (c3, -1.)):
        b = sim.sim_box(s, 'SIDE', 0)
        R = np.asarray(b['pose'])[:3, :3]
        assert np.allclose(R[:, 2], [0, ny, 0]) and np.linalg.det(R) == pytest.approx(1.) and sorted(np.round(b['size_m'], 3)) == [0.113, 0.133, 0.175]
        assert np.allclose(b['faces'][0]['center_m'], np.asarray(s['centre']) + [0, ny * 0.0875, 0])
    tool = json.loads((ROOT / 'configs/local/eco65_desktop/tool.json').read_text())
    side_contact_settings(conf['contact_search']['side_contact'])
    cands = contact_candidates(sim.sim_box(c1, 'SIDE', 0), tool, conf['topology'], conf['contact_search'])
    assert len(cands) == 2 and all(len(c['active_ids']) == 6 for c in cands)
    for c in cands:
        T = np.asarray(c['tcp_pose']); assert np.allclose(T[:3, 2], [0, -1, 0], atol=1e-9)     # suction toward -Y onto the +Y face
        assert c['contact_search']['side_contact']['grip'] == 'SIDE_FACE'
    with pytest.raises(ValueError):
        side_contact_settings(dict(sim.SIDE_CONTACT, long_side_toward=['+Y']))


def test_viewer_names_the_new_profiles_and_the_skipped_layers(tmp_path):
    vp = load_tool('view_plan_in_sim')
    fl = load_tool('view_face_layers_in_sim')
    assert vp.profile_name('LATERAL_060MM_THEN_OUT') == '先侧移 6 cm 再外拉' and vp.profile_name('LIFT_020MM_THEN_OUT') == '先抬 2 cm 再外拉'
    assert vp.profile_name('OUTWARD_160MM') == '外拉（余量 16 cm）' and vp.profile_name('OUTWARD') == '外拉'
    spec = dict(id='sim_L02_C1', layer=2, column=1, centre=[-.56, -.36, -.6], extent_m=[.113, .175, .133])
    run = dict(blocked={}, rows={'sim_L02_C1': (dict(result='NOT_ATTEMPTED_USER_SKIPPED_LOW_LAYER'), tmp_path)}, stack=[spec])
    status, label, detail, _ = fl.carton_status(run, spec)
    assert status == 'SKIPPED' and '不试' in label and 'L1–L5' in detail and fl.GRIP_CN['SIDE'] == '侧吸'
    assert list(fl.RUNS)[:4] == ['latest', 'chain-g60-pass2', 'chain-g60', 'r2-g50'] and 'new20' in fl.RUNS and fl.RUNS['r2-g70'][2][-1] == ('gate70/L06', None)


class _LegPlanner:
    """Just enough of SinglePlanner for plan_lin_legs: scripted native replies, prepare and finish recorded."""
    def __init__(self, replies):
        self.replies = list(replies); self.site = dict(native_lin_ladder=True); self.reach_bound = 0.; self.calls = []
        self.defer_output_check = False

    def plan_request(self, context, goal, linear):
        return dict(q_start=list(context['q_start']), goal_pose=np.asarray(goal).tolist(), velocity_scale=1., acceleration_scale=1.)

    def native_call(self, req, folder, record, timeout, cancelled, client):
        self.calls.append((record, req['q_start'])); return self.replies.pop(0)

    def write_evidence(self, *a):
        pass

    def send_preparers(self, client=None):
        return None, None

    def prepare_send(self, points, *a):
        return dict(points=points)

    def _finish_segment(self, context, stage, record, req, native, prepared, lin_timing, scale, ompl, folder, progress, extra_planner=None):
        return dict(stage=stage, record=record, native_result=native, prepared=prepared, planner=extra_planner)


def _knots(q0, q1, t1):
    return [dict(t=0., q=list(q0), v=[0.] * 6, a=[0.] * 6), dict(t=t1, q=list(q1), v=[0.] * 6, a=[0.] * 6)]


def test_two_legs_join_at_rest_and_a_colliding_leg_end_is_only_this_profile(tmp_path):
    q0, q1, q2 = [0.] * 6, [.1] + [0.] * 5, [.1, .2] + [0.] * 4
    ok = lambda a, b, t: dict(status='SUCCESS', native_output_status='PASS', points=_knots(a, b, t))
    pl = _LegPlanner([ok(q0, q1, 1.), ok(q1, q2, 2.)])
    seg = P.SinglePlanner.plan_lin_legs(pl, dict(q_start=q0), [np.eye(4), np.eye(4)], 'detach', 1., tmp_path, lambda _: None,
                                        record='detach-lateral_060mm_then_out', profile=dict(name='LATERAL_060MM_THEN_OUT'))
    pts = seg['prepared']['points']
    assert [p['t'] for p in pts] == [0., 1., 3.] and pts[1]['q'] == q1 and pts[-1]['q'] == q2
    assert pl.calls[1] == ('detach-lateral_060mm_then_out-leg2-pilz-ladder', q1)            # leg 2 starts where leg 1 ends
    assert [p['q'] for p in seg['native_result']['points']] == [q1, q2]                       # the straight pull a turn leaves
    assert [p['q'] for p in seg['native_result']['two_leg_prefix']] == [q0, q1]
    # Leg 1 planned (its waypoints are only audited later), leg 2 cannot start: this profile fails, never "blocked at rest".
    pl = _LegPlanner([ok(q0, q1, 1.), dict(status='INVALID_START_STATE', failure=dict(pair=['box', 'sim_L05_C2']))])
    with pytest.raises(P.SegmentRejected) as e:
        P.SinglePlanner.plan_lin_legs(pl, dict(q_start=q0), [np.eye(4), np.eye(4)], 'detach', 1., tmp_path, lambda _: None, record='r')
    assert e.value.native_result['status'] == 'TWO_LEG_EARLIER_LEG_ENDS_IN_COLLISION' and 'LEG_2_OF_2' in str(e.value)


# --- second round of 2026-12-10 -------------------------------------------------------------------------------------

def test_j1_window_gate_and_path_check():
    from unloading_sim.workbench.single_carton import posture
    pol = dict(j1_window_deg=[-60., 120.])
    keep, out = posture.j1_gate(pol, [[np.radians(47), 0, 0, 0, 0, 0], [np.radians(-98), 0, 0, 0, 0, 0]])
    assert len(keep) == 1 and round(out[0]['j1_deg']) == -98
    assert posture.j1_gate(None, [[3., 0, 0, 0, 0, 0]]) == ([[3., 0, 0, 0, 0, 0]], [])
    states = np.zeros((5, 6)); states[:, 0] = np.radians([-50, -70, -90, 0, 60])
    v = posture.j1_window_violation(pol, states)
    assert v['index'] == 1 and round(v['j1_deg']) == -70 and [round(x) for x in v['j1_range_deg']] == [-90, 60]
    assert posture.j1_window_violation(pol, states[3:]) is None
    base = dict(mode='SOFT_LINK_DIRECTIONS', upper_up_weight=4., forearm_horizontal_weight=2., joint_travel_weight=.05, basis='t')
    assert posture.settings(dict(posture_preference=dict(base, j1_window_deg=[-60, 120])))['j1_window_deg'] == [-60, 120]
    for bad in ([120, -60], [0], 'x'):
        with pytest.raises(ValueError):
            posture.settings(dict(posture_preference=dict(base, j1_window_deg=bad)))


def test_most_seals_orientation_lies_the_array_on_the_wide_face(tmp_path):
    sim, _, conf = _sim_config(tmp_path)
    face = load_tool('simulate_eco65_face_unloading')
    spec = dict(id='c', layer=11, column=2, centre=[-0.5641, -0.1435, 0.6], extent_m=[0.113, 0.175, 0.133],
                size_lwh=list(face.CARTON_SIZE_LWH), orientation='LONG_HORIZONTAL')
    tool = json.loads((ROOT / 'configs/local/eco65_desktop/tool.json').read_text())
    search = dict(conf['contact_search'], single_contact=dict(conf['contact_search']['single_contact'], **sim.ORIENTATION))
    cands = contact_candidates(sim.sim_box(spec, 'FRONT', 0), tool, conf['topology'], search)
    seals = [len(c['active_ids']) for c in cands]
    assert seals[0] == 12 and seals == sorted(seals, reverse=True) and 9 in seals          # lying 12 first, the standing 9 kept
    assert cands[0]['contact_search']['single_contact']['mode'].endswith('ALONG_BASE_Y')
    plain = contact_candidates(sim.sim_box(spec, 'FRONT', 0), tool, conf['topology'], conf['contact_search'])
    assert [len(c['active_ids']) for c in plain] == [9]                                        # unchanged without the key


def test_partial_top_grips_move_toward_the_robot_after_the_centred_ones(tmp_path):
    sim, _, conf = _sim_config(tmp_path)
    face = load_tool('simulate_eco65_face_unloading')
    spec = dict(id='c', layer=8, column=3, centre=[-0.5641, 0.077, 0.34], extent_m=[0.113, 0.175, 0.133],
                size_lwh=list(face.CARTON_SIZE_LWH), orientation='LONG_HORIZONTAL')
    tool = json.loads((ROOT / 'configs/local/eco65_desktop/tool.json').read_text())
    search = dict(conf['contact_search'], top_contact=dict(conf['contact_search']['top_contact'], partial_seal_shift=dict(sim.TOP_PARTIAL)))
    cands = contact_candidates(sim.sim_box(spec, 'TOP', 0), tool, conf['topology'], search)
    shifts = [c['contact_search']['top_contact'].get('partial_shift_m') for c in cands]
    assert shifts[:2] == [None, None] and all(s is not None for s in shifts[2:]) and len(shifts) > 2
    centre = np.asarray(cands[0]['tcp_pose'])[:3, 3]
    for c in cands[2:]:
        d = np.asarray(c['tcp_pose'])[:3, 3] - centre
        assert d[0] > 0 and abs(d[2]) < 1e-9 and len(c['active_ids']) >= 4                    # toward the robot (+X here)
    assert len(cands[0]['active_ids']) == 12 and min(len(c['active_ids']) for c in cands[2:]) < 12


def test_release_edge_alignment_turns_to_base_axes():
    from unloading_sim.workbench.single_carton import release_pose as rp
    Rz = lambda a: np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.]])
    G = np.eye(4); G[:3, :3] = Rz(np.radians(30)) @ np.diag([1, -1, -1.])       # tool down, turned 30 deg
    turns = rp.edge_turns(G[:3, :3], np.eye(3))
    assert round(np.degrees(turns[0])) == -30 or round(np.degrees(turns[0])) == 60 - 90
    T = rp.turned(G, turns[0])
    assert rp.edge_check(T, np.eye(3))['valid']
    assert rp.edge_alignment(dict(edge_alignment=dict(mode='CARTON_EDGES_PARALLEL_TO_BASE_XY', basis='t')))['tolerance_deg'] == 0.5


def test_most_seals_first_ranks_more_sealing_cups_before_the_posture(tmp_path):
    from unloading_sim.workbench.single_carton.geometry import SINGLE_ORIENTATION_MOST_SEALS, TOP_PARTIAL_SHIFT_MODE
    assert not P.most_seals_first({}) and not P.most_seals_first(dict(contact_search=dict(single_contact=dict(orientation='CONFIGURED'))))
    assert P.most_seals_first(dict(contact_search=dict(single_contact=dict(orientation=SINGLE_ORIENTATION_MOST_SEALS))))
    assert P.most_seals_first(dict(contact_search=dict(top_contact=dict(partial_seal_shift=dict(mode=TOP_PARTIAL_SHIFT_MODE)))))
    sim = load_tool('simulate_eco65_face_release_layers')
    assert P.most_seals_first(dict(contact_search=dict(single_contact=dict(sim.ORIENTATION))))  # the round-2 simulation's key
    src = Path(P.__file__).read_text()
    # the seal key is inserted last, so it sits right after CLEAR, before the line screen, holding tier and posture
    body = src[src.index('def candidate_priority(row):'):src.index('order=sorted(screened,key=candidate_priority)')]
    assert body.rstrip().endswith('return key') and body.index('if seals_first:') > body.index('if passive_policy is not None:')


def test_viewer_shows_the_approach_graze_of_the_audit(tmp_path):
    vp = load_tool('view_plan_in_sim')
    cdir = tmp_path/'sim_L05_C2-0'; cdir.mkdir()
    assert vp.approach_graze(cdir) is None
    pf = dict(pair=['part_002_lip', 'site_layout_layout_part_072'], q_rad=[1.17, .46, -1.76, .59, 1.57, -1.02],
              surface_distance_m=0.0014978, required_pair_clearance_m=0.0015, reason='CLEARANCE_INSUFFICIENT')
    (cdir/'approach-sent-check.json').write_text(json.dumps(dict(native_valid=True, failure=None, path_failure=pf)))
    assert vp.approach_graze(cdir)['pair'][1].endswith('072')
    got = []
    assert vp.approach_graze_state(lambda *a, **k: got.append((a, k)), cdir, 0, {}, None, '★ code')
    (kind, title), kw = got[0]
    assert kind == 'COLLISION' and '072' in title and '1.4978 mm' in title and kw['final'] and len(kw['hits']) == 2
