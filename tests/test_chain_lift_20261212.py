"""User 2026-12-12 on the full-face simulation: chained cartons (the next approach from the previous end), the lift moved
between cartons with the robot at rest (swept-envelope check), the transverse release only at the synchronised height
(belt = rest bottom - 5 cm), the longitudinal belt only when the lift cannot reach it. Offline geometry and bookkeeping."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import transverse_sync as ts
from unloading_sim.workbench.single_carton.planner import SinglePlanner

ROOT = Path(__file__).resolve().parents[1]
RANGE = [-0.0878, 0.5122]          # lift h range of the field layout (top plate 400-1000 mm above the CAD feet bottom)
BELT0 = -0.2201                    # belt surface at h 0


def load_tool(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / f'tools/{name}.py')
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


def sync_policy():
    return dict(transverse=dict(sync_drop_m=0.05, free_release=dict(mode=ts.FREE_RELEASE_SYNC_MODE, receiver_part_patterns=['a', 'b'],
                                                                     basis='test')))


def test_synchronised_release_has_one_height_and_never_clamps():
    # L9 bottom 0.275: belt at 0.225, h = 0.4451 inside the range.
    (h, H, rec), = ts.free_heights(0.275, sync_policy(), BELT0, RANGE)
    assert h == pytest.approx(0.4451) and H == pytest.approx(0.225) and rec['rule'] == ts.FREE_RELEASE_SYNC_MODE and rec['clamped'] is None
    # L5 bottom -0.257 is just inside the lower limit; L10 (0.408) and L4 (-0.390) are outside: LIFT_OUT_OF_RANGE (plan B).
    assert ts.free_heights(-0.257, sync_policy(), BELT0, RANGE)[0][0] == pytest.approx(-0.0869)
    for z in (0.408, -0.390):
        with pytest.raises(ValueError, match=ts.LIFT_OUT_OF_RANGE):
            ts.free_heights(z, sync_policy(), BELT0, RANGE)


def test_synchronised_mode_settings(tmp_path):
    sim = load_tool('simulate_eco65_face_release_layers')
    a = SimpleNamespace(config='outputs/workbench/single_carton.offline_transverse_sync_plan_a_20261208.json', ompl_budget_s=5.,
                        decisions_20261210=True, decisions_20261210b=False, decisions_20261212=True)
    if not (ROOT / a.config).exists():
        pytest.skip('offline plan A variant not present')
    out = ROOT / 'outputs' / ('pytest-chain-lift-' + tmp_path.name); out.mkdir(parents=True)
    try:
        _, _, cfg = sim.site_config(a, out)
    finally:
        import shutil
        shutil.rmtree(out)
    free = ts.settings(cfg)['transverse']['free_release']
    assert free['mode'] == ts.FREE_RELEASE_SYNC_MODE and 'lift_offsets_m' not in free and len(free['receiver_part_patterns']) == 2
    cfg['release_strategy']['transverse']['free_release'] = dict(sim.FREE_RELEASE_SYNC, lift_offsets_m=[0.0])
    with pytest.raises(ValueError):
        ts.settings(cfg)


def test_lift_sweep_envelope_covers_both_ends():
    manifest = ROOT / 'assets/layout/derived/0b5be70827083977/site-layout.json'
    if not manifest.exists():
        pytest.skip('private site layout assets not present')
    from unloading_sim.eco65.site_mechanism import load_roles, LiftMechanism, cad_robot_base
    roles = load_roles(ROOT / 'configs/workcells/eco65_site_layout_roles_20261127.yaml')
    mech = LiftMechanism(json.loads(manifest.read_text()), roles); T = cad_robot_base(roles)
    lo, hi = -0.046, 0.4451
    swept = {o['id']: o for o in ts.world_at_lift([], mech, T, lo, h_high=hi)}
    for h in (lo, (lo + hi) / 2, hi):
        for o in ts.world_at_lift([], mech, T, h):
            s = swept[o['id']]
            assert s['lift_h_range_m'] == [lo, hi] and s['lift_h_m'] == lo
            P = np.asarray(o['pose']); Q = np.asarray(s['pose'])
            corners = ts.corners(P, o['size'])
            local = (corners - Q[:3, 3]) @ Q[:3, :3]
            assert np.all(np.abs(local) <= np.asarray(s['size']) / 2 + 2e-4), o['id']
    assert all('lift_h_range_m' not in o for o in ts.world_at_lift([], mech, T, lo))


def test_return_goal_takes_the_reference_j1():
    goal = dict(q_deg=[92.4, 60, -110, 30, 90, -87.3])
    lower, upper = np.full(6, -np.pi * 1.9), np.full(6, np.pi * 1.9)
    fake = SimpleNamespace(cycle_policy=dict(mode='OBSERVATION_RELEASE_SEPARATE', return_to='OBSERVATION_START_KEEP_J1'),
                           site=dict(observation_start=goal), limits=SimpleNamespace(arrays=lambda: (lower, upper, None, None)),
                           return_j1_reference=None)
    import unloading_sim.workbench.single_carton.planner as P
    q = np.deg2rad([-20., 10, -90, 0, 80, 5])
    original = P.observation_start
    P.observation_start = lambda site: site['observation_start']
    try:
        assert np.rad2deg(SinglePlanner.return_goal(fake, q))[0] == pytest.approx(-20.)
        fake.return_j1_reference = np.deg2rad(goal['q_deg'])
        assert np.allclose(np.rad2deg(SinglePlanner.return_goal(fake, q)), goal['q_deg'])
    finally:
        P.observation_start = original


def _got(stages_points):
    q = np.zeros(6)
    return dict(segments=[dict(stage=s, prepared=dict(points=[dict(q=(q + k).tolist(), t=i * .005) for i in range(n)]), evidence={})
                          for k, (s, n) in enumerate(stages_points)], plan_a=dict(h_m=0.3))


def test_chain_step_waits_lifts_and_gates(monkeypatch):
    sim = load_tool('simulate_eco65_face_release_layers')
    monkeypatch.setattr(sim, 'clearing_for', lambda pl, cfg, plan, got, box, h: dict(clearing_time_s=5. if plan == 'A' else 3.))
    pl = SimpleNamespace(release_strategy=dict(home_lift=dict(h_m=-0.046)))
    chain = dict(h=-0.046, t=0., q=np.zeros(6), prev=None, events=[], lift_speed_m_s=0.05)
    spec = lambda cid: dict(id=cid)
    plan_a = _got([('approach', 400), ('contact', 200), ('detach', 200), ('transfer', 400), ('withdraw', 200), ('return_empty', 600)])
    # First carton, plan A at h 0.3: the lift rises 0.346 m (6.92 s) with the robot at the observation start, then the cycle.
    r1 = sim.chain_step(chain, pl, {}, spec('c1'), 'CHAINED', 'A', plan_a, dict(id='c1'), dict(valid=True), 'f1')
    assert r1["lift"]["seconds"] == pytest.approx(6.92) and r1["t_release_s"] == pytest.approx(6.92 + 2 + 1 + 1 + 1 + 2 + 1)
    assert r1['t_end_s'] == pytest.approx(r1['t_release_s'] + 1.) and np.allclose(chain['q'], np.full(6, 4.))
    # Same layer, plan A again: no lift move; the transverse belt clears (release + 5 s) before the next approach.
    r2 = sim.chain_step(chain, pl, {}, spec('c2'), 'CHAINED', 'A', plan_a, dict(id='c2'), None, 'f2')
    assert r2['lift'] is None and r2['waited_clear_s'] == pytest.approx(4.) and r2['t_start_s'] == pytest.approx(r1['t_end_s'])
    # Plan B next: the lift goes home after the clearing; then plan B again (no lift move): the transfer waits for the gate.
    plan_b = _got([('approach', 200), ('contact', 100), ('detach_transfer', 200), ('return_empty', 400)])
    plan_b['plan_a'] = None
    r3 = sim.chain_step(chain, pl, {}, spec('c3'), 'OBSERVATION_START_FALLBACK', 'B', plan_b, dict(id='c3'), dict(valid=True), 'f3')
    kinds = [e['kind'] for e in chain['events'] if e['carton'] == 'c3']
    assert kinds[:3] == ['return_previous', 'wait_clear', 'lift'] and r3['lift']['h_to_m'] == -0.046
    r4 = sim.chain_step(chain, pl, {}, spec('c4'), 'CHAINED', 'B', plan_b, dict(id='c4'), None, 'f4')
    assert r4['waited_clear_s'] == 0. and r4['transfer_gate_wait_s'] == pytest.approx(3. - 1. - 0.5 - 1.)
    rec = sim.chain_record(chain, None, final=True)
    assert rec['events'][-1]['kind'] == 'return_last' and rec['total_s'] == pytest.approx(r4['t_end_s'] + 2.)
    assert [e['t0'] for e in rec['events']] == sorted(e['t0'] for e in rec['events'])


def test_chain_playback_timeline(tmp_path, monkeypatch):
    """The viewer's chained timeline: joints along each sent segment, holds at rest, the lift height ramps, the
    carried / released carton and the stack shown at each instant (display only)."""
    import sys
    sys.path.insert(0, str(ROOT / 'tools'))
    fcp = load_tool('face_chain_playback')
    monkeypatch.setattr(fcp, '_flange', lambda model, q: np.eye(4))
    monkeypatch.setattr(fcp.sm, '_tcp', lambda model, q: np.zeros(3))
    landing = np.eye(4); landing[:3, 3] = [-0.3, 0.0, 0.2]

    def plan(stages, plan_a):
        segs = [dict(stage=s, prepared=dict(points=[dict(q=[k] * 6, t=0.), dict(q=[k + 1] * 6, t=2.)]), evidence={})
                for k, s in enumerate(stages)]
        return dict(segments=segs, attachment=np.eye(4).tolist(), plan_a=plan_a)
    for name, stages, a in (('00-c1-a-front', ['approach', 'contact', 'detach', 'transfer', 'withdraw', 'return_empty'],
                             dict(release=dict(landing_pose=landing.tolist()))),
                            ('01-c2-b-front', ['approach', 'contact', 'detach_transfer', 'return_empty'], None)):
        (tmp_path / name).mkdir(); (tmp_path / name / 'plan.json').write_text(json.dumps(plan(stages, a)))
    E = lambda kind, c, t0, t1, **kw: dict(kind=kind, carton=c, t0=t0, t1=t1, **kw)
    events = [E('lift', 'c1', 0, 4, h_from_m=0., h_to_m=0.2),
              E('segment', 'c1', 4, 6, stage='approach', index=0, folder='00-c1-a-front'),
              E('segment', 'c1', 6, 8, stage='contact', index=1, folder='00-c1-a-front'),
              E('grip', 'c1', 8, 9), E('segment', 'c1', 9, 11, stage='detach', index=2, folder='00-c1-a-front'),
              E('segment', 'c1', 11, 13, stage='transfer', index=3, folder='00-c1-a-front'), E('release', 'c1', 13, 14),
              E('segment', 'c1', 14, 16, stage='withdraw', index=4, folder='00-c1-a-front'),
              E('wait_clear', 'c2', 16, 18), E('lift', 'c2', 18, 22, h_from_m=0.2, h_to_m=0.),
              E('segment', 'c2', 22, 24, stage='approach', index=0, folder='01-c2-b-front'),
              E('segment', 'c2', 24, 26, stage='contact', index=1, folder='01-c2-b-front'), E('grip', 'c2', 26, 27),
              E('segment', 'c2', 27, 31, stage='detach_transfer', index=2, folder='01-c2-b-front'), E('release', 'c2', 31, 32),
              E('return_last', 'c2', 32, 34, folder='01-c2-b-front', index=3)]
    record = dict(events=events, q_observation=[9.] * 6, total_s=34.)
    stack = [dict(id='c1', layer=2, column=1, centre=[-0.5, 0., 0.3], extent_m=[0.1, 0.2, 0.1]),
             dict(id='c2', layer=2, column=2, centre=[-0.5, 0.3, 0.3], extent_m=[0.1, 0.2, 0.1]),
             dict(id='c3', layer=1, column=1, centre=[-0.5, 0., 0.15], extent_m=[0.1, 0.2, 0.1])]
    rows = dict(c1=dict(chain=dict(clearing=dict(clearing_time_s=3.))), c2=dict(chain=dict(clearing=dict(clearing_time_s=2.))))
    config = dict(release_strategy=dict(transverse=dict(belt_speed_m_s=0.2, exit_y_m=-0.16)))
    tl = fcp.ChainTimeline(tmp_path, record, stack, None, config, rows)
    assert tl.total == 34. and tl.order == ['c1', 'c2'] and tl.h0 == 0.
    assert np.allclose(tl.q(0.), 9.) and np.allclose(tl.q(5.), 0.5) and np.allclose(tl.q(8.5), 2.)     # held at rest while gripping
    assert tl.lift_h(2.) == pytest.approx(0.1) and tl.lift_h(10.) == pytest.approx(0.2) and tl.lift_h(20.) == pytest.approx(0.1)
    assert tl.carton_state(7.) == 'rest' and tl.carton_state(10.) == 'carried' and tl.carton_state(15.) == 'released'
    assert tl.cartons['c1']['clear_t'] == pytest.approx(17.)
    # c1 rides the transverse belt along -Y after its release, gone after its clearing time; c2 stays at rest until gripped.
    ids = lambda t: {o['id'] for o in tl.scene_world(t)}
    assert ids(5.) == {'c1', 'c2', 'c3'} and ids(16.5) == {'released-c1', 'c2', 'c3'} and ids(20.) == {'c2', 'c3'}
    y = lambda t: next(o for o in tl.scene_world(t) if o['id'] == 'released-c1')['pose'][1][3]
    assert y(16.5) < 0.0 and tl.counts(16.5) == (1, 1) and tl.counts(33.) == (2, 1)
    assert '升降' in tl.label(19.) and '最后一箱' in tl.label(33.)
