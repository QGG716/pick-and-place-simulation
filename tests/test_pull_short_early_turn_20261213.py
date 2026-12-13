"""User 2026-12-13 "尝试缩短外拉、提前转身这两个办法": detach_transfer_early_turn (offline what-if, default off)."""
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import loaded_merge as lm
from unloading_sim.workbench.single_carton import planner as P

ROOT = Path(__file__).resolve().parents[1]


def tcp(q):
    """A toy chain: the TCP position is the first three joints."""
    T = np.eye(4); T[:3, 3] = np.asarray(q, float)[:3]; return T


def lin(length=.2, n=11):
    return [[x, 0., 0., 0., 0., 0.] for x in np.linspace(0., length, n)]


def test_policy_validation():
    assert P.detach_transfer_early_turn({}) is None
    ok = dict(mode='TURN_AT_THE_PULL_EXTENT', basis='user')
    assert P.detach_transfer_early_turn(dict(detach_transfer_early_turn=ok)) == ok
    for bad in (dict(mode='TURN_AT_THE_PULL_EXTENT'), dict(mode='X', basis='b'), dict(ok, tails_m=[.1]), 'on'):
        with pytest.raises(ValueError):
            P.detach_transfer_early_turn(dict(detach_transfer_early_turn=bad))


def test_early_turn_path_leaves_the_lin_end_tangentially():
    qR = [.2, .6, 0., 0., 0., 0.]
    path = lm.early_turn_path(lin(), tcp, qR, .06, .19)
    q = np.asarray(path['samples'])
    assert path['split'] == len(lm.straight_path(lin(), tcp)['samples'])-1
    assert np.allclose(q[path['split']], [.2, 0, 0, 0, 0, 0])
    assert np.allclose(q[-1], qR)
    first = q[path['split']+1]-q[path['split']]
    assert first[0] > 0 and abs(first[1]) < first[0]           # continues along the pull first
    assert path['turn_tcp_further_out_m'] > 0 and path['turn_tcp_further_out_m'] < .06
    assert np.max(np.abs(np.diff(q, axis=0))) <= 1.1*lm.SAMPLE_STEP_RAD   # Bezier samples even in its parameter
    assert path['back_m'] == 0 and path['tail_m'] == .06 and path['straight_m'] == pytest.approx(.2)


def test_early_turn_path_checks_limits_and_extent():
    qR = [.2, .6, 0., 0., 0., 0.]
    lo, hi = -np.ones(6), np.ones(6)
    hi[0] = .21                                              # the corner pushes joint 1 past .21
    with pytest.raises(lm.MergeUnavailable, match='OUTSIDE_JOINT_LIMITS: joint_1'):
        lm.early_turn_path(lin(), tcp, qR, .06, .19, lo, hi)
    with pytest.raises(lm.MergeUnavailable, match='SHORTER_THAN_THE_PULL_EXTENT'):
        lm.early_turn_path(lin(), tcp, qR, .06, .25)
    with pytest.raises(lm.MergeUnavailable, match='HALF_THE_TRANSFER_LINE'):
        lm.early_turn_path(lin(), tcp, [.25, .02, 0, 0, 0, 0], .06, .19)


def test_profile_inserted_after_the_outward_profiles():
    site = dict(detach_pull_extent=dict(mode='ALONG_PULL_DIRECTION', basis='b'), detach_outward_clearance_m=[.06, .1],
                detach_transfer_early_turn=dict(mode='TURN_AT_THE_PULL_EXTENT', basis='b'))
    pose = np.eye(4); pose[:3, 3] = [-.6, 0., .3]
    box = dict(pose=pose.tolist(), size_m=[.2, .23, .16], corners_m=(np.array([[x, y, z] for x in (-.1, .1) for y in (-.115, .115)
                                                                               for z in (-.08, .08)])+pose[:3, 3]).tolist())
    candidate = dict(face=dict(normal=[1., 0., 0.]))
    actual = np.eye(4); actual[:3, 3] = [-.5, 0., .3]
    fake = SimpleNamespace(site=site, cycle_policy=dict(mode='OBSERVATION_RELEASE_SEPARATE', loaded_motion='DETACH_TRANSFER_ONE_SEGMENT'),
                           detach_goals=P.SinglePlanner.detach_goals)
    goals = P.SinglePlanner.allowed_detach_goals(fake, actual, box, candidate)
    names = [n for n, _ in goals]
    assert names[:3] == ['OUTWARD', 'OUTWARD_100MM', P.EARLY_TURN_PROFILE]
    goal = dict(goals)[P.EARLY_TURN_PROFILE]
    assert goal[0, 3] == pytest.approx(-.5+.2) and goal[2, 3] == pytest.approx(.31)   # extent along the pull, 1 cm rise
    site.pop('detach_transfer_early_turn')
    assert P.EARLY_TURN_PROFILE not in [n for n, _ in P.SinglePlanner.allowed_detach_goals(fake, actual, box, candidate)]


def test_variants():
    from unloading_sim.workbench.single_carton.config import issues, load
    W = ROOT/'outputs/workbench'
    early = W/'single_carton.field_obsR_20261213_box233_early_turn_analysis.json'
    short = W/'single_carton.field_obsR_20261213_box233_pull_short_analysis.json'
    if not early.exists() or not short.exists():
        pytest.skip('variants not generated (docs/evidence/20261213_pull_short_early_turn/make_variants.py)')
    c = load(early)
    assert P.detach_transfer_early_turn(c)['mode'] == 'TURN_AT_THE_PULL_EXTENT'
    assert not [e for e in issues(c) if 'early_turn' in e]
    c['detach_pull_extent'] = None
    assert [e for e in issues(c) if 'detach_transfer_early_turn 需要 detach_pull_extent' in e]
    assert P.detach_outward_clearances(load(short)) == [.06, .02, .005]
    assert json.loads(short.read_text()).get('detach_transfer_early_turn') is None
