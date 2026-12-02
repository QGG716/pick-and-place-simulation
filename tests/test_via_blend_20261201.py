"""User report 2026-12-01 "接近段和携箱返回段都分成了两段，不连贯": the path through the vias is
corner-rounded, screened as one path and retimed so the arm passes the via without stopping.
No device; the native screen is a stub."""
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import via_blend as B
from unloading_sim.workbench.single_carton.planner import SinglePlanner

D = np.deg2rad
START = D([92.4, 29.2, -111.3, -7.8, 90.0, -87.5])          # field 3709759c approach
VIA = D([12.0, 29.2, -111.3, 80.9, 75.6, -89.6])
GOAL = D([12.0, -23.7, -92.1, 114.6, 75.6, -89.6])
VMAX = np.full(6, .10); AMAX = np.full(6, .20)              # execution limits (rad/s, rad/s^2)


def test_blended_path_rounds_the_corner_inside_and_keeps_the_ends():
    samples, info = B.blended_path([START, VIA, GOAL], .4)
    np.testing.assert_allclose(samples[0], START); np.testing.assert_allclose(samples[-1], GOAL)
    assert np.max(np.abs(np.diff(samples, axis=0))) <= B.SAMPLE_STEP_RAD + 1e-9
    assert min(np.linalg.norm(samples - VIA, axis=1)) > 1e-3          # the via itself is cut
    assert info['corner_offset_deg_max'] == pytest.approx(np.degrees(min(np.linalg.norm(samples - VIA, axis=1))), rel=.05)
    small, s_info = B.blended_path([START, VIA, GOAL], .1)
    assert s_info['corner_offset_deg_max'] < info['corner_offset_deg_max']


def test_retimed_path_does_not_stop_at_the_via_and_respects_the_limits():
    samples, _ = B.blended_path([START, VIA, GOAL], .4)
    points, info = B.retime_joint_path(samples, VMAX, AMAX, .95)
    q = np.array([p['q'] for p in points]); v = np.array([p['v'] for p in points]); a = np.array([p['a'] for p in points])
    np.testing.assert_allclose(q[0], START, atol=1e-9); np.testing.assert_allclose(q[-1], GOAL, atol=1e-9)
    assert np.all(np.abs(v) <= VMAX * .95 + 1e-6) and np.all(np.abs(a) <= AMAX * .95 + 1e-6)
    assert np.allclose(v[[0, -1]], 0.)
    near = int(np.argmin(np.linalg.norm(q - VIA, axis=1)))
    assert np.linalg.norm(v[near]) > .02                                  # moving through the via region
    joined = 2 * sum(np.max(np.abs(b - a_)) / (VMAX[0] * .95) for a_, b in ((START, VIA), (VIA, GOAL))) / 2
    assert info['duration_s'] < joined * 1.6


def test_planner_uses_the_blend_when_the_screen_passes_else_stays_joined(tmp_path):
    calls = []
    def native(check, folder, name, timeout, cancelled, client):
        calls.append(name)
        return dict(native_valid=ok['value'], legacy_intersection_valid=True, path_failure=None)
    ok = {'value': True}
    planner = SimpleNamespace(site=dict(via_blend=dict(mode=B.MODE)), limits=SimpleNamespace(arrays=lambda: (None, None, VMAX, AMAX)),
                              audit_method=lambda context: 'SAMPLED', native_call=native)
    blend = lambda: SinglePlanner.blend_via_path(planner, dict(stage='approach'), [START, VIA, GOAL], tmp_path, 'approach', lambda t: None)
    points, evidence = blend()
    assert evidence['tries'][-1]['conclusion'] == 'USED' and calls == ['approach-blend-40']
    ok['value'] = False; calls.clear()
    assert blend() is None and calls == ['approach-blend-40', 'approach-blend-20', 'approach-blend-10']
    assert planner._last_blend['conclusion'] == 'JOINED_AT_REST_NO_BLEND_PASSED'
    planner.site = dict(via_blend=dict(mode='DISABLED')); calls.clear()
    assert blend() is None and calls == []


def test_policy_validation():
    # Off unless configured (user decision 2026-12-02 "关掉圆角过渡").
    assert B.policy({}) is None and B.policy(dict(via_blend=dict(mode='DISABLED'))) is None
    assert B.policy(dict(via_blend=dict(mode=B.MODE)))['fractions'] == list(B.FRACTIONS)
    for bad in (dict(mode='X'), dict(mode=B.MODE, fractions=[.7]), dict(mode=B.MODE, fractions=[])):
        with pytest.raises(ValueError):
            B.policy(dict(via_blend=bad))
