"""User decision 2026-12-01 "两项都改": approach vias keep the endpoint's tool attitude (no
"仰头"), loaded-return vias carry the carton tool-down (release attitude). Literal joints of
field records 3709759c (approach from the tool-down release) and c2d4e64c (loaded return)."""
import numpy as np
import pytest

from test_release_j1_same_as_start_20261201 import model
from unloading_sim.workbench.single_carton import planner as P
from unloading_sim.workbench.single_carton.config import issues

D = np.deg2rad
LOWER = D([-178, -130, -160, -178, -130, -360]); UPPER = D([178, 130, 160, 178, 130, 360])
RELEASE = D([92.4, 29.2, -111.3, -7.8, 90.0, -87.5])          # tool down
PRECONTACT = D([12.0, -23.7, -92.1, 114.6, 75.6, -89.6])       # tool horizontal toward the stack
DETACH_END = D([19.6, 6.3, -124.9, 117.5, 68.5, -89.5])        # carton held horizontally


def axis(m, q):
    return np.asarray(m.tcp(np.asarray(q, float)))[:3, 2]


def test_approach_via_keeps_the_target_attitude_no_upward_tilt():
    m = model()
    old = P.approach_vias(RELEASE, PRECONTACT, LOWER, UPPER)[0][1]
    new = P.approach_vias(RELEASE, PRECONTACT, LOWER, UPPER, keep_attitude_of=PRECONTACT)[0][1]
    assert axis(m, old)[2] > .4                                   # the field via: tool 26 deg above horizontal
    np.testing.assert_allclose(axis(m, new), axis(m, PRECONTACT), atol=1e-9)
    assert abs(axis(m, new)[2]) < .05                              # horizontal like the precontact
    for back, v in P.approach_vias(RELEASE, PRECONTACT, LOWER, UPPER, keep_attitude_of=PRECONTACT)[:8]:
        np.testing.assert_allclose(axis(m, v), axis(m, PRECONTACT), atol=1e-9)


def test_return_vias_carry_the_carton_tool_down():
    m = model()
    old = P.approach_vias(RELEASE, DETACH_END, LOWER, UPPER, DETACH_END)
    new = P.approach_vias(RELEASE, DETACH_END, LOWER, UPPER, keep_attitude_of=RELEASE, wrist_from=RELEASE)
    assert abs(axis(m, old[0][1])[2]) < .5                         # horizontal-ish, as at the detach end
    for back, v in new[:10]:
        np.testing.assert_allclose(axis(m, v)[2], axis(m, RELEASE)[2], atol=1e-9)   # tool down (release attitude) at every tilt
        assert axis(m, v)[2] < -.9999
        assert v[0] == pytest.approx(DETACH_END[0])               # J1 still at the detach end
    # the carried TCP is closer to the J1 axis tool-down than held out horizontally at the same tilt
    r = lambda q: float(np.hypot(*np.asarray(m.tcp(np.asarray(q)))[:2, 3]))
    assert r(new[0][1]) < r(old[0][1])


def test_switches_default_on_and_validated():
    assert P.approach_via_attitude({}) == 'KEEP_TARGET_ATTITUDE' and P.return_via_attitude({}) == 'RELEASE_ATTITUDE'
    assert P.approach_via_attitude(dict(approach_via_attitude=dict(mode='START_ARM'))) == 'START_ARM'
    assert P.return_via_wrist({}, DETACH_END, RELEASE) == (RELEASE, RELEASE)
    assert P.return_via_wrist(dict(loaded_return_via_attitude=dict(mode='KEEP_DETACH_ATTITUDE')), DETACH_END, RELEASE)[1] is None
    assert [e for e in issues(dict(approach_via_attitude=dict(mode='UP'))) if 'approach_via_attitude' in e]
    assert not [e for e in issues(dict(loaded_return_via_attitude=dict(mode='RELEASE_ATTITUDE'))) if 'loaded_return_via_attitude' in e]
