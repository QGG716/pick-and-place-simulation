"""User decision 2026-12-11 "把机械臂运行速度提到正常速度的0.5", with the tracking monitor choice "0.5 + 允许滞后":

- motion_limits CONTROLLER_RATED_FRACTION: planning and send joint limits = 0.5 x the controller's rated values;
- tracking_lag_allowance ALONG_PATH_WITHIN_LAG: the arm may trail its commands by up to 0.15 s along its own
  path; a deviation from the path still stops at 3 degrees sustained 0.10 s.

Fakes only; no device. Physical acceptance NOT_RUN.
"""
from __future__ import annotations

import numpy as np
import pytest

from unloading_sim.workbench.controlled.engine import Supervisor, tracking_lag_settings
from unloading_sim.workbench.controlled.trajectory import Limits, prepare
from unloading_sim.workbench.single_carton import motion_limits as ML
from test_controlled_execution import Clock, FakeSDK

RATED = dict(mode='CONTROLLER_RATED_FRACTION', fraction=0.5, rated_velocity_deg_s=[180, 180, 225, 225, 225, 225],
             rated_acceleration_deg_s2=[600] * 6, rated_basis='rm_get_joint_max_speed / rm_get_joint_max_acc, field 2026-12-11',
             basis='user decision 2026-12-11 "把机械臂运行速度提到正常速度的0.5"')
LAG = dict(mode='ALONG_PATH_WITHIN_LAG', max_lag_s=0.15, basis='user decision 2026-12-11 "0.5 + 允许滞后"')


# -- motion_limits -------------------------------------------------------------------------------

def test_half_the_rated_values_in_radians():
    v, a = ML.joint_limits_rad(ML.settings(RATED))
    assert np.allclose(np.rad2deg(v), [90, 90, 112.5, 112.5, 112.5, 112.5]) and np.allclose(np.rad2deg(a), [300] * 6)


@pytest.mark.parametrize('bad', [dict(RATED, fraction=0.6), dict(RATED, fraction=0), dict(RATED, rated_velocity_deg_s=[180] * 5),
                                 dict(RATED, rated_acceleration_deg_s2=[600] * 5 + [-1]), dict(RATED, basis=''),
                                 dict(RATED, rated_basis=' '), dict(RATED, mode='PERCENT'), dict(RATED, extra=1)])
def test_motion_limits_are_validated(bad):
    with pytest.raises(ValueError, match='MOTION_LIMITS_INVALID'):
        ML.settings(bad)


def test_absent_leaves_the_commissioning_envelope():
    assert ML.settings(None) is None


def test_apply_replaces_planning_and_send_limits_and_keeps_the_bounds():
    old = Limits((-3.,) * 6, (3.,) * 6, (.10,) * 6, (.20,) * 6)
    names = [f'joint_{i}' for i in range(1, 7)]
    params = {f'robot_description_planning.joint_limits.{n}.max_{q}': x for n in names for q, x in (('velocity', .1), ('acceleration', .2))}
    new = ML.apply(old, params, names, ML.settings(RATED))
    assert new.lower == old.lower and new.upper == old.upper
    assert np.isclose(params['robot_description_planning.joint_limits.joint_1.max_velocity'], np.deg2rad(90))
    assert np.isclose(params['robot_description_planning.joint_limits.joint_6.max_acceleration'], np.deg2rad(300))
    assert np.allclose(new.velocity, [params[f'robot_description_planning.joint_limits.{n}.max_velocity'] for n in names])


def test_apply_refuses_more_than_the_official_urdf_velocity():
    old = Limits((-3.,) * 6, (3.,) * 6, (.10,) * 6, (.20,) * 6)
    names = [f'joint_{i}' for i in range(1, 7)]
    official = {n: dict(velocity=1.5) for n in names}                   # below 112.5 deg/s = 1.96 rad/s
    with pytest.raises(ValueError, match='EXCEED_OFFICIAL_URDF_VELOCITY'):
        ML.apply(old, {}, names, ML.settings(RATED), official=official)
    assert ML.apply(old, {}, names, ML.settings(RATED), official={n: dict(velocity=3.14) for n in names}).velocity[0] > 1.5


def test_the_dated_variant_carries_both_switches():
    import json
    from pathlib import Path
    path = Path(__file__).resolve().parents[1] / 'outputs/workbench/single_carton.field_obsR_20261211_speed_half.json'
    if not path.is_file():
        pytest.skip('variant not generated in this checkout')
    c = json.loads(path.read_text())
    assert ML.settings(c['motion_limits'])['fraction'] == 0.5 and tracking_lag_settings(c['tracking_lag_allowance'])['max_lag_s'] == 0.15


# -- tracking lag allowance ------------------------------------------------------------------------

@pytest.mark.parametrize('bad', [dict(LAG, max_lag_s=0.3), dict(LAG, max_lag_s=0), dict(LAG, basis=''), dict(LAG, mode='X')])
def test_tracking_lag_is_validated(bad):
    with pytest.raises(ValueError, match='TRACKING_LAG_ALLOWANCE_INVALID'):
        tracking_lag_settings(bad)


def _ramp():
    """Joint 1 from 0 to 1 rad in 2 s (quintic: peak 0.94 rad/s = 54 deg/s), the other joints at rest."""
    T = 2.
    out = []
    for t in np.linspace(0, T, 41):
        s = t / T
        q = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
        v = 30 * s ** 2 * (1 - s) ** 2 / T
        a = 60 * s * (1 - s) * (1 - 2 * s) / T ** 2
        out.append(dict(t=float(t), q=[float(q)] + [0.] * 5, v=[float(v)] + [0.] * 5, a=[float(a)] + [0.] * 5))
    return out


class LagHarness:
    def __init__(self, lag=None):
        self.clock = Clock(); self.io = FakeSDK(self.clock); self.logs = []; self.seq = 0
        self.engine = Supervisor(self.io, self.clock, self.logs.append, tracking_lag=lag)
        self.prepared = prepare(_ramp(), Limits((-3.,) * 6, (3.,) * 6, (2.,) * 6, (10.,) * 6), time_scale=1)
        self.q = np.array([p['q'] for p in self.prepared['points']])

    def sample(self, q):
        self.seq += 1
        return dict(source='LIVE', sequence=self.seq, received_s=self.clock(), q=list(q), velocity=[0.] * 6, alarm=False, enabled=True)

    def commanded(self, behind_s):
        k = int(max(0, self.clock() - self.engine.start_time - behind_s) / self.prepared['period_s'])
        return self.q[min(k, len(self.q) - 1)]

    def run(self, behind_s, offset=None, seconds=1.6):
        self.engine.submit(self.prepared, self.sample(self.q[0]))
        for _ in range(int(seconds / .005)):
            self.clock.now += .005
            q = self.commanded(behind_s).copy()
            if offset is not None:
                q = q + offset
            self.engine.tick(self.sample(q))
            if self.engine.state != 'EXECUTING':
                break
        return self.engine


def test_trailing_100_ms_stops_without_the_allowance():
    e = LagHarness().run(0.10)
    assert e.state == 'STOPPING' and e.reason == 'TRACKING_ERROR'


def test_trailing_100_ms_along_the_path_runs_on_with_the_allowance():
    h = LagHarness(LAG)
    e = h.run(0.10)
    assert e.state == 'EXECUTING' and e.reason == ''
    tracking = [r for r in h.logs if r['kind'] == 'tracking']
    plain = max(max(abs(x) for x in r['plain_error_rad']) for r in tracking)
    allowed = max(max(abs(x) for x in r['error_rad']) for r in tracking)
    assert np.rad2deg(plain) > 3 and np.rad2deg(allowed) < 0.5          # 5 deg behind, on its own path
    accepted = next(r for r in h.logs if r['kind'] == 'accepted')
    assert accepted['tracking_lag_allowance'] == tracking_lag_settings(LAG)


def test_trailing_more_than_the_allowance_still_stops():
    e = LagHarness(LAG).run(0.30)
    assert e.state == 'STOPPING' and e.reason == 'TRACKING_ERROR'


def test_leaving_the_path_still_stops_at_3_degrees():
    off = np.zeros(6); off[1] = np.deg2rad(3.5)                          # joint 2 off the path, joint 1 on time
    e = LagHarness(LAG).run(0.0, offset=off)
    assert e.state == 'STOPPING' and e.reason == 'TRACKING_ERROR'
