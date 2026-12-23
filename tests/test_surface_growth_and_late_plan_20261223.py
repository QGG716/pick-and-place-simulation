"""Field job 8cca53b0 (2026-12-23), fourth layer, left carton: the front of the carton below pulled the envelope bottom 61 mm
under the measured bottom, so the carton was refused before any search; and its in-batch plan, ready 0.5 s after the release,
had been dropped because the arm had already started back."""
from threading import Event
from types import SimpleNamespace as NS

import numpy as np
import pytest

from unloading_sim.workbench.continuous.job import ContinuousJob
from unloading_sim.workbench.single_carton import geometry as geo
from unloading_sim.workbench.single_carton import measured_envelope as me
from test_field_layered_20261221 import config
from test_front_over_lower_carton_20261223 import geometry


def missing(growth):
    g = geometry()
    if growth is not None:
        g['missing_boundary_policy']['carton_types']['own_surface_growth'] = growth
    return me.missing_boundary_policy(g)


def test_option_is_explicit_and_checked():
    assert 'own_surface_growth' not in missing(None)['carton_types']
    assert missing(me.GROWTH_MODE)['carton_types']['own_surface_growth'] == me.GROWTH_MODE
    with pytest.raises(ValueError):
        missing('YES')
    g = geometry(); g['missing_boundary_policy']['carton_types'].update(own_surface_growth=me.GROWTH_MODE, face_match='EVIDENCED_EDGES')
    with pytest.raises(ValueError):
        me.missing_boundary_policy(g)


def envelope(growth, front_down_to, top=(.233, .133), seen=.155):
    """Camera above and in front. Top face at z=0, its front edge at x=+; the front plane is seen from z=0 down to
    -front_down_to in one mask. ``seen``: the side thickness the geometry step accepted."""
    n, m, w = 80, 120, 80
    y = np.broadcast_to(np.linspace(-top[1]/2, top[1]/2, w), (n+m, w))
    x = np.full((n+m, w), top[0]/2); z = np.zeros((n+m, w))
    x[:n] = np.linspace(-top[0]/2, top[0]/2, n)[:, None]; z[n:] = np.linspace(-.002, -front_down_to, m)[:, None]
    world = np.stack([x, y, z], -1)
    W = np.eye(4); W[:3, :3] = np.diag([1., -1., -1.]); W[2, 3] = 1.
    points = (world-W[:3, 3])@W[:3, :3]
    mask = np.zeros((n+m+8, w+8), bool); mask[4:-4, 4:-4] = True
    full = np.full(mask.shape+(3,), np.nan); full[4:-4, 4:-4] = points
    pose = np.eye(4); pose[2, 3] = -seen/2
    size = [top[0], top[1], seen]
    box = dict(id='c', category='carton', detection_index=0, pose=pose.tolist(), size_m=size, corners_m=geo.corners(pose, size).tolist(), faces=[],
               uncertainty={}, observed_plane_models=[dict(center_m=[0., 0., 0.], normal=[0., 0., 1.], residual_m=.001),
                                                     dict(center_m=[top[0]/2, 0., -seen/2], normal=[1., 0., 0.], residual_m=.001)],
               quality=dict(residual_m=.001, plane_rms_m=.0005))
    out = me.conservative_envelope(box, full, mask, W, .25, missing_policy=missing(growth))
    row = next(i for i in out['uncertainty']['intervals'] if i['axis'] == 2 and i['side'] < 0)
    return -(row['outer_m']-seen/2), row


def test_growth_stops_at_the_type_when_the_surface_runs_on_over_the_seam():
    old, _ = envelope(None, .23)
    new, row = envelope(me.GROWTH_MODE, .23)
    assert old > .225                                    # the coplanar front of the carton below was swallowed
    assert .168 <= new < .180 and row['own_surface_beyond_type']['longest_edge_m'] == .168


def test_growth_within_the_type_is_unchanged():
    old, _ = envelope(None, .166)
    new, row = envelope(me.GROWTH_MODE, .166)
    assert new == old and 'own_surface_beyond_type' not in row


def test_unknown_face_keeps_the_full_growth():
    old, _ = envelope(None, .23, top=(.20, .19))
    new, row = envelope(me.GROWTH_MODE, .23, top=(.20, .19))
    assert new == old and 'own_surface_beyond_type' not in row


def decide(wait, now, alive=True, **cycle):
    cfg = config()
    if wait is not None:
        cfg['layered_pick']['wait_for_late_plan'] = wait
    obs = NS(generation=1)
    job = ContinuousJob.__new__(ContinuousJob)
    job.manager = NS(lift_height_changed=lambda _: None, backend=NS(observation_generation=1))
    job.config, job.settings, job.stop_requested, job.clock = cfg, cfg['continuous_job'], Event(), lambda: now
    pre = dict(direct=True, thread=NS(is_alive=lambda: alive), cancel=Event(), started=0., deadline_s=20., error='NO_PLAN')
    c = NS(**dict(dict(grip_failed=False, clock=job.clock, entered=10., record_only=None), **cycle))
    return job._next_start_decision(dict(set=True, pre=pre), dict(observation=obs), c, np.zeros(6)), pre


def test_waits_only_until_the_deadline_of_that_plan():
    assert decide(None, 19.)[0] == dict(action='RETURN', reason='NO_BOUNDED_READY_COST')
    assert decide(True, 19.)[0] == dict(action='WAIT', reason='NEXT_CARTON_STILL_PLANNING')
    assert decide(True, 20.)[0] == dict(action='RETURN', reason='NO_BOUNDED_READY_COST')


def test_a_failed_plan_or_an_unconfirmed_release_never_waits():
    assert decide(True, 19., alive=False)[0]['reason'] == 'NEXT_NOT_PLANNED'
    result, pre = decide(True, 19., record_only=True, release_confirmed=False, pressure_evidence=lambda: None)
    assert result['reason'] == 'PRESSURE_UNCONFIRMED_REOBSERVE' and pre['cancel'].is_set()
