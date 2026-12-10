"""detach_side_step (user decision 2026-12-10 "靠箱壁的左箱或右箱，若走直线会碰到箱壁，可以考虑先沿着y轴横向移动再沿+x脱垛。
以左箱为例，可以先向+Y运动再沿+X脱垛", then "按这个做"): side step away from the wall, then the outward pull, rounded corner."""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton import loaded_merge as lm
from unloading_sim.workbench.single_carton import side_detach as S
from unloading_sim.workbench.single_carton.config import issues

SETTING = dict(mode=S.MODE, step_m=.03, min_step_m=.01, margin_m=.005, walls_base_y_m=[-.497, .21], walls_basis='STEP', basis='SYNTHETIC')
FACE = dict(face=dict(normal=[1., 0., 0.]))        # face toward the robot (+X)


def _carton(i, y, size=(.1, .15, .12), x=-.7, z=.36):
    T = np.eye(4); T[:3, 3] = [x, y, z]
    return dict(id=f'c{i}', pose=T.tolist(), size_m=list(size), size=list(size), category='carton')


def test_settings():
    assert S.policy({}) is None and S.policy(dict(detach_side_step=dict(mode='DISABLED'))) is None
    p = S.policy(dict(detach_side_step=SETTING))
    assert p['step_m'] == .03 and p['walls_base_y_m'] == [-.497, .21]
    for bad in (dict(SETTING, basis=''), dict(SETTING, walls_base_y_m=[.2, -.5]), dict(SETTING, walls_basis=''),
                dict(SETTING, step_m=.2), dict(SETTING, min_step_m=.05), dict(SETTING, extra=1), dict(SETTING, step_m=True)):
        assert S.issues(bad), bad
        with pytest.raises(ValueError, match='DETACH_SIDE_STEP_INVALID'):
            S.policy(dict(detach_side_step=bad))


def test_left_carton_steps_towards_plus_y_by_the_step_or_the_free_gap():
    left, right = _carton(1, -.23), _carton(0, .052)          # 102f3c75: left y -0.305..-0.155, right -0.023..0.127
    out = S.side_step([left, right], left, FACE, S.policy(dict(detach_side_step=SETTING)))
    assert out['applies'] and out['wall'] == 'LEFT' and out['direction'][1] > .99 and out['step_m'] == pytest.approx(.03)
    assert out['free_gap_m'] == pytest.approx(.132) and out['nearest_object'] == 'c0'
    # the right carton steps towards -Y (away from the right wall)
    out = S.side_step([left, right], right, FACE, S.policy(dict(detach_side_step=SETTING)))
    assert out['applies'] and out['wall'] == 'RIGHT' and out['direction'][1] < -.99
    # touching neighbours (gap 2 mm): no side step
    near = _carton(2, -.23 + .152)
    out = S.side_step([left, near], left, FACE, S.policy(dict(detach_side_step=SETTING)))
    assert not out['applies'] and out['reason'] == 'FREE_GAP_TOO_SMALL'
    # a gap of 2 cm: step limited to gap - margin
    mid = _carton(3, -.23 + .17)
    out = S.side_step([left, mid], left, FACE, S.policy(dict(detach_side_step=SETTING)))
    assert out['applies'] and out['step_m'] == pytest.approx(.015)
    # not the wall-side carton: its nearer wall is the right one (y -0.08: 0.29 m to the right wall, 0.42 m to the
    # left one) and another carton stands between it and that wall
    inner, outer = _carton(4, -.08), _carton(7, .1)
    out = S.side_step([left, inner, outer], inner, FACE, S.policy(dict(detach_side_step=SETTING)))
    assert not out['applies'] and out['wall'] == 'RIGHT' and out['reason'] == 'NOT_THE_WALL_SIDE_CARTON'
    assert out['cartons_towards_the_wall'] == ['c7']
    # a carton behind or below (no depth / height overlap) does not count
    behind = _carton(5, -.08, x=-.9); below = _carton(6, -.08, z=.2)
    assert S.side_step([left, behind, below], left, FACE, S.policy(dict(detach_side_step=SETTING)))['step_m'] == pytest.approx(.03)
    # any obstacle beside it counts, e.g. an adjacent-contact piece of observed returns 5 mm off its side (102f3c75):
    # no side step; a support slab under the carton (height overlap < 2 cm) does not count
    v = np.array([[sx, sy, sz] for sx in (-.74, -.66) for sy in (-.150, -.148) for sz in (.32, .40)])
    piece = dict(id='piece_adj0', pose=np.eye(4).tolist(), convex_mesh=dict(vertices=v.tolist(), faces=[]), category='adjacent_contact')
    out = S.side_step([left, right, piece], left, FACE, S.policy(dict(detach_side_step=SETTING)))
    assert not out['applies'] and out['reason'] == 'FREE_GAP_TOO_SMALL' and out['nearest_object'] == 'piece_adj0'
    # the carton's own adjacent contact plane on the stepping side (normal into the carton, i.e. towards -Y here),
    # whatever the piece's size: no side step (102f3c75, an 11 mm high piece)
    v2 = np.array([[sx, sy, sz] for sx in (-.74, -.72) for sy in (-.156, -.150) for sz in (.30, .311)])
    own = dict(id='own_adj0', pose=np.eye(4).tolist(), convex_mesh=dict(vertices=v2.tolist(), faces=[]), category='adjacent_contact',
               supports_target_id='c1', support_plane=dict(normal_world=[0., -1., 0.], offset_m=.155))
    out = S.side_step([left, right, own], left, FACE, S.policy(dict(detach_side_step=SETTING)))
    assert not out['applies'] and out['reason'] == 'OWN_ADJACENT_CONTACT_PLANE_ON_THE_STEPPING_SIDE' and out['adjacent_contact'] == ['own_adj0']
    other_side = dict(own, id='own_adj1', support_plane=dict(normal_world=[0., 1., 0.], offset_m=-.305))
    assert S.side_step([left, right, other_side], left, FACE, S.policy(dict(detach_side_step=SETTING)))['applies']
    slab = dict(id='support', pose=_carton(9, -.1, z=.28)['pose'], size=[.12, .4, .05], category='confirmed_stack_support')
    assert S.side_step([left, right, slab], left, FACE, S.policy(dict(detach_side_step=SETTING)))['step_m'] == pytest.approx(.03)


class _Line:
    """A planar 'robot' whose TCP is q[:3] (positions), for the corner geometry."""
    @staticmethod
    def tcp(q):
        T = np.eye(4); T[:3, 3] = np.asarray(q, float)[:3]; return T


def _lin(a, b, n=20):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return [list(a + (b - a) * k / n) for k in range(n + 1)]


def test_corner_path_is_smooth_and_joins_both_lines():
    q0 = [0., 0., 0., 0., 0., 0.]; qa = [0., .03, 0., 0., 0., 0.]; qb = [.19, .03, 0., 0., 0., 0.]
    path = lm.corner_path(_lin(q0, qa), _lin(qa, qb, 60), _Line.tcp)
    s = np.asarray(path['samples'])
    assert path['curved'] and np.allclose(s[0], q0) and np.allclose(s[-1], qb)
    assert path['corner_back_m'] == pytest.approx(.01) and path['corner_angle_deg'] == pytest.approx(90.)
    assert 0 < path['corner_cut_m'] < .01                      # the corner is cut by a few mm, the junction itself is not reached
    step = np.linalg.norm(np.diff(s, axis=0), axis=1)
    assert step.max() <= lm.SAMPLE_STEP_RAD + 1e-12 and step.min() > 0
    d = np.diff(s, axis=0); d /= np.linalg.norm(d, axis=1)[:, None]
    bend = np.degrees(np.arccos(np.clip((d[1:] * d[:-1]).sum(1), -1, 1)))
    # the 90 deg turn is spread over the corner samples (no kink at the junction): several steps, none above 20 deg
    assert bend.sum() == pytest.approx(90., abs=1.) and (bend > .5).sum() >= 6 and bend.max() < 20
    with pytest.raises(lm.MergeUnavailable, match='CORNER_LINES_DO_NOT_MEET'):
        lm.corner_path(_lin(q0, qa), _lin([0., .031, 0, 0, 0, 0], qb), _Line.tcp)
    # timed without a stop at the corner
    vmax = np.ones(6) * .1; amax = np.ones(6) * .2
    cart = dict(velocity_m_s=.05, acceleration_m_s2=.1, rotation_rad_s=.5)
    points, info = lm.retime(path, _Line.tcp, vmax, amax, cart, .95)
    speeds = [np.linalg.norm(p['v']) for p in points]
    assert speeds[0] == 0 and speeds[-1] == 0 and min(speeds[1:-1]) > 0
    assert info['cartesian_limits_along'] == 'PATH_TANGENT_CURVED_DETACH' and info['straight_knot_max_line_deviation_m'] is None
    assert max(np.linalg.norm(p['v'][:3]) for p in points) <= .05 + 1e-6      # TCP speed along the path within the LIN limit


def test_straight_detach_timing_unchanged():
    """A straight detach (no ``curved``) is timed exactly as before."""
    q0 = [0., 0., 0., 0., 0., 0.]; qe = [.2, 0., .01, 0., 0., 0.]
    path = lm.straight_path(_lin(q0, qe, 40), _Line.tcp)
    assert 'curved' not in path
    cart = dict(velocity_m_s=.05, acceleration_m_s2=.1, rotation_rad_s=.5)
    a, ia = lm.retime(path, _Line.tcp, np.ones(6) * .1, np.ones(6) * .2, cart, .95)
    b, ib = lm.retime(dict(path, curved=True), _Line.tcp, np.ones(6) * .1, np.ones(6) * .2, cart, .95)
    # along a straight line the tangent is the axis: the same profile up to rounding
    assert abs(ia['duration_s'] - ib['duration_s']) < 1e-6
    assert 'cartesian_limits_along' not in ia


def test_config_validation():
    from test_single_carton_candidate_strategy import example
    c = example()
    ok = dict(c, detach_side_step=SETTING, cycle_structure=dict(c.get('cycle_structure') or {}, mode='OBSERVATION_RELEASE_SEPARATE',
                                                                    loaded_motion='DETACH_TRANSFER_ONE_SEGMENT'))
    assert not any('detach_side_step' in e for e in issues(ok))
    assert any('detach_side_step' in e for e in issues(dict(c, detach_side_step=SETTING)))           # needs the merged cycle
    assert any('detach_side_step' in e for e in issues(dict(ok, detach_side_step=dict(SETTING, step_m=.5))))
