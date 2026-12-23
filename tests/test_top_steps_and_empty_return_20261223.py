"""User 2026-12-23 "改并离线验证": a mask over top faces of different heights is split by height; an empty return refused on its
straight line goes through a via, and a release refused once is not checked again for every pull."""
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import planner as P
from unloading_sim.workbench.single_carton import stacked_mask_split as S

GEOMETRY = dict(max_carton_extent_m=.25, stacked_mask_split=dict(mode=S.MODE, basis='test', top_steps=S.TOP_STEPS))


def scene(high=(0, 80), low=(80, 200), step=.12, tilt=0.):
    """A camera looking straight down: 1.5 mm pixels, columns ``high`` at z=0 and ``low`` ``step`` lower, floor elsewhere."""
    h, w = 120, 220
    y, x = np.indices((h, w))
    world = np.stack([x*.0015, y*.0015, np.full((h, w), -.6)], -1).astype(float)
    mask = np.zeros((h, w), bool)
    for (a, b), z in ((high, 0.), (low, -step)):
        part = (x >= a) & (x < b) & (y >= 10) & (y < 110)
        world[part, 2] = z + tilt*(x[part] - a)*.0015; mask |= part
    return mask, world


def split(mask, world):
    return S.split_top_steps(mask, world, np.ones(mask.shape, bool), S.policy(GEOMETRY))


def test_two_heights_become_two_parts_upper_first():
    mask, world = scene()
    parts, ev = split(mask, world)
    assert ev['status'] == 'SPLIT' and len(parts) == 2
    assert np.allclose(ev['top_heights_m'], [0., -.12], atol=.002)
    assert not (parts[0] & parts[1]).any() and ((parts[0] | parts[1]) == mask).all()
    assert (world[parts[0]][:, 2] > -.01).all() and (world[parts[1]][:, 2] < -.1).all()


@pytest.mark.parametrize('kw', [dict(step=0.), dict(step=.03), dict(step=0., tilt=np.tan(np.deg2rad(4))), dict(low=(80, 95))])
def test_one_height_a_small_step_a_tilt_and_a_strip_stay_one(kw):
    mask, world = scene(**kw)
    parts, ev = split(mask, world)
    assert parts is None and ev['status'] == 'ONE_TOP_HEIGHT'


def test_the_option_is_off_unless_configured_and_must_be_known():
    plain = dict(GEOMETRY, stacked_mask_split=dict(mode=S.MODE, basis='test'))
    assert 'top_steps' not in S.policy(plain)
    with pytest.raises(ValueError):
        S.policy(dict(GEOMETRY, stacked_mask_split=dict(mode=S.MODE, basis='test', top_steps='OTHER')))


def test_vias_mix_the_two_ends_only():
    start, goal = np.deg2rad([33, -13, -124, 47, 90, 126]), np.deg2rad([90, 60, -110, 30, 90, -87])
    vias = dict(P.empty_return_vias(start, goal))
    assert list(vias) == ['arm-up-first', 'wrist-last', 'wrist-first']
    for via in vias.values():
        assert all(np.isclose(v, a) or np.isclose(v, b) for v, a, b in zip(via, start, goal))
    assert np.allclose(np.asarray(vias['arm-up-first'])[[1, 2]], goal[[1, 2]]) and np.isclose(vias['arm-up-first'][5], start[5])
    assert P.empty_return_vias(goal, goal) == []


@pytest.mark.parametrize('clear_at, name', [(1, 'arm-up-first'), (2, 'wrist-last'), (99, None)])
def test_the_first_via_with_both_legs_clear_is_kept(tmp_path, clear_at, name):
    start, goal = np.deg2rad([33, -13, -124, 47, 90, 126]), np.deg2rad([90, 60, -110, 30, 90, -87]); tried = []

    def line(context, a, b, folder, record, cancelled, client):
        option = len({r.rsplit('-', 1)[0] for r in tried + [record]}); tried.append(record)
        return dict(clear=option >= clear_at, failure=None if option >= clear_at else dict(surface_distance_m=.0014))
    fake = SimpleNamespace(joint_line_check=line, write_evidence=lambda *a, **k: None)
    fake.via_legs = lambda *a: P.SinglePlanner.via_legs(fake, *a)
    via = P.SinglePlanner.empty_return_via(fake, {}, start, goal, tmp_path, 't')
    assert via == (dict(P.empty_return_vias(start, goal))[name] if name else None)
