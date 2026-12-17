"""User 2026-12-17 "第 1 项照改，选 a" on job 9803857e: top grip keeps the placement with the most sealing cups only (both J6
orientations), and the approach search keeps 1 mm more from the site STEP layout (the sent-path audit unchanged)."""
import numpy as np
import pytest

from test_base_shift_top_touch_20261212 import PLACE, rebound, touch_search
from test_stack_closer_top_grip_20261211 import tool, topology
from unloading_sim.workbench.single_carton.geometry import contact_candidates, contact_search_settings, top_placement_settings

ONE = dict(max_placements=1, max_placements_basis='user 2026-12-17')


def spot(c):
    return tuple(np.round(np.asarray(c['tcp_pose'])[:3, 3], 6))


def test_max_placements_validation():
    assert top_placement_settings(dict(PLACE, **ONE))['max_placements'] == 1
    for bad in (dict(PLACE, max_placements=0), dict(PLACE, max_placements=1), dict(PLACE, max_placements=1.,
                max_placements_basis='x'), dict(PLACE, max_placements_basis='x'), dict(PLACE, max_placements=2, max_placements_basis=' ')):
        with pytest.raises(ValueError, match='CONTACT_TOP_CONTACT_PLACEMENT_INVALID'):
            top_placement_settings(bad)


def test_one_placement_keeps_the_first_spot_with_every_direction_there():
    out = rebound()
    every = contact_candidates(out, tool(), topology(), touch_search())
    one = contact_candidates(out, tool(), topology(), touch_search(**ONE))
    first = spot(every[0])
    assert one == [c for c in every if spot(c) == first][:len(one)] and len(one) >= 1
    assert {spot(c) for c in one} == {first}
    assert len(every) > len(one)
    two = contact_candidates(out, tool(), topology(), touch_search(max_placements=2, max_placements_basis='x'))
    assert len({spot(c) for c in two}) == 2 and two[:len(one)] == one


def test_search_reserve_setting():
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    p = SinglePlanner.__new__(SinglePlanner)
    p.site = {}
    assert p.approach_search_reserve_setting() is None
    good = dict(mode='APPROACH_SEARCH_KEEPS_MORE_FROM_SITE_LAYOUT', reserve_m=.001, basis='user 2026-12-17')
    p.site = dict(approach_search_layout_reserve=good)
    assert p.approach_search_reserve_setting()['reserve_m'] == .001
    for bad in (dict(good, reserve_m=0), dict(good, reserve_m=.003), dict(good, mode='X'), dict(good, basis=''), dict(good, extra=1)):
        p.site = dict(approach_search_layout_reserve=bad)
        with pytest.raises(ValueError, match='APPROACH_SEARCH_LAYOUT_RESERVE_INVALID'):
            p.approach_search_reserve_setting()
