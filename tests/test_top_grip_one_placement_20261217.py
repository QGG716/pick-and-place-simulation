"""User 2026-12-17 "第 1 项照改，选 a" on job 9803857e: top grip keeps the placement with the most sealing cups only (both J6
orientations), and the approach search keeps 1 mm more from the site STEP layout (the sent-path audit unchanged)."""
from pathlib import Path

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


def test_generation_keeps_every_placement_the_planner_caps_after_the_screen():
    out = rebound()
    every = contact_candidates(out, tool(), topology(), touch_search())
    capped = contact_candidates(out, tool(), topology(), touch_search(**ONE))
    assert [c['tcp_pose'] for c in capped] == [c['tcp_pose'] for c in every]
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    p = SinglePlanner.__new__(SinglePlanner)
    p.site = dict(contact_search=dict(top_contact=dict(placement=dict(PLACE, **ONE))))
    written = {}
    p.write_evidence = lambda path, value, name, **k: written.update(value)
    def row(i, conclusion):
        return (i, every[i], None, dict(screen=dict(conclusion=conclusion)))
    first, second = spot(every[0]), next(spot(c) for c in every if spot(c) != spot(every[0]))
    same = [i for i, c in enumerate(every) if spot(c) == second]
    # The first spot is not clear (e.g. the upper-arm gate removed its IK): the first clear spot is kept, all its directions.
    rows = [row(i, 'NOT_CONCLUSIVE' if spot(every[i]) == first else 'CLEAR') for i in range(len(every))]
    kept = p.top_placement_cap(dict(id='b'), rows[::-1], Path('/nonexistent'))
    assert sorted(r[0] for r in kept) == same and written['chosen_from'] == 'CLEAR'
    # Nothing clear: the first spot of all screened.
    rows = [row(i, 'NOT_CONCLUSIVE') for i in range(len(every))]
    assert {spot(r[1]) for r in p.top_placement_cap(dict(id='b'), rows, Path('/nonexistent'))} == {first}
    # Absent: unchanged.
    p.site = dict(contact_search=dict(top_contact=dict(placement=PLACE)))
    assert p.top_placement_cap(dict(id='b'), rows, Path('/nonexistent')) == rows


def test_other_face_world_carries_the_alternate_envelope():
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    p = SinglePlanner.__new__(SinglePlanner)
    p.site = {}; p.enabled = lambda name: False
    shared = [dict(id='c1', pose=[[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], size=[.232, .158, .168], category='carton'),
              dict(id='w', pose=[[1, 0, 0, 1], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], size=[.1, .1, .1], category='site_layout_cad')]
    alt = dict(id='c1', pose=[[0, 0, 1, 0], [0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1]], size_m=[.168, .158, .219], faces=[])
    p.detach_supports = lambda world, box: []
    world = p.target_world(shared, alt, [alt], None, Path('/nonexistent'))
    assert world is not shared and world[0]['pose'] == alt['pose'] and world[0]['size'] == alt['size_m'] and world[1] is shared[1]
    assert shared[0]['size'] == [.232, .158, .168]
    same = dict(alt, pose=shared[0]['pose'], size_m=shared[0]['size'])
    assert p.target_world(shared, same, [same], None, Path('/nonexistent')) is shared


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
