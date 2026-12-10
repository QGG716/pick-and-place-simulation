"""payload_neighbour_contact (user decision 2026-12-10 "脱垛段允许被抓箱与其临箱接触，这可以解决重叠、相交的问题。
现实中的箱子，是不可能出现重叠、相交的"): in the detach stage the carried carton may touch its neighbouring cartons."""
import numpy as np
import pytest

from test_single_carton_planner import case  # noqa: F401
from test_single_carton_candidate_strategy import example
from unloading_sim.workbench.single_carton.config import issues
from unloading_sim.workbench.single_carton.geometry import corners
from unloading_sim.workbench.single_carton.payload_neighbour import (MODE, RECORD_KEY, neighbours, policy,
                                                                     without_permission)
from unloading_sim.workbench.single_carton.rest_overlap import RULE as REST_OVERLAP_RULE

NEIGHBOUR = dict(mode=MODE, reach_m=.02, basis='SYNTHETIC')
SUPPORT = dict(mode='PAYLOAD_SUPPORT_CONTACT_RECORD_ONLY', basis='SYNTHETIC_SUPPORT')


def _at(box, offset, size=(.15, .1, .1)):
    """A box beside the target: its centre moved along the target's own axes by ``offset`` (target frame)."""
    T = np.asarray(box['pose'], float).copy()
    T[:3, 3] = T[:3, 3] + T[:3, :3] @ np.asarray(offset, float)
    return T.tolist(), list(size)


def _world(box):
    """Target 0.15 x 0.1 x 0.1 m. Along its x axis: a carton 5 mm away, a carton overlapping it by 12 mm, a carton
    10 cm away; a neighbour shadow 1 cm away; an observed return and a layout part touching it; an adjacent-contact
    piece bound to the target (its own support) and a rest-overlap piece."""
    plane = dict(normal_world=[0., 0., 1.], offset_m=float(np.min(np.asarray(box['corners_m'])[:, 2])))
    def obj(i, offset, category, **extra):
        pose, size = _at(box, offset)
        return dict(id=i, pose=pose, size=size, category=category, **extra)
    world = [dict(id=box['id'], pose=box['pose'], size=box['size_m'], category='carton'),
             obj('beside', (.155, 0, 0), 'carton'),
             obj('overlap', (-.138, 0, 0), 'carton'),
             obj('far', (0, .2, 0), 'carton'),
             obj('shadow', (0, -.11, 0), 'neighbor_shadow'),
             obj('obs', (0, 0, .1), 'observed'),
             obj('layout', (0, 0, -.1), 'site_layout_cad'),
             obj('own_adj', (.155, 0, 0), 'adjacent_contact', supports_target_id=box['id'], support_plane=plane),
             obj('rest_piece', (0, 0, -.1), 'adjacent_contact', rule=REST_OVERLAP_RULE)]
    supports = [dict(id='own_adj', plane=plane, kind='ADJACENT_CONTACT'), dict(id='rest_piece', plane=plane)]
    return world, supports


def _candidate(p, box):
    connected = p.site['topology']['connected_cup_ids']
    return dict(target_lip_contact_ids=connected[:2], active_ids=connected[:1], face=box['faces'][0])


def test_payload_neighbour_contact_is_validated():
    c = example()
    assert not any('payload_neighbour_contact' in e for e in issues(dict(c, payload_neighbour_contact=NEIGHBOUR)))
    assert not any('payload_neighbour_contact' in e for e in issues(dict(c, payload_neighbour_contact=dict(mode='DISABLED'))))
    for bad in (dict(NEIGHBOUR, basis=''), dict(NEIGHBOUR, mode='X'), dict(NEIGHBOUR, extra=1),
                dict(NEIGHBOUR, reach_m=.06), dict(NEIGHBOUR, reach_m=True), dict(NEIGHBOUR, reach_m=-.01)):
        assert any('payload_neighbour_contact' in e for e in issues(dict(c, payload_neighbour_contact=bad))), bad
    assert any('payload_neighbour_contact' in e for e in issues(dict(c, planning_module='NATIVE', payload_neighbour_contact=NEIGHBOUR)))
    assert policy({}) is None and policy(dict(payload_neighbour_contact=dict(mode='DISABLED'))) is None
    assert policy(dict(payload_neighbour_contact=dict(mode=MODE, basis='B'))) == dict(mode=MODE, reach_m=.02, basis='B')
    with pytest.raises(ValueError, match='PAYLOAD_NEIGHBOUR_CONTACT_INVALID'):
        policy(dict(payload_neighbour_contact=dict(mode=MODE)))


def test_neighbours_are_other_cartons_within_reach_never_observed_returns_or_layout(case):
    p, obs, box, folder, calls, opts = case
    world, supports = _world(box)
    found = {i: (c, g) for i, c, g in neighbours(world, box, NEIGHBOUR, {s['id'] for s in supports})}
    assert set(found) == {'beside', 'overlap', 'shadow'}
    assert abs(found['beside'][1] - .005) < 1e-9 and found['overlap'][1] == 0. and abs(found['shadow'][1] - .01) < 1e-9
    # reach 0: only touching / overlapping ones
    # reach 0 and no exclusion: only the overlapping carton and the touching rest piece
    assert {i for i, _, _ in neighbours(world, box, dict(NEIGHBOUR, reach_m=0.), set())} == {'overlap', 'rest_piece'}


def test_detach_requests_allow_the_neighbours_for_the_carried_carton_only(case):
    p, obs, box, folder, calls, opts = case
    world, supports = _world(box)
    candidate = _candidate(p, box); attach = np.eye(4)
    before = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    assert RECORD_KEY not in before and RECORD_KEY not in before['single_carton_contact']
    p.site = dict(p.site, payload_neighbour_contact=NEIGHBOUR)
    ctx = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    record = ctx[RECORD_KEY]
    assert record['object_ids'] == ['beside', 'overlap', 'shadow'] and record['basis'] == 'SYNTHETIC' and record['reach_m'] == .02
    assert ctx['single_carton_contact'][RECORD_KEY] == dict(basis='SYNTHETIC', object_ids=['beside', 'overlap', 'shadow'])
    # the worker's order: lips, supports, then the neighbours (no payload support record here)
    tail = [[box['id'], i] for i in record['object_ids']]
    k = ctx['allowed_pairs'].index(tail[0])
    assert ctx['allowed_pairs'][k-2:k] == [[box['id'], 'own_adj'], [box['id'], 'rest_piece']]
    assert ctx['allowed_pairs'][k:k+3] == tail
    assert ctx['allowed_pairs'][:k] + ctx['allowed_pairs'][k+3:] == before['allowed_pairs']
    # supports keep their rules; observed returns, layout, far cartons are not allowed
    assert [s['id'] for s in ctx['single_carton_contact']['supports']] == ['own_adj', 'rest_piece']
    pairs = {tuple(x) for x in ctx['allowed_pairs']}
    for other in ('obs', 'layout', 'far'):
        assert (box['id'], other) not in pairs
    # the record re-check restores exactly the unchanged request
    restored = without_permission(ctx)
    assert restored['allowed_pairs'] == before['allowed_pairs']
    assert restored['single_carton_contact'] == before['single_carton_contact'] and RECORD_KEY not in restored
    # every other stage is unchanged: transfer (loaded), the returns, approach and contact (unloaded)
    for stage, attached in (('transfer', attach), ('return', attach), ('approach', None), ('contact', None)):
        a = p.context([0.]*6, world, box, candidate, stage, attached, supports if attached is not None else ())
        assert RECORD_KEY not in a and RECORD_KEY not in a['single_carton_contact']
        assert not any(x[0] == box['id'] and x[1] in ('beside', 'overlap', 'shadow') for x in a['allowed_pairs'])
    assert p.record_runner('payload_neighbour_contact') == p.record_payload_neighbour_contacts
    ready = dict(capabilities=dict(bounded_single_carton_planning=True, payload_support_record_only_v1=True))
    with pytest.raises(ValueError, match='NATIVE_WORKER_UPDATE_REQUIRED_FOR_PAYLOAD_NEIGHBOUR_RECORD_ONLY'):
        p.worker_ready(ready)


def test_with_payload_support_on_the_neighbours_follow_the_support_bodies(case):
    p, obs, box, folder, calls, opts = case
    world, supports = _world(box)
    candidate = _candidate(p, box); attach = np.eye(4)
    p.site = dict(p.site, payload_support_contact=SUPPORT, payload_neighbour_contact=NEIGHBOUR)
    ctx = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    support_ids = ctx['payload_support_record_only']['object_ids']
    assert 'rest_piece' in support_ids and not set(support_ids) & set(ctx[RECORD_KEY]['object_ids'])
    assert ctx[RECORD_KEY]['object_ids'] == ['beside', 'overlap', 'shadow']
    s0 = ctx['payload_support_record_only']['pairs_start']; kept = ctx['payload_support_record_only']['kept']
    end = s0 + kept + len(support_ids)
    assert ctx['allowed_pairs'][end:end+3] == [[box['id'], i] for i in ctx[RECORD_KEY]['object_ids']]
    # each record strips only its own permission
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    only_support = without_permission(ctx)
    assert 'payload_support_record_only' in only_support and RECORD_KEY not in only_support
    only_neighbour = SinglePlanner.without_payload_support_permission(ctx)
    assert RECORD_KEY in only_neighbour and 'payload_support_record_only' not in only_neighbour
    assert [x for x in only_neighbour['allowed_pairs'] if x[1] in ('beside', 'overlap', 'shadow')] == [[box['id'], i] for i in ('beside', 'overlap', 'shadow')]


def test_an_overlap_with_a_neighbouring_carton_at_rest_is_recorded_not_refused(case):
    p, obs, box, folder, calls, opts = case
    world, supports = _world(box)
    p.detach_supports = lambda w, b: supports
    hits = lambda r: [h['id'] for h in r['intersections']]
    assert 'overlap' in hits(p.payload_rest_check(world, box))
    p.site = dict(p.site, payload_neighbour_contact=NEIGHBOUR)
    p._payload_neighbour_cache = None
    rest = p.payload_rest_check(world, box)
    assert 'overlap' not in hits(rest)
    assert [h['id'] for h in rest['payload_neighbour_contact']['overlaps']] == ['overlap']
    assert abs(rest['payload_neighbour_contact']['overlaps'][0]['overlap_depth_m'] - .012) < 1e-9
    assert rest['payload_neighbour_contact']['status'] == 'RECORD_ONLY_NOT_A_DECISION'
    # an overlap with an observed return or a layout part is still refused
    pose, size = _at(box, (0, 0, .09))
    world2 = world + [dict(id='obs_in', pose=pose, size=size, category='observed')]
    assert 'obs_in' in hits(p.payload_rest_check(world2, box))


def test_record_rows_keep_a_start_in_contact_on_state_zero_only():
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    hit = dict(pair=['t', 'n'], reason='INTERSECTION_OR_CONTACT', surface_distance_m=-1.)
    parts = [(0, 10, dict(path_failure=dict(hit, edge=0, fraction=0.), failure=hit, native_valid=False, legacy_intersection_valid=False)),
             (10, 20, dict(path_failure=None, failure=hit, native_valid=False, legacy_intersection_valid=False)),
             (20, 30, dict(path_failure=dict(hit, edge=3, fraction=.5), failure=hit, native_valid=False, legacy_intersection_valid=False)),
             (30, 40, dict(path_failure=None, failure=None, native_valid=True, legacy_intersection_valid=True))]
    rows = SinglePlanner.loaded_record_rows(parts)
    assert [r['result'] for r in rows] == ['CONTACT_OR_CLEARANCE_SHORTFALL', 'PASS', 'CONTACT_OR_CLEARANCE_SHORTFALL', 'PASS']
    assert [None if r['first'] is None else r['first']['state'] for r in rows] == [0, None, 23, None]
    assert rows[1]['start_state']['pair'] == ['t', 'n'] and 'start_state' not in rows[3]
