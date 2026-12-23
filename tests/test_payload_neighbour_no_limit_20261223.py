"""payload_neighbour_contact NO_LIMIT (user decision 2026-12-23 "外拉时允许与邻箱接触，不再设置条件与阈值")."""
import numpy as np
import pytest

from test_payload_neighbour_detach_20261210 import NEIGHBOUR, SUPPORT, _candidate, _world, case, example  # noqa: F401
from unloading_sim.workbench.single_carton.config import issues
from unloading_sim.workbench.single_carton.payload_neighbour import NO_LIMIT, RECORD_KEY, neighbours, policy, without_permission

FREE = dict(mode=NO_LIMIT, basis='SYNTHETIC')


def test_no_limit_has_no_reach_and_needs_a_basis():
    c = example(); bad = lambda v: any('payload_neighbour_contact' in e for e in issues(dict(c, payload_neighbour_contact=v)))
    assert not bad(FREE) and bad(dict(FREE, reach_m=.02)) and bad(dict(FREE, basis=' ')) and bad(dict(FREE, extra=1))
    assert any('payload_neighbour_contact' in e for e in issues(dict(c, planning_module='NATIVE', payload_neighbour_contact=FREE)))
    assert policy(dict(payload_neighbour_contact=FREE)) == dict(mode=NO_LIMIT, reach_m=None, basis='SYNTHETIC')


def test_every_neighbouring_carton_whatever_its_distance_but_nothing_else(case):
    p, obs, box, folder, calls, opts = case
    world, supports = _world(box)
    found = {i for i, _, _ in neighbours(world, box, policy(dict(payload_neighbour_contact=FREE)), {s['id'] for s in supports})}
    assert found == {'beside', 'overlap', 'far', 'shadow'}                # not 'obs', 'layout', the target or its supports


@pytest.mark.parametrize('native_pairs', [False, True])
def test_detach_has_no_neighbour_plane_and_keeps_the_support_rule(case, native_pairs):
    p, obs, box, folder, calls, opts = case
    world, supports = _world(box); candidate = _candidate(p, box); attach = np.eye(4)
    if native_pairs:
        p.allowed_pairs_native = lambda: True
    before = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    p.site = dict(p.site, payload_neighbour_contact=FREE); p._payload_neighbour_cache = None
    ctx = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    spec = ctx['single_carton_contact']
    assert [s['id'] for s in spec['supports']] == ['rest_piece']          # the support under the carton keeps its rule
    assert spec[RECORD_KEY]['object_ids'] == ['own_adj', 'beside', 'overlap', 'far', 'shadow']
    if native_pairs:
        assert 'allowed_pairs' not in ctx
    else:
        pairs = [x for x in ctx['allowed_pairs'] if x[0] == box['id']]
        k = pairs.index([box['id'], 'rest_piece'])                        # the worker's order: supports, then neighbours
        assert pairs[k+1:k+6] == [[box['id'], i] for i in spec[RECORD_KEY]['object_ids']]
        assert not any(x[1] in ('obs', 'layout') for x in pairs)
        # nobody but the carried carton gains a pair with a neighbour
        gained = [x for x in ctx['allowed_pairs'] if x not in before['allowed_pairs']]
        assert gained and all(x[0] == box['id'] for x in gained)
    restored = without_permission(ctx)
    assert restored['single_carton_contact'] == before['single_carton_contact'] and RECORD_KEY not in restored
    assert restored.get('allowed_pairs') == before.get('allowed_pairs')
    assert [s['id'] for s in supports] == ['own_adj', 'rest_piece']       # the caller's list is not touched


def test_other_stages_and_the_limited_mode_are_unchanged(case):
    p, obs, box, folder, calls, opts = case
    world, supports = _world(box); candidate = _candidate(p, box); attach = np.eye(4); site = p.site
    for stage, attached in (('transfer', attach), ('return', attach), ('approach', None), ('contact', None)):
        got = []
        for extra in ({}, dict(payload_neighbour_contact=FREE)):
            p.site = dict(site, **extra)
            got.append(p.context([0.]*6, world, box, candidate, stage, attached, supports if attached is not None else ()))
        assert got[0] == got[1]
    p.site = dict(site, payload_neighbour_contact=NEIGHBOUR); p._payload_neighbour_cache = None
    ctx = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    assert [s['id'] for s in ctx['single_carton_contact']['supports']] == ['own_adj', 'rest_piece']
    assert 'adjacent_supports' not in ctx[RECORD_KEY]


def test_with_payload_support_on_each_record_restores_its_own_part(case):
    p, obs, box, folder, calls, opts = case
    world, supports = _world(box); candidate = _candidate(p, box); attach = np.eye(4); site = p.site
    p.site = dict(site, payload_support_contact=SUPPORT); p._payload_support_cache = None
    before = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    p.site = dict(p.site, payload_neighbour_contact=FREE); p._payload_neighbour_cache = None
    ctx = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    ids = lambda c, k: set(c['single_carton_contact'].get(k, {}).get('object_ids', []))
    assert not ids(ctx, 'payload_support_record_only') & ids(ctx, RECORD_KEY) and ctx['single_carton_contact']['supports'] == []
    restored = without_permission(ctx)
    assert restored['single_carton_contact'] == before['single_carton_contact'] and restored['allowed_pairs'] == before['allowed_pairs']
