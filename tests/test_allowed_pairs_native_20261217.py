"""allowed_pairs_derivation NATIVE_FROM_SPEC (user decision 2026-12-17 "按此方案做", on "只推导一次"):
requests carry no allowed_pairs; the native worker derives them once from single_carton_contact."""
import numpy as np
import pytest

from test_single_carton_planner import case  # noqa: F401
from test_single_carton_candidate_strategy import example
from test_payload_neighbour_detach_20261210 import NEIGHBOUR, SUPPORT, _candidate, _world
from unloading_sim.workbench.single_carton.config import issues
from unloading_sim.workbench.single_carton.payload_neighbour import without_permission

NATIVE = dict(mode='NATIVE_FROM_SPEC', basis='SYNTHETIC')


def test_allowed_pairs_derivation_is_validated():
    c = example()
    assert not any('allowed_pairs_derivation' in e for e in issues(dict(c, allowed_pairs_derivation=NATIVE)))
    for bad in (dict(NATIVE, basis=''), dict(NATIVE, mode='X'), dict(NATIVE, extra=1), 'NATIVE_FROM_SPEC'):
        assert any('allowed_pairs_derivation' in e for e in issues(dict(c, allowed_pairs_derivation=bad))), bad
    assert any('allowed_pairs_derivation' in e for e in issues(dict(c, planning_module='NATIVE', allowed_pairs_derivation=NATIVE)))


def _contexts(p, world, box, candidate, supports):
    attach = np.eye(4)
    return {stage: p.context([0.]*6, world, box, candidate, stage, a, supports if a is not None else ())
            for stage, a in (('approach', None), ('contact', None), ('detach', attach), ('transfer', attach), ('return', attach))}


def test_requests_carry_no_list_and_are_otherwise_unchanged(case):
    p, obs, box, folder, calls, opts = case
    world, supports = _world(box)
    candidate = _candidate(p, box)
    p.site = dict(p.site, payload_support_contact=SUPPORT, payload_neighbour_contact=NEIGHBOUR)
    before = _contexts(p, world, box, candidate, supports)
    assert all('allowed_pairs' in c and 'allowed_pairs_source' not in c for c in before.values())
    p.site = dict(p.site, allowed_pairs_derivation=NATIVE)
    after = _contexts(p, world, box, candidate, supports)
    for stage, c in after.items():
        assert 'allowed_pairs' not in c and c['allowed_pairs_source'] == 'NATIVE_FROM_SPEC', stage
        expected = {k: v for k, v in before[stage].items() if k != 'allowed_pairs'}
        assert {k: v for k, v in c.items() if k != 'allowed_pairs_source'} == expected, stage


def test_record_rechecks_strip_only_the_spec_without_a_list(case):
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    p, obs, box, folder, calls, opts = case
    world, supports = _world(box)
    candidate = _candidate(p, box); attach = np.eye(4)
    p.site = dict(p.site, payload_support_contact=SUPPORT, payload_neighbour_contact=NEIGHBOUR)
    listed = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    p.site = dict(p.site, allowed_pairs_derivation=NATIVE)
    ctx = p.context([0.]*6, world, box, candidate, 'detach', attach, supports)
    for strip in (without_permission, SinglePlanner.without_payload_support_permission):
        a, b = strip(listed), strip(ctx)
        assert 'allowed_pairs' not in b and b['allowed_pairs_source'] == 'NATIVE_FROM_SPEC'
        assert b['single_carton_contact'] == a['single_carton_contact']


def test_worker_without_the_capability_is_refused(case):
    p, obs, box, folder, calls, opts = case
    p.site = dict(p.site, allowed_pairs_derivation=NATIVE)
    with pytest.raises(ValueError, match='NATIVE_WORKER_UPDATE_REQUIRED_FOR_ALLOWED_PAIRS_DERIVATION'):
        p.worker_ready(dict(capabilities=dict(bounded_single_carton_planning=True)))
