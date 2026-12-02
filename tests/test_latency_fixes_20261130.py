"""2026-11-30 latency fixes (user "把中间点放回最前，其余按你的意见来改").

Field a0339bbf / fa6a4af8 / c409f612: perception 10.8-14 s, planning
13.6-19.6 s (2026-11-26: 3-4 s / 5-6 s). Each fix keeps the decision and the
record: rejected faces' diagnostic contact candidates in resident children,
loaded-return via options screened concurrently with the first in order
taken, record-only audits started once a segment's decision audit passed.
"""
from pathlib import Path
from types import SimpleNamespace
import threading
import time

import pytest

from unloading_sim.workbench.single_carton.config import issues, load
from unloading_sim.workbench.single_carton.planner import SinglePlanner

EXAMPLE = Path(__file__).resolve().parents[1]/'configs/workbench/single_carton.example.json'


def test_switches_are_code_defaults_and_validated():
    c = load(EXAMPLE)
    assert c['rejected_contact_check_processes'] == 4 and c['ordered_parallel_via_screen'] and 'early_record_audits' not in c
    assert issues(c) == []
    assert [e for e in issues(dict(c, rejected_contact_check_processes=9)) if 'rejected_contact_check_processes' in e]
    assert [e for e in issues(dict(c, rejected_contact_check_processes=True)) if 'rejected_contact_check_processes' in e]
    assert [e for e in issues(dict(c, ordered_parallel_via_screen='yes')) if 'ordered_parallel_via_screen' in e]
    assert issues(dict(c, rejected_contact_check_processes=0, ordered_parallel_via_screen=False)) == []


def _screen(parallel, clear, delays=None, fail=()):
    """first_clear_option on a stub with named workers; returns (index, rows, workers used)."""
    used = []; lock = threading.Lock()
    workers = [f'w{k}' for k in range(8)]
    stub = SimpleNamespace(site=dict(ordered_parallel_via_screen=parallel), client=workers[0], checkers=lambda: list(workers),
                           VIA_SCREEN_WIDTH=SinglePlanner.VIA_SCREEN_WIDTH)

    def evaluate(k, option, worker):
        with lock: used.append(worker)
        time.sleep((delays or {}).get(k, 0.))
        if k in fail: raise RuntimeError(f'IPC_{k}')
        return dict(option=option, conclusion='PASS' if k in clear else 'REJECTED'), k in clear
    rows = []
    found = SinglePlanner.first_clear_option(stub, list(range(12)), evaluate, rows)
    return found, rows, used


@pytest.mark.parametrize('clear', [{7}, {3, 9}, set(), {0}, {11}])
def test_ordered_parallel_screen_takes_the_sequential_option(clear):
    seq = _screen(False, clear)
    par = _screen(True, clear, delays={k: 0.02*(12-k)/12 for k in range(12)})   # later options finish first
    assert par[0] == seq[0] and par[1] == seq[1]
    assert set(seq[2]) == {'w0'}                                   # sequential: the lane's own worker only
    assert len(set(par[2])) == SinglePlanner.VIA_SCREEN_WIDTH       # parallel: lane worker + idle workers


def test_ordered_parallel_screen_errors_as_sequential():
    # An error after the chosen option is never reached sequentially: ignored.
    assert _screen(True, {2}, fail={5})[0] == 2
    # An error before the first clear option is raised, as sequentially.
    with pytest.raises(RuntimeError, match='IPC_1'):_screen(True, {4}, fail={1})


def test_rejected_contact_check_record_is_the_inline_record(monkeypatch):
    from unloading_sim.workbench.single_carton import geometry, rejected_contact
    seen = []
    monkeypatch.setattr(geometry, 'contact_candidates', lambda faces, tool, top, search: seen.append((faces, tool, top, search)) or [
        dict(active_ids=[1, 2], seal_check=dict(observed_surface_covered=True)),
        dict(active_ids=[1, 2, 3], seal_check=dict(observed_surface_covered=True))])
    assert rejected_contact.check({'f': 1}, 'T', 'P', 'S') == dict(count=2, anticipated_seal_counts=[2, 3], all_observed_coverage=True,
                                                                  scope='OBSERVED_CONTACT_GEOMETRY_ONLY_NOT_A_PLAN')
    assert seen == [(dict(faces=[{'f': 1}]), 'T', 'P', 'S')]
    monkeypatch.setattr(geometry, 'contact_candidates', lambda *a: (_ for _ in ()).throw(ValueError('NO_SEAL')))
    assert rejected_contact.check({}, 'T', 'P', 'S') == dict(count=0, reason='NO_SEAL')


def test_a_via_held_at_the_j3_bound_lies_strictly_inside_it():
    # Field a0339bbf replays: the mirrored return via at J3 = -160 deg left the send grid at
    # -2.7920000000000003 rad and the audit rejected it (JOINT_BOUNDS) in 8 of 9 runs.
    import numpy as np
    from unloading_sim.workbench.single_carton.planner import approach_vias, VIA_BOUND_INSET_RAD
    lower = np.radians([-178., -130., -160., -178., -178., -360.]); upper = np.radians([178., 130., 160., 178., 178., 360.])
    goal = np.radians([71.8, 29.6, -123.5, 3.9, 90., -100.7]); qe = np.radians([-25.1, 41., -145., 109., 112.9, -88.])
    vias = approach_vias(goal, qe, lower, upper, keep_attitude_of=qe)
    held = [v for _, v in vias if abs(v[2]-lower[2]) < 1e-3]
    assert held and all(v[2] == lower[2]+VIA_BOUND_INSET_RAD for v in held)
    assert all(np.all(np.asarray(v) > lower) and np.all(np.asarray(v) < upper) for _, v in vias)
