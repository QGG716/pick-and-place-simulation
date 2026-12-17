"""2026-12-18 (user 2026-12-17 "开始改…2、3、5", item 3; field job ccd5557e batch 2: the in-batch preplan used 18.4 s of
its 20 s budget, ended OMPL_FALLBACK_NOT_STARTED, and the arm waited at the release pose meanwhile):
continuous_job.batch.preplan_early_end - once an in-batch preplan's native time left is below the OMPL fallback
budget, no new target, screening or candidate chain starts; the preplan ends as budget exhaustion sooner.
Chains already started finish; every check and the deadline are unchanged; absent = unchanged."""
import threading
import time
import types
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import budget, lifecycle
from unloading_sim.workbench.single_carton import pipeline as pipeline_module
from unloading_sim.workbench.single_carton.config import ROOT, issues, load
from unloading_sim.workbench.single_carton.planner import (FALLBACK_NOT_STARTED, PREPLAN_EARLY_END_MODE, PREPLAN_NOT_STARTED,
                                                            PlanningBudgetExhausted, SinglePlanner, preplan_early_end)

ON = dict(mode=PREPLAN_EARLY_END_MODE, basis='user 2026-12-17 开始改 item 3')


def site(on=True, **extra):
    return dict(native_ompl_budget_s=5.0, deadline_ompl_fallback='NOT_STARTED_WHEN_SHORT',
                continuous_job=dict(batch=dict(mode='SINGLE_VIEW_BATCH', basis='x', **({'preplan_early_end': ON} if on else {}))),
                **extra)


def stub(tmp_path, left, on=True, in_batch=True, lanes=4, **extra):
    """A planner shell: ``left`` is the native time left (a number or a callable)."""
    p = SinglePlanner.__new__(SinglePlanner)
    p.site = site(on, parallel_screening=True, **extra)
    p.in_batch_preplan = in_batch
    p.preplan_folder = tmp_path
    p.pool_lock = threading.Lock()
    p.fallback_not_started = {}
    p.native_left = left if callable(left) else (lambda: left)
    p.checkers = lambda: [f'w{k}' for k in range(lanes)]
    p.native_planning = lambda: False
    p.written = {}
    p.write_evidence = lambda path, value, name, **k: p.written.__setitem__(Path(path).name, value)
    return p


def test_setting_is_validated():
    assert preplan_early_end({}) is None
    assert preplan_early_end(dict(continuous_job=dict(batch=dict(mode='OFF')))) is None
    assert preplan_early_end(site()) == ON
    for bad in (dict(ON, mode='X'), dict(ON, basis=' '), dict(ON, extra=1), 'on'):
        with pytest.raises(ValueError, match='CONTINUOUS_BATCH_PREPLAN_EARLY_END_INVALID'):
            preplan_early_end(dict(continuous_job=dict(batch=dict(preplan_early_end=bad))))


def test_config_issues():
    mine = lambda cfg: [e for e in issues(cfg) if 'preplan_early_end' in e]
    c = load(ROOT/'configs/workbench/single_carton.example.json')
    assert c.get('deadline_ompl_fallback') == 'NOT_STARTED_WHEN_SHORT'          # the code default
    on = deepcopy(c); on.setdefault('continuous_job', {}).setdefault('batch', {})['preplan_early_end'] = ON
    assert not mine(c) and not mine(on)
    assert any('NOT_STARTED_WHEN_SHORT' in e for e in mine(dict(on, deadline_ompl_fallback='CAPPED_BY_DEADLINE')))
    assert any('PLANNING_MODULE_PYTHON' in e for e in mine(dict(on, planning_module='NATIVE')))
    bad = deepcopy(on); bad['continuous_job']['batch']['preplan_early_end'] = dict(ON, mode='X')
    assert any('INVALID' in e for e in mine(bad))


def test_closed_only_for_an_in_batch_preplan_with_the_switch_and_too_little_time(tmp_path):
    assert stub(tmp_path, 4.9).preplan_work_closed() == dict(left_s=4.9, ompl_budget_s=5.0)
    assert stub(tmp_path, 5.0).preplan_work_closed() is None                         # a fallback could still start
    assert stub(tmp_path, 4.9, on=False).preplan_work_closed() is None               # absent = unchanged
    assert stub(tmp_path, 4.9, in_batch=False).preplan_work_closed() is None         # batch head / single carton
    assert stub(tmp_path, None).preplan_work_closed() is None                        # no deadline
    p = stub(tmp_path, 4.9)
    with pytest.raises(PlanningBudgetExhausted, match=PREPLAN_NOT_STARTED):
        p.preplan_stop_new_work('TARGET', 'box-1')
    entry = p.written['preplan-early-end.json']['entries'][0]
    assert entry['what'] == 'TARGET' and entry['status'] == 'NOT_STARTED_UNSEARCHED_NOT_INFEASIBLE'
    stub(tmp_path, 6.).preplan_stop_new_work('TARGET', 'box-1')                     # open: nothing raised


def test_plan_cycle_isolated_marks_an_in_batch_preplan(tmp_path, monkeypatch):
    seen = {}
    monkeypatch.setattr(lifecycle, 'run_task', lambda *a, **k: seen.update(k['options']))
    SinglePlanner.plan_cycle_isolated(SimpleNamespace(), None, [], tmp_path)
    assert seen == dict(fast_only=False, in_batch_preplan=True, preplan_folder=tmp_path)


def screens(calls, pause=0.):
    def screen(q, world, box, candidate, sub, cancelled, solutions, client):
        calls.append(candidate['_i'])
        if pause:
            time.sleep(pause)
        return dict(release_supports=[], screen=dict(conclusion='CLEAR'))
    return screen


def countdown(after):
    """Native time left: plenty for the first ``after`` reads, then 1 s."""
    reads = [0]; lock = threading.Lock()
    def left():
        with lock:
            reads[0] += 1
            return 30. if reads[0] <= after else 1.
    return left


@pytest.mark.parametrize('after', [0, 3])
def test_parallel_screen_starts_no_screen_once_closed(tmp_path, after):
    cands = [dict(_i=i) for i in range(12)]
    p = stub(tmp_path, countdown(after)); calls = []
    p.screen_candidate = screens(calls)
    folder = tmp_path/'s'; folder.mkdir()
    with pytest.raises(PlanningBudgetExhausted, match=PREPLAN_NOT_STARTED):
        p.parallel_screen(np.zeros(6), [], dict(id='b'), cands, None, folder, lambda _: None, lambda: False, [])
    assert len(calls) == after
    assert p.written['preplan-early-end.json']['entries'][-1]['what'] == 'SCREENING_REST'


def test_parallel_screen_unchanged_with_time_left_or_switch_off(tmp_path):
    cands = [dict(_i=i) for i in range(12)]
    for k, p in enumerate((stub(tmp_path, 30.), stub(tmp_path, 1., on=False), stub(tmp_path, 1., in_batch=False))):
        calls = []; p.screen_candidate = screens(calls)
        folder = tmp_path/f's{k}'; folder.mkdir()
        screened = p.parallel_screen(np.zeros(6), [], dict(id='b'), cands, None, folder, lambda _: None, lambda: False, [])
        assert sorted(calls) == list(range(12)) and [r[0] for r in screened] == list(range(12))
        assert 'preplan-early-end.json' not in p.written


def test_candidate_not_started_is_unsearched_not_infeasible(tmp_path):
    p = stub(tmp_path, 2.)
    failures = []
    for i in (0, 1):
        sub = tmp_path/f'box-1-{i}'
        failures.append(dict(target='box-1', candidate=i, reason=str(p.preplan_candidate_not_started(dict(id='box-1'), i, sub))))
    assert all(FALLBACK_NOT_STARTED in f['reason'] and PREPLAN_NOT_STARTED in f['reason'] for f in failures)
    assert set(p.fallback_not_started) == {'box-1-0', 'box-1-1'}
    p.search_counts = {'box-1': dict(candidates=2, phase='DONE', screened=2, considered=[0, 1], accepted=None)}
    p.deadline = time.monotonic() + 2.
    summary = budget.snapshot(p, [dict(id='box-1', detection_index=0)], failures, None, None)['targets'][0]
    assert summary['status'] == 'SEARCH_INCOMPLETE_OMPL_FALLBACK_NOT_STARTED_NO_PLAN'
    assert summary['infeasible_candidates'] == 0 and summary['unsearched'] == 2
    assert stub(tmp_path, 6.).preplan_candidate_not_started(dict(id='box-1'), 0, tmp_path/'box-1-0') is None


def lane_stub(tmp_path, left, planned):
    p = stub(tmp_path, left, lanes=12, parallel_candidate_lanes=2, pipelined_audit_workers=4)
    p.cycle_policy = None; p.deadline = None

    def plan(q, world, box, candidate, sub, screened, say, cancelled, clients, reuse=None):
        planned.append(sub.name)
        raise ValueError('approach:NATIVE_REJECTED:fake')
    p.plan_candidate_segments = plan
    return p


def order(tmp_path, n=6):
    return [(i, dict(_i=i), tmp_path/f'b-{i}', dict(screen=dict(conclusion='CLEAR'))) for i in range(n)]


@pytest.mark.parametrize('kind', ['parallel', 'pipelined'])
def test_candidate_lanes_start_no_chain_once_closed(tmp_path, kind):
    for left, expect in ((1., 0), (30., 6)):
        planned = []; failures = []
        p = lane_stub(tmp_path, left, planned)
        if kind == 'parallel':
            found = p.parallel_candidates(np.zeros(6), [], dict(id='b'), order(tmp_path), lambda _: None, lambda: False, failures)
        else:
            found = pipeline_module.pipelined_candidates(p, np.zeros(6), [], dict(id='b'), order(tmp_path), lambda _: None,
                                                         lambda: False, failures)
        assert found is None and len(planned) == expect and len(failures) == 6
        assert all((PREPLAN_NOT_STARTED in f['reason']) == (left < 5) for f in failures)
        assert len(p.fallback_not_started) == (6 if left < 5 else 0)
