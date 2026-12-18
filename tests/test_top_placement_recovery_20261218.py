"""codex_task_20261218_eco65_planning.md 3.2 / 3.3: top_placement_recovery.

A top-grip candidate of the kept placements stops after its front-pull profiles (ProfilesDeferred); the next placement is
screened and planned on demand; the deferred candidates resume their remaining profiles in placement order. Fakes only:
no worker, no device."""
import threading
import time
from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest

from test_base_shift_top_touch_20261212 import PLACE, rebound, touch_search
from test_stack_closer_top_grip_20261211 import tool, topology
from unloading_sim.workbench.single_carton import pipeline as pipeline_module
from unloading_sim.workbench.single_carton import planning_options
from unloading_sim.workbench.single_carton.config import ROOT, issues, load
from unloading_sim.workbench.single_carton.geometry import contact_candidates
from unloading_sim.workbench.single_carton.planner import (TOP_GRIP_SCREENING_MODE, PlanningBudgetExhausted, ProfilesDeferred,
                                                            SegmentRejected, SinglePlanner, TargetBlocked, is_top_grip, top_spot)

ONE = dict(max_placements=1, max_placements_basis='user 2026-12-17')
LAZY = dict(mode=TOP_GRIP_SCREENING_MODE, basis='user 2026-12-17 开始改')
RECOVER = dict(mode=planning_options.TOP_PLACEMENT_RECOVERY, basis='codex task 2026-12-18 3.2')


@pytest.fixture(scope='module')
def tops():
    every = contact_candidates(rebound(), tool(), topology(), touch_search(**ONE))
    assert len(every) >= 8 and all(is_top_grip(c) for c in every)
    return [dict(deepcopy(c), _i=i) for i, c in enumerate(every)]


def spots_of(tops):
    return list(dict.fromkeys(top_spot(c) for c in tops))


def at(tops, k):
    s = spots_of(tops)[k]
    return [i for i, c in enumerate(tops) if top_spot(c) == s]


def planner(lanes=4, extra=1):
    p = SinglePlanner.__new__(SinglePlanner)
    p.site = dict(contact_search=dict(top_contact=dict(placement=dict(PLACE, **ONE))), parallel_screening=True,
                  top_grip_screening=LAZY, top_placement_recovery=dict(RECOVER, max_extra_placements=extra))
    p.checkers = lambda: [f'w{k}' for k in range(lanes)]
    p.native_planning = lambda: False
    p.preplan_work_closed = lambda: None
    p.written = {}
    p.write_evidence = lambda path, value, name, **k: p.written.__setitem__(Path(path).name, deepcopy(value))
    return p


def screen_fake(conclusions, calls):
    lock = threading.Lock()

    def screen(q, world, box, candidate, sub, cancelled, solutions, client):
        with lock:
            calls.append((candidate['_i'], sub.name))
        return dict(release_supports=[], screen=dict(conclusion=conclusions[candidate['_i']]))
    return screen


class Script:
    """pipelined_candidates stand-in: per candidate 'PLAN', 'DEFER' (front pulls failed), 'FAIL', or 'DEFER_THEN_PLAN' /
    'DEFER_THEN_FAIL' (what the resumed chain gives). Records every phase's rows and reuse states."""

    def __init__(self, outcome, raise_in=None, rejected=None):
        self.outcome, self.calls, self.raise_in = outcome, [], raise_in
        self.rejected = rejected or [dict(profile='TOP_GRIP_FRONT_PULL', reason='x')]

    def __call__(self, planner, q, world, box, order, progress, cancelled, failures, deferred=None, initial_reuse=None):
        self.calls.append(dict(rows=[r[0] for r in order], marked=[bool(r[3].get('defer_fallback_profiles')) for r in order],
                               initial=dict(initial_reuse or {}), subs=[r[2].name for r in order]))
        if self.raise_in is not None and len(self.calls) == self.raise_in[0]:
            raise self.raise_in[1]
        for rank, row in enumerate(order):
            i = row[0]; kind = self.outcome[i]; resumed = rank in (initial_reuse or {})
            if kind == 'PLAN' or (resumed and kind == 'DEFER_THEN_PLAN'):
                return dict(index=i)
            if kind.startswith('DEFER') and not resumed:
                assert row[3].get('defer_fallback_profiles')
                deferred.append((row, ProfilesDeferred(dict(rejected=deepcopy(self.rejected),
                                                            resume_screened=row[3], marker=i), 'VERTICAL_CLEARANCE')))
                continue
            failures.append(dict(candidate=i, reason='fake'))
        return None


def search(tmp_path, tops, conclusions, outcome, extra=1, raise_in=None, monkeypatch=None, rejected=None, carton_path=None):
    p = planner(extra=extra)
    if carton_path is not None:
        p.site['top_placement_recovery']['carton_path_failures'] = carton_path
    calls = []
    p.screen_candidate = screen_fake(conclusions, calls)
    folder = tmp_path/'f'; folder.mkdir(parents=True, exist_ok=True)
    failures = []
    lazy = p.lazy_top_screening(tops, list(range(len(tops))))
    screened = p.lazy_parallel_screen(np.zeros(6), [], dict(id='b'), tops, None, folder, lambda _: None, lambda: False, failures, lazy)
    order = p.top_placement_cap(dict(id='b'), sorted(screened, key=lambda r: r[0]), folder)
    script = Script(outcome, raise_in, rejected)
    monkeypatch.setattr(pipeline_module, 'pipelined_candidates', script)
    found = p.recovering_candidates(np.zeros(6), [], dict(id='b'), order, tops, screened, lazy, folder, lambda _: None,
                                    lambda: False, failures, lambda rows: sorted(rows, key=lambda r: r[0]))
    return found, script, p, calls, failures, order


def test_setting_and_config_issues():
    assert planning_options.setting({}, 'top_placement_recovery') is None
    assert planning_options.extra_placements(dict(top_placement_recovery=RECOVER)) == 1
    for bad in (dict(RECOVER, mode='X'), dict(RECOVER, basis=''), dict(RECOVER, max_extra_placements=0),
                dict(RECOVER, max_extra_placements=True), dict(RECOVER, other=1)):
        with pytest.raises(ValueError, match='TOP_PLACEMENT_RECOVERY_INVALID'):
            planning_options.setting(dict(top_placement_recovery=bad), 'top_placement_recovery')
    c = load(ROOT/'configs/workbench/single_carton.example.json', code_defaults=False)
    mine = lambda cfg: [e for e in issues(cfg) if 'top_placement_recovery' in e or 'rejected_detach_audits' in e]
    assert not mine(c)
    assert any('NEEDS_TOP_GRIP_SCREENING' in e for e in mine(dict(deepcopy(c), top_placement_recovery=RECOVER)))
    ok = dict(deepcopy(c), top_placement_recovery=RECOVER, top_grip_screening=LAZY, pipelined_audits=True)
    assert not mine(ok)
    assert any('PIPELINED' in e for e in mine(dict(ok, planning_module='NATIVE')))
    assert any('INVALID' in e for e in mine(dict(ok, top_placement_recovery=dict(RECOVER, mode='X'))))
    assert planning_options.preferred_profile('TOP_GRIP_FRONT_PULL_060MM') and not planning_options.preferred_profile('VERTICAL_CLEARANCE')


def test_first_placement_succeeds_without_waiting(tmp_path, tops, monkeypatch):
    found, script, p, calls, failures, order = search(tmp_path, tops, ['CLEAR']*len(tops), ['PLAN']*len(tops),
                                                      monkeypatch=monkeypatch)
    assert found == dict(index=at(tops, 0)[0]) and len(script.calls) == 1
    assert all(script.calls[0]['marked'])
    assert not any(name.endswith('-r1') for _, name in calls)                  # no further placement screened
    record = p.written['b-top-placement-recovery.json']
    assert [ph['label'] for ph in record['phases']] == ['INITIAL_PLACEMENTS'] and record['phases'][0]['outcome'] == 'PLAN_READY'


def test_next_placement_after_front_pulls_failed(tmp_path, tops, monkeypatch):
    n = len(tops); first, second = at(tops, 0), at(tops, 1)
    outcome = ['FAIL']*n
    for i in first:outcome[i] = 'DEFER_THEN_PLAN'
    for i in second:outcome[i] = 'PLAN'
    found, script, p, calls, failures, order = search(tmp_path, tops, ['CLEAR']*n, outcome, monkeypatch=monkeypatch)
    assert found == dict(index=second[0])
    assert [c['rows'] for c in script.calls] == [first, second]           # the original placement is not resumed
    # A row the initial (parallel, cancellable) screen already finished keeps its folder; one screened on demand gets -r1.
    assert all(script.calls[1]['marked'])
    assert all(s in (f'b-{i}', f'b-{i}-r1') for i, s in zip(second, script.calls[1]['subs']))
    record = p.written['b-top-placement-recovery.json']
    assert [d['candidate'] for d in record['deferred']] == first and not any(d['resumed'] for d in record['deferred'])
    assert record['phases'][1]['trigger'].startswith('EARLIER_PLACEMENTS_FAILED')
    assert not [f for f in failures if f.get('candidate') in first]          # deferred is not a failure


def test_back_to_the_original_placement_when_the_next_one_fails(tmp_path, tops, monkeypatch):
    n = len(tops); first, second = at(tops, 0), at(tops, 1)
    outcome = ['FAIL']*n
    for i in first:outcome[i] = 'DEFER_THEN_PLAN'
    for i in second:outcome[i] = 'DEFER_THEN_FAIL'
    found, script, p, calls, failures, order = search(tmp_path, tops, ['CLEAR']*n, outcome, monkeypatch=monkeypatch)
    assert found == dict(index=first[0])
    resume = script.calls[-1]
    assert resume['rows'] == first + second and not any(resume['marked'])     # original placement first
    assert [resume['initial'][k]['marker'] for k in range(len(resume['rows']))] == first + second
    assert all('resume_screened' not in s for s in resume['initial'].values())
    assert [ph['label'] for ph in p.written['b-top-placement-recovery.json']['phases']] == [
        'INITIAL_PLACEMENTS', 'PLACEMENT_1', 'RESUME_DEFERRED']


def test_only_the_last_placement_is_feasible(tmp_path, tops, monkeypatch):
    n = len(tops); k = len(spots_of(tops))-1
    outcome = ['DEFER_THEN_FAIL']*n
    for i in at(tops, k):outcome[i] = 'PLAN'
    found, script, p, calls, failures, order = search(tmp_path, tops, ['CLEAR']*n, outcome, extra=k, monkeypatch=monkeypatch)
    assert found == dict(index=at(tops, k)[0]) and len(script.calls) == k+1
    # With one extra placement only, the last one is not reached: every deferred candidate resumes and fails.
    found, script, p, calls, failures, order = search(tmp_path/'b', tops, ['CLEAR']*n, outcome, extra=1, monkeypatch=monkeypatch)
    assert found is None and script.calls[-1]['rows'] == at(tops, 0) + at(tops, 1)


def test_no_clear_placement_left(tmp_path, tops, monkeypatch):
    n = len(tops); first = at(tops, 0)
    conclusions = ['NOT_CONCLUSIVE']*n
    for i in first:conclusions[i] = 'CLEAR'
    outcome = ['FAIL']*n
    for i in first:outcome[i] = 'DEFER_THEN_FAIL'
    found, script, p, calls, failures, order = search(tmp_path, tops, conclusions, outcome, monkeypatch=monkeypatch)
    assert found is None
    phases = p.written['b-top-placement-recovery.json']['phases']
    assert [ph.get('trigger') for ph in phases][1] == 'NO_FURTHER_CLEAR_PLACEMENT' and phases[-1]['label'] == 'RESUME_DEFERRED'
    # Already screened candidates were not screened again; the rest got their own folders.
    again = [i for i, name in calls if name.endswith('-r1')]
    assert not set(again) & {r[0] for r in order} and len(set(again)) == len(again)


def test_budget_target_block_and_cancel_are_not_retried(tmp_path, tops, monkeypatch):
    n = len(tops); outcome = ['DEFER_THEN_PLAN']*n
    for k, error in enumerate((PlanningBudgetExhausted('WAITING_FOR_CANDIDATE_LANE'), TargetBlocked('blocked'), ValueError('CANCELLED'))):
        with pytest.raises(type(error)):
            search(tmp_path/str(k), tops, ['CLEAR']*n, outcome, raise_in=(2, error), monkeypatch=monkeypatch)


def lane_planner(tmp_path, plan):
    p = SinglePlanner.__new__(SinglePlanner)
    p.site = dict(parallel_candidate_lanes=2, pipelined_audit_workers=2, parallel_screening=True)
    p.cycle_policy = None; p.deadline = None
    p.checkers = lambda: [f'w{k}' for k in range(6)]
    p.native_planning = lambda: False
    p.preplan_candidate_not_started = lambda box, i, sub: None
    p.written = {}
    p.write_evidence = lambda path, value, name, **k: p.written.__setitem__(Path(path).name, value)
    p.plan_candidate_segments = plan
    return p


def test_pipeline_reports_deferred_rows_and_resumes_from_their_state(tmp_path):
    seen = []

    def plan(q, world, box, candidate, sub, screened, say, cancelled, clients, reuse=None):
        seen.append((candidate['_i'], reuse))
        if reuse is None:raise ProfilesDeferred(dict(rejected=[], marker=candidate['_i']), 'VERTICAL_CLEARANCE')
        raise ValueError('detach:ALL_PROFILES_REJECTED:fake')
    p = lane_planner(tmp_path, plan)
    order = [(i, dict(_i=i), tmp_path/f'b-{i}', dict(screen=dict(conclusion='CLEAR'))) for i in range(4)]
    deferred, failures = [], []
    assert pipeline_module.pipelined_candidates(p, np.zeros(6), [], dict(id='b'), order, lambda _: None, lambda: False, failures,
                                                deferred=deferred) is None
    assert [row[0] for row, _ in deferred] == [0, 1, 2, 3] and not failures
    initial = {k: e.state for k, (row, e) in enumerate(deferred)}
    seen.clear()
    assert pipeline_module.pipelined_candidates(p, np.zeros(6), [], dict(id='b'), [row for row, _ in deferred], lambda _: None,
                                                lambda: False, failures, initial_reuse=initial) is None
    assert sorted((i, r['marker']) for i, r in seen) == [(i, i) for i in range(4)] and len(failures) == 4
    # Without a recovery caller a deferral is an error, never a silent failure.
    with pytest.raises(RuntimeError, match='DEFERRED_WITHOUT_RECOVERY'):
        pipeline_module.pipelined_candidates(p, np.zeros(6), [], dict(id='b'), order[:1], lambda _: None, lambda: False, [])


class ChainShell(SinglePlanner):
    """Only what _plan_candidate_chain reads on a replan (reuse given): no worker, every detach plan rejected."""

    def __init__(self, names):
        self.site = {}; self.cycle_policy = None; self.names = names; self.tried = []

    def allowed_detach_goals(self, actual, box, candidate):
        return [(n, None) for n in self.names]

    def context(self, *a, **k):
        return {}


def chain(shell, screened, reuse):
    def plan(context, goal, stage, scale, sub, progress, flag, cancelled, record=None, **k):
        shell.tried.append(record)
        raise SegmentRejected('detach', 'detach:NATIVE_REJECTED:fake', dict(status='NO_SOLUTION'))
    return shell._plan_candidate_chain(np.zeros(6), [], dict(id='b'), {}, Path('/nonexistent'), screened, lambda _: None,
                                       None, [], reuse, False, None, None, plan, None, 1., None, [], None)


def test_chain_defers_before_the_first_fallback_and_resumes_there():
    names = ['TOP_GRIP_FRONT_PULL', 'TOP_GRIP_FRONT_PULL_060MM', 'VERTICAL_CLEARANCE', 'OUTWARD']
    shell = ChainShell(names)
    reuse = dict(actual=np.eye(4), qc=[0.]*6, attachment=np.eye(4), original=[], rejected=[], approach=None)
    with pytest.raises(ProfilesDeferred) as caught:
        chain(shell, dict(screen={}, defer_fallback_profiles=True), reuse)
    assert caught.value.profile == 'VERTICAL_CLEARANCE'
    assert shell.tried == ['detach-top_grip_front_pull', 'detach-top_grip_front_pull_060mm']
    assert [x['profile'] for x in caught.value.state['rejected']] == names[:2]
    with pytest.raises(SegmentRejected, match='ALL_PROFILES_REJECTED'):
        chain(shell, dict(screen={}), caught.value.state)
    assert shell.tried[2:] == ['detach-vertical_clearance', 'detach']             # nothing tried twice
    # Without a front pull there is nothing to try first: no deferral.
    shell = ChainShell(['VERTICAL_CLEARANCE'])
    with pytest.raises(SegmentRejected):
        chain(shell, dict(screen={}, defer_fallback_profiles=True), dict(reuse, rejected=[]))


# Rejection texts in the planner's own format (SegmentRejected messages, field job d2897573 round 3 and frame 06e49d08).
PAYLOAD = ("detach:SENT_PATH_REJECTED:{'edge': 0, 'fraction': 0.0, 'q_rad': [0.2, 0.8, -2.3, -0.04, 1.5, -1.3], "
           "'reason': 'SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION', 'support': 'rgbd_resting_support_6_for_b'}")
WORLD_PAIR = "detach:SENT_PATH_REJECTED:{'edge': 3, 'fraction': 1.0, 'pair': ['b', 'site_layout_layout_part_253']}"
ROBOT_TOOL = "detach:SENT_PATH_REJECTED:{'edge': 0, 'fraction': 0.0, 'pair': ['link_2', 'part_000'], 'surface_distance_m': -0.001}"
ROBOT_CARTON = "detach:SENT_PATH_REJECTED:{'edge': 9, 'fraction': 1.0, 'pair': ['link_2', 'b']}"


def test_carton_path_failure_classification():
    f = planning_options.carton_path_failure
    assert f(PAYLOAD, 'b') and f(WORLD_PAIR, 'b')
    assert not f(ROBOT_TOOL, 'b') and not f(ROBOT_CARTON, 'b')
    assert not f("detach:SENT_PATH_REJECTED:{'pair': ['x-carton-1', 'site_layout_part_1']}", 'b')   # not the carried one
    assert not f('detach:NATIVE_REJECTED:PILZ_IK_FAILED', 'b') and not f('transfer:NO_RELEASE_REGION_POINT_PASSED:[]', 'b')
    assert not f(None, 'b') and not f('x', 'b')
    pulls = ['TOP_GRIP_FRONT_PULL', 'TOP_GRIP_FRONT_PULL_060MM']
    blocked, every = planning_options.carton_blocked_front_pulls(
        pulls, [[dict(profile=pulls[0], reason=PAYLOAD)], [dict(profile=pulls[1], reason=WORLD_PAIR)]], 'b')
    assert blocked == pulls and every
    blocked, every = planning_options.carton_blocked_front_pulls(
        pulls, [[dict(profile=pulls[0], reason=PAYLOAD), dict(profile=pulls[1], reason=ROBOT_TOOL)]], 'b')
    assert blocked == pulls[:1] and not every
    assert planning_options.carton_blocked_front_pulls([], [], 'b') == ([], False)
    with pytest.raises(ValueError, match='carton_path_failures'):
        planning_options.setting(dict(top_placement_recovery=dict(RECOVER, carton_path_failures='X')), 'top_placement_recovery')


def test_no_further_placement_when_the_carried_carton_blocks_every_front_pull(tmp_path, tops, monkeypatch):
    n = len(tops)
    rejected = [dict(profile='TOP_GRIP_FRONT_PULL', reason=PAYLOAD), dict(profile='TOP_GRIP_FRONT_PULL_060MM', reason=PAYLOAD)]
    found, script, p, calls, failures, order = search(tmp_path, tops, ['CLEAR']*n, ['DEFER_THEN_PLAN']*n,
                                                      monkeypatch=monkeypatch, rejected=rejected)
    assert found == dict(index=at(tops, 0)[0]) and len(script.calls) == 2            # initial, then the resume at once
    assert not any(name.endswith('-r1') for _, name in calls)
    record = p.written['b-top-placement-recovery.json']
    assert [x['label'] for x in record['phases']] == ['INITIAL_PLACEMENTS', 'PLACEMENT_1', 'RESUME_DEFERRED']
    assert record['phases'][1]['trigger'] == 'CARTON_PATH_BLOCKS_EVERY_FRONT_PULL'
    assert record['carton_path_blocked_front_pulls'] == ['TOP_GRIP_FRONT_PULL', 'TOP_GRIP_FRONT_PULL_060MM']
    # Switched to TRY_FURTHER_PLACEMENTS, or with a placement-bound rejection among the front pulls: next placement.
    for k, (mode, why) in enumerate([('TRY_FURTHER_PLACEMENTS', PAYLOAD), (None, ROBOT_TOOL)]):
        rej = [dict(profile='TOP_GRIP_FRONT_PULL', reason=PAYLOAD), dict(profile='TOP_GRIP_FRONT_PULL_060MM', reason=why)]
        found, script, p, calls, failures, order = search(tmp_path/str(k), tops, ['CLEAR']*n, ['DEFER_THEN_PLAN']*n,
                                                          monkeypatch=monkeypatch, rejected=rej, carton_path=mode)
        assert len(script.calls) == 3 and script.calls[1]['rows'] == at(tops, 1)
