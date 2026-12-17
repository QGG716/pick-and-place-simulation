"""Third layer of field job 587bd756, round 4 (user 2026-12-16 "先只修第三层"): the top grip's own front pulls, a coarse check
of a transfer line before the full one, and a time share per carton. Fakes only, no native worker, no device."""
import copy
import json
from types import SimpleNamespace
import time

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import release_pose as rp, top_grip as TG
from unloading_sim.workbench.single_carton.geometry import contact_candidates, top_detach_settings
from unloading_sim.workbench.single_carton.planner import (PlanningBudgetExhausted, SinglePlanner, TARGET_TIME_SHARE, coarse_line_states,
                                                           target_time_share, transfer_line_coarse_check)
from test_observation_release_separate_20261202 import RELEASE, FakeRegionPlanner, transfer
from test_single_carton_planner import case, cand_of, lanes_case  # noqa: F401  (fixture reuse)
from test_stack_closer_top_grip_20261211 import front_box, search, tool, top_samples, topology

B = 'USER_2026_12_16_TEST'
DETACH = dict(mode='HORIZONTAL_ALONG_THE_MEASURED_FRONT_FIRST', rise_m=.01, basis=B)
COARSE = dict(mode='DENSE_SAMPLES_SUBSET_FIRST', states=24, basis=B)
SHARE = dict(mode='EQUAL_SHARE_PER_CARTON', basis=B)


# -- the top grip's own front pulls ------------------------------------------------------------

def goals_of(detach):
    box = front_box(); pts, valid = top_samples(box)
    out, _ = TG.rebind_to_top_face(box, pts, valid, np.ones(valid.shape, bool))
    candidate = contact_candidates(out, tool(), topology(), dict(search(), top_contact=dict(search()['top_contact'], detach=detach)))[0]
    T = np.asarray(candidate['tcp_pose'])
    fake = SimpleNamespace(site=dict(detach_outward_clearance_m=[.06], detach_pull_extent=dict(mode='ALONG_PULL_DIRECTION', basis=B)),
                           detach_goals=SinglePlanner.detach_goals)
    return [(n, (g[:3, 3]-T[:3, 3]).round(9).tolist()) for n, g in SinglePlanner.allowed_detach_goals(fake, T, out, candidate)]


def test_longer_front_pull_first_then_the_previous_one_and_nothing_else_changes():
    before = goals_of(DETACH)
    after = goals_of(dict(DETACH, outward_clearance_m=[.12, .06], outward_clearance_basis=B))
    assert [n for n, _ in after[:3]] == ['TOP_GRIP_FRONT_PULL', 'TOP_GRIP_FRONT_PULL_060MM', 'OUTWARD']
    # The envelope's extent along the front is 0.140 m: 0.26 m first, then the 0.20 m of before; the rise unchanged.
    assert np.allclose(after[0][1], [.26, 0, .01]) and np.allclose(after[1][1], [.20, 0, .01])
    assert after[1][1] == before[0][1] and after[2:] == before[1:]


@pytest.mark.parametrize('bad', [dict(outward_clearance_m=[.12]), dict(outward_clearance_m=[], outward_clearance_basis=B),
                                 dict(outward_clearance_m=[.12, .12], outward_clearance_basis=B),
                                 dict(outward_clearance_m=.5, outward_clearance_basis=B), dict(outward_clearance_m=True, outward_clearance_basis=B),
                                 dict(outward_clearance_m=[.01, .02, .03, .04], outward_clearance_basis=B)])
def test_front_pull_clearances_are_validated(bad):
    with pytest.raises(ValueError, match='OUTWARD_CLEARANCE_INVALID'):
        top_detach_settings(dict(DETACH, **bad))
    assert top_detach_settings(DETACH) == DETACH
    assert top_detach_settings(dict(DETACH, outward_clearance_m=.12, outward_clearance_basis=B))['outward_clearance_m'] == [.12]


# -- the coarse check of a transfer line -------------------------------------------------------

def dense_fractions(a, b, resolution=.0005):
    """The samples of clearance.h checkPath on one edge."""
    d = np.abs(np.asarray(b)-np.asarray(a))
    n = 2*max(1, int(np.ceil(d.max()/resolution)), int(np.ceil(4*d.sum()/.0025)))
    return np.arange(n+1)/n


def test_coarse_states_are_samples_of_the_full_check():
    rng = np.random.default_rng(3)
    for _ in range(20):
        a, b = rng.uniform(-2, 2, 6), rng.uniform(-2, 2, 6)
        states = coarse_line_states(a, b, .0005, 24)
        f = [x for x, _ in states]
        assert len(f) == 24 and set(f) <= set(dense_fractions(a, b).tolist())
        assert min(f) > 0 and f[-1] == 1. and np.allclose(states[-1][1], b)       # no start, the end kept
        assert np.allclose([q for _, q in states], [a+x*(b-a) for x in f]) and np.ptp(np.diff(f)) < 1e-2
    assert len(coarse_line_states([0.]*6, [0.]*6, .0005, 24)) == 2                # a zero-length line: its own samples only


class CoarseFake(FakeRegionPlanner):
    """Every line is blocked on an interval of fractions; the full check walks checkPath's samples."""
    coarse_line_failure = SinglePlanner.coarse_line_failure

    def __init__(self, intervals, coarse):
        super().__init__()
        self.intervals = intervals; self.site = dict(release_region_screen_order=dict(mode='LINE_FIRST', basis=B)); self.coarse = []
        if coarse:
            self.site['transfer_line_coarse_check'] = COARSE

    def context(self, *a, **k):
        return dict(super().context(*a, **k), clearance_policy=dict(edge_resolution_rad=.0005))

    def bad(self, b, fraction):
        lo, hi = self.intervals.get(self.point_of(b), (2., 2.))
        return lo <= fraction <= hi

    def native_call(self, request, folder, name, timeout, cancelled=None, client=None):
        if 'probe_states' not in request:
            return super().native_call(request, folder, name, timeout, cancelled, client)
        self.coarse.append(name); end = request['probe_states'][-1]
        return dict(status='SUCCESS', states=[dict(valid=not self.bad(end, q[0]/end[0]), failure=dict(pair=['carton', 'part'], reason='R',
                                                                                                      surface_distance_m=.0014)) for q in request['probe_states']])

    def joint_line_check(self, context, a, b, folder, name, cancelled=None, client=None):
        self.lines.append(name)
        hit = context['stage'] == 'transfer' and any(self.bad(b, f) for f in dense_fractions(a, b))
        return dict(clear=not hit, conclusion='PASS' if not hit else 'REJECTED', failure=dict(pair=['carton', 'part']) if hit else None)


def test_coarse_check_never_changes_the_chosen_point(tmp_path):
    points = rp.region_points(RELEASE)
    narrow = (.5211, .5213)                                                       # between two coarse samples, found by the full check
    intervals = {points[0]: (.6, .7), points[1]: (.9, .95), points[2]: narrow, points[3]: (.3, .4)}
    out = {}
    for coarse in (False, True):
        fake = CoarseFake(intervals, coarse)
        seg, r = transfer(fake, tmp_path / str(coarse))
        out[coarse] = (r['release_region']['chosen']['point'], fake.planned, [t['point'] for t in r['region_tried']])
        lines = [n for n in fake.lines if 'transfer-line' in n]
        if coarse:
            # The first point goes straight to the full check; the wide hits never reach it; the narrow one and the good one do.
            assert [int(n.rsplit('-', 1)[1]) for n in fake.coarse] == [1, 2, 3, 4]
            assert [int(n.rsplit('-', 1)[1]) for n in lines] == [0, 2, 4]
            reason = r['region_tried'][1]['reason']
            assert reason.startswith('TRANSFER_LINE:') and json.loads(reason.split(':', 1)[1])['coarse'] is True
        else:
            assert not fake.coarse and len(lines) == 5
    assert out[False] == out[True] and out[True][0] == list(points[4])


def test_coarse_check_at_the_deadline_is_budget_exhaustion_not_a_rejection():
    late = dict(status='SUCCESS', states=[dict(valid=False, failure=dict(reason='NATIVE_ABSOLUTE_DEADLINE_EXPIRED'))]*24)
    fake = SimpleNamespace(native_call=lambda *a, **k: late)
    context = dict(clearance_policy=dict(edge_resolution_rad=.0005))
    with pytest.raises(PlanningBudgetExhausted, match='NATIVE_DEADLINE'):
        SinglePlanner.coarse_line_failure(fake, context, [0.]*6, [1.]*6, 24, None, 'n')
    fake.native_call = lambda *a, **k: dict(status='SUCCESS', states=[])
    with pytest.raises(RuntimeError, match='COARSE_LINE_REPLY_INVALID'):
        SinglePlanner.coarse_line_failure(fake, context, [0.]*6, [1.]*6, 24, None, 'n')


# -- the time share per carton -----------------------------------------------------------------

def two_cartons(case, monkeypatch, slow, fail=()):
    """Two cartons; the plans of those in ``slow`` take 1.5 s each and never succeed, those in ``fail`` never succeed.
    Methods are patched on the class: plan_cycle runs the task on its own copy of the planner."""
    p, obs, box, folder, calls, opts, cands = lanes_case(case, monkeypatch, count=2, lanes=1)
    other = dict(copy.deepcopy(box), id='real-observation-box-1', detection_index=1)
    searched = []; real = SinglePlanner.search_box

    def search_box(self, q, world, target, *a):
        searched.append(target['id']); opts['now'] = target['id']
        return real(self, q, world, target, *a)
    monkeypatch.setattr(type(p), 'search_box', search_box)

    def plan(r):
        if opts['now'] in slow:
            time.sleep(1.5)
        if opts['now'] in slow or opts['now'] in fail:
            return dict(status='NATIVE_PLANNING_FAILED')
    opts['plan'] = plan
    monkeypatch.setattr(type(p), 'target_world', lambda self, world, target, *a: [o for o in world if o['id'] in ('wall', target['id'])])
    return p, obs, [box, other], folder, searched


def test_second_carton_is_planned_when_the_first_uses_up_its_share(case, monkeypatch):
    p, obs, boxes, folder, searched = two_cartons(case, monkeypatch, slow={'real-observation-box-0'})
    p.site['target_time_share'] = SHARE
    ids = [b['id'] for b in boxes]
    plan = p.plan_cycle(obs, boxes, folder, deadline=time.monotonic()+6.)
    assert plan['target']['id'] == ids[1] and searched[-1] == ids[1]
    row, = plan['target_time_share']['targets']                                   # the last carton keeps all that is left
    assert row['target'] == ids[0] and row['result'] == TARGET_TIME_SHARE and 2. < row['share_s'] <= 3.
    skipped = json.loads((folder/'skipped-target-failures.json').read_text())
    assert TARGET_TIME_SHARE in json.dumps(skipped)
    assert p.deadline is None


def test_a_cut_carton_is_budget_exhaustion_never_infeasible():
    from unloading_sim.workbench.single_carton.budget import snapshot
    counts = dict(a=dict(considered=[0, 1, 2], candidates=3, screened=3, phase='PLANNING'))
    fake = SimpleNamespace(search_counts=counts, deadline=0.)
    boxes = [dict(id='a', detection_index=0)]
    cut = [dict(target='a', reason=TARGET_TIME_SHARE, unsearched=True)]
    target, = snapshot(fake, boxes, cut, None, PlanningBudgetExhausted('TARGET_TIME_SHARE'))['targets']
    assert target['status'] == 'BUDGET_EXHAUSTED_IN_PLANNING' and target['infeasible_candidates'] == 0 and target['unsearched'] == 3
    verdict = [dict(target='a', reason='TARGET_BLOCKED_X')]                       # a real verdict still concludes every candidate
    target, = snapshot(fake, boxes, verdict, None, None)['targets']
    assert target['status'] == 'TARGET_BLOCKED' and target['infeasible_candidates'] == 3


def test_frame_without_a_plan_after_a_cut_carton_ends_as_budget_exhaustion(case, monkeypatch):
    p, obs, boxes, folder, searched = two_cartons(case, monkeypatch, slow=set(), fail={'real-observation-box-1'})
    p.site['target_time_share'] = SHARE

    def cut(self, q, world, box, folder, progress, cancelled, failures, left):
        assert left == 2 and box['id'] == boxes[0]['id']
        failures.append(dict(target=box['id'], reason=TARGET_TIME_SHARE, unsearched=True))
    monkeypatch.setattr(type(p), 'share_search', cut)
    with pytest.raises(PlanningBudgetExhausted, match='TARGET_TIME_SHARE'):
        p.plan_cycle(obs, boxes, folder, deadline=time.monotonic()+60.)
    assert searched == [boxes[1]['id']]


def test_one_carton_or_no_deadline_has_no_share(case, monkeypatch):
    p, obs, boxes, folder, searched = two_cartons(case, monkeypatch, slow=set())
    p.site['target_time_share'] = SHARE
    monkeypatch.setattr(type(p), 'share_search', lambda *a: pytest.fail('no share expected'))
    plan = p.plan_cycle(obs, boxes[:1], folder, deadline=time.monotonic()+60.)
    assert 'target_time_share' not in plan


def test_other_face_of_a_cut_carton_is_not_searched_on_the_next_cartons_time():
    failures = []; said = []
    fake = SimpleNamespace(deadline=time.monotonic()+50., time_share_record=dict(share_ends=dict(a=time.monotonic()-1.), targets=[]),
                           bounded_search=lambda *a: pytest.fail('searched'))
    assert SinglePlanner.share_search(fake, None, None, dict(id='a'), None, said.append, None, failures, 2) is None
    assert failures == [dict(target='a', reason=TARGET_TIME_SHARE, unsearched=True)] and '换下一个箱子' in said[0]


# -- settings, viewer --------------------------------------------------------------------------

def test_settings_default_off_and_validated():
    assert transfer_line_coarse_check({}) is None and target_time_share({}) is None
    assert transfer_line_coarse_check(dict(transfer_line_coarse_check=COARSE)) == COARSE
    for bad in (dict(COARSE, states=4), dict(COARSE, states=24.), dict(COARSE, basis=''), dict(COARSE, mode='X'), dict(COARSE, extra=1)):
        with pytest.raises(ValueError):
            transfer_line_coarse_check(dict(transfer_line_coarse_check=bad))
    for bad in (dict(SHARE, basis=' '), dict(SHARE, mode='X'), dict(SHARE, seconds=3)):
        with pytest.raises(ValueError):
            target_time_share(dict(target_time_share=bad))


def test_config_refuses_combinations_that_would_not_apply():
    from unloading_sim.workbench.single_carton.config import issues, load
    from test_stack_closer_top_grip_20261211 import EXAMPLE
    c = load(EXAMPLE, code_defaults=False); base = set(issues(c))
    ok = dict(c, transfer_line_coarse_check=COARSE, target_time_share=SHARE, planning_deadline_s=90.)
    assert not [e for e in set(issues(ok))-base if 'transfer_line_coarse_check' in e or 'target_time_share' in e]
    assert any('需要 planning_deadline_s' in e for e in issues(dict(ok, planning_deadline_s=None)))
    assert any('target_time_share 不能与' in e for e in issues(dict(ok, fast_planning=dict(mode='FAST_THEN_FULL', basis=B))))
    grouped = dict(ok, concurrent_native_checks=dict(mode='REGION_POINT_AND_DETACH_END', basis=B))
    assert any('transfer_line_coarse_check 不能与' in e for e in issues(grouped))


def test_viewer_shows_a_line_rejected_by_the_coarse_check(tmp_path):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
    from viewer_failure_paths import failure_views
    sub = tmp_path/'box-0'; sub.mkdir()
    probes = [[f]*6 for f in (.25, .5, .75, 1.)]
    states = [dict(valid=True, failure=None), dict(valid=False, failure=dict(pair=['box', 'part'], surface_distance_m=.0014, required_pair_clearance_m=.0015)),
              dict(valid=True, failure=None), dict(valid=True, failure=None)]
    request = dict(op='validate', q_start=[0.]*6, probe_states=probes, attachment=None)
    (sub/'release-region-transfer-coarse-top_grip_front_pull-1-native.json').write_text(json.dumps(dict(request=request, result=dict(states=states))))
    passed = [dict(valid=True, failure=None)]*4
    (sub/'release-region-transfer-coarse-top_grip_front_pull-2-native.json').write_text(json.dumps(dict(request=request, result=dict(states=passed))))
    view, = failure_views(tmp_path, 'box')
    assert '顶吸外拉' in view['label'] and '1/1 个点' in view['label'] and np.allclose(view['path'][-1], [.5]*6)
