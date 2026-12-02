"""Loaded return order VIA_THEN_DIRECT_THEN_OMPL (user decision 2026-12-01 "按建议改").

Field records of 11-30 / 12-01: the direct Pilz loaded return failed 25 of 25
times (1.49-1.50 mm to the carton below, 1.5 mm required), the mirrored vias
solved all 13 returns of 12-01, and the above-release, lane-centre and lift
options never solved one. The mirrored vias are tried first (then the point
above the release, kept because the release at the start J1 needs it), then the
direct return, then OMPL with the same goal; lane-centre and lift are off.
"""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton.config import load, issues
from unloading_sim.workbench.single_carton.planner import (SinglePlanner, SegmentRejected, loaded_return_order,
                                                            return_lift_enabled, return_above_release_enabled,
                                                            return_centre_via_enabled)

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT/'configs/workbench/single_carton.example.json'
RELEASE = list(np.radians([71.8, 29.2, -111.3, -7.8, -90.0, 88.0]))
QE = list(np.radians([18.4, -12.0, -88.0, 10.5, 75.0, 90.0]))
VIA = list(np.radians([30., 20., -100., 0., 90., 0.]))


def test_code_default_order_and_switches():
    c = load(EXAMPLE)
    assert c['loaded_return_retry']['mode'] == 'VIA_THEN_DIRECT_THEN_OMPL' and issues(c) == []
    assert loaded_return_order(c) == ('VIA', 'DIRECT', 'OMPL')
    assert not return_lift_enabled(c) and not return_centre_via_enabled(c)
    assert return_above_release_enabled(c)          # kept: release at the start J1 needs it (2026-12-01)
    assert [e for e in issues(dict(c, loaded_return_retry=dict(mode='VIA_THEN_DIRECT_THEN_OMPL'))) if 'loaded_return_retry' in e]
    assert [e for e in issues(dict(c, planning_module='NATIVE')) if 'loaded_return_retry' in e]
    assert loaded_return_order(dict(loaded_return_retry=dict(mode='DISABLED'))) is None


def test_retry_via_runs_the_mirrored_vias_then_above_release_by_default():
    c = load(EXAMPLE)
    order = []
    stub = SimpleNamespace(site=c, return_via=lambda *a, **k: order.append('MIRRORED') or None,
                           return_above_release=lambda *a, **k: order.append('ABOVE') or None,
                           return_centre_via=lambda *a, **k: order.append('CENTRE'),
                           limits=SimpleNamespace(arrays=lambda: order.append('LIFT')))
    assert SinglePlanner.return_retry_via(stub, {}, [0.]*6, [0.]*6, Path('.'), world=['W']) is None
    assert order == ['MIRRORED', 'ABOVE']           # no lane centre, no lift


def _stub(site, fail, vias=True, next_release=False):
    calls = []

    def plan(context, goal, stage, *a, via=None, **k):
        kind = 'OMPL' if k.get('ompl_only') else ('VIA' if via is not None else 'DIRECT')
        if stage == 'return':
            calls.append((kind, k.get('record')))
            if kind in fail:
                raise SegmentRejected('return', f'return:SENT_PATH_REJECTED:{kind}')
        end = list(QE) if stage == 'detach' else list(goal)
        return dict(prepared=dict(points=[dict(q=list(QE)), dict(q=end)]),
                    planner=dict(pipeline_id='ompl' if kind == 'OMPL' else 'pilz_industrial_motion_planner'))
    screened = []
    stub = SimpleNamespace(site=site, cycle_policy=None, release_policy=dict(mode='TOOL_DOWN_SAME_POSITION'), posture_policy=None,
                           context=lambda *a, **k: {}, allowed_detach_goals=lambda *a: [('OUTWARD', np.eye(4))],
                           check_payload_layout_clearance=lambda *a: None,
                           release_pose=lambda q: np.asarray(RELEASE), detach_supports=lambda *a: [],
                           next_release=lambda *a, **k: next_release,
                           return_via=lambda *a, **k: calls.append(('MIRROR_UPFRONT', None)) or [list(RELEASE)],
                           return_retry_via=lambda *a, **k: screened.append(a[-1] if a else None) or ([list(VIA)] if vias else None))
    reuse = dict(approach=dict(done=True), known=None, qpre=[0.]*6, contact={}, qc=[0.]*6, actual=np.eye(4), seal={},
                 attachment=np.eye(4), release={}, original=[], rejected=[], q_release=list(RELEASE))
    return stub, plan, reuse, calls, screened


def _chain(stub, plan, reuse):
    return SinglePlanner._plan_candidate_chain(stub, RELEASE, [], {}, {}, None, dict(screen={}), lambda *_: None, None, [None],
                                               reuse, False, None, None, plan, None, 1.0, np.eye(4), [], None)


@pytest.mark.parametrize('fail,vias,used,expected', [
    ((), True, 'MIRRORED_VIA_POINTS', [('VIA', 'return-retry-via')]),
    (('VIA',), True, 'DIRECT_PILZ', [('VIA', 'return-retry-via'), ('DIRECT', None)]),
    ((), False, 'DIRECT_PILZ', [('DIRECT', None)]),
    (('DIRECT',), False, 'OMPL_SAME_GOAL', [('DIRECT', None), ('OMPL', 'return-retry-ompl')]),
    (('VIA', 'DIRECT'), True, 'OMPL_SAME_GOAL', [('VIA', 'return-retry-via'), ('DIRECT', None), ('OMPL', 'return-retry-ompl')]),
])
def test_mirrored_vias_first_then_direct_then_ompl(fail, vias, used, expected):
    c = load(EXAMPLE)
    stub, plan, reuse, calls, screened = _stub(dict(loaded_return_retry=c['loaded_return_retry']), fail, vias)
    out = _chain(stub, plan, reuse)
    assert calls == expected and len(screened) == 1                     # vias screened once, no upfront mirror
    retry = out['returning']['planner']['loaded_return_retry']
    assert retry['planner'] == used and retry['order'] == ['VIA', 'DIRECT', 'OMPL']
    steps = [f['step'] for f in retry['failures']]
    assert steps == ['VIA', 'DIRECT'][:len(expected)-1+(0 if vias else 1)]   # no clear via counts as the VIA step
    if not vias:
        assert 'NO_CLEAR_VIA_OPTION' in retry['failures'][0]['after']
    assert (retry['after'] is None) == ('DIRECT' not in steps and not retry['failures'])


def test_all_steps_failing_moves_on_to_the_next_release_then_rejects_the_profile():
    c = load(EXAMPLE)
    stub, plan, reuse, calls, _ = _stub(dict(loaded_return_retry=c['loaded_return_retry']), ('VIA', 'DIRECT', 'OMPL'))
    with pytest.raises(SegmentRejected) as e:
        _chain(stub, plan, reuse)
    assert e.value.stage == 'detach' and 'ALL_PROFILES_REJECTED' in str(e.value)
    assert [k for k, _ in calls] == ['VIA', 'DIRECT', 'OMPL']


def test_audit_rejection_advances_the_step_then_switches_the_release():
    c = load(EXAMPLE)
    stub = SimpleNamespace(site=dict(loaded_return_retry=c['loaded_return_retry']))
    error = SegmentRejected('return', "return:SENT_PATH_REJECTED:{'pair': ['box', 'rgbd_resting_support_2']}")
    planned = dict(rejected=[], profile='OUTWARD', release_queue=[dict(q=[0.]*6)],
                   returning=dict(planner=dict(pipeline_id='pilz_industrial_motion_planner')))
    first = SinglePlanner.replan_after(stub, planned, error)
    assert first['return_step']['k'] == 1 and first['return_step']['failures'][0]['step'] == 'VIA' and first['rejected'] == []
    second = SinglePlanner.replan_after(stub, first, error)
    assert second['return_step']['k'] == 2 and [f['step'] for f in second['return_step']['failures']] == ['VIA', 'DIRECT']
    third = SinglePlanner.replan_after(stub, second, error)
    assert third['switch_release'].startswith('return:') and 'return_step' not in third and third['rejected'] == []
    # Another profile starts from the vias again.
    from unloading_sim.workbench.single_carton.planner import return_step
    assert return_step(second, 'DOWNWARD', ('VIA', 'DIRECT', 'OMPL')) == (0, 'VIA')


def test_approach_is_planned_beside_the_via_screen():
    import threading
    c = load(EXAMPLE)
    stub, plan, reuse, calls, screened = _stub(dict(loaded_return_retry=c['loaded_return_retry']), ())
    started, release = threading.Event(), threading.Event()
    approached = []

    def plan_with_approach(context, goal, stage, *a, **k):
        if stage == 'approach':
            started.set(); approached.append(k.get('via')); assert release.wait(5)
        return plan(context, goal, stage, *a, **k)

    def screen(*a, **k):
        assert started.wait(5)              # the approach is already being planned
        screened.append(a[6]); release.set()   # (context, qe, goal, folder, cancelled, record, client)
        return [list(VIA)]
    stub.return_retry_via = screen
    reuse = dict(reuse, approach=None, known=[0.]*6, qpre=[0.]*6)
    out = SinglePlanner._plan_candidate_chain(stub, RELEASE, [], {}, {}, None, dict(screen={}), lambda *_: None, None, ['A', 'B'],
                                              reuse, False, 'A', 'B', plan_with_approach, None, 1.0, np.eye(4), [], None)
    assert approached == [None] and screened == ['B'] and out['approach'] is not None
    assert calls == [('VIA', 'return-retry-via')]
