"""Task P2-6 (2026-12-02): the loaded-return layout-clearance fallback and the
outer replan loop are bounded. Test doubles only (no native worker)."""
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.planner import SinglePlanner, SegmentRejected
from test_loaded_return_via_first_20261201 import EXAMPLE, RELEASE, QE, VIA, _chain

AUDIT = SegmentRejected('return', "return:SENT_PATH_REJECTED:{'pair': ['box', 'layout_part_072']}")


def stub(verdicts):
    """Every step plans; the layout verdict per step kind is ``verdicts``."""
    c = load(EXAMPLE)
    calls = []

    def plan(context, goal, stage, *a, via=None, **k):
        kind = 'OMPL' if k.get('ompl_only') else ('VIA' if via is not None else 'DIRECT')
        if stage == 'return':
            calls.append(kind)
        end = list(QE) if stage == 'detach' else list(goal)
        return dict(prepared=dict(points=[dict(q=list(QE)), dict(q=end)]), kind=kind,
                    planner=dict(pipeline_id='ompl' if kind == 'OMPL' else 'pilz_industrial_motion_planner'))

    def layout(returning, *a):
        status = verdicts[returning['kind']]
        returning['planner']['loaded_payload_layout_clearance'] = dict(status=status)
        return dict(status=status)
    s = SimpleNamespace(site=dict(loaded_return_retry=c['loaded_return_retry']), cycle_policy=None,
                        release_policy=dict(mode='TOOL_DOWN_SAME_POSITION'), posture_policy=None,
                        context=lambda *a, **k: {}, allowed_detach_goals=lambda *a: [('OUTWARD', np.eye(4))],
                        check_payload_layout_clearance=layout, payload_layout_policy=dict(preferred_m=.02, minimum_m=.01),
                        release_pose=lambda q: np.asarray(RELEASE), detach_supports=lambda *a: [],
                        next_release=lambda *a, **k: False, return_via=lambda *a, **k: [list(RELEASE)],
                        return_retry_via=lambda *a, **k: [list(VIA)])
    reuse = dict(approach=dict(done=True), known=None, qpre=[0.]*6, contact={}, qc=[0.]*6, actual=np.eye(4), seal={},
                 attachment=np.eye(4), release={}, original=[], rejected=[], q_release=list(RELEASE))
    return s, plan, reuse, calls


def fallback_used(out):
    return out['returning']['planner']['loaded_payload_layout_clearance'].get('used_as', '').startswith('MINIMUM_FALLBACK')


def test_fallback_always_rejected_by_the_audit_ends_in_finitely_many_steps():
    s, plan, reuse, calls = stub(dict(VIA='MINIMUM_ONLY', DIRECT='MINIMUM_ONLY', OMPL='BELOW_MINIMUM'))
    used = []
    with pytest.raises(SegmentRejected) as error:
        for _ in range(10):
            out = _chain(s, plan, reuse)
            assert fallback_used(out)
            used.append((out['returning']['kind'], out['return_step']['k']))
            reuse = SinglePlanner.replan_after(s, out, AUDIT)          # the audit rejects the fallback every time
    assert 'ALL_PROFILES_REJECTED' in str(error.value)
    assert used == [('VIA', 0), ('DIRECT', 1)]                       # never back to a rejected step


def test_kept_fallback_is_used_after_a_later_step_is_rejected_by_the_audit():
    s, plan, reuse, calls = stub(dict(VIA='MINIMUM_ONLY', DIRECT='PREFERRED', OMPL='BELOW_MINIMUM'))
    out = _chain(s, plan, reuse)
    assert out['returning']['kind'] == 'DIRECT' and not fallback_used(out)
    reuse = SinglePlanner.replan_after(s, out, AUDIT)                  # DIRECT rejected by the sent-path audit
    out = _chain(s, plan, reuse)
    assert out['returning']['kind'] == 'VIA' and fallback_used(out)    # the VIA path found before is kept
    assert out['return_step']['k'] == 0 and 1 in out['return_step']['audit_rejected']
    assert calls == ['VIA', 'DIRECT', 'OMPL']                           # DIRECT is not planned again


def test_outer_replan_loop_is_bounded():
    planned = dict(rejected=[], profile='OUTWARD')
    s = SimpleNamespace(plan_candidate_segments=lambda *a, **k: dict(planned),
                        verify_candidate=lambda *a, **k: (_ for _ in ()).throw(AUDIT),
                        replan_after=lambda p, e: dict(p), replan_limit=lambda: 5)
    s.check_replans = lambda count, error: SinglePlanner.check_replans(s, count, error)
    with pytest.raises(SegmentRejected) as error:
        SinglePlanner.plan_candidate(s, [0.]*6, [], {}, {}, None, {})
    assert 'REPLAN_LIMIT_EXCEEDED' in str(error.value) and '上限 5' in str(error.value)


def test_replan_limit_is_finite_and_covers_steps_times_profiles():
    c = load(EXAMPLE)
    s = SimpleNamespace(site=c, release_policy=None, cycle_policy=None)
    limit = SinglePlanner.replan_limit(s)
    assert 3 * 2 <= limit < 100000
