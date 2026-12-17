"""User 2026-12-17 "用a": approach J1 first through a blended via, never a stop at the via (via_blend.without_blend NOT_USED)."""
import pytest

from unloading_sim.workbench.single_carton import via_blend
from unloading_sim.workbench.single_carton.planner import SinglePlanner


def test_without_blend_setting():
    assert via_blend.policy({}) is None
    on = dict(mode='BLEND_THROUGH_VIAS')
    assert via_blend.policy(dict(via_blend=on))['without_blend'] == 'JOIN_AT_REST'
    assert via_blend.policy(dict(via_blend=dict(on, without_blend='NOT_USED', basis='x')))['without_blend'] == 'NOT_USED'
    for bad in (dict(on, without_blend='STOP'), dict(on, extra=1)):
        with pytest.raises(ValueError, match='VIA_BLEND_INVALID'):
            via_blend.policy(dict(via_blend=bad))


def _planner(without):
    p = SinglePlanner.__new__(SinglePlanner)
    p.site = dict(via_blend=dict(mode='BLEND_THROUGH_VIAS', without_blend=without))
    p.plan_request = lambda context, goal, linear: dict(context, q_goal=list(goal))
    p.native_call = lambda leg, *a, **k: dict(status='SUCCESS', native_output_status='PASS',
                                               points=[dict(q=leg['q_start'], t=0.), dict(q=leg['q_goal'], t=1.)])
    p.blend_via_path = lambda *a, **k: None
    return p


def test_no_blend_drops_the_via_path_instead_of_stopping():
    ctx = dict(q_start=[0.] * 6); via = [.5] + [0.] * 5; goal = [1.] * 6
    assert _planner('NOT_USED').plan_via(ctx, goal, via, {}, None, 'approach', lambda s: None) is None
    joined = _planner('JOIN_AT_REST').plan_via(ctx, goal, via, {}, None, 'approach', lambda s: None)
    assert [p['q'] for p in joined['points']] == [[0.] * 6, via, goal]
