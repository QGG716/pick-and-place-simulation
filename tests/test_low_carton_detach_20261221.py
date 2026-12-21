"""Geometry and interlocks, no camera or robot sessions."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import field_layered as field, layered
from unloading_sim.workbench.single_carton.planner import SinglePlanner

SPEC=dict(mode='BASE_Z_THEN_BASE_X',max_top_m=0.,raised_top_m=.06,clearance_m=.06,basis='test')
SETTING=dict(low_carton_detach=SPEC)


def target(top):
    T=np.eye(4)
    T[:2,:2]=[[.8,-.6],[.6,.8]]
    return dict(pose=T,size_m=[.23,.16,.13],layer_measurement=dict(frame='base_link',layer='LOWER',
                top_m=top,bottom_rest_m=top-.13))


@pytest.mark.parametrize('top',[-.0401857,-.04373,-.038176,0.])
def test_z_then_x_uses_absolute_top_and_projected_envelope(top):
    profile=layered.low_detach(SETTING,target(top))
    assert profile['rise_m']==pytest.approx(.06-top)
    assert profile['extent_x_m']==pytest.approx(.23*.8+.16*.6)
    assert profile['outward_m']==pytest.approx(.23*.8+.16*.6+.06)


@pytest.mark.parametrize('top',[.11659,.12147,.1235,.25228,.35])
def test_other_rows_are_unchanged(top):
    assert layered.low_detach(SETTING,target(top)) is None


def test_disabled_or_unknown_geometry_does_not_enable_a_profile():
    assert layered.low_detach({}, {}) is None
    for change in [dict(frame='camera'),dict(layer='UPPER'),dict(bottom_rest_m=None),dict(top_m=np.nan)]:
        b=target(-.04)
        b['layer_measurement'].update(change)
        assert layered.low_detach(SETTING,b) is None


@pytest.mark.parametrize('bad',[dict(mode='X_THEN_Z'),dict(max_top_m=.2),dict(clearance_m=True),
    dict(raised_top_m=.0),dict(basis=' '),dict(unchecked=True),dict(clearance_m=np.inf)])
def test_bad_options_are_rejected(bad):
    with pytest.raises(ValueError,match='LOW_CARTON_DETACH_INVALID'):
        layered.low_detach_settings(dict(SPEC,**bad))


def test_budget_counts_only_verified_unavailable_release_and_never_extends_the_original_deadline():
    rows=[dict(index=2,rejected='REOBSERVE_BOTTOM_ENVELOPE_CONSUMES_RELEASE_GAP'),dict(index=3)]
    assert field.low_preplan_deadline((100.,2),120.,rows)==120.
    assert field.low_preplan_deadline((100.,3),120.,rows)==110.
    assert field.low_preplan_deadline((100.,3),120.,rows+rows)==110.
    assert field.low_preplan_deadline((100.,2),99.,rows)==99.
    assert field.low_preplan_deadline((100.,2),120.,[dict(index=2,rejected='OTHER')])==110.


def test_early_conditional_retry_only_in_valid_pair_and_only_once():
    p=SinglePlanner.__new__(SinglePlanner)
    p.site=dict(layered_pick=dict(mode=layered.FIELD,direct_layer_pair=True))
    p.layered_active=True
    p.conditional_layer_detach=False
    p.in_batch_preplan=True
    p.drop_obstacle=dict(field_layer_pair=True)
    assert p.can_retry_after_clearing()
    for key in ('in_batch_preplan','layered_active','conditional_layer_detach'):
        old=getattr(p,key)
        setattr(p,key,not old)
        assert not p.can_retry_after_clearing()
        setattr(p,key,old)
    p.drop_obstacle=dict(field_layer_pair=False)
    assert not p.can_retry_after_clearing()


def test_base_axis_goals_do_not_follow_the_slanted_carton_or_camera():
    class ReachedBothGoals(Exception):
        pass
    p=SinglePlanner.__new__(SinglePlanner)
    T=np.eye(4)
    T[:2,:2]=[[0.,-1.],[1.,0.]]
    p.coordinate_model=NS(world_from_base=T,tcp=lambda q:q)
    p.context=lambda *args: {}
    goals=[]
    def capture(context,goal,stage,scale,sub,progress,linear,cancelled,record):
        assert stage=='detach' and linear
        goals.append(goal)
        if len(goals)==2:
            raise ReachedBothGoals
        return dict(prepared=dict(points=[dict(q=goal)]))
    box=target(-.04)
    profile=layered.low_detach(SETTING,box)
    start=box['pose'].copy()
    r=dict(qc=[],attachment={},original=[],actual=start)
    with pytest.raises(ReachedBothGoals):
        p.plan_corner_detach(r,[],box,{},profile,1.,None,lambda msg:None,None,capture)
    np.testing.assert_allclose(goals[0][:3,3]-start[:3,3],[0.,0.,.1])
    np.testing.assert_allclose(goals[1][:3,3]-goals[0][:3,3],[0.,profile['outward_m'],0.])
    for goal in goals:
        np.testing.assert_array_equal(goal[:3,:3],start[:3,:3])
