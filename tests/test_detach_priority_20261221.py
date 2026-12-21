"""Only measured successful choices may reorder current goals."""
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import detach_priority as dp
from unloading_sim.workbench.single_carton.layered import LOW_DETACH, FIELD

REFS=json.loads((Path(__file__).resolve().parents[1]/'docs/evidence/20261221_priority/references.json').read_text())


def box_for(ref):
    pose=np.eye(4)
    pose[:3,3]=ref['center_m']
    return dict(grip_face='top', id='fresh', detection_index=100,
                measured_box=dict(pose=pose, size_m=list(ref['size_m'])),
                layer_measurement=dict(top_m=ref['top_m'], frame='base_link',
                                       bottom_rest_m=ref['top_m']-.16,layer='LOWER'))


def test_promotes_newly_computed_goal_and_preserves_every_fallback():
    row=REFS[0]
    box=box_for(row)
    box['measured_box']['pose'][1,3]+=.01
    new_goal=object()
    goals=[('TOP_GRIP_FRONT_PULL',object()),(dp.SHORT,new_goal),('OUTWARD',object())]
    original=goals.copy()
    result=dp.promote(REFS,goals,box,np.radians(row['contact_deg'])+.01,False)
    assert result['previous_rank']==2
    assert goals==[original[1],original[0],original[2]] and goals[0][1] is new_goal


@pytest.mark.parametrize('change',['location','size','top','pose','front','layer','missing','ambiguous','frame','bottom'])
def test_mismatch_preserves_order(change):
    ref=REFS[0]
    box=box_for(ref)
    q=np.radians(ref['contact_deg'])
    profiles=[('TOP_GRIP_FRONT_PULL',object()),(dp.SHORT,object())]
    if change=='location':box['measured_box']['pose'][1,3]+=.12
    if change=='size':box['measured_box']['size_m'][2]+=.03
    if change=='top':box['layer_measurement']['top_m']+=.10
    if change=='pose':q[5]+=np.pi
    if change=='front':box['grip_face']='front'
    if change=='layer':box['layer_measurement']['layer']='UPPER'
    if change=='missing':profiles.pop()
    if change=='frame':box['layer_measurement']['frame']='camera'
    if change=='bottom':box['layer_measurement']['bottom_rest_m']=None
    refs=REFS+[ref] if change=='ambiguous' else REFS
    original=profiles.copy()
    assert dp.promote(refs,profiles,box,q,False) is None
    assert profiles==original


@pytest.mark.parametrize('row',REFS[1:])
def test_low_profile_requires_current_profile_and_matching_landing_context(row):
    q=np.radians(row['contact_deg'])
    goals=[(LOW_DETACH,object()),(dp.SHORT,object())]
    previous=row['wait_for_landing']
    assert dp.promote(REFS,goals,box_for(row),q,previous)['previous_rank']==1
    if previous:
        assert dp.promote(REFS,goals,box_for(row),q,False) is None
    assert dp.promote(REFS,goals[1:],box_for(row),q,previous) is None


def test_only_complete_plans_are_references():
    dp.validate(dict(mode=FIELD,low_carton_detach=True,measured_detach_priority=REFS))
    assert len(REFS)==3 and not any('左箱' in r['source'] for r in REFS)


@pytest.mark.parametrize('edit',[dict(profile='BYPASS'),dict(top_m=True),dict(top_m=float('nan')),
    dict(contact_deg=[1,2]),dict(size_m=[1,0,1]),dict(wait_for_landing=True),dict(permit=1)])
def test_bad_refs_fail_configuration(edit):
    with pytest.raises(ValueError,match='INVALID_DETACH_REFERENCE'):
        dp.validate(dict(mode=FIELD,low_carton_detach=True,measured_detach_priority=[dict(REFS[0],**edit)]))


@pytest.mark.parametrize('stage,pair,want',[
    ('detach',['box','last'],True),('detach',['last','box'],True),('detach',['box','last2'],False),
    ('detach',['link_2','last'],False),('return',['box','last'],False),('detach',[],False)])
def test_only_the_current_exact_carton_pair_can_reuse_knots(stage,pair,want):
    failure=SimpleNamespace(stage=stage,native_result=dict(path_failure=dict(pair=pair)))
    assert dp.landing_conflict(failure,'box','last') is want


def test_reaudit_has_fresh_identity_and_context_and_no_old_result():
    old=dict(stage='detach',context={'world':['last']},record='detach-zx',prepared=object(),
             planner={},native_result={'points':[]},low_carton_detach={},evidence={'sent_path_collision':'FAIL'})
    fresh={'world':[]}
    new=dp.fresh_check(old,fresh)
    assert new is not old and new['record']!=old['record'] and 'evidence' not in new
    assert new['context'] is fresh and old['context']['world']==['last']
    assert new['prepared'] is old['prepared'] and new['native_result'] is old['native_result']
    assert new['planner']['same_candidate_reaudit'] and not old['planner']


def test_fourth_right_from_another_observation_as_a_successor():
    row=REFS[0]
    box=box_for(row)
    # Saved task 666c7ae6, a different detection and start at the middle release.
    box['measured_box']['pose'][:3,3]=[-.637868,.006242,.045286]
    box['measured_box']['size_m']=[.222072,.133466,.158155]
    box['layer_measurement']['top_m']=.124359
    q=np.radians([-7.301,-40.227,-52.896,2.564,90.221,-97.182])
    goals=[('TOP_GRIP_FRONT_PULL',object()),(dp.SHORT,object())]
    hit=dp.promote(REFS,goals,box,q,True)
    assert hit['profile']==dp.SHORT and not hit['wait_for_landing']
    assert goals[0][0]==dp.SHORT
