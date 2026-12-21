"""Wrist choices are branch-local preferences; no historical plan is trusted."""
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest

from test_layered_pick_20261219 import mock_search
from unloading_sim.workbench.single_carton import wrist_priority as wp, layered_direct as direct, pipeline

REFS=json.loads((Path(__file__).resolve().parents[1]/'docs/evidence/20261221_wrist/references.json').read_text())


def fixture():
    ref=REFS[0]
    pose=np.eye(4)
    pose[:3,3]=ref['center_m']
    b=dict(id='different',grip_face='front',pose=pose,size_m=[.105,.130,.207],
           layer_measurement=dict(layer='UPPER',top_m=ref['top_m'],bottom_rest_m=.2,bottom_source='MEASURED_CORNERS',frame='base_link'),
           measured_box=dict(pose=pose,size_m=ref['size_m']))
    c=dict(contact_search=dict(single_contact=dict(long_side_toward='+Z')),
           active_ids=list(range(9)),face=dict(normal=[0,0,1]))
    return ref,b,c,np.radians(ref['contact_deg'])


@pytest.mark.parametrize('case',['match','none','ambiguous','missing','invalid','lower','top','neutral','changed','partial','source','nan_start'])
def test_match(case):
    ref,b,_,q=fixture()
    refs=REFS
    if case=='none':b['measured_box']['pose'][0,3]+=.03
    if case=='ambiguous':refs=refs+[ref]
    if case=='missing':b['layer_measurement'].pop('bottom_rest_m')
    if case=='invalid':b['layer_measurement']['bottom_rest_m']=float('nan')
    if case=='lower':b['layer_measurement']['layer']='LOWER'
    if case=='top':b['grip_face']='top'
    if case=='neutral':q[4]=.001
    if case=='changed':q[4]*=-1
    if case=='source':b['layer_measurement'].pop('bottom_source')
    if case=='nan_start':q[0]=float('nan')
    if case=='partial':b.pop('measured_box')
    assert wp.match(refs,b,q)==(ref if case=='match' else None)


@pytest.mark.parametrize('case',['ok','pre','changed','wrong_sign','fewer','disabled','clearance'])
def test_branch_and_fallback(case):
    ref,b,c,q=fixture()
    c['face']['normal']=[1,0,0]
    site=dict(layered_pick={wp.KEY:REFS},detach_outward_clearance_m=[.06])
    actual=np.eye(4)
    original=('OUTWARD',object())
    profiles=[original]
    before=q.copy()
    after=q.copy()
    if case=='pre':before[0]+=.2
    if case=='changed':after[2]-=.3
    if case=='wrong_sign':c['contact_search']['single_contact']['long_side_toward']='-Z'
    if case=='fewer':c['active_ids'].pop()
    if case=='disabled':site['layered_pick'].clear()
    if case=='clearance':site['detach_outward_clearance_m']=[.02]
    info=wp.promote(site,profiles,q,b,c,dict(contact_q=before),after,actual)
    assert profiles[-1] is original and len(profiles)==1+(case=='ok')
    if case=='ok':
        assert profiles[0][0]==wp.HIGH and info['applied']
        assert np.allclose(profiles[0][1][:3,3],[.267,0,.09])
        assert np.allclose(info['goal'],profiles[0][1])
    else:assert not info or not info['applied']


def test_unsigned_z_is_not_equivalent_or_a_shortest_angle():
    r=REFS[1]
    q=np.radians(r['contact_deg'])
    c=dict(contact_search=dict(single_contact=dict(long_side_toward='-Z')),active_ids=list(range(9)))
    assert not wp.branch(r,c,q)
    start=q.copy()
    start[5]-=np.deg2rad(178.25)
    assert wp.risk(start,q)['reason']=='J6_LARGE_TRAVEL'
    q[5]=np.radians(170)
    start[5]=-q[5]
    assert wp.risk(start,q)['wrist_deg'][2]==pytest.approx(340)
    with pytest.raises(ValueError):wp.validate({wp.KEY:[dict(r,axis='Z')]})
    with pytest.raises(ValueError):wp.validate({wp.KEY:[dict(r,trajectory=[])]})


@pytest.mark.parametrize('case',['second','only_flip','pending','cancel','disabled','changed_frame'])
def test_restore_only_untried_branches(monkeypatch,tmp_path,case):
    p,events,_=mock_search(monkeypatch)
    p.direct_observation_id='a'
    p.coordinate_model=SimpleNamespace(tool=SimpleNamespace(matrix=np.eye(4)))
    p.site['layered_pick']=dict(wrist_across_poses=case!='disabled',compact_candidates=True)
    box=dict(id='b',layered_points=[],grip_face='front',layer_measurement=dict(layer='UPPER'),pose=np.eye(4))
    q=np.array([0.,0.,0.,0.,1.,0.])
    data=direct.context(p,box,None)['data']
    def candidates():
        for i in range(2):
            row=dict(face='front',index=i,slot=i,screen='NOT_STARTED')
            data['candidates'].append(row)
            yield row,dict(id=i,active_ids=list(range(9)),tcp_pose=np.eye(4))
    def screen(q,w,b,c,*args):
        i=c['id']
        events.append(('screen',i))
        goal=q if i or case=='pending' else -q
        return dict(screen=dict(conclusion='CLEAR',approach_q=goal,contact_q=goal,
                                pending_branches=[-q] if not i and case=='pending' else []))
    def check(*args,branches_override=None,**kw):
        events.append(('alt',0))
        return dict(conclusion='CLEAR',approach_q=branches_override[0],contact_q=branches_override[0])
    p.endpoint_precheck=check
    p.screen_candidate=screen
    def full(planner,q,w,b,rows,*args):
        i,_,_,screened=rows[0]
        flip=screened['screen']['approach_q'][4]<0
        events.append(('full',i,flip))
        if case=='changed_frame':p.direct_observation_id='b'
        return dict(index=i) if flip or case in ('second','cancel') else None
    monkeypatch.setattr(pipeline,'pipelined_candidates',full)
    def run():
        return direct.search(p,q,[],box,candidates(),tmp_path,None,
                             lambda:case=='cancel' and ('screen',0) in events,[])
    if case in ('cancel','changed_frame'):
        with pytest.raises((ValueError,RuntimeError),match='CANCELLED|STALE'):run()
        assert ('full',0,True) not in events
        return
    assert run()['index']==int(case=='second')
    assert len(set(data['planning_order']))==len(data['planning_order'])<=2
    assert events.count(('screen',0))==1
    fulls=[x[1:] for x in events if x[0]=='full']
    assert fulls=={'second':[(1,False)],'only_flip':[(1,False),(0,True)],
                   'pending':[(0,False),(1,False),(0,True)],'disabled':[(0,True)]}[case]
