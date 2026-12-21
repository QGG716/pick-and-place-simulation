import numpy as np
import pytest
from unloading_sim.workbench.single_carton import layered_job as job, loaded_merge as lm, layered_direct as direct
from test_layered_third_round_20261220 import setup
from test_layered_pick_20261219 import tool, topology, touch_search
from unloading_sim.workbench.single_carton import geometry as geo


@pytest.mark.parametrize('extra,passed',[(.041285,False),(.011583,True)])
def test_landing_uses_padded_height_once_and_the_observed_lip_plane(extra,passed):
    T=np.eye(4)
    T[2,3]=.25
    b=dict(grip_face='top',measured_box=dict(pose=T,size_m=[.22,.16,.125]),
           pose=T.copy(),size_m=[.23,.18,.125+extra+.004],
           faces=[dict(observed=True,center_m=[0,0,.3125],normal=[0,0,1])])
    b['pose'][2,3]+=(.004-extra)/2
    margin=job.release_margin(b,.005,.0015)
    assert margin['remaining_m']==pytest.approx(.05-extra-.005-.0015)
    lip=job.landed_top_margin(b,margin)
    assert lip['predicted_lip_gap_m']==pytest.approx(.05-extra-.005-.004)
    assert (lip['remaining_m']>=0)==passed
    b['faces'][0]['observed']=False
    assert job.landed_top_margin(b,margin) is None


@pytest.mark.parametrize('sign',[1,-1])
def test_top_roll_stays_monotone_and_does_not_change_other_joints(sign):
    a=np.arange(6)*.04
    b=a+np.array([.2,.5,-.3,.9,.2,sign*1.6])
    step=np.deg2rad(.05)
    path=lm.top_transfer(a,b,step)
    ordinary=np.linspace(a,b,len(path))
    assert np.allclose(path[[0,-1]],[a,b])
    assert np.allclose(path[:,:5],ordinary[:,:5])
    assert np.max(abs(np.diff(path,axis=0)))<=step
    assert np.min(np.diff(path[:,5])*sign)>0
    assert np.max((path[:,5]-ordinary[:,5])*sign)>.30
    box=dict(grip_face='top',centerline_front_backup=True)
    assert lm.lead_enabled(box,'TOP_GRIP_FRONT_PULL',dict(top_transfer_lead=True))
    assert not lm.lead_enabled(box,'TOP_GRIP_FRONT_PULL',{})
    assert not lm.lead_enabled(box,'TOP_GRIP_FRONT_PULL_060MM',dict(top_transfer_lead=True))


def test_reachable_region_uses_one_pose_and_reserves_front(monkeypatch):
    box,p,_=setup()
    box['centerline_front_backup']=True
    box['grip_face']='top'
    p.site=dict(layered_pick=dict(strict_pose_budget=True,refine_top_reach=True,compact_candidates=True,
                                 reachable_top_first=True,top_transfer_lead=True))
    ctx=direct.context(p,box,None)
    monkeypatch.setattr(direct,'elbow_disks',lambda *a:[(np.zeros(2),1.)])
    raw=direct.row_interval
    def clip(lo,hi,across,disks):
        # Only off-centre row groups fit the synthetic approach cross-section.
        if np.all(lo<=0) and np.all(hi>=0):
            return None
        return raw(lo,hi,across,disks)
    monkeypatch.setattr(direct,'row_interval',clip)
    def generate():
        return list(geo.contact_candidates(box,tool(),topology(),touch_search(min_sealing_cups=1),
                    layered_start=(np.eye(4),0,(-3.,3.)),layered_direct=ctx))
    generate()
    data=ctx['data']
    assert data['geometry_work']['top_regions']['nominal_seals']>=1
    assert len(data['candidates'])==1 and data['candidates'][0]['basis']=='ELBOW_CHORD_REGION'
    assert generate()==[]
    assert data['geometry_work']['reach_checks']==1
    assert data['events'][-1]['event']=='RESERVE_FRONT'


def test_retreat_order_only_for_previous_landing_collision():
    from unloading_sim.workbench.single_carton.planner import landing_escape_needed
    site=dict(layered_pick=dict(landing_escape_first=True))
    box=dict(centerline_front_backup=True,grip_face='top')
    conflict=dict(failure=dict(pair=['part_024_lip','previous-release-head']))
    assert landing_escape_needed(site,box,conflict)
    assert not landing_escape_needed({},box,conflict)
    assert not landing_escape_needed(site,box,dict(failure=None))
    assert not landing_escape_needed(site,dict(box,grip_face='front'),conflict)
    assert not landing_escape_needed(site,box,dict(failure=dict(pair=['link_5','layout_part_072'])))


@pytest.mark.parametrize('reject,cancel',[(False,False),(True,False),(False,True)])
def test_landing_via_checks_cover_both_legs_and_propagate_errors(reject,cancel):
    from types import SimpleNamespace
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    q,via,goal=np.zeros(6),np.ones(6),np.arange(6.)-3
    workers=list(range(6))
    seen={}
    def check(context,a,b,folder,tag,cancelled,worker):
        assert context=='occupied' and cancelled is marker
        seen[worker]=(a,b)
        if cancel and worker==1:raise ValueError('CANCELLED')
        if reject and worker in (1,3):
            return dict(clear=False,failure=dict(fraction=.5,pair=['lip','previous-release-head']))
        return dict(clear=True,failure=None)
    marker=object()
    planner=SimpleNamespace(context=lambda *args:'occupied',joint_line_check=check)
    args=(planner,q,via,goal,[],{},None,None,'test',marker,workers)
    if cancel:
        with pytest.raises(ValueError,match='CANCELLED'):SinglePlanner.landing_via_checks(*args)
        return
    first,second=SinglePlanner.landing_via_checks(*args)
    assert first['clear']!=reject and second['clear']
    if reject:assert first['failure']['fraction']==pytest.approx(.375)
    for i in range(5):np.testing.assert_array_equal(seen[i][1],seen[i+1][0])
    np.testing.assert_array_equal(seen[0][0],q)
    np.testing.assert_array_equal(seen[3][1],via)
    np.testing.assert_array_equal(seen[5][1],goal)
