"""Offline policy, budget, lift interlocks and release geometry. No robot/board transport."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from test_base_shift_top_touch_20261212 import rebound, touch_search
from test_stack_closer_top_grip_20261211 import front_box, top_samples, tool, topology, R_FRONT, pose
from unloading_sim.workbench.single_carton import (geometry, holding_capacity, layered as lp,
    layered_job as job, layered_lift as ll, layered_release as lr, lift, pipeline, release_pose as rp)
from unloading_sim.workbench.single_carton.planner import PlanningBudgetExhausted, TargetBlocked
from unloading_sim.workbench.single_carton.runtime import TaskManager


@pytest.mark.parametrize('mm,layer',[(329,'LOWER'),(330,'UPPER'),(331,'UPPER')])
def test_frozen_tilted_height_before_rebinding(mm,layer):
    box=front_box()
    plane=box['observed_plane_models'][1]
    plane.update(center_m=[-.716,.063,mm/1000], normal=[.01,0,np.sqrt(.9999)])
    z=lp.measure(box,.33)
    assert z['layer']==layer and z['top_m']==pytest.approx(mm/1000)
    assert z['bottom_rest_m']==pytest.approx(.130)
    # No layer index or envelope height participates.
    box.update(remaining_layers=1,corners_m=[[0,0,5]]*8)
    assert lp.measure(box,.33)==z


def test_missing_top_plane_or_measured_box_never_estimated_from_envelope():
    b=front_box()
    b['observed_plane_models'].pop()
    assert lp.measure(b,.33)['source']=='MEASURED_BOX_HIGHEST_CORNER'
    p,v=top_samples(b)
    faces,data=lp.bind(b,dict(upper_from_m=.33,rebound_face_envelope=None),p,v,v)
    assert [x['grip_face'] for x in faces]==['front']
    assert 'NO_MEASURED_TOP_PLANE' in data['bindings']['top']['reason']
    del b['measured_box']
    with pytest.raises(ValueError,match='HEIGHT_UNAVAILABLE'):
        lp.measure(b,.33)


def test_binding_is_one_way_and_never_reclassifies_after_face_change():
    b=front_box()
    p,v=top_samples(b)
    settings=dict(upper_from_m=.33,rebound_face_envelope=None)
    faces,r=lp.bind(b,settings,p,v,v)
    assert [x['grip_face'] for x in faces]==['top','front']
    assert all(x['layer_measurement']==r['height'] for x in faces)
    upper,r=lp.bind(b,dict(settings,upper_from_m=.25),p,v,v)
    assert [x['grip_face'] for x in upper]==['front'] and 'top' not in r['bindings']
    b=faces[0]
    b['observed_plane_models']=[]
    assert not lp.bind(b,dict(settings,upper_from_m=.25),p,v,v)[0]


def test_compress_flips_before_full_candidates(monkeypatch):
    b=dict(rebound(),grip_face='top',layer_measurement=dict(layer='LOWER'))
    calls=[]
    original=geometry.top_face_candidate
    def count(*args,**kwargs):
        calls.append(args[0])
        return original(*args,**kwargs)
    monkeypatch.setattr(geometry,'top_face_candidate',count)
    rows=geometry.contact_candidates(b,tool(),topology(),touch_search(min_sealing_cups=4),
                                     layered_start=(np.eye(4),0,(-3.,3.)))
    assert len(rows)==len(calls)==2
    assert len(rows[0]['active_ids'])>len(rows[1]['active_ids'])>=4
    assert np.linalg.norm(calls[0][:2,3])>np.linalg.norm(calls[1][:2,3])
    assert len({tuple(np.asarray(t).ravel()) for t in calls})==2


def test_opposite_roll_tie_and_upper_screen_priority():
    a=lp.Placement(np.eye(4),'+X',np.eye(3)[0],(0,0),[1]*8,(-.1,1))
    b=lp.Placement(np.diag([-1,-1,1,1]),'-X',-a.axis,(0,0),[1]*8,(-.8,.8))
    assert lp.shortlist([a,b],True,2)==[b]
    def row(i,n,direct,rad):
        return i,dict(active_ids=[1]*n),None,dict(screen=dict(approach_path_screen=direct,approach_q=[rad]))
    rows=[row(0,5,'PASS',.1),row(1,6,'FAIL',.1),row(2,6,'PASS',1),row(3,6,'PASS',.8),row(4,6,'PASS',.8)]
    assert [x[0] for x in sorted(rows,key=lambda r:lp.rank_key(r,np.zeros(1)))]==[3,4,2,1,0]


def mock_search(monkeypatch):
    events=[]
    p=NS(site={},source=dict(tool={}),deadline=None,search_counts={'b':dict(screened=0)},
         wait_check_pool=lambda:None,checkers=lambda:[None],layered_blocked=set(),
         preplan_stop_new_work=lambda *args:None,write_evidence=lambda *a,**kw:None)
    monkeypatch.setattr(holding_capacity,'evaluate',lambda *a:dict(valid=True))
    def screen(q,world,box,c,*args):
        events.append(('screen',c['id']))
        return dict(screen=dict(conclusion='CLEAR',approach_q=q,approach_path_screen='PASS'))
    p.screen_candidate=screen
    def call(face,path,stop=lambda:False):
        box=dict(id='b',grip_face=face,layer_measurement=dict(layer='LOWER'),layered_points=[])
        rows=[dict(id=i,active_ids=[1]*6,tcp_pose=np.eye(4),contact_search=dict(single_contact={}))
              for i in ([0,1] if face=='top' else [2])]
        return lp.search(p,np.zeros(6),[],box,rows,path,None,stop,[])
    return p,events,call


@pytest.mark.parametrize('success',[0,1,2,None])
def test_recover_after_full_failure_without_prescreening_backups(monkeypatch,tmp_path,success):
    p,events,call=mock_search(monkeypatch)
    def plan(p,q,world,box,rows,*args):
        assert len(rows)==1
        i=rows[0][0]
        events.append(('plan',i))
        return dict(index=i) if i==success else None
    monkeypatch.setattr(pipeline,'pipelined_candidates',plan)
    found=call('top',tmp_path) or call('front',tmp_path)
    assert (found and found['index'])==success
    assert events==[(name,i) for i in range(3 if success is None else success+1) for name in ('screen','plan')]


def test_cancel_timeout_and_target_block_are_distinct(monkeypatch,tmp_path):
    p,events,call=mock_search(monkeypatch)
    with pytest.raises(ValueError,match='CANCELLED'):
        call('top',tmp_path,lambda:True)
    p,events,call=mock_search(monkeypatch)
    p.deadline=0.
    with pytest.raises(PlanningBudgetExhausted):
        call('top',tmp_path)
    assert not events
    p,events,call=mock_search(monkeypatch)
    def blocked(*a):
        raise TargetBlocked('payload at rest')
    p.screen_candidate=blocked
    assert call('top',tmp_path) is None and p.layered_blocked=={'b'}


def belt(name='A',width=.34,length=.38,z=.1):
    return dict(id=name,x_m=[-width/2,width/2],y_m=[-length/2,length/2],reserve_m=.01,top_z_m=z)


def test_shared_point_budget_and_footprint_skip():
    a=dict(rebound(),grip_face='top',layer_measurement=dict(layer='LOWER'))
    b=dict(front_box(),grip_face='front',layer_measurement=a['layer_measurement'])
    one,two,small=belt(),belt('B',.26,.16),belt('C',.1,.1)
    rows=lr.points([a,b],{},[one,two])
    assert [r['receiver']['id'] for r in rows[:2]]==['A','B']
    assert len(rows)==3 and len(lr.points([a,b],{},[one,small]))==3
    assert not lr.points([a,b],{},[small])
    row={}
    assert lr.option(NS(release_policy=dict(start_height_m=.2)),b,np.eye(4),np.eye(4),[0.,0.],small,
                     None,None,None,None,None,row) is None
    assert 'NOT_INSIDE' in row['reason']
    b['layer_measurement']['layer']='UPPER'
    rows=lr.points([b],dict(position_region=dict(x_m=[-.2,.1],y_m=[-.4,-.2])),[one,two])
    assert np.allclose([r['xy'] for r in rows],[[-.05,-.3],[-.2,-.3],[.1,-.3]])
    assert all(r['receiver'] is None for r in rows)


@pytest.mark.parametrize('bottom,target,clip',[(.12,.07,0),(.15,.1,0),(.18,.1,.03),(-.17,None,0)])
@pytest.mark.parametrize('face',['top','front'])
def test_release_bottom_follows_feedback_not_excess_height(bottom,target,clip,face):
    req=ll.target(bottom,-.2,.1)
    assert req['clipped_m']==pytest.approx(clip)
    if target is None:
        assert req['target_m'] is None and req['status']=='BELOW_MINIMUM_PENDING'
        return
    assert req['target_m']==pytest.approx(target)
    assert (req['status']=='CAPPED_AT_MAXIMUM')==(clip>0)
    b=dict(rebound() if face=='top' else front_box(),grip_face=face)
    T=pose(np.diag([1,-1,-1]) if face=='top' else R_FRONT@np.diag([1,-1,-1]),[-.64,.09,.255])
    actual=T.copy()
    actual[:3,3]+=[.0004,-.0002,.0003]
    receiver=belt(z=target-.0004)
    goal,rel,detail=lr.goal_for(b,T,actual,[0.,0.],receiver,.2)
    assert np.allclose(goal[:3,2],[0,0,-1] if face=='top' else [-1,0,0])
    assert np.allclose((goal@rel)[:2,3],[0,0])
    assert detail['footprint']['drop_to_belt_m']==pytest.approx(.05)
    assert detail['footprint']['inside']


@pytest.fixture
def board(monkeypatch):
    monkeypatch.setattr(ll,'travel',lambda h:dict(board_mm=[200,645]))
    h=NS(sensor=dict(stationary_window_s=.1),canonical=lambda mm:dict(h_m=mm/1000),
         for_frame=lambda samples,mm,ns:(dict(h_m=mm/1000),[r.current_mm for r in samples]))
    control=dict(status_max_age_s=.2,arrival_tolerance_mm=2,poll_moving_s=.05,motion_timeout_s=5.,progress_timeout_s=.5)
    return ll.FakeBoard(422,control,ll.Interlocks(True,True)),h


def clear(a,b):
    return dict(status='CLEAR',interval=[a,b])


def test_arrival_and_generation_and_pre_release_recheck(board):
    b,h=board
    current,samples=b.prepare(645,h,clear)
    assert samples==[645]*3
    generation=b.generation
    b.confirm(h,current,generation)
    b.prepare(645,h,clear)
    assert [v.get('kind') for v in b.events].count('SIMULATED_MOVE')==1
    with pytest.raises(ValueError,match='HEIGHT_CHANGED'):
        b.confirm(h,current,generation)
    b.mm-=1
    with pytest.raises(ValueError,match='HEIGHT_CHANGED'):
        b.confirm(h,current,b.generation)
    b.locks.clear=False
    with pytest.raises(ValueError,match='NOT_CLEAR'):
        b.confirm(h,current,b.generation)


@pytest.mark.parametrize('fault,reason',[('stuck','STALLED'),('timeout','TIMEOUT'),('stale','STALE'),
                         ('sweep','SWEEP_ROBOT_BLOCKED'),('clear','NOT_CLEAR'),('held','INTERLOCK'),
                         ('moving','INTERLOCK'),('active','INTERLOCK'),('stop','CANCELLED'),('fault','LIFT_FAULT'),
                         ('offset','OUTSIDE_USABLE_RANGE')])
def test_board_fails_closed(board,fault,reason):
    b,h=board
    if fault=='stuck':b.stuck=True
    if fault=='timeout':b.control['motion_timeout_s']=.12
    if fault=='stale':b.lag=1
    if fault=='clear':b.locks.clear=False
    if fault=='held':b.locks.holding=True
    if fault=='moving':b.locks.stationary=False
    if fault=='active':b.locks.active=True
    if fault=='fault':b.state=lift.FAULT
    if fault=='offset':b.offset=3
    check=(lambda *a:dict(status='SWEEP_ROBOT_BLOCKED')) if fault=='sweep' else clear
    with pytest.raises(ValueError,match=reason):
        b.prepare(645,h,check,lambda:fault=='stop' and b.mm!=422)
    if any(e.get('kind')=='SIMULATED_MOVE' for e in b.events):
        assert b.events[-1]['kind']=='SIMULATED_STOP'


def test_off_default_no_live_entry_or_unverified_calibration():
    assert lp.settings({}) is lp.settings(dict(layered_pick={'mode':'OFF'})) is None
    with pytest.raises(ValueError,match='OFFLINE_ONLY'):
        TaskManager(None,None,None,None,None,None,dict(layered_pick=dict(mode=lp.MODE)))
    with pytest.raises(ValueError,match='CALIBRATION'):
        ll.travel(NS(calibrated=False))
    with pytest.raises(ValueError,match='CALIBRATION'):
        ll.simulated_config(dict(layered_pick=dict(lift=dict(mode='SIMULATED_BOARD',calibration=dict(mode='ONE_POINT')))))
    with pytest.raises(ValueError,match='PREPARATION_REQUIRED'):
        job.validate_prepared(NS(),{},[])


def test_repeated_face_cannot_restart_budget(monkeypatch,tmp_path):
    p,events,call=mock_search(monkeypatch)
    monkeypatch.setattr(pipeline,'pipelined_candidates',lambda *args:None)
    call('top',tmp_path)
    call('front',tmp_path)
    assert p.search_counts['b']['considered']==[0,1,2]
    assert p.search_counts['b']['screened']==3
    with pytest.raises(ValueError,match='DUPLICATE_DISPATCH'):
        call('top',tmp_path)
    assert len(events)==3


def test_identical_feedback_cannot_reuse_old_ticket_or_release_on_drift(board):
    b,h=board
    state,_=b.prepare(422,h,clear)
    generation=b.generation
    io=job.SimulatedIO(None,dict(q_start=[0.]*6),b,lambda:b.confirm(h,state,generation))
    io.establish('test')
    b.mm+=1
    with pytest.raises(ValueError,match='HEIGHT_CHANGED'):
        io.release('test')
    assert io.holding and io.valves==['SIMULATED_GRIP']
    b.mm-=1
    b.locks.clear=False
    with pytest.raises(ValueError,match='RECEIVER_NOT_CLEAR'):
        io.release('test')
    io.request_stop()
    with pytest.raises(ValueError,match='CANCELLED'):
        io.release('test')
    assert io.holding and io.valves==['SIMULATED_GRIP']


def test_calibration_intersection_and_non_unit_slope(monkeypatch):
    monkeypatch.setattr(lift,'settings',lambda config:dict(target_range_mm=[30,835]))
    safe=dict(safe_overall_m=[.2,.65])
    model=NS(calibrated=True,sensor=dict(uncertainty_m=.005,calibration=dict(mode='TWO_POINT',points=[
        dict(reading_m=.1,overall_height_m=.18),dict(reading_m=.7,overall_height_m=.81)])),
        mechanism=NS(overall_height_cad_m=.346),range_m=[-.18,.49],
        config=dict(layered_pick=dict(lift=safe)),canonical=lambda mm:dict(h_m=(mm/1000-.1)*1.05+.18-.346))
    span=ll.travel(model)
    assert span['board_mm']==[124,542]
    assert ll.board_target(model,span,span['h_m'][1])==542
    safe.update(safe_overall_m=[.2,.21])
    with pytest.raises(ValueError,match='NO_USABLE_SPAN'):
        ll.travel(model)
    model.sensor['calibration']['points'][1]['overall_height_m']=1.08
    with pytest.raises(ValueError,match='SCALE_UNVERIFIED'):
        ll.travel(model)


def test_sweep_checks_linked_parts_and_every_obstacle(monkeypatch):
    monkeypatch.setattr(ll,'RobotSelfFilter',lambda *a,**kw:NS(world_solids=lambda q:[{}]))
    monkeypatch.setattr(ll,'swept_hit',lambda *a:None)
    intervals=[]
    def boxes(lo,hi):
        intervals.append((lo,hi))
        return [dict(pose=np.eye(4),size=[.05,.05,hi-lo],role='SLIDER',id='slider')]
    h=NS(sensor=dict(uncertainty_m=.005),T_base_cad=np.eye(4),mechanism=NS(boxes=boxes))
    p=NS(init=dict(parameters=dict(robot_description='test')),coordinate_model=None,site=dict(pair_clearance=dict(clearance_m=.0015)))
    for kind in ('confirmed_stack_support','carton','observed'):
        o=dict(id='obstacle',category=kind,pose=np.eye(4),size=[.01]*3)
        report=ll.sweep(p,h,np.zeros(6),.1,-.1,[],dict(world=[o]))
        assert report['status']=='SWEEP_STACK_BLOCKED' and report['pair']==['slider','obstacle']
    assert np.allclose(intervals,[[-.105,.105]]*3)


def test_front_orientation_is_checked_after_ik():
    b=dict(front_box(),grip_face='front')
    T=pose(R_FRONT@np.diag([1,-1,-1]),[-.64,.09,.255])
    q=np.zeros(6)
    def ik(goal,*args,**kwargs):
        return [q],[]
    planner=NS(release_policy=dict(start_height_m=.2),spread_seeds=lambda:[],endpoint_ik=ik,
               coordinate_model=NS(tcp=lambda q:np.eye(4)))
    row={}
    assert lr.option(planner,b,T,T,[0.,0.],belt(),q,None,'test',None,None,row) is None
    assert row['reason']=='RELEASE_FK_OR_GAP_FAILED'
    planner.coordinate_model.tcp=lambda q:np.asarray(row['layered_goal']['tcp'])
    _,_,check=lr.option(planner,b,T,T,[0.,0.],belt(),q,None,'test',None,None,row)
    assert check['valid'] and check['tool_orientation']==rp.TOOL_YZ_MODE
