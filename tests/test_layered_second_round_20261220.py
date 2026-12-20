from types import SimpleNamespace as NS
import numpy as np
import pytest
from test_layered_pick_20261219 import board, clear, front_box, rebound
from unloading_sim.workbench.single_carton import layered as lp, layered_lift as ll, layered_job as job

@pytest.mark.parametrize('target,offset',[(645,1),(645,5),(200,-1),(200,-5)])
def test_arrival_tolerance_does_not_allow_out_of_range(board,target,offset):
    b,h=board;b.offset=offset
    with pytest.raises(ValueError,match='OUTSIDE_USABLE_RANGE'):
        b.prepare(target,h,clear)
    assert {'kind':'SIMULATED_STOP'} in b.events

def test_normal_tolerance_and_exact_limit(board):
    b,h=board;b.offset=1
    state,_=b.prepare(500,h,clear)
    assert b.mm==501
    b.offset=0
    b.prepare(645,h,clear)
    b.confirm(h,h.canonical(645),b.generation)

def test_single_top_placeholder_cannot_supply_bottom():
    b=rebound();b['quality']['depth_measured']=False
    m=lp.measure(b,.33)
    assert m['bottom_rest_m'] is None and m['top_m'] is not None
    with pytest.raises(ValueError,match='BOTTOM_UNMEASURED'):
        job.LayerSession().select([dict(b,layer_measurement=m)],[b],.33)

def test_layer_uses_common_bottom_and_holds_height_across_new_detection_ids():
    b=front_box();m=lp.measure(b,.33)
    b2=front_box()
    b2['measured_box']['corners_m']= (np.array(b2['measured_box']['corners_m'])+[0,0,-.005]).tolist()
    session=job.LayerSession()
    session.select([dict(b,layer_measurement=m)],[b,b2],.33)
    assert session.bottom==pytest.approx(m['bottom_rest_m']-.005)
    session.reading=420
    session.select([dict(b,layer_measurement=dict(m,top_m=m['top_m']-.01))],[b],.33)
    assert session.sequence==1 and session.reading==420
    session.select([dict(b,layer_measurement=dict(m,top_m=m['top_m']-.15,bottom_rest_m=m['bottom_rest_m']-.15))],[],.33)
    assert session.sequence==2 and session.reading is None

@pytest.mark.parametrize('extra', [False, True])
def test_187_record_continues_to_other_parts(monkeypatch,extra):
    ll.robot_sweep_model.cache_clear()
    monkeypatch.setattr(ll,'RobotSelfFilter',lambda *a,**kw:NS(world_solids=lambda q:[{}]))
    robot_checks=[]
    def robot(mech,*args):
        ids=[b['id'] for b in mech.boxes(0,1)];robot_checks.append(ids)
        return dict(part_id='layout_part_187') if ids==['layout_part_187'] else None
    monkeypatch.setattr(ll,'swept_hit',robot)
    def boxes(a,b):
        ids=['layout_part_187']+(['other'] if extra else [])
        return [dict(id=i,role='LIFT_TOP',pose=np.eye(4),size=[.1]*3) for i in ids]
    h=NS(sensor=dict(uncertainty_m=.005),T_base_cad=np.eye(4),mechanism=NS(boxes=boxes))
    p=NS(init=dict(parameters=dict(robot_description='test-r2')),coordinate_model=None,
         site=dict(pair_clearance=dict(clearance_m=.0015),layered_pick=dict(lift_187_record_only=True)))
    o=dict(id='stack',category='carton',pose=np.eye(4),size=[.1]*3)
    r=ll.sweep(p,h,np.zeros(6),0,.1,[],dict(world=[o]))
    assert r['record_only_robot']['part_id']=='layout_part_187'
    assert r['record_only'][0]['pair']==['layout_part_187','stack']
    assert len(r['record_only'][0]['samples'])==3
    assert r['status']==('SWEEP_STACK_BLOCKED' if extra else 'CLEAR')
    if extra:assert r['pair']==['other','stack']
    assert 'layout_part_187' not in robot_checks[-1]
    ll.robot_sweep_model.cache_clear()

def test_second_candidate_max_seals_among_expected_reachable():
    def row(cups,x):
        P=np.eye(4);P[0,3]=x
        return lp.Placement(P,'+X',np.array([1,0,0]),(x,0),list(range(cups)),(0,0))
    rows=[row(12,.61),row(10,.60),row(8,.57),row(4,.52)]
    called=[]
    def estimate(P):
        called.append(P[0,3])
        return dict(status='EXPECTED_REACHABLE' if P[0,3]<.58 else 'INCONCLUSIVE')
    chosen=lp.shortlist(rows,True,2,estimate)
    assert [len(x.seals) for x in chosen]==[12,8]
    assert called==[.60,.57]
    chosen=lp.shortlist(rows,True,2,lambda p:dict(status='INCONCLUSIVE'))
    assert len(chosen)==2 and chosen[1].reach['status']=='INCONCLUSIVE'

def test_reach_estimate_uses_exact_tool_transform_and_urdf():
    from unloading_sim.workbench.single_carton.layered_reach import Estimate
    from unloading_sim.workbench.ui import URDF,URDF_SHA
    from unloading_sim.workbench.coordinates import CoordinateModel
    from scipy.spatial.transform import Rotation
    T=np.eye(4);T[:3,3]=[.01,-.02,.19];T[:3,:3]=Rotation.from_euler('z',.3).as_matrix()
    model=CoordinateModel(URDF,URDF_SHA,np.eye(4),NS(matrix=T))
    lo,hi=model.robot.joint_limits.T
    q=np.array([.1,-.7,-.8,-.05,1.56,-1.4])
    e=Estimate(model,q,(lo,hi))
    np.testing.assert_allclose(e.fk_jac(q)[0],model.tcp(q),atol=1e-12)
    r=e(model.tcp(q),.03)
    assert r['status']=='EXPECTED_REACHABLE'
    for key in ('approach_q','contact_q'):
        witness=model.tcp(r[key])
        assert np.linalg.norm(witness[:3,3]-model.tcp(q)[:3,3])<.031
    assert r['not_an_execution_permit']

def test_frame_187_permission_is_off_by_default(monkeypatch):
    ll.robot_sweep_model.cache_clear()
    monkeypatch.setattr(ll,'RobotSelfFilter',lambda *a,**kw:NS(world_solids=lambda q:[{}]))
    monkeypatch.setattr(ll,'swept_hit',lambda *a:dict(part_id='layout_part_187'))
    h=NS(sensor=dict(uncertainty_m=.005),T_base_cad=np.eye(4),mechanism=None)
    p=NS(init=dict(parameters=dict(robot_description='default')),coordinate_model=None,site={})
    assert ll.sweep(p,h,np.zeros(6),0,.1,[],{})['status']=='SWEEP_ROBOT_BLOCKED'
    ll.robot_sweep_model.cache_clear()



@pytest.mark.parametrize('separate', [False, True])
def test_preparation_budget_switch_and_actual_end_inheritance(monkeypatch, board, tmp_path, separate):
    b,h=board
    clock=[100.]
    monkeypatch.setattr(job.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(job.ll,'LiftHeight',lambda *a:h)
    monkeypatch.setattr(job.lift,'settings',lambda *a:b.control)
    setting=dict(upper_from_m=.33,prepare_per_layer=True,separate_preparation_budget=separate)
    monkeypatch.setattr(job.layered,'settings',lambda *a:setting)
    box=front_box();box.update(id='b',detection_index=3)
    face=dict(box,layer_measurement=lp.measure(box,.33))
    monkeypatch.setattr(job,'frozen_faces',lambda *a:([face],{}))
    session=job.LayerSession();session.board=b
    original=h.canonical
    h.canonical=lambda mm:dict(original(mm),reading_m=mm/1000)
    observation=NS(lift_state=h.canonical(b.mm),q_start=[0.]*6)
    seen=[]
    def prepare(p,ob,boxes,scene,box,faces,height,board,case,cancelled,layer):
        assert layer is session and board is b
        clock[0]+=3.;b.now+=2.
        return ob,boxes,scene,dict(state=h.canonical(b.mm),generation=b.generation)
    monkeypatch.setattr(job,'prepare',prepare)
    monkeypatch.setattr(b,'confirm',lambda *a:None)
    def plan(ob,*args,deadline,**kwargs):
        seen.append((ob.q_start,deadline));clock[0]+=1.
        return {'q_start':list(ob.q_start)}
    def cycle(p,plan,board,confirm,case):
        confirm();board.now+=5.
        case['simulation']=dict(q_end=[.2]*6)
    monkeypatch.setattr(job,'run_cycle',cycle)
    p=NS(site={},authority=NS(invalidate=lambda:None),plan_cycle=plan)
    case=dict(preplan=False,key='timing')
    job.replay_carton(p,observation,[box],{},box,None,None,tmp_path,None,case,110.,session=session)
    assert seen[0][1]==(113. if separate else 110.)
    assert case['motion_budget_s']==10. and case['preparation_s']==3.
    assert case['motion_planning_s']==1. and case['total_virtual_s']==7.
    assert session.q==[.2]*6 and session.taken=={'b'}
    observation.q_start=session.q
    job.replay_carton(p,observation,[box],{},box,None,None,tmp_path,None,dict(preplan=False),114.,session=session)
    assert seen[1][0]==[.2]*6

from test_single_carton_planner import case

@pytest.mark.parametrize('stage',['approach','contact','detach','transfer','release','return'])
def test_lift_exemptions_do_not_change_arm_collision_context(case,stage):
    from unloading_sim.workbench.single_carton.geometry import contact_candidates
    from unloading_sim.workbench.controlled.trajectory import digest
    p,obs,box,folder,calls,opts=case
    c=contact_candidates(box,p.source['tool'],p.site['topology'])[0]
    world=p.world+[dict(id='site_layout_layout_part_'+i,category='site_layout_cad',
                       pose=np.eye(4).tolist(),size=[.2]*3) for i in ('187','356','387')]
    attachment=np.eye(4) if stage in ('detach','transfer','release') else None
    before=p.context([0.]*6,world,box,c,stage,attachment)
    p.site['layered_pick']=dict(lift_187_record_only=True,lift_transverse_record_only=True)
    after=p.context([0.]*6,world,box,c,stage,attachment)
    assert digest(before)==digest(after)

@pytest.mark.parametrize('identity,allowed',[(i,True) for i in (
    'layout_part_356','site_layout_layout_part_356','layout_part_387','site_layout_layout_part_387')]+[
    ('layout_part_3560',False),('layout_part_187',False),('layout_part_341',False)])
def test_transverse_switch_exact_parts_and_independent_from_frame(monkeypatch,identity,allowed):
    ll.robot_sweep_model.cache_clear()
    monkeypatch.setattr(ll,'RobotSelfFilter',lambda *a,**kw:NS(world_solids=lambda q:[{}]))
    monkeypatch.setattr(ll,'swept_hit',lambda *a:None)
    h=NS(sensor=dict(uncertainty_m=.005),T_base_cad=np.eye(4),mechanism=NS(boxes=lambda *a:[
        dict(id=identity,role='LIFT_TOP',pose=np.eye(4),size=[.1]*3)]))
    p=NS(init=dict(parameters=dict(robot_description='belts')),coordinate_model=None,
         site=dict(pair_clearance=dict(clearance_m=.0015),layered_pick=dict(lift_transverse_record_only=True)))
    scene=dict(world=[dict(id='obstacle',category='observed',pose=np.eye(4),size=[.1]*3)])
    r=ll.sweep(p,h,np.zeros(6),0,.1,[],scene)
    assert r['status']==('CLEAR' if allowed else 'SWEEP_STACK_BLOCKED')
    assert bool(r['record_only'])==allowed
    ll.robot_sweep_model.cache_clear()

def test_layer_switch_off_preserves_independent_carton_boards(monkeypatch,board,tmp_path):
    prototype,h=board
    original=h.canonical
    h.canonical=lambda mm:dict(original(mm),reading_m=mm/1000)
    box=front_box();box.update(id='b',detection_index=3)
    face=dict(box,layer_measurement=lp.measure(box,.33))
    monkeypatch.setattr(job.layered,'settings',lambda *a:dict(upper_from_m=.33))
    monkeypatch.setattr(job,'frozen_faces',lambda *a:([face],{}))
    monkeypatch.setattr(job.ll,'LiftHeight',lambda *a:h)
    monkeypatch.setattr(job.lift,'settings',lambda *a:prototype.control)
    monkeypatch.setattr(ll.FakeBoard,'confirm',lambda *a:None)
    seen=[]
    def prepare(p,ob,boxes,scene,target,faces,height,b,case,cancelled,layer):
        assert layer is None
        seen.append(b)
        return ob,boxes,scene,dict(state=ob.lift_state,generation=b.generation)
    monkeypatch.setattr(job,'prepare',prepare)
    monkeypatch.setattr(job,'run_cycle',lambda p,plan,b,confirm,case:case.update(simulation=dict(q_end=[.2]*6)))
    p=NS(site={},authority=NS(invalidate=lambda:None),plan_cycle=lambda *a,**kw:{})
    session=job.LayerSession();session.board=prototype;session.q=[1.]*6
    for _ in range(2):
        ob=NS(lift_state=h.canonical(422),q_start=[0.]*6)
        job.replay_carton(p,ob,[box],{},box,None,None,tmp_path,None,dict(preplan=False),job.time.monotonic()+10.,session=session)
    assert seen[0] is not seen[1] and all(b is not prototype for b in seen)
    assert session.q==[1.]*6 and not session.events
