"""Offline R5. All scheduling assertions are made at call boundaries."""
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import threading
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from test_site_mechanism import synthetic, LiftMechanism
from test_layered_pick_20261219 import board, mock_search, tool, topology, touch_search
from test_layered_third_round_20261220 import setup
from unloading_sim.workbench.single_carton import (
    geometry, layered_direct as direct, layered_lift as lift, layered_release as release,
    layered_link as link, layered_audit as audit, layered_job as job, pipeline,
)
from unloading_sim.workbench.single_carton.planner import PlanningBudgetExhausted, TargetBlocked


@pytest.mark.parametrize('case,expected,dispatch',[
    ('clear',0,[0]),('irrelevant',0,[0]),('disabled',0,[0]),('second',1,[1]),
    ('recover',0,[1,0]),('missing',0,[0]),('seal',0,[0]),('reject',0,[0]),
    ('both',None,[1,0]), ('cancel',None,[1]), ('expire',None,[1]),
    ('late',None,[1]), ('block',None,[1]), ('preblocked',None,[]),
])
def test_deferred_dispatch(monkeypatch,tmp_path,case,expected,dispatch):
    p,events,_=mock_search(monkeypatch)
    p.direct_observation_id='frame'
    p.coordinate_model=None
    p.site['layered_pick']=dict(defer_first_top=case!='disabled',compact_candidates=True)
    box=dict(id='b',layered_points=[])
    cancelled=threading.Event()
    ctx=direct.context(p,box,cancelled.is_set)
    data=ctx['data']
    screens={}
    def screen(q,w,b,c,*args):
        i=c['id']
        assert i not in screens
        events.append(('screen',i))
        if i==1 and case=='preblocked':raise TargetBlocked('WHOLE')
        if i==1 and case=='reject':raise ValueError('REJECT')
        result=dict(screen=dict(conclusion='CLEAR' if i or case=='clear' else 'NOT_CONCLUSIVE',
            reason='contact_IK_NOT_FOUND' if case=='irrelevant' else 'approach_IK_NOT_FOUND'))
        screens[i]=result
        return result
    p.screen_candidate=screen
    def candidates():
        for i in range(1 if case=='missing' else 2):
            events.append(('generate',i))
            row=dict(face='top',index=i,slot=i,screen='NOT_STARTED')
            data['candidates'].append(row)
            yield row,None if i and case=='seal' else dict(id=i,active_ids=[1])
    def call(planner,q,w,b,rows,*args):
        assert len(rows)==1
        i,_,_,result=rows[0]
        assert result is screens[i]
        events.append(('full',i))
        if case=='block':raise TargetBlocked('WHOLE')
        if case=='late':p.direct_observation_id='other'
        if case=='cancel':cancelled.set()
        if case=='expire':p.deadline=time.monotonic()-1
        return dict(index=i) if i==expected or case in ('late','cancel','expire') else None
    monkeypatch.setattr(pipeline,'pipelined_candidates',call)
    def run():
        return direct.search(p,np.zeros(6),[],box,candidates(),tmp_path,None,cancelled.is_set,[])
    if case in ('late','cancel','expire'):
        with pytest.raises((ValueError,RuntimeError,PlanningBudgetExhausted), match='STALE|CANCELLED|DEADLINE'):
            run()
    else:
        result=run()
        assert (result and result['index'])==expected
    assert [i for name,i in events if name=='full']==data['planning_order']==dispatch
    assert sum(e['event']=='RESUME' for e in data['events'])<=1
    if case in ('clear','irrelevant','disabled'):
        assert events==[('generate',0),('screen',0),('full',0)]
    if case=='second':
        assert events==[('generate',0),('screen',0),('generate',1),('screen',1),('full',1)]
        assert data['candidates'][0]['deferred_observation']=='frame'
    if 'block' in case:assert 'b' in p.layered_blocked


def test_atomic_seal_rejections_cross_face_and_retry(monkeypatch):
    b,p,_=setup()
    p.site=dict(layered_pick=dict(compact_candidates=True))
    calls=[]
    def refuse(T,f,r,*args,**kw):
        calls.append(T.tolist())
        assert any(x['tcp']==T.tolist() for x in p.direct_pose_ledgers['frozen','b']['candidates'])
        return {k:False for k in r}
    monkeypatch.setattr(geometry,'valid_cups',refuse)
    def run(_):
        ctx=direct.context(p,b,lambda:False)
        return list(geometry.contact_candidates(b,tool(),topology(),touch_search(min_sealing_cups=1),
            layered_start=(np.eye(4),0,(-3.,3.)),layered_direct=ctx))
    with ThreadPoolExecutor(8) as pool:
        rows=sum(pool.map(run,range(20)),[])
    assert 0<len(calls)==len(rows)<=2 and run(0)==[]
    assert all(row['result']=='SEAL_REJECTED' and c is None for row,c in rows)
    assert direct.context(p,dict(b,grip_face='front'),None)['data'] is p.direct_pose_ledgers['frozen','b']


def test_two_shared_release_points_before_dispatch():
    b,p,ctx=setup()
    ctx['compact']=True
    poses=[np.eye(4),np.diag([-1.,-1.,1.,1.])]
    ctx['data']['candidates']=[dict(tcp=x.tolist(),face='top') for x in poses]
    pts=[[.2,.1],[.1,.1],[.3,.1]]
    ctx['data']['points']=[dict(receiver=None,xy=x) for x in pts]
    def register(i):
        try:
            direct.reserve_release(ctx,b,poses[i%2],pts[(i//2)%3],None)
            return True
        except ValueError as e:
            assert 'COMBINATION_LIMIT' in str(e)
            return False
    with ThreadPoolExecutor(12) as pool:
        results=list(pool.map(register,range(120)))
    assert sum(results)==80
    assert len(ctx['data']['used_points'])==2 and len(ctx['data']['release_combinations'])==4
    p.direct_observation_id='changed'
    with pytest.raises(RuntimeError,match='STALE'):register(2)


def test_longitudinal_priority_and_switch_off():
    b=[dict(layer_measurement=dict(layer='UPPER'))]
    p=dict(position_region=dict(x_m=[-1.,0.],y_m=[0.,.1]))
    assert [r['xy'] for r in release.points(b,p,[],compact=True)]==[[-.5,.05],[-1.,.05]]
    assert len(release.points(b,p,[]))==3


@pytest.mark.parametrize('deg',[0,.17,2,18,44,86])
def test_irregular_interval_equivalence(deg):
    rng=np.random.default_rng(890)
    a=np.deg2rad(deg)
    R=np.array([[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1]])
    t=np.linspace(0,2*np.pi,32,endpoint=False)
    ring=np.stack([.012*np.cos(t),.012*np.sin(t),np.zeros_like(t)],axis=1)
    rings={k:ring+[i*.041,j*.043,0]+rng.normal(0,.00011,3)
           for k,(i,j) in enumerate(np.ndindex(3,4))}
    args=rings,R,np.array([.036,.063,.001]),np.eye(3)[:,:2],np.array([.073,.089]),.004
    old=sorted(direct.intervals(*args),key=lambda v:-v[0])
    new=list(direct.intersection_groups(*args,dict(interval_loops=0,unique_intervals=0)))
    assert [v[4] for v in new]==[v[4] for v in old] and old
    for a,b in zip(old,new):
        np.testing.assert_allclose(a[1:4],b[1:4],rtol=0,atol=1e-14)


@pytest.mark.parametrize('lo,hi',[(-.186,-.046),(-.046,-.046),(-.186,-.186),(.24,.28),(-.001,.001)])
def test_swept_hinged_belt_conservatively_contains_scalar(synthetic,lo,hi):
    m=LiftMechanism(*synthetic)
    old=m.boxes(lo,hi)
    new=m.boxes(lo,hi,batch=True)
    assert [x['id'] for x in new]==[x['id'] for x in old]
    for a,b in zip(old,new):
        np.testing.assert_allclose(a['pose'],b['pose'],rtol=0,atol=1e-11)
        np.testing.assert_allclose(a['size'],b['size'],rtol=0,atol=1e-11)
        local=np.linalg.inv(b['pose'])@a['pose']
        width=abs(local[:3,3])+abs(local[:3,:3])@np.array(a['size'])/2
        assert np.all(width<=np.array(b['size'])/2+1.e-15)


def test_cancellation_between_bounded_blocks(synthetic):
    calls=[]
    def cancel():
        calls.append(1)
        return len(calls)==2
    with pytest.raises(ValueError,match='CANCELLED'):
        LiftMechanism(*synthetic).boxes(-.186,-.046,batch=True,cancelled=cancel)


@pytest.mark.parametrize('category,robot,gap,status',[
    ('observed',False,.00149,'SWEEP_STACK_BLOCKED'),('unknown',False,.00151,'CLEAR'),
    ('released_carton',False,.00149,'SWEEP_STACK_BLOCKED'),('adjacent_contact',False,.00149,'CLEAR'),
    ('measured_carton',True,.002,'SWEEP_ROBOT_BLOCKED')])
def test_sweep_direction_zero_gap_and_unknown(monkeypatch,category,robot,gap,status):
    monkeypatch.setattr(lift,'robot_sweep_model',lambda *args:NS(world_solids=lambda q:[{}]))
    monkeypatch.setattr(lift,'swept_hit',lambda *args:dict(pair=['arm','scissor']) if robot else None)
    h=NS(sensor=dict(uncertainty_m=.002),T_base_cad=np.eye(4),mechanism=NS(boxes=lambda *a,**k:[
        dict(id='lift_interior_envelope',role='LIFT_TOP',pose=np.eye(4),size=[.1]*3)]))
    flags=dict(lift_stack_record_only=True,omit_lift_diagnostics=True,batch_lift_envelope=True)
    p=NS(init=dict(parameters=dict(robot_description='fixture')),coordinate_model=None,
         site=dict(pair_clearance=dict(clearance_m=.0015),layered_pick=flags))
    T=np.eye(4)
    T[0,3]=.1+gap
    obj=dict(id='test',category=category,pose=T,size=[.1]*3)
    for lo,hi in ((0.,.1),(.1,0.),(.1,.1)):
        report=lift.sweep(p,h,np.zeros(6),lo,hi,[],dict(world=[obj]))
        assert report['status']==status
        assert report['h_interval_m']==[min(lo,hi)-.002,max(lo,hi)+.002]
        for record in report['record_only']:
            assert 'samples' not in record and record['diagnostic_sampling']=='NOT_SAMPLED'


@pytest.mark.parametrize('change',['state','range','world','payload','method','version','threshold','permissions'])
def test_exact_validation_fingerprint(change):
    request=dict(op='validate',probe_path=np.zeros((3,6)),world=[dict(id='x')],payload=[.2],
                 method='ADAPTIVE',threshold=.0015,permissions=['grip'])
    a=audit.fingerprint(request,(0,2),'dev24')
    b=deepcopy(request)
    if change=='state':b['probe_path'][1,1]=np.nextafter(0.,1.)
    elif change not in ('version','range'):b[change]=None
    assert a!=audit.fingerprint(b,(1,3) if change=='range' else (0,2),'dev23' if change=='version' else 'dev24')


def test_inflight_success_only_and_expired_guard():
    cache=audit.IdenticalChecks()
    started,finish=threading.Event(),threading.Event()
    calls=[]
    def execute():
        calls.append(1)
        started.set()
        assert finish.wait(3)
        return dict(native_valid=True,legacy_intersection_valid=True)
    def request():
        return cache.run('same','original',lambda:None,execute)
    with ThreadPoolExecutor(5) as pool:
        futures=[pool.submit(request) for _ in range(5)]
        assert started.wait(3)
        finish.set()
        replies=[f.result() for f in futures]
    assert calls==[1] and sum('_identical_audit_reused' in x for x in replies)==4
    def expired():raise RuntimeError('STALE')
    with pytest.raises(RuntimeError,match='STALE'):cache.run('same','late',expired,execute)
    for _ in range(2):
        assert cache.run('invalid','bad',lambda:None,lambda:dict(native_valid=False))==dict(native_valid=False)
        assert 'invalid' not in cache.entries


def test_compare_whole_pair_includes_withdrawal():
    a=dict(approach=2,contact=1,detach_transfer=8,withdraw=1,return_empty=3)
    old=dict(approach=4,contact=1,detach_transfer=8,return_empty=2)
    d=dict(old,approach=2,detach_transfer=14)
    result=link.compare(a,d,old)
    assert result['direct_between_s']==3 and result['return_between_s']==8
    assert result['direct_pair_s']==31 and result['return_pair_s']==30
    assert result['route']=='RETURN'
    assert link.compare(a,dict(d,detach_transfer=12),old)['route']=='DIRECT'


@pytest.mark.parametrize('fault',['invalid','timeout','cancelled','hold','late','normal'])
def test_receiver_rechecked_before_the_merged_motion(board,fault):
    b,_=board
    released=b.now
    valid=fault!='invalid'
    gate=link.ReceiverGate(b,released,{'late':7.,'timeout':100.}.get(fault,3.),
                           lambda:valid,lambda:fault=='cancelled',10.)
    b.now+=2.
    b.locks.holding=fault=='hold'
    if fault not in ('normal','late'):
        with pytest.raises(ValueError):gate.before_grip()
        assert b.now==released+2.
        return
    assert gate.remaining()>0.
    gate.before_grip()
    assert b.now==pytest.approx(released+(7. if fault=='late' else 3.))
    assert gate.remaining()==0
    valid=False
    with pytest.raises(ValueError,match='FEEDBACK_INVALID'):gate.remaining()


def test_no_unprotected_conditional_plan():
    plan=dict(receiver_drop_assumption=dict(previous_drop=dict(offline_layer_pair=True)))
    with pytest.raises(ValueError,match='MISSING_PREVIOUS_RECEIVER_GATE'):
        job.run_cycle(None,plan,None,None,{})


def test_release_and_pressure_must_both_be_confirmed():
    c=NS(release_confirmed=True,release_sent=True,grip_failed=False,vacuum=NS(holding=False),
         release_s=0.,pressure_evidence=lambda:dict(held=True,released=False))
    assert not link.confirmed(c)
    c.pressure_evidence=lambda:dict(held=True,released=True)
    assert link.confirmed(c)
    c.vacuum.holding=True
    assert not link.confirmed(c)


def test_hard_and_soft_start_limits():
    policy=dict(tolerance_deg=.02,hard_cap_deg=.5)
    assert link.start_action(np.zeros(6),np.full(6,.0002),policy)=='NONE'
    assert link.start_action(np.zeros(6),np.full(6,.001),policy)=='REPLAN_FROM_ACTUAL_JOINTS'
    for err in (.01,np.inf,np.nan):
        with pytest.raises(ValueError):link.start_action(np.zeros(6),np.full(6,err),policy)


@pytest.mark.parametrize('invalid',['CANCELLED','RELEASE_OR_PRESSURE_UNCONFIRMED','SCENE_OR_HEIGHT_CHANGED'])
def test_no_stale_empty_return(invalid):
    from test_direct_next_edge_align_20261209 import _waiting_cycle
    def decide(*args):raise ValueError(invalid)
    c,_=_waiting_cycle(decide)
    c.guarded_layer_link=True
    c.tick()
    assert c.state=='STOPPING' and invalid in c.reason
    assert c.robot.submitted==[]


@pytest.mark.parametrize('action',['RETURN','DIRECT'])
def test_withdraw_terminus_is_the_only_link_origin(action):
    from test_direct_next_edge_align_20261209 import _waiting_cycle
    from unloading_sim.workbench.single_carton import cycle as C
    q=np.full(6,.2)
    c,_=_waiting_cycle(lambda *a:pytest.fail('linked before withdrawal'),q=q)
    c.guarded_layer_link=True
    c.movements=(*c.movements[:-1],'WITHDRAW_EMPTY','RETURN_EMPTY')
    c.plan['segments'].insert(3,dict(package=dict(stage='withdraw',prepared=dict(points=[dict(q=q)]))))
    c.after_withdraw=lambda *a:dict(action=action)
    c.tick()
    if action=='DIRECT':
        assert c.state=='COMPLETE' and c.ended_at==C.WITHDRAW_END and c.robot.submitted==[]
        np.testing.assert_allclose(c.end_q(),q)
    else:
        assert c.robot.submitted==['return_empty']


def test_concurrent_iterator_cannot_force_lazy_backup():
    b,p,_=setup()
    p.site=dict(layered_pick=dict(compact_candidates=True))
    ctx=direct.context(p,b,None)
    def candidates():
        return geometry.contact_candidates(b,tool(),topology(),touch_search(min_sealing_cups=1),
            layered_start=(np.eye(4),0,(-3.,3.)),layered_direct=ctx)
    first=candidates()
    row,candidate=next(first)
    assert candidate is not None
    with ThreadPoolExecutor(4) as pool:
        assert not any(pool.map(lambda _:list(candidates()),range(8)))
    row['result']='FULL_PLAN_PASSED'
    first.close()
    assert list(candidates())==[]
    assert ctx['data']['slots']==[['top',0]]


def test_sequence_view_trims_only_executed_return(tmp_path):
    import importlib.util
    from pathlib import Path
    spec=importlib.util.spec_from_file_location('review',Path(__file__).resolve().parents[1]/'tools/layered_review_records.py')
    review=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(review)
    p=dict(segments=[dict(stage=k) for k in ('approach','contact','detach_transfer','withdraw','return_empty')])
    c=dict(link=dict(route='DIRECT',executed=True,start_at='withdraw'),simulation=dict(ended_at='WITHDRAW'))
    assert review.executed(p,c)['segments'][-1]['stage']=='withdraw'
    assert len(p['segments'])==5
    assert review.executed(p,dict(link=dict(route='RETURN'))) is p


def test_partition_reuse_limited_to_the_same_transfer_and_rules():
    cache=audit.IdenticalChecks()
    path=np.zeros((19,6))
    ctx=dict(world=[dict(id='drop')],permissions=['support'],clearance=.0015)
    def query(record,n,context=ctx,a=7):
        return cache.transfer_count(record,context,path,a,18,'ADAPTIVE',n)
    assert query('detach-transfer',3)==3
    assert query('detach_transfer-payload-support-record',7)==7
    name='detach_transfer-payload-neighbour-record'
    assert query(name,7)==3
    assert query(name,7,a=8)==7
    assert query(name,7,dict(ctx,permissions=[]))==7
    path[10,3]=.000001
    assert query(name,7)==7


@pytest.mark.parametrize('valid',[True,False])
def test_cycle_cannot_submit_the_merged_path_before_clearance(board,valid):
    from test_direct_next_edge_align_20261209 import _waiting_cycle
    from unloading_sim.workbench.single_carton import cycle as C
    b,_=board
    start=b.now
    ok=True
    g=link.ReceiverGate(b,start,3.,lambda:ok,lambda:False,5.)
    c,_=_waiting_cycle(None)
    c.plan['segments'][1]['package']['prepared']=dict(points=[dict(q=[0.]*6)])
    c.transfer_gate=dict(remaining_s=g.remaining,evidence=g.evidence)
    c._advance(2)
    assert c.state==C.WAIT_RECEIVER and not c.robot.submitted
    b.now=start+2.999
    c.tick()
    assert not c.robot.submitted
    ok=valid
    b.now=start+3.
    c.tick()
    if valid:
        assert c.robot.submitted==['detach_transfer']
    else:
        assert not c.robot.submitted and c.state=='STOPPING'


@pytest.mark.parametrize('fault',['timeout','no_plan','slower','expired','drift','cancel'])
def test_selection_requires_live_pose_board_and_permit(board,tmp_path,fault):
    b,_=board
    obj=link.LayerLink(tmp_path,'next',None)
    obj.board=b
    obj.q=[0.]*6
    obj.a={}
    obj.identity=link.digest([{},[],'obs'])
    obj.scene={}
    obj.boxes=[]
    obj.observation=NS(frame=NS(observation_id='obs'))
    obj.mm=b.mm
    obj.generation=b.generation
    obj.auth=7
    obj.planner=NS(authority=NS(session=7))
    obj.confirm=lambda:None
    obj.began=obj.frame_started=time.monotonic()
    obj.job=dict(batch=dict(frame_validity_s=10.),plan_validity_s=5.)
    obj.cancelled=lambda:fault=='cancel'
    obj.prediction_cancelled=obj.cancelled
    obj.deadline=time.monotonic()-1.
    if fault!='timeout':obj.ready.set()
    if fault=='drift':b.mm+=1
    if fault=='expired':obj.frame_started-=15.
    if fault=='slower':
        obj.pre=NS()
        obj.evidence.update(comparison=dict(route='RETURN'))
    c=NS(release_confirmed=True,release_sent=True,grip_failed=False,vacuum=NS(holding=False),
         release_s=b.now,pressure_evidence=lambda:dict(held=True,released=True))
    if fault in ('timeout','no_plan','slower'):
        assert obj.decide(c,np.zeros(6))['action']=='RETURN'
    else:
        with pytest.raises(RuntimeError):obj.decide(c,np.zeros(6))


def test_new_options_are_default_off_and_independent():
    from pathlib import Path
    from unloading_sim.workbench.single_carton import layered
    import importlib.util
    directory=Path(__file__).resolve().parents[1]/'docs/evidence/20261220_layered_r5'
    spec=importlib.util.spec_from_file_location('variants',directory/'make_variant.py')
    variants=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(variants)
    assert variants.MODES['r5-off']==0
    for flag in variants.SWITCHES:
        with pytest.raises(ValueError,match='MUST_BE_BOOLEAN'):
            layered.settings(dict(layered_pick=dict(mode=layered.MODE,**{flag:'off'})))


def test_only_matching_transfer_has_a_fingerprint_cost():
    check=audit.IdenticalChecks.eligible
    parts=[dict(stage='detach',context={'payload_neighbour_record_only':{}}),dict(stage='transfer',context={})]
    assert check('detach-transfer',{},parts)
    assert check('detach_transfer-payload-neighbour-record',{},[dict(context={})])
    assert not check('detach_transfer-payload-support-record',{},parts)
    assert not check('detach-transfer',{},[dict(context={})])
    assert not check('approach',{},None)


@pytest.mark.parametrize('case,checked,planned,choice',[
    ('preferred', [0], [0], 0),
    ('ik_fail', [0,1], [1], 1),
    ('line_fail', [0,1], [1], 1),
    ('plan_fail', [0,1], [0,1], 1),
    ('minimum', [0,1], [0,1], 1),
    ('keep_minimum', [0,1], [0], 0),
    ('stopped', [], [], None),
])
def test_compact_release_dispatch_at_actual_window(monkeypatch,tmp_path,case,checked,planned,choice):
    """Exercise region_transfer with eager dispatch configured and four available workers."""
    from test_region_point_window_20261218 import WindowFake, POINTS
    from unloading_sim.workbench.single_carton.planner import SinglePlanner, DetachAuditRejected

    fake=WindowFake(True, blocked=([POINTS[0]] if case=='line_fail' else
                                    [POINTS[1]] if case=='keep_minimum' else []),
                    minimum=[POINTS[0]] if 'minimum' in case else [],
                    plan_fails=[POINTS[0]] if case=='plan_fail' else [],
                    detach_rejected_after=0 if case=='stopped' else None)
    fake.layered_active=True
    fake.site['layered_pick']=dict(compact_candidates=True)
    pre=np.eye(4)
    pre[0,3]=.06
    candidate=dict(tcp_pose=np.eye(4).tolist(),precontact_pose=pre.tolist(),
                   face=dict(normal=[1.,0,0],center_m=[0.,0,0],u=[0.,1,0],v=[0.,0,1]))
    box=dict(id='b',pose=np.eye(4).tolist(),size_m=[.1]*3,corners_m=[[0.,0,0]]*8,
             layered_points=[dict(xy=list(p),receiver=None) for p in POINTS[:2]])
    floor=np.eye(4)
    floor[2,3]=-1.
    world=[dict(id='b',pose=box['pose'],size=box['size_m'],category='carton'),
           dict(id='floor',pose=floor.tolist(),size=[4.,4.,.02],category='workspace_boundary')]
    attempts=[]
    empty=[]
    def option(planner,box,nominal,actual,point,belt,qe,sub,tag,client,cancelled,row):
        i=POINTS.index(tuple(point))
        attempts.append(i)
        if i==0 and case=='ik_fail':
            row['reason']='NO_RELEASE_IK'
            return None
        return fake.region_release_option(point,qe,[],nominal,0,sub,tag,cancelled,client)
    original=fake.plan_empty_return
    def returning(*args):
        empty.append(POINTS.index(fake.point_of(args[4]['q_release'])))
        return original(*args)
    monkeypatch.setattr(release,'option',option)
    monkeypatch.setattr(fake,'plan_empty_return',returning)
    r=dict(attachment=np.eye(4),actual=np.eye(4),rejected=[],region_tried=[])
    def run():
        return SinglePlanner.region_transfer(fake,[0.]*6,[0.]*6,r,'OUTWARD',world,box,candidate,tmp_path,
            lambda _:None,None,fake.plan,1.,None,[],clients=list('abcd'),extraction=dict(record='x'))
    if choice is None:
        with pytest.raises(DetachAuditRejected):
            run()
        assert not empty
    else:
        assert run() is not None and empty==[choice]
        assert r['release_region']['chosen']['point']==list(POINTS[choice])
    assert attempts==checked and fake.planned==[POINTS[i] for i in planned]
    assert not fake.overlaps
