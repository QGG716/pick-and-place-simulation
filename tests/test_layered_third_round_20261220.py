"""R3 work accounting, laziness and irreversible rejection of an attempted pose."""
from types import SimpleNamespace as NS
import numpy as np
import pytest
from test_layered_pick_20261219 import rebound,tool,topology,touch_search,mock_search
from unloading_sim.workbench.single_carton import geometry as geo,layered_direct as direct,layered as lp

def setup(top=True,upper=False):
    b=dict(rebound(),id='b',grip_face='top' if top else 'front',layer_measurement=dict(layer='UPPER' if upper else 'LOWER'),layered_points=[])
    model=NS(robot=NS(joints=[]))
    p=NS(direct_observation_id='frozen',coordinate_model=model,deadline=None,preplan_stop_new_work=lambda *a:None)
    ctx=direct.context(p,b,lambda:False)
    return b,p,ctx

@pytest.mark.parametrize('step',[.005,.01,.05])
def test_no_grid_no_numerical_estimate_and_lazy_second(monkeypatch,step):
    b,p,ctx=setup();search=touch_search(min_sealing_cups=1);search['top_contact']['placement']['grid_step_m']=step
    monkeypatch.setattr(geo,'valid_cups_many',lambda *a,**k:pytest.fail('grid called'))
    from unloading_sim.workbench.single_carton.layered_reach import Estimate
    monkeypatch.setattr(Estimate,'solve',lambda *a:pytest.fail('numerical estimate called'))
    gen=geo.contact_candidates(b,tool(),topology(),search,layered_start=(np.eye(4),0,(-3.,3.)),layered_direct=ctx)
    assert ctx['data']['candidates']==[]
    row,c=next(gen)
    assert len(ctx['data']['candidates'])==1
    assert ctx['data']['slots']==[['top',0]]
    assert ctx['data']['seal_batches']==[1]
    assert c is not None
    gen.close()
    assert len(ctx['data']['candidates'])==1

def test_failed_seal_uses_slot_and_retries_do_not_reset(monkeypatch):
    b,p,ctx=setup()
    monkeypatch.setattr(geo,'valid_cups',lambda T,f,r,*a,**k:{k:False for k in r})
    def run():return list(geo.contact_candidates(b,tool(),topology(),touch_search(min_sealing_cups=1),layered_start=(np.eye(4),0,(-3.,3.)),layered_direct=ctx))
    rows=run();assert rows and all(c is None for _,c in rows)
    before=len(ctx['data']['candidates']);assert 1<=before<=2
    assert run()==[] and len(ctx['data']['candidates'])==before
    assert direct.context(p,b,lambda:False)['data'] is ctx['data']

def test_cancel_before_generation(monkeypatch):
    b,p,ctx=setup();ctx['guard']=lambda:(_ for _ in ()).throw(ValueError('CANCELLED'))
    gen=geo.contact_candidates(b,tool(),topology(),touch_search(min_sealing_cups=1),layered_start=(np.eye(4),0,(-3.,3.)),layered_direct=ctx)
    with pytest.raises(ValueError,match='CANCELLED'):next(gen)
    assert not ctx['data']['candidates']

def test_full_failure_then_second_success_is_sequential(monkeypatch,tmp_path):
    from unloading_sim.workbench.single_carton import pipeline
    p,events,_=mock_search(monkeypatch)
    p.direct_observation_id='frozen';p.coordinate_model=None
    b=dict(id='b',layered_points=[])
    ctx=direct.context(p,b,lambda:False)
    def candidates():
        for i in range(3):
            events.append(('generate',i));r=dict(index=i,screen='NOT_STARTED');ctx['data']['candidates'].append(r)
            yield r,dict(id=i,active_ids=[1])
    def full(planner,q,w,b,rows,*args):
        i=rows[0][0];events.append(('full',i));return {'index':i} if i==1 else None
    monkeypatch.setattr(pipeline,'pipelined_candidates',full)
    assert direct.search(p,np.zeros(6),[],b,candidates(),tmp_path,lambda *a:None,lambda:False,[])
    assert events==[('generate',0),('screen',0),('full',0),('generate',1),('screen',1),('full',1)]

@pytest.mark.parametrize('stop',['CANCELLED','deadline','blocked'])
def test_no_backups_after_stop(monkeypatch,tmp_path,stop):
    from unloading_sim.workbench.single_carton import pipeline
    from unloading_sim.workbench.single_carton.planner import PlanningBudgetExhausted,TargetBlocked
    p,events,_=mock_search(monkeypatch);p.direct_observation_id='frozen';p.coordinate_model=None
    b=dict(id='b',layered_points=[]);ctx=direct.context(p,b,lambda:False)
    def candidates():
        for i in range(3):
            events.append(('generate',i));r=dict(index=i,screen='NOT_STARTED');ctx['data']['candidates'].append(r)
            yield r,dict(id=i,active_ids=[1])
    def full(*args):
        if stop=='blocked':raise TargetBlocked('WHOLE_CARTON')
        if stop=='deadline':raise PlanningBudgetExhausted('TEST_DEADLINE')
        raise ValueError('CANCELLED')
    monkeypatch.setattr(pipeline,'pipelined_candidates',full)
    if stop=='blocked':
        assert direct.search(p,np.zeros(6),[],b,candidates(),tmp_path,lambda *a:None,lambda:False,[]) is None
        assert 'b' in p.layered_blocked
    else:
        with pytest.raises((ValueError,PlanningBudgetExhausted)):
            direct.search(p,np.zeros(6),[],b,candidates(),tmp_path,lambda *a:None,lambda:False,[])
    assert [e for e in events if e[0]=='generate']==[('generate',0)]

@pytest.mark.parametrize('width,density',[(.1,2),(.4,20),(.8,100)])
def test_surface_size_and_support_do_not_expand_pose_budget(monkeypatch,width,density):
    b,p,ctx=setup()
    for f in b['faces']:
        f['size_m']=[width,width]
        f['support_points_uv_m']=np.array(np.meshgrid(np.linspace(-width/2,width/2,density),np.linspace(-width/2,width/2,density))).reshape(2,-1).T.tolist()
        f['support_radius_m']=width/density*2
    calls=[]
    original=geo.valid_cups
    def counted(T,*a,**kw):calls.append(np.array(T));return original(T,*a,**kw)
    monkeypatch.setattr(geo,'valid_cups',counted)
    monkeypatch.setattr(geo,'valid_cups_many',lambda *a,**kw:pytest.fail('grid'))
    list(geo.contact_candidates(b,tool(),topology(),touch_search(min_sealing_cups=1),layered_start=(np.eye(4),0,(-3.,3.)),layered_direct=ctx))
    assert len(calls)==len(ctx['data']['candidates'])<=2

def test_cross_face_uses_same_frozen_budget_and_new_frame_gets_new_budget():
    b,p,c=setup();c['data']['candidates']=[dict(index=i) for i in range(3)]
    front=dict(b,grip_face='front')
    cf=direct.context(p,front,lambda:False)
    assert cf['data'] is c['data']
    assert list(geo.contact_candidates(front,tool(),topology(),touch_search(min_sealing_cups=1),layered_start=(np.eye(4),0,(-3.,3.)),layered_direct=cf))==[]
    p.direct_observation_id='new_frame'
    assert not direct.context(p,front,lambda:False)['data']['candidates']

def test_missing_top_front_fallback_only_one_pose():
    from test_layered_pick_20261219 import front_box
    b,p,ctx=setup()
    b=dict(front_box(),id='b',grip_face='front',layer_measurement=dict(layer='LOWER'),layered_points=[])
    rows=list(geo.contact_candidates(b,tool(),topology(),touch_search(min_sealing_cups=1),layered_start=(np.eye(4),0,(-3.,3.)),layered_direct=ctx))
    assert len(rows)<=1 and ctx['data']['slots']==[['front',2]]

def test_native_batch_seed_counter_counts_dispatched_seeds():
    import threading,time
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    p=NS(deadline=time.monotonic()+5,pool_lock=threading.Lock(),ipc_executors={},direct_dispatch_ledger={},abandoned=set())
    client=NS(request=lambda *a,**kw:dict(status='SUCCESS'))
    try:
        SinglePlanner.bounded_request(p,client,dict(op='sc_ik_batch',ik_seeds=[[0]*6 for _ in range(12)]),2,lambda:False,'test-ik')
        assert p.direct_dispatch_ledger['native_dispatches']==[dict(name='test-ik',operation='sc_ik_batch',seed_count=12)]
    finally:
        for client,executor in p.ipc_executors.values():executor.shutdown(wait=True)
