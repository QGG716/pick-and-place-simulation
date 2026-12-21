"""R6, offline only. Test the decision and permit boundaries independently of native replay."""
from types import SimpleNamespace as NS
import time
import numpy as np
import pytest

from test_layered_pick_20261219 import board
from test_site_mechanism import synthetic, LiftMechanism
from unloading_sim.workbench.single_carton import layered_roll as roll, layered_direct as direct
from unloading_sim.workbench.controlled.trajectory import Limits


def route(a=1.,tail=2.):
    return dict(approach=a,contact=.1,detach_transfer=tail,return_empty=.9)


@pytest.mark.parametrize('ready,clear,back,tail,choice',[
    (0.,0.,0.,2.,'DIRECT'), (.1,0.,0.,2.,'RETURN'), (.01,0.,0.,2.,'RETURN'),
    (.1,0.,.3,2.,'DIRECT'), (.1,2.,0.,2.,'RETURN'), (.0,.0,0.,2.5,'RETURN')])
def test_cadence(ready,clear,back,tail,choice):
    r=roll.cadence(route(tail=tail),route(),empty=.01,clear=clear,direct_ready=ready,back_ready=back)
    assert r['route']==choice
    assert r['extra_wait_s']==0.
    assert r['via_return']['uncovered_s']==pytest.approx(max(0.,back-.01))
    if clear:
        assert r['direct']['grip_s']==r['via_return']['grip_s']==clear


def test_start_correction_reverses_gain():
    assert roll.cadence(route(),route(),empty=.01)['route']=='DIRECT'
    assert roll.cadence(route(1.02),route(),empty=.01)['route']=='RETURN'


def test_unknown_cost_is_not_a_number():
    assert roll.choose_ready(False)['route']=='RETURN'
    with pytest.raises(ValueError): roll.cadence(route(np.nan),route(),empty=.1)
    with pytest.raises(ValueError): roll.cadence(route(),{},empty=.1)


def test_joint_lower_bound():
    limits=Limits([-6]*6,[6]*6,[2]*6,[1]*6)
    assert roll.travel_bound([0]*6,[0,1,0,0,0,0],limits,2)==pytest.approx(4.)
    assert roll.travel_bound([0]*6,[5]*6,limits,1)==pytest.approx(4.5)


def test_intersect_row_before_selecting_a_representative():
    lo,hi=np.array([-5.,-2.]),np.array([5.,3.])
    clipped=direct.row_interval(lo,hi,1,[(np.array([1.,0.]),2.),(np.array([0.,1.]),1.25)])
    np.testing.assert_allclose(clipped,[[-.75,0.],[.75,0.]])
    assert direct.row_interval(lo,hi,1,[(np.array([1.,-3.]),1.)]) is None
    np.testing.assert_allclose([lo,hi],[[-5.,-2.],[5.,3.]])


def link_state(b,tmp_path):
    x=roll.RollingLink(tmp_path,'next',None)
    x.board=b
    x.q=[0.]*6
    x.a={}
    x.scene,x.boxes={},[]
    x.observation=NS(frame=NS(observation_id='obs'))
    x.identity=roll.digest([{},[],'obs'])
    x.mm,x.generation,x.auth=b.mm,b.generation,7
    x.planner=NS(authority=NS(session=7))
    x.confirm=lambda:pytest.fail('No feedback for a pure decision')
    x.began=x.frame_started=time.monotonic()
    x.job=dict(batch=dict(frame_validity_s=10.),plan_validity_s=5.)
    x.cancelled=lambda:b.locks.stopped
    c=NS(release_confirmed=True,release_sent=True,grip_failed=False,vacuum=NS(holding=False),
         release_s=b.now,pressure_evidence=lambda:dict(held=True,released=True))
    return x,c


def test_do_not_wait_a_tenth_for_ten_milliseconds(board,tmp_path):
    b,_=board
    x,c=link_state(b,tmp_path)
    x.deadline=x.began+.100
    x.ready.wait=lambda *a:pytest.fail('Should not wait even one tick')
    x.evidence['comparison']=roll.cadence(route(),route(),empty=.010)
    start=b.now
    assert x.decide(c,x.q)['action']=='RETURN'
    assert x.evidence['wait_plan_s']==0 and b.now==start


@pytest.mark.parametrize('failure',['height','scene','frame','generation','authorization','holding','pressure',
    'release','grip','cancel','expired','motion','hard_offset'])
def test_fault_does_not_choose_either_stale_path(board,tmp_path,failure):
    b,_=board
    x,c=link_state(b,tmp_path)
    q=np.zeros(6)
    if failure=='height':b.mm+=1
    if failure=='scene':x.scene['obstacle']=1
    if failure=='frame':x.observation.frame.observation_id='other'
    if failure=='generation':b.generation+=1
    if failure=='authorization':x.planner.authority.session+=1
    if failure=='holding':b.locks.holding=True
    if failure=='pressure':c.pressure_evidence=lambda:dict(held=True,released=False)
    if failure=='release':c.release_confirmed=False
    if failure=='grip':c.grip_failed=True
    if failure=='cancel':b.locks.stopped=True
    if failure=='expired':x.frame_started-=11.
    if failure=='motion':b.locks.stationary=False
    if failure=='hard_offset':q[0]=2.
    with pytest.raises((ValueError,RuntimeError)):x.decide(c,q)


def test_two_independent_releases_and_lost_feedback(board):
    b,_=board
    ok=True
    for delay in [4.,3.]:
        gate=roll.ReceiverGate(b,b.now,delay,lambda:ok,lambda:False,6.)
        gate.before_grip()
        assert gate.evidence['wait_before_grip_s']==pytest.approx(delay)
    ok=False
    with pytest.raises(ValueError,match='FEEDBACK_INVALID'):gate.remaining()
    stuck=roll.ReceiverGate(b,b.now,30.,lambda:True,lambda:False,4.)
    with pytest.raises(ValueError,match='TIMEOUT'):stuck.before_grip()


def test_one_charge_for_prediction_and_correction(tmp_path):
    x=roll.RollingLink(tmp_path,'next',None)
    x.share=dict(limit_s=10.,used_s=0.)
    x.charge(8.5)
    x.charge(.9)
    assert x.share['remaining_s']==pytest.approx(.6)
    x.charge(.7)
    assert x.share['remaining_s']==0.


def test_same_frozen_target_cannot_claim_twice_even_with_new_planner():
    session=roll.job.LayerSession()
    p=NS()
    session.claim_target(p,'original','box',10.,[0,2])
    p.direct_pose_ledgers[('original','box')]=dict(candidates=[{'rejected':True}])
    with pytest.raises(ValueError,match='ALREADY_BUDGETED'):
        session.claim_target(NS(),'original','box',20.,[2])
    q=NS()
    session.claim_target(q,'fresh','box',20.,[2])
    assert p.direct_pose_ledgers is q.direct_pose_ledgers
    assert ('fresh','box') not in q.direct_pose_ledgers
    session.execution_fault='PRESSURE_UNKNOWN'
    with pytest.raises(ValueError,match='EXECUTION_FAULT'):
        session.claim_target(q,'third','box',20.,[2])


def test_late_callback_cannot_promote_after_close(tmp_path):
    import threading
    x=roll.RollingLink(tmp_path,'late',None)
    class Staged:
        state='READY'
        def wait_cleanup(self,timeout):return True
        def discard(self):self.state='DISCARDED'
        def promote(self):pytest.fail('late promotion')
    def late():
        x.stop.wait()
        x.pre=Staged()
        x.ready.set()
    x.thread=threading.Thread(target=late)
    x.thread.start()
    x.close()
    assert x.ready.is_set() and not x.thread.is_alive() and x.pre.state=='DISCARDED'


def test_duplicate_commit_rejected_and_pressure_required():
    session=roll.job.LayerSession()
    sim=dict(state='COMPLETE',release_confirmed=True,may_hold=False,release_sent=True,
             q_end=[0.]*6,pressure={'held':False,'released':True})
    plan=dict(segments=[],target=dict(grip_face='top'),candidate_index=0,candidate=dict(active_ids=[]),
              release={},q_release=[0.]*6,q_return=[0.]*6)
    row={'simulation':sim}
    with pytest.raises(ValueError,match='PRESSURE'):
        roll.commit(session,row,{'id':'x'},plan)
    assert not session.taken
    sim['pressure']['held']=True
    roll.commit(session,row,{'id':'x'},plan)
    with pytest.raises(ValueError,match='ALREADY_COMMITTED'):
        roll.commit(session,row,{'id':'x'},plan)
    assert len(session.removed)==1


@pytest.mark.parametrize('origin',['release','withdraw'])
def test_ready_switch_uses_actual_endpoint_without_duplicate_feedback(board,tmp_path,origin):
    b,_=board
    x,c=link_state(b,tmp_path)
    x.q=[.2]*6 if origin=='withdraw' else [.1]*6
    x.ready.set()
    x.pre=NS(plan={})
    x.validate=lambda:None
    x.compare=lambda plan:roll.cadence(route(),route(),empty=1.)
    x.evidence['start_at']=origin
    t=b.now
    assert x.decide(c,x.q)['action']=='DIRECT'
    assert b.now==t and x.evidence['wait_plan_s']==0.


def test_frame_owner_preserves_pending_in_denominator(monkeypatch):
    from unloading_sim.workbench.continuous import job
    monkeypatch.setattr(job,'settings',lambda cfg:dict(batch={},target_order={}))
    monkeypatch.setattr(job,'target_order',lambda boxes,*a:dict(layers=[
        dict(order=[b['detection_index'] for b in boxes],top_m=.2)]))
    s=roll.job.LayerSession()
    boxes=[dict(detection_index=i) for i in (1,0,2)]
    _,first=s.frame_requests({},boxes,[],np.eye(4))
    assert [v['target'] for v in first]==[1,0,2] and first[0]['budget']==30.
    _,second=s.frame_requests({},boxes[1:],[],np.eye(4))
    s.reject_request(boxes,second[0],'BOTTOM_ENVELOPE')
    assert second[1]['target']==2 and second[1]['budget']==10.
    assert s.pending==boxes[1:2]
    s.execution_fault='stopped'
    s.new_frame()
    assert not s.pending and not s.taken and not s.failed
    with pytest.raises(ValueError,match='SESSION_MUST_STOP'):
        s.frame_requests({},boxes,[],np.eye(4))


@pytest.mark.parametrize('flag',['rolling_layer','streamline_planning','strict_pose_budget'])
def test_r6_flags_are_explicit_booleans(flag):
    from unloading_sim.workbench.single_carton import layered
    with pytest.raises(ValueError,match='MUST_BE_BOOLEAN'):
        layered.settings(dict(layered_pick=dict(mode=layered.MODE,**{flag:1})))
    with pytest.raises(ValueError,match='ROLLING_REQUIRES_DIRECT_PAIR'):
        layered.settings(dict(layered_pick=dict(mode=layered.MODE,rolling_layer=True)))
    with pytest.raises(ValueError,match='STRICT_REQUIRES_COMPACT_ELBOW_REGIONS'):
        layered.settings(dict(layered_pick=dict(mode=layered.MODE,strict_pose_budget=True)))


def test_registered_rejections_and_flip_consume_both_slots(monkeypatch):
    from test_layered_third_round_20261220 import setup
    box,planner,_=setup()
    planner.site=dict(layered_pick=dict(strict_pose_budget=True,compact_candidates=True,refine_top_reach=True))
    ctx=direct.context(planner,box,None)
    face=dict(center_m=[0.,0.,0.],u=[1.,0.,0.],v=[0.,1.,0.])
    args=(None,None,None,None,np.zeros(3),None,None,None,None,None,None,None)
    def two_rotations(*a,**kwargs):
        slot=a[6]
        r=np.eye(3) if slot==0 else np.diag([-1.,-1.,1.])
        return (0,r,r[:,0],'+X',np.zeros(2),1,[],face,{},.06,r[:,2],1,'ELBOW_CHORD_REGION')
    monkeypatch.setattr(direct,'choose',two_rotations)
    monkeypatch.setattr(direct,'elbow_disks',lambda *a:[(np.ones(2),.1)])
    check=direct.registered_reach
    def after_registration(row,xy,disks):
        assert ctx['data']['events'][-1]['event']=='REGISTER'
        assert ctx['data']['candidates'][-1] is row
        return check(row,xy,disks)
    monkeypatch.setattr(direct,'registered_reach',after_registration)
    for target in (box,box,dict(box,grip_face='front')):
        assert not list(direct._generate(target,{},args,None,None,None,context=ctx))
    data=ctx['data']
    assert data['geometry_work']['reach_checks']==len(data['candidates'])==2
    assert not data['seal_batches']
    assert all(r['result']=='REGISTERED_ELBOW_REJECTED' for r in data['candidates'])
    assert data['candidates'][0]['tcp']!=data['candidates'][1]['tcp']


@pytest.mark.parametrize('change',['hard','spent','expired'])
def test_changed_feedback_or_exhausted_correction_cannot_promote(board,tmp_path,change):
    b,_=board
    link,_=link_state(b,tmp_path)
    link.ready.set()
    link.evidence['route']='DIRECT'
    link.validate=lambda:None
    link.confirm=lambda:None
    link.pre=NS(plan={'q_start':link.q},wait_cleanup=lambda timeout:True,
                promote=lambda:pytest.fail('invalidated successor was promoted'))
    link.deadline=time.monotonic()+(-1 if change=='expired' else 10)
    link.share={'remaining_s':0. if change=='spent' else 2.}
    actual=np.zeros(6)
    actual[0]=np.deg2rad(5. if change=='hard' else .08)
    with pytest.raises((ValueError,TimeoutError),match='HARD_CAP|NO_APPROACH_REPLAN_BUDGET'):
        link.take(actual)
