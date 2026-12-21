"""No machine, camera, serial commands or simulated lift in the field adapter tests."""
from copy import deepcopy
from types import SimpleNamespace as NS
from threading import Event

import numpy as np
import pytest

from unloading_sim.workbench.continuous.job import ContinuousJob
from unloading_sim.workbench.single_carton import field_layered as field
from unloading_sim.workbench.single_carton import cycle, lift_sensor
from test_fast_cycle_20261216 import make, to_vacuum


def config():
    return dict(layered_pick=dict(mode='FIELD_LAYERED_PICK',basis='test',lift=dict(mode='LIVE_SETTLED_HEIGHT'),
                rolling_layer=True,strict_pose_budget=True,direct_lazy_poses=True,compact_candidates=True,
                prepare_per_layer=True,separate_preparation_budget=True),
        continuous_job=dict(receiver_clearing=dict(wait_position='BEFORE_TRANSFER',clearing_time_s=3.),
            batch=dict(next_carton_start=dict(mode='RELEASE_POSE_DIRECT'),frame_validity_s=90.),plan_validity_s=30.),
        site_layout=dict(lift=dict(source='DRAW_WIRE_SENSOR')),lift_control=dict(mode='VACUUM_BOARD_SERIAL',target_range_mm=[0,100]),
        batch_preplan_process=dict(mode='SEPARATE_PROCESS'),start_joint_check='ENABLED')


def test_field_requires_real_lift_and_bounded_isolated_lookahead():
    cfg=config()
    field.check_settings(cfg,cfg['layered_pick'])
    for change in (dict(lift=dict(mode='SIMULATED_BOARD')),dict(lift_stack_record_only=True),
                   dict(strict_pose_budget=False),dict(rolling_layer=False)):
        with pytest.raises(ValueError):
            field.check_settings(cfg,dict(cfg['layered_pick'],**change))
    for key in ('lift_control','site_layout','continuous_job','batch_preplan_process'):
        with pytest.raises(ValueError):
            field.check_settings(dict(cfg,**{key:{}}),cfg['layered_pick'])


def test_frozen_window_is_rechecked_with_current_calibration(monkeypatch):
    sensor=dict(stationary_tolerance_m=.001,max_age_s=.2,stationary_window_s=.4,uncertainty_m=.005,
                identity_sha256='cal',calibration=dict(mode='ONE_POINT_SCALE',scale=1.,basis='test',
                    points=[dict(reading_m=.035,overall_height_m=.423)]))
    mechanism=NS(overall_height_cad_m=.346,state=lambda _:None,range_h_m=(0.,.6))
    state=dict(source=lift_sensor.SOURCE,reading_m=.034,config_sha256='cal')
    height=NS(sensor=sensor,calibrated=True,mechanism=mechanism,range_m=mechanism.range_h_m,
              canonical=lambda n:state if n==34 else None)
    monkeypatch.setattr(field,'LiftHeight',lambda *_:height)
    samples=[lift_sensor.LiftSample(.034,t,lift_sensor.CHECKED,'83') for t in (500000000,1000000000)]
    evidence=lift_sensor.freeze_lift(samples,sensor,mechanism,1000000000)
    obs=NS(lift_state=state,lift_evidence=evidence,frame=NS(stamp=NS(received_monotonic_ns=1000000000)))
    assert field.verified_height(config(),obs) is height
    for attr in ('simulated_preparation','lift_state','lift_evidence'):
        bad=deepcopy(obs)
        setattr(bad,attr,True if attr=='simulated_preparation' else None)
        with pytest.raises(ValueError):field.verified_height(config(),bad)
    obs.lift_evidence['window_samples'][0]['reading_m']=.039
    with pytest.raises(ValueError,match='NOT_STATIONARY'):field.verified_height(config(),obs)


def test_live_height_requires_fresh_read_and_rejects_change():
    m=NS(lift=NS(height=NS(calibrated=True,canonical=lambda mm:dict(mm=mm)),settled_mm=34),
         observation=NS(lift_state=dict(mm=34)))
    seen=[]
    m._lift_gate=lambda:seen.append(True)
    field.require_live_height(m)
    assert seen
    m.lift.settled_mm=35
    with pytest.raises(ValueError,match='HEIGHT_CHANGED'):field.require_live_height(m)


def test_frame_generation_target_and_layout_are_bound(monkeypatch):
    obs=NS(frame=NS(observation_id='rgbd'),generation=4,q_start=[0.]*6,lift_state=dict(h_m=.076,h_interval_m=[.071,.081]))
    layout=dict(mechanism=dict(lift=dict(obs.lift_state,sensor=obs.lift_state)))
    scene=dict(observation_id='rgbd',layout_registration=dict(identity=layout))
    box=dict(id='b',grip_face='front',layer_measurement=dict(layer='UPPER'),layered_points=[dict(xy=[0.,0.],receiver=None)])
    scene['layered_preparation']=field.binding(obs,scene,[box],False)
    monkeypatch.setattr(field,'verified_height',lambda *a:None)
    field.validate(config(),obs,scene,[box],False)
    for change in (dict(id='other'),dict(grip_face='top')):
        with pytest.raises(ValueError):field.validate(config(),obs,scene,[dict(box,**change)],False)
    obs.generation+=1
    with pytest.raises(ValueError):field.validate(config(),obs,scene,[box],False)
    layout['mechanism']['lift']['h_m']+=.01
    with pytest.raises(ValueError,match='LAYOUT_HEIGHT'):field.binding(obs,scene,[box],False)


def loaded():
    c,t,r,v,events=to_vacuum(make())
    v.kpa=-80.
    t.step(.73); c.tick(); r.finish(); c.tick()
    assert c.state=='TRANSFER_LOADED'
    r.finish()
    return c,t,r,v,events


def test_delayed_feedback_never_opens_valve_before_fk_or_after_timeout():
    for expires in (True,False):
        c,t,r,v,events=loaded()
        def pending(*args):
            raise cycle.ReleasePosePending('RELEASE_FK_CHANGED')
        c.release_check=pending
        c.tick()
        assert not c.release_sent and v.commands==['grip']
        c.release_check=lambda *args:None
        t.step(3.1 if expires else .1)
        c.tick()
        if expires:
            assert not c.release_sent and 'TIMEOUT' in c.reason
        else:
            assert c.release_sent and v.commands==['grip','release']


@pytest.mark.parametrize('action',['DIRECT','RETURN'])
def test_yz_never_skips_withdraw_and_uses_its_endpoint(action):
    c,t,r,v,events=loaded()
    c.field_rolling=True
    seen=[]
    c.after_withdraw=lambda _,q:seen.append(q.tolist()) or dict(action=action)
    c.tick()
    v.kpa=-1.;t.step(.1);c.tick()
    assert c.state=='WITHDRAW_EMPTY' and not seen
    r.finish();c.tick()
    assert c.state==cycle.WAIT_NEXT
    c.tick()
    assert seen==[field.successor_start(c.plan)]
    if action=='DIRECT':
        assert c.state=='COMPLETE' and c.ended_at==cycle.WITHDRAW_END
    else:
        assert c.state=='RETURN_EMPTY'


def test_landing_replaces_only_pose_and_preserves_withdrawal_envelope():
    drop=dict(source_object_id='a',object=dict(size=[1,2,3],pose='at_release'))
    landed=dict(id='a',size=[1,2,3],pose='at_landing')
    plan=dict(segments=[dict(stage='withdraw'),dict(package=dict(evidence=dict(
        released_carton=dict(landed=dict(released_carton=landed)))))])
    assert field.landing_obstacle(plan,drop)['object']['pose']=='at_landing'
    assert drop['object']['pose']=='at_release'
    landed['id']='bad'
    with pytest.raises(ValueError):field.landing_obstacle(plan,drop)


def test_unfinished_successor_does_not_hold_arm_at_release(tmp_path):
    cfg=dict(config(),record_root=str(tmp_path))
    obs=NS(generation=1)
    manager=NS(lift_height_changed=lambda _:None,backend=NS(observation_generation=1))
    job=ContinuousJob.__new__(ContinuousJob)
    job.manager=manager;job.config=cfg;job.settings=cfg['continuous_job'];job.stop_requested=Event()
    c=NS(grip_failed=False,clock=lambda:10.,entered=10.,record_only=None)
    holder=dict(set=True,pre=dict(direct=True,thread=NS(is_alive=lambda:True),cancel=Event()))
    decision=job._next_start_decision(holder,dict(observation=obs),c,np.zeros(6))
    assert decision==dict(action='RETURN',reason='NO_BOUNDED_READY_COST')
    c.record_only=True;c.release_confirmed=False;c.pressure_evidence=lambda:None
    assert job._next_start_decision(holder,dict(observation=obs),c,np.zeros(6))['reason']=='PRESSURE_UNCONFIRMED_REOBSERVE'
    assert holder['pre']['cancel'].is_set()
    manager.backend.observation_generation+=1
    with pytest.raises(ValueError,match='INVALIDATED'):
        job._next_start_decision(holder,dict(observation=obs),c,np.zeros(6))


def segment(stage,seconds):
    return dict(stage=stage,package=dict(evidence={},prepared=dict(
        points=[dict(q=[0.]*6)],send_duration_s=seconds)))


@pytest.mark.parametrize('approach,action',[(1.,'DIRECT'),(6.,'RETURN')])
@pytest.mark.parametrize('debug',[False,True])
def test_roll_uses_only_preview_and_rechecks_the_promoted_content(approach,action,debug):
    cfg=config()
    previous=dict(q_release=[0.]*6,q_return=[0.]*6,
                  segments=[segment('detach_transfer',2.),segment('return_empty',3.)])
    obs=NS(generation=2,frame=NS(observation_id='f'),lift_state=dict(reading_m=.034))
    planner=NS(authority=NS(session='s'),task_generation=12,site=dict(time_scale=2),
               limits=NS(arrays=lambda:(None,None,np.ones(6),np.ones(6))))
    manager=NS(lift_height_changed=lambda _:None,backend=NS(observation_generation=2),plan=previous,planner=planner)
    plan=dict(target=dict(id='next'),q_start=[0.]*6,receiver_drop_assumption=dict(
        previous_drop=dict(field_layer_pair=True,source_task_id='a')),
        segments=[segment('approach',approach),segment('contact',1.),segment('return_empty',3.)])
    pre=NS(session='s',generation=12,preview=field.route_preview(plan))
    handle=dict(observation=obs,preplan=pre,plan_ready_s=9.,task_id='b')
    head=dict(frame_s=5.,observation=obs)
    holder=dict(set=True,pre=dict(previous_task='a',handle=handle,direct=True,thread=NS(is_alive=lambda:False)))
    job=ContinuousJob.__new__(ContinuousJob)
    job.manager=manager;job.config=cfg;job.settings=cfg['continuous_job'];job.stop_requested=Event();job.clock=lambda:10.
    c=NS(grip_failed=False,clock=job.clock,entered=10.,record_only=None,release_s=6.,plan=previous)
    if debug:
        from unloading_sim.workbench.single_carton.vacuum import DEBUG_REMOVAL, PRESSURE_RECORD_ONLY_MODE
        c.record_only=dict(mode=PRESSURE_RECORD_ONLY_MODE,grip_dwell_s=.7,release_dwell_s=.6,basis='test')
        cfg['vacuum']=dict(pressure_record_only=c.record_only,debug_carton_removal=dict(mode=DEBUG_REMOVAL,basis='test'))
        c.vacuum=NS(holding=False,check_shared_board=lambda:None)
        c.debug_removal=True
        c.release_attempted=c.release_confirmed=True
        c.release_sent=False
        c.pressure_evidence=lambda:dict(held=None,released=None)
        c.record=lambda **kw:None
        for obj,key in ((c.vacuum,'holding'),(c,'release_attempted'),(c,'release_confirmed'),(c,'debug_removal')):
            was=getattr(obj,key)
            setattr(obj,key,not was)
            with pytest.raises(ValueError,match='DEBUG_RELEASE_PHASE_NOT_COMPLETE'):
                job._next_start_decision(holder,head,c,np.zeros(6))
            setattr(obj,key,was)
    result=job._next_start_decision(holder,head,c,np.zeros(6))
    assert result['action']==action and result['comparison']['route']==action
    pre.plan=plan
    assert field.check_handover(manager,head,handle,'a') is plan
    pre.plan['target']['id']='swapped'
    with pytest.raises(ValueError,match='PREVIEW_MISMATCH'):
        field.check_handover(manager,head,handle,'a')
    planner.task_generation+=1
    with pytest.raises(ValueError,match='PREPLAN_INVALIDATED'):
        field.check_handover(manager,head,handle,'a',preview=True)


@pytest.mark.parametrize('corners,faces,layer,expected',[
    ((-.12,.04), ('top','front'), 'LOWER', True),
    ((-.26,-.11), ('top','front'), 'LOWER', False),
    ((.03,.20), ('top','front'), 'LOWER', False),
    ((-.12,.04), ('top',), 'LOWER', False),
    ((-.12,.04), ('front',), 'LOWER', False),
    ((-.12,.04), ('top','front'), 'UPPER', False),
])
def test_centerline_backup_is_a_dual_measured_lower_face_only(corners,faces,layer,expected):
    box=dict(measured_box=dict(corners_m=[[0,y,0] for y in corners]))
    bound=[dict(grip_face=name,layer_measurement=dict(layer=layer)) for name in faces]
    setting=dict(strict_pose_budget=True,defer_first_top=True)
    assert field.centerline_backup(box,bound,setting) is expected
    for key in setting:
        assert not field.centerline_backup(box,bound,dict(setting,**{key:False}))


@pytest.mark.parametrize('backup,result,reason,reserved',[
    (True,'DEFERRED','approach_IK_NOT_FOUND',True),
    (False,'DEFERRED','approach_IK_NOT_FOUND',False),
    (True,'FULL_PLAN_FAILED','approach_IK_NOT_FOUND',False),
    (True,'DEFERRED','OTHER',False),
])
def test_second_slot_stays_available_for_front_only_on_deferred_top_ik(monkeypatch,backup,result,reason,reserved):
    from unloading_sim.workbench.single_carton import layered_direct as ld
    called=[]
    monkeypatch.setattr(ld,'choose',lambda *args,**kwargs:called.append((args[0]['grip_face'],args[6])))
    box=dict(grip_face='top',centerline_front_backup=backup,layer_measurement=dict(layer='LOWER'))
    first=dict(face='top',slot=0,result=result,screen_reason=reason)
    data=dict(candidates=[first],slots=[['top',0]],events=[],times=dict(direct=0.))
    ctx=dict(data=data,strict=True,compact=True,model=None,guard=lambda:None)
    for item in (box,dict(box,grip_face='front')):
        assert not list(ld._generate(item,None,None,None,None,None,context=ctx))
    assert called==([('front',2)] if reserved else [('top',1),('front',2)])
    assert [e['event'] for e in data['events']]==(['RESERVE_FRONT'] if reserved else [])
