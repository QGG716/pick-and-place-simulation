"""No device, actuator or camera access. Only the final mock submit may start an empty move."""
from types import SimpleNamespace as NS
from unittest.mock import Mock
import threading
import time

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import manual_start as home
from unloading_sim.workbench.single_carton.ui import SingleWorkbench


def manager():
    q=np.deg2rad([60.,28.,-111.,-7.,90.,-119.])
    obs=NS(q_start=tuple(q), generation=7)
    journal=Mock(error=None)
    journal.thread.is_alive.return_value=True
    m=NS(task_id='test-task',config=dict(vacuum=dict(release_above_kpa=-10.),continuous_job={}),
         vacuum=NS(holding=False,task_id=None,pressure=lambda:dict(kpa=-2.)),
         stop_event=threading.Event(),closing=threading.Event(),busy=False,active=False,
         batch_active=False,cycle=None,backend=NS(observation_generation=7),observation=obs,
         service=Mock(),journal=journal,planner=Mock(),_reset_record=Mock(),progress=Mock(),
         _enter=Mock(),_lift_gate=Mock(),plan_remaining_s=lambda:60.,lift_height_changed=lambda _:None,
         reset=dict(kind=home.KIND,goal=home.goal(),segments=[dict(package='audited')],duration_s=2.))
    def sample():
        actual=np.deg2rad(home.GOAL_DEG) if m.service.submit.called else q
        return dict(source='LIVE',received_s=time.monotonic(),alarm=False,enabled=True,q=actual,velocity=[0.]*6)
    m.service.snapshot.side_effect=sample
    m.service.feedback.side_effect=lambda: (dict(state='SUCCEEDED',task_id='move',arrival_confirmed=True)
        if m.service.submit.called else dict(state='READY',capabilities=dict(payload_agrees=True)))
    m.service.submission_ticket.return_value=17
    m.service.submit.return_value='move'
    return m


def test_current_goal_and_confirmed_submission_once():
    assert home.goal()['q_deg']==[89.914,54.500,-122.007,67.461,92.754,-91.700]
    m=manager()
    assert home.execute(m)['max_error_deg']<1e-8
    with pytest.raises(ValueError):home.execute(m)
    m.service.submit.assert_called_once_with('audited',cancel_ticket=17)
    assert not m.busy and m.reset is None


@pytest.mark.parametrize('fault',['stop','held','expired','camera','lift','moved','pressure','velocity',
                                  'stale','wrong_goal','payload','unconfirmed','during_check'])
def test_block_before_submit(fault):
    m=manager()
    if fault=='stop':m.stop_event.set()
    if fault=='held':m.vacuum.holding=True
    if fault=='expired':m.plan_remaining_s=lambda:0
    if fault=='camera':m.backend.observation_generation+=1
    if fault=='lift':m.lift_height_changed=lambda _:'changed'
    if fault=='moved':m.observation.q_start=(0.,)*6
    if fault=='pressure':m.vacuum.pressure=lambda:dict(kpa=-62.)
    if fault in ('stale','velocity'):
        sample=m.service.snapshot()
        sample.update(dict(received_s=0) if fault=='stale' else dict(velocity=[float('nan')]*6))
        m.service.snapshot.side_effect=lambda:sample
    if fault=='wrong_goal':m.reset['goal']['q_deg'][0]=0.
    if fault=='payload':m.service.feedback.side_effect=lambda:dict(state='READY')
    if fault=='unconfirmed':m.service.feedback.side_effect=lambda:dict(state='STOP_UNCONFIRMED')
    if fault=='during_check':m._lift_gate.side_effect=m.stop_event.set
    with pytest.raises(ValueError):home.execute(m)
    m.service.submit.assert_not_called()
    assert m.reset is None


def test_stop_on_lost_motion_feedback():
    m=manager()
    m.service.feedback.side_effect=[dict(state='READY',capabilities=dict(payload_agrees=True)),dict(task_id='other')]
    with pytest.raises(ValueError):home.execute(m)
    m.service.request_stop.assert_called_once()


def test_prepare_fresh_empty_scene_only_and_cancel(monkeypatch,tmp_path):
    m=manager()
    m.config['record_root']=tmp_path
    result,m.reset=m.reset,None
    result['q_now']=m.observation.q_start
    m.standing_observer=NS(failure=None)
    def refresh():
        m.observation.frame=NS(stamp=NS(received_monotonic_ns=time.monotonic_ns()))
        m.standing=NS(observation=m.observation)
    m.request_standing_refresh=refresh
    m._bind_standing=Mock()
    m.evidence_flush=Mock()
    m.boxes,m.scene,m.folder=[],dict(world=['fixture']),None
    mock=Mock(return_value=result)
    monkeypatch.setattr(home,'plan',mock)
    value=home.prepare(m)
    assert mock.call_args.args[2]==[] and mock.call_args.args[-1] is m.scene
    ui=NS(manager=m,notice=Mock(),details=Mock(),root=None,confirmed_job=Mock())
    ask=Mock(return_value=False)
    monkeypatch.setattr('tkinter.messagebox.askokcancel',ask)
    SingleWorkbench.confirm_home(ui,value)
    assert '89.914' in ask.call_args.args[1] and '-91.700' in ask.call_args.args[1]
    assert m.reset is None and not ui.confirmed_job.called and not m.service.submit.called


def test_already_at_start_does_not_move(tmp_path):
    m=manager()
    m.config['record_root']=tmp_path
    sample=m.service.snapshot()
    sample['q']=np.deg2rad(home.GOAL_DEG)
    m.service.snapshot.side_effect=lambda: sample
    assert home.prepare(m)['already_there']
    m.service.submit.assert_not_called()


def fault_gauge(m):
    m.config['vacuum']['pressure_record_only']=dict(mode='RECORD_ONLY_SHORT_DWELL',grip_dwell_s=.7,
                                                    release_dwell_s=.6,basis='test')
    m.vacuum.pressure=lambda:dict(kpa=-1000.)
    m.reset['requires_empty_confirmation']=True


@pytest.mark.parametrize('case',['no_mode','no_confirmation','wrong_task','fault_after_dialog','real_vacuum',
                                 'holding','expired','alarm','stale','not_finite'])
def test_confirmation_is_narrow_and_bound_to_this_task(case):
    m=manager()
    fault_gauge(m)
    task=m.task_id
    if case=='no_mode':m.config['vacuum'].pop('pressure_record_only')
    if case=='no_confirmation':task=None
    if case=='wrong_task':task='different'
    if case=='fault_after_dialog':m.reset['requires_empty_confirmation']=False
    if case=='real_vacuum':m.vacuum.pressure=lambda:dict(kpa=-61.)
    if case=='holding':m.vacuum.holding=True
    if case=='expired':m.plan_remaining_s=lambda:0
    if case=='alarm':m.vacuum.pressure=Mock(side_effect=ValueError('VACUUM_BOARD_ALARM'))
    if case=='stale':m.vacuum.pressure=Mock(side_effect=ValueError('GRIPPER_PRESSURE_STALE'))
    if case=='not_finite':m.vacuum.pressure=lambda:dict(kpa=float('nan'))
    with pytest.raises(ValueError):home.execute(m,confirmed_empty_task=task)
    m.service.submit.assert_not_called()


@pytest.mark.parametrize('empty,move,stop',[(False,False,False),(True,False,False),(True,True,True),(True,True,False)])
def test_faulty_gauge_needs_two_explicit_confirmations(monkeypatch,tmp_path,empty,move,stop):
    m=manager()
    fault_gauge(m)
    m.config['record_root']=tmp_path
    result,m.reset=m.reset,None
    result.pop('requires_empty_confirmation')
    result['q_now']=m.observation.q_start
    m.standing_observer=NS(failure=None)
    def refresh():
        m.observation.frame=NS(stamp=NS(received_monotonic_ns=time.monotonic_ns()))
        m.standing=NS(observation=m.observation)
    m.request_standing_refresh=refresh
    m._bind_standing=Mock()
    m.evidence_flush=Mock()
    m.boxes,m.scene,m.folder=[],dict(world=['fixture']),None
    monkeypatch.setattr(home,'plan',Mock(return_value=result))
    value=home.prepare(m)
    assert value['empty_check_task']==m.task_id and not m.service.submit.called
    ui=NS(manager=m,notice=Mock(),details=Mock(),root=None,job_pending=True,confirmed_job=lambda k,fn:fn())
    dialogs=[]
    def ask_empty(title,text,**kw):
        assert '1000' in text and kw['default']=='no'
        dialogs.append('empty')
        if stop:m.stop_event.set()
        return empty
    def ask_move(title,text,**kw):
        assert kw['default']=='cancel'
        dialogs.append('move')
        return move
    monkeypatch.setattr('tkinter.messagebox.askyesno',ask_empty)
    monkeypatch.setattr('tkinter.messagebox.askokcancel',ask_move)
    SingleWorkbench.confirm_home(ui,value)
    assert dialogs==(['empty','move'] if empty and not stop else ['empty'])
    assert m.service.submit.call_count==int(empty and move and not stop)
    assert m.reset is None
    assert 'REQUESTED' in (tmp_path/'manual-start-events.jsonl').read_text()


def test_initial_refusal_recorded_before_observation(tmp_path):
    m=manager()
    m.reset=None
    m.config['record_root']=tmp_path
    m.vacuum.pressure=lambda:dict(kpa=-1000.)
    with pytest.raises(ValueError,match='-1000'):home.prepare(m)
    assert 'REFUSED' in (tmp_path/'manual-start-events.jsonl').read_text()
    m.service.submit.assert_not_called()
