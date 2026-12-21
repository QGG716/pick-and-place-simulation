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
    m=NS(config=dict(vacuum=dict(release_above_kpa=-10.),continuous_job={}),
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


def test_prepare_fresh_empty_scene_only_and_cancel(monkeypatch):
    m=manager()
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
    ui=NS(manager=m,details=Mock(),root=None,confirmed_job=Mock())
    ask=Mock(return_value=False)
    monkeypatch.setattr('tkinter.messagebox.askokcancel',ask)
    SingleWorkbench.confirm_home(ui,value)
    assert '89.914' in ask.call_args.args[1] and '-91.700' in ask.call_args.args[1]
    assert m.reset is None and not ui.confirmed_job.called and not m.service.submit.called


def test_already_at_start_does_not_move():
    m=manager()
    sample=m.service.snapshot()
    sample['q']=np.deg2rad(home.GOAL_DEG)
    m.service.snapshot.side_effect=lambda: sample
    assert home.prepare(m)['already_there']
    m.service.submit.assert_not_called()
