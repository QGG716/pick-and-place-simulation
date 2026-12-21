"""No hardware. Run the field cycle, valve encoding and job gates over local fakes."""
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from test_fast_cycle_20261216 import make, RECORD_ONLY, VACUUM
from test_manual_start import manager, fault_gauge
from unloading_sim.workbench.continuous.job import ContinuousJob, JobEnded
from unloading_sim.workbench.single_carton import vacuum as V, manual_start as home
from unloading_sim.workbench.single_carton.cycle import WAIT_NEXT

DEBUG = dict(mode=V.DEBUG_REMOVAL, basis='test external removal')


def test_explicit_debug_only():
    assert not V.debug_removal(dict(VACUUM, pressure_record_only=RECORD_ONLY))
    with pytest.raises(ValueError):
        V.debug_removal(dict(VACUUM, debug_carton_removal=DEBUG))
    for bad in ('on', dict(DEBUG, basis=' '), dict(DEBUG, mode='ON'), dict(DEBUG, extra=True)):
        with pytest.raises(ValueError):
            V.debug_removal(dict(VACUUM, pressure_record_only=RECORD_ONLY, debug_carton_removal=bad))


def setup_cycle(kpa=-1000., write_fault='', age=0., alarm=None):
    c,t,r,_,events = make(decide=lambda c,q:dict(action='DIRECT'), debug_carton_removal=DEBUG)
    writes = []
    def write(frame):
        writes.append(frame)
        if write_fault == 'error':
            raise OSError('fake valve error')
        return 1 if write_fault == 'partial' else len(frame)
    def gauges():
        return {} if kpa is None else {1:NS(integrity='CHECKED_BINARY', kpa=kpa,
                                           stamp=NS(received_monotonic_ns=int((t()-age)*1e9)))}
    c.vacuum = v = V.VacuumOwner(dict(c.config, establish_commands=[0x12], release_commands=[0x13]),
                                 open_port=lambda path:None, clock=t)
    v.connected = True
    v.observer = NS(gauges=gauges, alarms={} if alarm is None else {alarm:True}, _port=NS(write=write))
    return c,t,r,v,events,writes


def job_for(c):
    j = ContinuousJob.__new__(ContinuousJob)
    j.config = dict(vacuum=c.config)
    j.generation = 1
    j.manager = NS(cycle=c, vacuum=c.vacuum, backend=NS(observation_generation=1,
        device_state=lambda k:'数据无效' if k=='vacuum' else '数据有效'))
    j.settings = dict(receiver_clearing=dict(mode='USER_CONFIRMED_SELF_CLEARING', clearing_time_s=3.,
        basis='test', wait_position='BEFORE_TRANSFER', wait_position_basis='test'))
    j._event = lambda **kw:None
    return j


@pytest.mark.parametrize('kpa,age,alarm,write_fault',[
    (-1000.,0.,None,''), (-2.,0.,0x22,''), (-65.,0.,0xF2,''), (-2.,9.,None,''),
    (None,0.,None,''), (float('nan'),0.,None,''), (None,0.,None,'error'), (-1000.,0.,0x22,'partial')])
def test_pressure_and_valve_faults_are_recorded_without_rejecting_next_round(kpa,age,alarm,write_fault):
    c,t,r,v,events,writes = setup_cycle(kpa,write_fault,age,alarm)
    c.start(); r.finish(); c.tick(); r.finish(); c.tick()
    assert c.state == 'ESTABLISH_VACUUM'
    t.step(.71); c.tick(); r.finish(); c.tick(); r.finish(); c.tick()
    assert c.state == 'RELEASE'
    t.step(.61); c.tick()
    assert c.state == WAIT_NEXT and not v.holding
    c.tick()
    assert c.state == 'COMPLETE' and not c.physical_complete
    status = c.status()
    assert status['cycle_release_command_attempted'] and status['cycle_release_command_sent'] == (not write_fault)
    assert writes == [V.valve_frame(0x12),V.valve_frame(0x13)]
    assert status['physical_result'] == 'NOT_COMPLETE'
    if write_fault:
        assert any(e['kind']=='debug_release_write_failed' for e in events)
        assert not any(e['kind']=='cycle_release_command_sent' for e in events)
    if kpa is None or age or kpa != kpa or write_fault:
        assert any(e['kind']=='debug_vacuum_fault' for e in events)
    if kpa == -1000. or kpa is None or age or kpa != kpa:
        assert status['pressure_evidence']['held'] is status['pressure_evidence']['released'] is None
    j = job_for(c)
    j._between_rounds()
    assert j.clear_s == c.release_s
    v.holding = True
    with pytest.raises(JobEnded,match='LOAD_MAY_BE_HELD'):
        j._between_rounds()


def test_only_vacuum_freshness_is_optional():
    c,_,_,v,_,_ = setup_cycle(None)
    j = job_for(c)
    j._check_session()
    j.config = dict(vacuum=VACUUM)
    with pytest.raises(JobEnded,match='DEVICE_DATA_INVALID'):
        j._check_session()
    j.config = dict(vacuum=c.config)
    j.manager.backend.device_state = lambda k:'失效' if k=='robot' else '数据有效'
    with pytest.raises(JobEnded,match='DEVICE_DATA_INVALID'):
        j._check_session()


@pytest.mark.parametrize('alarm',[0xF1,0x23,None])
def test_lift_faults_stop_even_with_a_bad_gauge(alarm):
    c,_,_,v,_,writes = setup_cycle(None,alarm=alarm)
    v.lift = NS(blocking_reason=lambda:None)
    v.connected = alarm is not None
    with pytest.raises(ValueError,match='VACUUM_BOARD_ALARM|LIFT_LINK_NOT_CONNECTED'):
        job_for(c)._check_session()
    assert not writes


def test_stop_still_inhibits_valve_commands():
    c,t,r,v,_,writes = setup_cycle(None)
    c.start()
    c.stop()
    with pytest.raises(RuntimeError,match='STOPPING'):
        v.establish(c.task_id)
    assert not writes and r.ticket == 1 and c.stop_requested.is_set()


@pytest.mark.parametrize('confirm',[False,True])
def test_debug_home_needs_independent_visual_confirmation(confirm):
    m = manager()
    fault_gauge(m)
    m.config['vacuum']['debug_carton_removal'] = DEBUG
    m.vacuum.check_shared_board = Mock()
    m.vacuum.pressure = Mock(side_effect=ValueError('GRIPPER_PRESSURE_STALE'))
    if confirm:
        home.execute(m,confirmed_empty_task=m.task_id)
        m.service.submit.assert_called_once()
    else:
        with pytest.raises(ValueError):
            home.execute(m)
        m.service.submit.assert_not_called()
    m.vacuum.pressure.assert_not_called()
    m.vacuum.check_shared_board.assert_called()


@pytest.mark.parametrize('shared,debug,keep',[(False,True,True),(True,True,False),(False,False,False)])
def test_only_the_dedicated_debug_board_can_drop_without_invalidating_the_frame(shared,debug,keep):
    from threading import RLock
    from unloading_sim.workbench.single_carton.live import SingleBackend
    backend=SingleBackend.__new__(SingleBackend)
    backend.observation_lock=RLock()
    backend.observation_generation=4
    backend.frame=object()
    backend.joint_history=[]
    backend.sample_cutoff={}
    backend.vision=None
    backend.log=Mock()
    owner=NS(debug_enabled=debug,lift=object() if shared else None)
    backend.workers={'vacuum':NS(device=NS(owner=owner))}
    backend.invalidate_device('vacuum')
    assert (backend.observation_generation==4) == keep
    assert (backend.frame is not None) == keep
    assert backend.pressure is None and owner.min_received_s>0


@pytest.mark.parametrize('alarm',[None,0x23])
def test_stopped_debug_task_needs_visual_empty_reset_even_if_pressure_is_missing(alarm):
    from unloading_sim.workbench.single_carton.runtime import TaskManager
    c,t,r,v,events,writes=setup_cycle(None,'error')
    c.start(); r.finish(); c.tick(); r.finish(); c.tick()
    c.stop(); r.stopped=True; r.state='FAILED'; c.tick()
    assert v.holding and c.state=='FAILED'
    m=TaskManager.__new__(TaskManager)
    m.cycle=c; m.vacuum=v; m.busy=False; m.config=dict(vacuum=v.config); m._reset_record=Mock()
    with pytest.raises(ValueError,match='空载'):
        m.vacuum_reset(confirmed_empty_task='other-task')
    assert v.holding and writes==[V.valve_frame(0x12)]
    if alarm:
        v.observer.alarms[alarm]=True
        with pytest.raises(ValueError,match='VACUUM_BOARD_ALARM'):
            m.vacuum_reset(confirmed_empty_task=c.task_id)
        assert v.holding and len(writes)==1
    else:
        result=m.vacuum_reset(confirmed_empty_task=c.task_id)
        assert result['outcome']=='OPERATOR_CONFIRMED_EMPTY' and not result['valve_write_ok']
        assert not v.holding and v.task_id is None and writes[-1]==V.valve_frame(0x13)
    assert v.inhibited and not m.busy
