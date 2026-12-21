"""Fake clock/SDK only; no hardware connection."""
import pytest
from test_controlled_execution import Harness
from unloading_sim.workbench.controlled.engine import send_timing_settings

POLICY=dict(mode='RECORD_ONLY',basis='User 2026-12-21 disables send timing stops')

def enabled():
    h=Harness();h.engine.send_timing=send_timing_settings(POLICY);h.start()
    return h

def test_first_point_2007654_ms_late_continues():
    h=enabled()
    h.clock.now=h.engine.start_time+.002007654
    h.engine.tick(h.sample())
    assert h.engine.state=='EXECUTING' and len(h.io.sent)==1
    assert any(x['kind']=='send_deadline_detail' for x in h.logs)

def test_gap_and_overrun_are_record_only_and_no_catchup_burst():
    h=enabled();h.clock.now=h.engine.start_time;h.engine.tick(h.sample())
    h.io.delay=.003;h.tick(dt=.02)
    assert h.engine.state=='EXECUTING' and len(h.io.sent)==2
    assert any(x['kind']=='sdk_send_overrun_record_only' for x in h.logs)
    h.io.delay=0
    h.engine.tick(h.sample())
    assert len(h.io.sent)==2
    h.tick(dt=.002)
    assert len(h.io.sent)==3
    assert min(b[0]-a[0] for a,b in zip(h.io.sent,h.io.sent[1:]))>=.005-1e-9

@pytest.mark.parametrize('fault',['sdk','alarm','stale'])
def test_other_faults_still_stop(fault):
    h=enabled()
    if fault=='sdk':
        h.io.code=-1;h.clock.now=h.engine.start_time;h.engine.tick(h.sample())
    elif fault=='alarm':
        sample=h.sample();sample['alarm']=True;h.engine.tick(sample)
    else:
        sample=h.sample();sample['received_s']-=1;h.engine.tick(sample)
    assert h.engine.state in {'STOPPING','FAILED','STOP_UNCONFIRMED'}
    assert h.io.stops

@pytest.mark.parametrize('value',[{},True,dict(mode='OFF',basis='x'),dict(mode='RECORD_ONLY')])
def test_invalid_policy_rejected(value):
    with pytest.raises(ValueError):send_timing_settings(value)


def test_send_thread_watchdog_records_once_per_stall():
    from unloading_sim.workbench.controlled.service import check_send_thread_progress
    h=enabled()
    check_send_thread_progress(h.engine,.03)
    check_send_thread_progress(h.engine,.04)
    assert h.engine.state=='EXECUTING' and not h.io.stops
    assert sum(x['kind']=='send_thread_stalled_record_only' for x in h.logs)==1
    check_send_thread_progress(h.engine,.001)
    check_send_thread_progress(h.engine,.03)
    assert sum(x['kind']=='send_thread_stalled_record_only' for x in h.logs)==2


def test_default_send_thread_watchdog_still_stops():
    from unloading_sim.workbench.controlled.service import check_send_thread_progress
    h=Harness();h.start()
    check_send_thread_progress(h.engine,.03)
    assert h.io.stops and h.engine.reason=='SEND_THREAD_STALLED'
