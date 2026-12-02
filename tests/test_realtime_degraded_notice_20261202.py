"""Task P2-12 (2026-12-02): a SCHED_FIFO refusal is shown in the UI status and
recorded per task; it never blocks execution. sched_setscheduler is faked."""
import os
import threading
from types import SimpleNamespace

from unloading_sim.workbench.controlled import service as S
from unloading_sim.workbench.single_carton.ui import scheduling_text


def refuse(*a):
    raise PermissionError(1, 'Operation not permitted')


def test_refused_fifo_is_reported_with_its_reason(monkeypatch):
    monkeypatch.setattr(os, 'sched_setscheduler', refuse)
    caps = dict(sender_scheduling=S.sender_realtime(), thread_scheduling=dict(command_loop=S.thread_realtime('command_loop')))
    status = S.scheduling_status(caps)
    assert status['degraded'] is True and status['blocks_execution'] is False
    assert {i['role'] for i in status['items']} == {'sender', 'command_loop'}
    assert 'Operation not permitted' in status['items'][0]['error']
    text = scheduling_text(caps)
    assert '实时调度降级' in text and '发送线程' in text and 'Operation not permitted' in text and '不拦截执行' in text


def test_obtained_or_disabled_is_not_degraded(monkeypatch):
    monkeypatch.setattr(os, 'sched_setscheduler', lambda *a: None)
    caps = dict(sender_scheduling=S.sender_realtime(), thread_scheduling=dict(command_loop=S.thread_realtime('command_loop')))
    assert S.scheduling_status(caps)['degraded'] is False and scheduling_text(caps) is None
    off = dict(sender_scheduling=S.sender_realtime(dict(mode='DISABLED')))
    assert S.scheduling_status(off)['degraded'] is False
    assert S.scheduling_status({})['degraded'] is False and S.scheduling_status({})['items'] == []


def test_each_task_records_the_scheduling_before_motion(monkeypatch):
    from unloading_sim.workbench.single_carton.runtime import TaskManager
    monkeypatch.setattr(os, 'sched_setscheduler', refuse)
    caps = dict(sender_scheduling=S.sender_realtime())
    m = TaskManager.__new__(TaskManager)
    events = []
    m.journal = lambda **e: events.append(e)
    m.service = SimpleNamespace(feedback=lambda: dict(capabilities=caps))
    m.record_scheduling()
    assert events[-1]['kind'] == 'realtime_scheduling' and events[-1]['degraded'] is True
    m.service = SimpleNamespace(feedback=lambda: (_ for _ in ()).throw(RuntimeError('rpc')))
    m.record_scheduling()                                  # never blocks: the error is recorded
    assert events[-1]['kind'] == 'realtime_scheduling' and 'rpc' in events[-1]['error']
