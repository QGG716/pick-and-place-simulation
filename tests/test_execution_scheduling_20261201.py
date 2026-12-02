"""User request 2026-12-01 "SEND_DEADLINE_MISSED ... 必须要根治": every lock-holding helper
thread of the execution process runs SCHED_FIFO below the sender, and the execution
process gets reserved CPUs that the UI process leaves. No device; os calls are stubbed."""
import os
import threading

import pytest

from unloading_sim.workbench.controlled import service as S


def test_thread_realtime_reports_what_was_obtained(monkeypatch):
    calls = []
    monkeypatch.setattr(os, 'sched_setscheduler', lambda pid, policy, param: calls.append((pid, policy, param.sched_priority)))
    record = S.thread_realtime('udp_receiver')
    assert record == dict(role='udp_receiver', requested='SCHED_FIFO', priority=S.HELPER_REALTIME_PRIORITY, obtained='SCHED_FIFO')
    assert calls == [(0, os.SCHED_FIFO, S.HELPER_REALTIME_PRIORITY)] and S.HELPER_REALTIME_PRIORITY < S.SENDER_REALTIME_PRIORITY
    def denied(*a):
        raise PermissionError(1, 'Operation not permitted')
    monkeypatch.setattr(os, 'sched_setscheduler', denied)
    assert S.thread_realtime('record_writer')['obtained'] == 'SCHED_OTHER'
    assert S.thread_realtime('x', dict(mode='DISABLED'))['obtained'] == 'SCHED_OTHER'
    with pytest.raises(ValueError):
        S.thread_realtime('x', dict(priority=S.SENDER_REALTIME_PRIORITY))


def test_reserved_cpus_are_the_last_two_of_sixteen(monkeypatch):
    monkeypatch.setattr(os, 'cpu_count', lambda: 16)
    assert S.reserved_cpus() is None                                  # off by default (bench 2026-12-01: 863 ms pinned stall)
    assert S.reserved_cpus(dict(mode='RESERVED')) == {14, 15}
    assert S.reserved_cpus(dict(mode='RESERVED', count=3)) == {13, 14, 15}
    assert S.reserved_cpus(dict(mode='DISABLED')) is None
    monkeypatch.setattr(os, 'cpu_count', lambda: 4)
    assert S.reserved_cpus(dict(mode='RESERVED')) is None             # too few CPUs: nothing reserved


def test_ui_leaves_and_execution_takes_the_reserved_cpus(monkeypatch):
    monkeypatch.setattr(os, 'cpu_count', lambda: 16)
    masks = {}
    monkeypatch.setattr(os, 'listdir', lambda path: ['101', '102'] if path == '/proc/self/task' else [])
    monkeypatch.setattr(os, 'sched_setaffinity', lambda tid, cpus: masks.__setitem__(tid, set(cpus)))
    current = {'mask': set(range(16))}
    monkeypatch.setattr(os, 'sched_getaffinity', lambda pid: current['mask'])
    assert S.leave_execution_cpus()['mode'] == 'NOT_RESERVED' and S.pin_execution_process()['mode'] == 'NOT_RESERVED'
    ui = S.leave_execution_cpus(dict(mode='RESERVED'))
    assert ui['mode'] == 'UI_LEAVES_RESERVED' and ui['reserved'] == [14, 15] and masks == {101: set(range(14)), 102: set(range(14))}
    masks.clear()
    current['mask'] = {14, 15}
    ex = S.pin_execution_process(dict(mode='RESERVED'))
    assert ex['mode'] == 'RESERVED' and ex['cpus'] == [14, 15] and masks == {101: {14, 15}, 102: {14, 15}}


def test_transport_threads_call_the_hook(monkeypatch):
    from unloading_sim.workbench.controlled.transport import RealmanTransport
    t = RealmanTransport.__new__(RealmanTransport)
    roles = []
    t.thread_realtime = roles.append
    t._halt = threading.Event(); t._halt.set()                        # _receive returns at once
    t._receive()
    assert roles == ['udp_receiver']
