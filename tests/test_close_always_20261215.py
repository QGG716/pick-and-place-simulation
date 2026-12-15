"""User 2026-12-15 "任何时候界面都应该能退出": the UI closes with a stop not confirmed, a cycle stopping or a load possibly
held once the operator confirms; nothing is released or moved; a refused close can be forced; a hung close ends."""
from __future__ import annotations

import threading
from types import SimpleNamespace as NS

import pytest

from unloading_sim.workbench.controlled import service as SV
from unloading_sim.workbench.single_carton import runtime as R
from unloading_sim.workbench.single_carton import ui as U


def _manager(state='STOP_UNCONFIRMED', active=False, holding=False):
    calls = []
    m = object.__new__(R.TaskManager)
    m.stop_event = threading.Event(); m.closing = threading.Event()
    m.cycle = NS(state=state, active=active, stop_requested=threading.Event())
    m.vacuum = NS(holding=holding, inhibit=lambda: calls.append('vacuum.inhibit'))
    m.service = NS(request_stop=lambda: calls.append('stop'),
                   close=lambda force=False: calls.append(('service.close', force)))
    m.planner = NS(authority=NS(invalidate=lambda: None), close=lambda: calls.append('planner.close'))
    m.thread = NS(join=lambda t=None: None)
    m.standing_observer = m.scene_pool = None
    m.contact_pool = m.box_pool = m.evidence = m.plan_process = m.gc_recorder = None
    class Journal:
        def __call__(self, **e): calls.append(('journal', e['kind'], tuple(e['hazards']), e['vacuum_holding']))
        def close(self): calls.append('journal.close')
    m.journal = Journal()
    return m, calls


def test_hazards_name_the_unconfirmed_stop_the_active_cycle_and_the_held_load():
    assert R.TaskManager.close_hazards(_manager(state='COMPLETE')[0]) == []
    assert '停止未确认' in R.TaskManager.close_hazards(_manager()[0])[0]
    assert 'APPROACH' in R.TaskManager.close_hazards(_manager(state='APPROACH', active=True)[0])[0]
    assert len(R.TaskManager.close_hazards(_manager(holding=True)[0])) == 2


def test_unconfirmed_close_still_refuses_and_a_forced_close_goes_through_without_release():
    m, calls = _manager(holding=True)
    with pytest.raises(ValueError, match='等待实测停止确认'):
        m.close()
    assert not m.closing.is_set() and ('service.close', False) not in calls
    m, calls = _manager(holding=True)
    m.close(force=True)
    assert m.closing.is_set() and 'stop' in calls and ('service.close', True) in calls
    journal = [c for c in calls if isinstance(c, tuple) and c[0] == 'journal']
    assert journal and journal[0][1] == 'forced_close' and journal[0][3] is True
    assert not any('release' in str(c) for c in calls)        # nothing but the software stop and the closes


def test_forced_close_waits_for_a_stopping_cycle(monkeypatch):
    monkeypatch.setattr(R, 'FORCED_CLOSE_STOP_WAIT_S', 1.)
    m, calls = _manager(state='STOPPING', active=True)
    def settle():
        m.cycle.active = False; m.cycle.state = 'FAILED'
    threading.Timer(.2, settle).start()
    m.close(force=True)
    assert m.cycle.state == 'FAILED' and ('service.close', True) in calls


class _Process:
    def __init__(self, dies_on):
        self.alive = True; self.dies_on = dies_on; self.calls = []
    def is_alive(self): return self.alive
    def join(self, t=None): self.calls.append('join')
    def terminate(self):
        self.calls.append('terminate'); self.alive = self.dies_on == 'kill'
    def kill(self): self.calls.append('kill'); self.alive = False


def _service(process, reply):
    s = object.__new__(SV.ExecutionService)
    s.process = process; s._package_writer = None
    s.authority = NS(invalidate=lambda: None)
    s.stopped = []
    s.request_stop = lambda: s.stopped.append(True)
    s._call = reply
    return s


def test_forced_service_close_ends_a_process_refusing_to_close():
    def refuse(op, arg=None): raise RuntimeError('STOP_UNCONFIRMED_KEEP_CONNECTION_AND_USE_LOCAL_STOP')
    p = _Process(dies_on='kill'); s = _service(p, refuse)
    with pytest.raises(RuntimeError):
        SV.ExecutionService.close(s)                      # unchanged without force
    assert s.process is p
    SV.ExecutionService.close(s, force=True)
    assert s.process is None and s.stopped and p.calls[-2:] == ['kill', 'join'] and 'terminate' in p.calls
    p = _Process(dies_on='terminate')
    s = _service(p, lambda op, arg=None: None)
    p.alive = False                                       # closed normally: not terminated
    SV.ExecutionService.close(s, force=True)
    assert s.process is None and 'terminate' not in p.calls


def _ui(hazards, confirm):
    ui = object.__new__(U.SingleWorkbench)
    ui.closing_single = False; ui.asked = []
    started = []
    ui.manager = NS(close_hazards=lambda: hazards, stop=lambda: started.append('stop'),
                    close=lambda force=False: started.append(('manager.close', force)))
    ui.live_vision = NS(close=lambda: None); ui.backend = NS(close=lambda: None)
    ui.jobs = NS(put=lambda item: started.append(item))
    ui.root = NS(after=lambda ms, fn: started.append(('after', ms)))
    def ask(h):
        ui.asked.append(h); return confirm
    ui.ask_close = ask
    return ui, started


def _wait_for(started, item):
    for _ in range(100):
        if item in started: return True
        threading.Event().wait(.01)
    return False


def test_ui_close_asks_only_with_hazards_and_forces_when_confirmed():
    ui, started = _ui([], confirm=False)
    U.SingleWorkbench.close(ui)
    assert ui.asked == [] and _wait_for(started, ('manager.close', False))
    assert ('after', int(U.CLOSE_WATCHDOG_S * 1000)) in started
    ui, started = _ui(['机械臂停止未确认'], confirm=False)
    U.SingleWorkbench.close(ui)
    assert ui.asked and not ui.closing_single and started == []      # cancelled: stays open, nothing stopped
    ui, started = _ui(['机械臂停止未确认'], confirm=True)
    U.SingleWorkbench.close(ui)
    assert ui.closing_single and _wait_for(started, ('manager.close', True)) and _wait_for(started, ('close_done', None))


def test_watchdog_ends_a_close_that_did_not_finish(monkeypatch):
    ended = []
    monkeypatch.setattr(U, 'force_exit', lambda reason: ended.append(reason))
    ui, _ = _ui([], confirm=True)
    ui.closing_single = True
    U.SingleWorkbench._close_watchdog(ui)
    assert ended and '没有完成' in ended[0]
    ended.clear(); ui._closed = True
    U.SingleWorkbench._close_watchdog(ui)
    assert ended == []
