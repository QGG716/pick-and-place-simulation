"""A stop ends what is running, not what the operator starts afterwards (field 2026-12-16, jobs 14347a97 / 162ea07a:
after the stop of 17:21 every job ended NO_COMPLETE_PLAN: CANCELLED before planning). Fakes only, no device."""
import threading
from types import SimpleNamespace

import pytest

from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.single_carton.runtime import TaskManager
from test_continuous_job import FakeManager, config, events, frame, run
from test_single_carton_standing_observation import standing_manager


def planned(manager, planner, obs, forced, before_dispatch=lambda: None):
    """Standing frame installed, then prepare_plan with the dispatch guard of lifecycle.run_task."""
    def plan_cycle(observation, boxes, folder, progress, selected, cancelled, **k):
        before_dispatch()
        raise RuntimeError('CANCELLED' if cancelled() else 'REACHED_PLANNING')
    planner.plan_cycle = plan_cycle
    manager.standing_observer._build(obs, forced=forced)
    with pytest.raises(RuntimeError) as e:
        manager.prepare_plan(None)
    return str(e.value)


def test_standing_mode_plans_after_a_stop_once_the_operator_starts_again(monkeypatch, tmp_path):
    m, obs, planner = standing_manager(monkeypatch, tmp_path)
    m.service.request_stop = lambda: None; m.vacuum.inhibit = lambda: None
    try:
        m.stop()
        assert planned(m, planner, obs, True) == 'CANCELLED'          # no operator start: the stop stays in force
        assert m.clear_stop_request() is True
        assert planned(m, planner, obs, True) == 'REACHED_PLANNING'
        assert m.clear_stop_request() is False
        # A stop pressed while planning still cancels.
        assert planned(m, planner, obs, True, before_dispatch=m.stop) == 'CANCELLED'
    finally:
        m.closing.set()


@pytest.mark.parametrize('busy,holding,state', [(True, False, None), (False, True, None), (False, False, 'STOPPING'),
                                                (False, False, 'STOP_UNCONFIRMED')])
def test_the_stop_is_never_cleared_under_a_running_task_or_a_held_load(busy, holding, state):
    m = TaskManager.__new__(TaskManager)
    m.lock = threading.Lock(); m.stop_event = threading.Event(); m.stop_event.set()
    m.busy = busy; m.vacuum = SimpleNamespace(holding=holding)
    m.cycle = None if state is None else SimpleNamespace(state=state, active=state == 'STOPPING')
    with pytest.raises(ValueError, match='TASK_ACTIVE_OR_HELD_LOAD'):
        m.clear_stop_request()
    assert m.stop_event.is_set()


class StopManager(FakeManager):
    """FakeManager with TaskManager's stop flag: planning is refused while it is set."""
    during_planning = None
    def __init__(self, frames):
        super().__init__(frames); self.lock = threading.Lock(); self.busy = False
    def clear_stop_request(self):
        return TaskManager.clear_stop_request(self)
    def stop(self):
        super().stop(); self.stop_event.set()
    def prepare_plan(self, selected):
        if self.during_planning: self.during_planning()
        if self.stop_event.is_set():
            raise RuntimeError('CANCELLED')
        super().prepare_plan(selected)


def test_a_job_started_after_a_stop_runs_and_records_it(tmp_path):
    m = StopManager([frame(0)]); m.stop()
    job = J.ContinuousJob(m, config(tmp_path, max_cartons=1))
    assert run(job)['end']['reason'] == 'CARTON_COUNT_REACHED' and m.executed == 1
    assert events(job)[0]['kind'] == 'job_started' and events(job)[0]['earlier_stop_cleared'] is True


def test_a_stop_pressed_while_the_job_plans_still_ends_it(tmp_path):
    m = StopManager([frame(0)])
    job = J.ContinuousJob(m, config(tmp_path, max_cartons=1)); m.during_planning = job.stop
    assert run(job)['end']['reason'] == 'OPERATOR_STOP' and m.executed == 0
    assert 'earlier_stop_cleared' not in events(job)[0]


def test_the_ui_clears_it_only_for_an_accepted_plan_click():
    from unloading_sim.workbench.single_carton import ui as U
    widget = SimpleNamespace(configure=lambda **k: None, set=lambda *a: None, select=lambda *a: None)
    cleared = []
    ui = object.__new__(U.SingleWorkbench)
    for name in ('execute_button', 'observe_button', 'plan_button', 'tabs', 'task_status', 'details', 'notice'):
        setattr(ui, name, widget)
    ui.restart_required = False; ui.job_serial = 0; ui.task_tab = None; ui.jobs = SimpleNamespace(put=lambda *a: None)
    ui.manager = SimpleNamespace(active=False, clear_stop_request=lambda: cleared.append(1))
    ui.job_pending = True
    with pytest.raises(ValueError, match='操作尚未完成'):
        ui.job('plan_done', lambda: None)
    assert cleared == []
    for kind in ('payload', 'execute_done', 'plan_done'):
        ui.job_pending = False; ui.job(kind, lambda: None)
    assert cleared == [1]
