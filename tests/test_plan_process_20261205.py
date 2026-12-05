"""batch_preplan_process SEPARATE_PROCESS (user decision 2026-12-05 "改成独立进程规划"): policy,
task-state hand-over and the UI-side promotion rules. No device, no native worker; the one
subprocess test starts the planning process with a missing configuration and checks that the
failure is reported (never a silent in-process fallback)."""
import pickle
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.single_carton import plan_process as P

BASIS = 'test basis'


def test_policy_absent_valid_and_invalid():
    assert P.policy({}) is None
    assert P.policy(dict(batch_preplan_process=dict(mode='SEPARATE_PROCESS', basis=BASIS))) == dict(mode='SEPARATE_PROCESS', nice=0, basis=BASIS)
    assert P.policy(dict(batch_preplan_process=dict(mode='SEPARATE_PROCESS', nice=5, basis=BASIS)))['nice'] == 5
    for bad in (dict(mode='IN_PROCESS', basis=BASIS), dict(mode='SEPARATE_PROCESS'), dict(mode='SEPARATE_PROCESS', basis=' '),
                dict(mode='SEPARATE_PROCESS', basis=BASIS, nice=20), dict(mode='SEPARATE_PROCESS', basis=BASIS, nice=True),
                dict(mode='SEPARATE_PROCESS', basis=BASIS, extra=1), 'SEPARATE_PROCESS'):
        with pytest.raises(ValueError):
            P.policy(dict(batch_preplan_process=bad))
    with pytest.raises(ValueError, match='PYTHON_PLANNING_FLOW'):
        P.policy(dict(batch_preplan_process=dict(mode='SEPARATE_PROCESS', basis=BASIS), planning_module='NATIVE'))


def test_task_state_keeps_reassigned_data_only():
    shared = dict(a=1)
    owner = SimpleNamespace(cache=shared, files={'x': 'h'}, pool=[1], method=None)
    before = dict(owner.__dict__)
    task = SimpleNamespace(**before)
    task.files = dict(owner.files, y='h2')        # reassigned: handed over
    task.cycle_binding = dict(task_id='t')        # new: handed over
    task.pool = [2]                               # resource: never
    task.evidence = object()                      # resource: never
    task.lock = threading.Lock()                  # not picklable: skipped
    task.method = lambda: None                    # function: skipped
    task.resident_handback = 'previous task event'  # owner event: never
    task.record_start_gate = 'gate'               # owner event: never
    state, skipped = P.task_state(task, before)
    assert state == dict(files={'x': 'h', 'y': 'h2'}, cycle_binding=dict(task_id='t'))
    assert skipped == ['lock', 'method']


class Owner:
    """The UI planner's surface ProcessPrePlan.promote uses."""

    def __init__(self):
        self.authority = Authority('eco65_single_carton_segment_v1')
        self.task_lock = threading.RLock(); self.task_generation = 0; self.closed = False
        self.evidence = None; self.record_thread = None; self.deadline = None; self.deadline_reference = None
        self.cycle_binding = None

    def binding(self):
        return dict(files='f', physical_cycle=self.cycle_binding)


def staged(owner, generation=None, session=None, state=None, tamper=None):
    """A reply as the planning process sends it (its own Authority, the UI's session)."""
    child = Authority('eco65_single_carton_segment_v1'); child.session = session or owner.authority.session
    binding = dict(files='f', physical_cycle=dict(task_id='t2'))
    evidence = dict(native_plan='PASS', sent_path_collision='PASS')
    packages = [child.register(dict(points=[i]), binding, evidence) for i in range(2)]
    if tamper:
        tamper(packages)
    plan = dict(segments=[dict(stage=f's{i}', package=p) for i, p in enumerate(packages)], binding=binding)
    reply = dict(plan=plan, state=state if state is not None else dict(cycle_binding=dict(task_id='t2')), skipped=[],
                 plan_ids=sorted(child._plans), session=child.session, planning_s=1.)
    owner.task_generation += 1
    return P.ProcessPrePlan(owner, pickle.dumps(reply), owner.authority.session, generation or owner.task_generation, dict(status='PREPLANNED'))


def test_promote_issues_permits_in_the_ui_authority():
    owner = Owner(); owner.authority._plans['old'] = 'x'
    pre = staged(owner)
    plan = pre.promote()
    assert owner.cycle_binding == dict(task_id='t2') and 'old' not in owner.authority._plans
    for s in plan['segments']:
        owner.authority.claim(s['package'], owner.binding())   # what the execution service does
    assert pre.status['permits_issued_by'] == 'UI_PROCESS_AUTHORITY' and pre.status['adopted_state'] == ['cycle_binding']
    assert 'unpickle_s' in pre.status


def test_promote_refuses_a_newer_task_or_session():
    owner = Owner(); pre = staged(owner); owner.task_generation += 1
    with pytest.raises(RuntimeError, match='PREPLAN_INVALIDATED'):
        pre.promote()
    owner = Owner(); pre = staged(owner); owner.authority.invalidate()
    with pytest.raises(RuntimeError, match='PREPLAN_INVALIDATED'):
        pre.promote()
    assert owner.authority._plans == {}


def test_promote_refuses_a_binding_mismatch_and_rolls_back():
    owner = Owner(); owner.cycle_binding = dict(task_id='head')
    pre = staged(owner, state=dict(cycle_binding=dict(task_id='other')))
    with pytest.raises(ValueError, match='PREPLAN_BINDING_MISMATCH'):
        pre.promote()
    assert owner.cycle_binding == dict(task_id='head') and owner.authority._plans == {}


def test_promote_refuses_packages_that_would_not_register():
    def failed_audit(packages):
        packages[1]['evidence'] = dict(native_plan='PASS', sent_path_collision='FAIL')
    owner = Owner()
    with pytest.raises(ValueError, match='PREPLAN_PACKAGE_REFUSED'):
        staged(owner, tamper=failed_audit).promote()
    def extra_permit(packages):
        packages.pop()
    owner = Owner()
    with pytest.raises(RuntimeError, match='PREPLAN_PERMITS_DIFFER'):
        staged(owner, tamper=extra_permit).promote()
    assert owner.authority._plans == {}


def test_a_missing_configuration_is_reported_not_planned_in_process(tmp_path):
    owner = SimpleNamespace(authority=Authority('eco65_single_carton_segment_v1'), config_digest=lambda: 'd',
                            task_lock=threading.RLock(), task_generation=0, closed=False)
    process = P.PlanProcess(dict(config_path=str(tmp_path / 'missing.json')), owner, dict(mode='SEPARATE_PROCESS', nice=0, basis=BASIS))
    try:
        assert process.ready.wait(120)
        assert process.error and process.error.startswith('PLAN_PROCESS_START_FAILED')
        with pytest.raises(RuntimeError, match='PLAN_PROCESS_START_FAILED'):
            process.plan(None, [], tmp_path / 't', [], lambda: False, lambda _: None, {}, False)
        assert owner.task_generation == 0
    finally:
        process.close()
    assert process.process.poll() is not None
