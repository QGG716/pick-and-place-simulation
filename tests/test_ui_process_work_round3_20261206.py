"""Round 3 task 3.2 (2026-12-06): Python work out of the UI process while a cycle runs.

- ui_gc: policy, collection records, collect + freeze before a cycle, unfreeze at job end;
- record_only_audits.runner PLAN_PROCESS: policy, the record thread hands the jobs (with the
  task's scene world and fingerprint) to the planning process after the gate and never runs
  them here, a failure is a record only; the socket protocol of the planning-process side;
- rejected_contact_evidence.writer CHILD_PROCESS: policy and the child-side file.
No device, no native worker, no planning process is started.
"""
import gc
import json
import pickle
import socket
import threading
from multiprocessing.connection import Connection
from pathlib import Path
from types import SimpleNamespace

import pytest

from unloading_sim.workbench.single_carton import plan_process as P
from unloading_sim.workbench.single_carton import rejected_contact as RC
from unloading_sim.workbench.single_carton import ui_gc
from unloading_sim.workbench.single_carton.planner import SinglePlanner, record_audit_runner, record_audits_after_plan_ready
from unloading_sim.workbench.single_carton.runtime import rejected_contact_writer

BASIS = 'test basis'
ASYNC = dict(mode='AFTER_PLAN_READY_ASYNC', basis=BASIS, worker=dict(mode='DEDICATED_PROCESS', basis=BASIS))


def test_ui_gc_policy():
    assert ui_gc.policy({}) is None
    assert ui_gc.policy(dict(ui_gc=dict(mode='RECORD', basis=BASIS)))['mode'] == 'RECORD'
    for bad in (dict(mode='RECORD'), dict(mode='FREEZE', basis=BASIS), dict(mode='RECORD', basis=BASIS, extra=1), 'RECORD'):
        with pytest.raises(ValueError):
            ui_gc.policy(dict(ui_gc=bad))


def test_gc_recorder_records_and_collect_freeze_then_job_end():
    state = ['APPROACH']
    recorder = ui_gc.GcRecorder(dict(mode='COLLECT_FREEZE_BEFORE_CYCLE', basis=BASIS), state=lambda: state[0])
    try:
        gc.collect()
        collections, dropped = recorder.drain()
        assert dropped == 0 and collections and collections[-1]['generation'] == 2
        assert collections[-1]['cycle_state'] == 'APPROACH' and collections[-1]['duration_s'] >= 0
        info = recorder.collect_freeze()
        assert info['frozen_objects'] > 0 and info['collect_s'] >= 0 and gc.get_freeze_count() == info['frozen_objects']
        end = recorder.job_end()
        assert end['unfrozen_objects'] == info['frozen_objects'] and gc.get_freeze_count() == 0
    finally:
        gc.unfreeze(); recorder.close()
    record_only = ui_gc.GcRecorder(dict(mode='RECORD', basis=BASIS))
    try:
        assert record_only.collect_freeze() is None and record_only.job_end() is None and gc.get_freeze_count() == 0
    finally:
        record_only.close()


def test_record_audit_runner_policy():
    assert record_audit_runner(dict(record_only_audits=ASYNC)) == 'UI_PROCESS'
    runner = dict(mode='PLAN_PROCESS', basis=BASIS)
    proc = dict(mode='SEPARATE_PROCESS', nice=5, basis=BASIS)
    site = dict(record_only_audits=dict(ASYNC, runner=runner), batch_preplan_process=proc)
    assert record_audit_runner(site) == 'PLAN_PROCESS' and record_audits_after_plan_ready(site)
    with pytest.raises(ValueError, match='NEEDS_BATCH_PREPLAN_PROCESS'):
        record_audit_runner(dict(record_only_audits=dict(ASYNC, runner=runner)))
    with pytest.raises(ValueError, match='NEEDS_WORKER_DEDICATED_PROCESS'):
        record_audit_runner(dict(record_only_audits=dict(mode='AFTER_PLAN_READY_ASYNC', basis=BASIS, runner=runner), batch_preplan_process=proc))
    for bad in (dict(mode='PLAN_PROCESS'), dict(mode='ELSEWHERE', basis=BASIS)):
        with pytest.raises(ValueError):
            record_audit_runner(dict(record_only_audits=dict(ASYNC, runner=bad), batch_preplan_process=proc))


def _fake_task(tmp_path, remote):
    site = dict(record_only_audits=dict(ASYNC, runner=dict(mode='PLAN_PROCESS', basis=BASIS)),
                batch_preplan_process=dict(mode='SEPARATE_PROCESS', nice=5, basis=BASIS))
    world = [dict(id='box')]
    task = SimpleNamespace(site=site, checkers=lambda: [1, 2, 3], scene_world=world, scene_fingerprint='fp',
                           remote_record_audits=remote, record_mast_contacts=lambda *a: pytest.fail('ran in the UI process'),
                           record_target_cup_contacts=lambda *a: pytest.fail('ran in the UI process'))
    return task, world


def test_plan_process_runner_hands_the_jobs_over_after_the_gate(tmp_path):
    calls = []

    class Done:
        error = None

        def wait(self, timeout=None):
            return True

    def remote(jobs, digests, folder, name, count, scene):
        calls.append((jobs, digests, folder, name, count, scene)); return Done()
    task, world = _fake_task(tmp_path, remote)
    jobs = [('mast_contact', dict(stage='approach'))]
    SinglePlanner.start_dedicated_record_audits(task, jobs, [('approach', 'p', 'd')], tmp_path, 'record-only-audits.json')
    task.record_thread.join(.3)
    assert task.record_thread.is_alive() and not calls          # waits for the plan evidence gate
    task.record_start_gate.set(); task.record_thread.join(5)
    assert len(calls) == 1
    got_jobs, digests, folder, name, count, scene = calls[0]
    assert got_jobs is jobs and count == 3 and scene[0] is world and scene[1] == 'fp' and name == 'record-only-audits.json'
    assert not (tmp_path / 'record-only-audits.json').exists()   # the planning process writes it


def test_in_the_planning_process_its_own_plans_audits_run_there(tmp_path):
    # The planning process reads the same configuration (runner PLAN_PROCESS) but has no hook: in_plan_process
    # makes it run its own plans' audits on its dedicated worker (never the failure record).
    task, _ = _fake_task(tmp_path, None)
    task.in_plan_process = True
    ran = []
    task.record_runner_copy = lambda: 'copy'
    task.run_dedicated_record_audits = lambda rec, jobs, digests, folder, name, count: ran.append((rec, count))
    SinglePlanner.start_dedicated_record_audits(task, [('mast_contact', dict(stage='approach'))], [('approach', 'p', 'd')],
                                                tmp_path, 'record-only-audits.json')
    task.record_start_gate.set(); task.record_thread.join(5)
    assert ran == [('copy', 3)] and not (tmp_path / 'record-only-audits.json').exists()


def test_plan_process_runner_failure_is_a_record_only(tmp_path):
    task, _ = _fake_task(tmp_path, None)
    SinglePlanner.start_dedicated_record_audits(task, [('mast_contact', dict(stage='approach'))], [('approach', 'p', 'd')],
                                                tmp_path, 'record-only-audits.json')
    task.record_start_gate.set(); task.record_thread.join(5)
    record = json.loads((tmp_path / 'record-only-audits.json').read_text())
    assert record['status'] == 'RECORD_FAILED_NOT_A_DECISION' and record['results'] == []
    assert record['worker']['runner'] == 'PLAN_PROCESS' and 'PLAN_PROCESS_NOT_AVAILABLE' in record['worker']['error']
    assert record['decision'] == 'RECORD_ONLY_NEVER_A_DECISION'


def test_record_request_protocol_ui_side():
    a, b = socket.socketpair()
    ui, child = Connection(a.detach()), Connection(b.detach())
    proc = object.__new__(P.PlanProcess)
    proc.conn = ui; proc.send_lock = threading.Lock(); proc.ready = threading.Event(); proc.ready.set()
    proc.info = dict(pid=1); proc.error = None; proc.waiters = {}; proc.next_id = 0; proc.closed = False
    proc.process = SimpleNamespace(poll=lambda: None)
    reader = threading.Thread(target=proc._read, daemon=True); reader.start()
    world = [dict(id='w')]
    jobs = [('mast_contact', dict(stage='approach', context=dict(world=world)))]
    handle = proc.record_audits(jobs, [('approach', 'p', 'd')], Path('/tmp/x'), 'n.json', 2, (world, 'fp'))
    message = child.recv(); payload = child.recv_bytes()
    assert message[0] == 'record' and message[2]['bytes'] == len(payload)
    job = pickle.loads(payload)
    assert job['count'] == 2 and job['scene_fingerprint'] == 'fp' and job['folder'] == Path('/tmp/x')
    assert job['scene_world'] is job['jobs'][0][1]['context']['world']   # identity kept: the scene handle is used as there
    assert not handle.wait(.05)
    child.send(('record_done', message[1], dict(results=1, error=None)))
    assert handle.wait(5) and handle.error is None and handle.summary['results'] == 1 and not proc.waiters
    handle2 = proc.record_audits(jobs, [], Path('/tmp/x'), 'n.json', 2, (world, 'fp'))
    message = child.recv(); child.recv_bytes()
    child.send(('record_error', message[1], 'RuntimeError', 'boom', None, 'tb'))
    assert handle2.wait(5) and handle2.error == 'RuntimeError: boom'
    child.close()   # the planning process exits: a waiting record request ends with an error
    reader.join(5)


def test_rejected_contact_writer_policy():
    after = dict(mode='AFTER_PLAN_READY_FILE', basis=BASIS)
    assert rejected_contact_writer(dict(rejected_contact_evidence=after)) == 'UI_THREAD'
    child = dict(after, writer=dict(mode='CHILD_PROCESS', basis=BASIS))
    assert rejected_contact_writer(dict(rejected_contact_evidence=child, rejected_contact_check_processes=4)) == 'CHILD_PROCESS'
    with pytest.raises(ValueError, match='CHECK_PROCESSES'):
        rejected_contact_writer(dict(rejected_contact_evidence=child, rejected_contact_check_processes=0))
    with pytest.raises(ValueError, match='AFTER_PLAN_READY_FILE'):
        rejected_contact_writer(dict(rejected_contact_evidence=dict(mode='JOINED_BEFORE_SCENE', basis=BASIS,
                                                                    writer=dict(mode='CHILD_PROCESS', basis=BASIS)),
                                     rejected_contact_check_processes=4))
    with pytest.raises(ValueError):
        rejected_contact_writer(dict(rejected_contact_evidence=dict(after, writer=dict(mode='CHILD_PROCESS')), rejected_contact_check_processes=4))


def test_child_side_file_has_the_same_records(tmp_path, monkeypatch):
    monkeypatch.setattr(RC, '_ARGS', ('tool', 'topology', None))
    monkeypatch.setattr(RC, 'check', lambda face, tool, topology, search: dict(count=len(face), scope=RC.SCOPE))
    out = RC._check_and_write([(0, 'ab'), (3, 'abc')], tmp_path / 'r.json', 123)
    record = json.loads((tmp_path / 'r.json').read_text())
    assert out['records'] == 2
    assert record['records'] == [dict(detection_index=0, contact_candidate_check=dict(count=2, scope=RC.SCOPE)),
                                 dict(detection_index=3, contact_candidate_check=dict(count=3, scope=RC.SCOPE))]
    assert record['status'] == 'WRITTEN_AFTER_PLAN_READY' and record['scope'] == RC.SCOPE and record['writer'] == 'CHILD_PROCESS'


# -- batch_recheck_sweep PLAN_PROCESS: the recheck sweep of a preplan comes with it -------------------------

def test_recheck_sweep_policy_and_reply():
    proc = dict(mode='SEPARATE_PROCESS', nice=5, basis=BASIS)
    assert P.sweep_policy({}) is None and P.sweep_policy(dict(batch_recheck_sweep=dict(mode='JOB'))) is None
    assert P.sweep_policy(dict(batch_recheck_sweep=dict(mode='PLAN_PROCESS', basis=BASIS), batch_preplan_process=proc))['mode'] == 'PLAN_PROCESS'
    for bad in (dict(batch_recheck_sweep=dict(mode='PLAN_PROCESS', basis=BASIS)),                     # no planning process
                dict(batch_recheck_sweep=dict(mode='PLAN_PROCESS'), batch_preplan_process=proc),
                dict(batch_recheck_sweep=dict(mode='LATER', basis=BASIS), batch_preplan_process=proc)):
        with pytest.raises(ValueError):
            P.sweep_policy(bad)
    import numpy as np
    sweep = (np.zeros(3), .02, np.ones((2, 2, 2), bool))
    pre = P.ProcessPrePlan(SimpleNamespace(), pickle.dumps(dict(plan=dict(a=1), sweep=sweep)), 's', 1, {})
    assert pre.sweep[1] == .02 and pre.sweep[2].all()
    assert P.ProcessPrePlan(SimpleNamespace(), pickle.dumps(dict(plan=dict(a=1))), 's', 1, {}).sweep is None
