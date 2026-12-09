"""memory_guard (user decision 2026-12-09 "内存耗尽导致停机这一点，要从软件上加防护").

Fake /proc trees and stand-ins only; the memory lock runs for real in a child process (no device, no motion).
"""
import json
import multiprocessing as mp
from pathlib import Path
from types import SimpleNamespace
import pytest
from unloading_sim.workbench.single_carton import memory_guard as G

ENABLED = dict(mode='ENABLED', basis='User decision 2026-12-09 (test)', lock_execution_memory=True,
               start_min_available_gib=4.0, preplan_min_available_gib=2.0, planning_oom_score_adj=500)


def test_issues():
    assert G.issues(None) == [] and G.issues(dict(mode='DISABLED')) == [] and G.issues(ENABLED) == []
    assert G.policy({}) is None and G.policy(dict(memory_guard=dict(mode='DISABLED'))) is None
    assert G.policy(dict(memory_guard=ENABLED))['start_min_available_gib'] == 4.0
    for bad in (dict(ENABLED, basis=' '), dict(ENABLED, lock_execution_memory=1), dict(ENABLED, start_min_available_gib=0),
                dict(ENABLED, preplan_min_available_gib=5.0), dict(ENABLED, planning_oom_score_adj=-100),
                dict(ENABLED, planning_oom_score_adj=1001), dict(ENABLED, extra=1), dict(mode='ON')):
        assert G.issues(bad), bad


def test_snapshot_reads_meminfo_and_pressure(tmp_path):
    (tmp_path/'meminfo').write_text('MemTotal:       32491564 kB\nMemFree:  1 kB\nMemAvailable:    2097152 kB\n'
                                    'SwapTotal:      16777212 kB\nSwapFree:        2097148 kB\n')
    (tmp_path/'pressure').write_text('some avg10=12.50 avg60=3.00 avg300=1.00 total=1\nfull avg10=9.25 avg60=2.00 avg300=0.50 total=1\n')
    s = G.read_snapshot(tmp_path/'meminfo', tmp_path/'pressure')
    assert s['available_gib'] == pytest.approx(2.0) and s['swap_used_gib'] == pytest.approx(14.0)
    assert s['psi_some_avg10'] == 12.5 and s['psi_full_avg10'] == 9.25
    assert G.read_snapshot(tmp_path/'meminfo', tmp_path/'missing')['psi'] == 'UNAVAILABLE'


def test_start_gate_and_preplan_watch():
    level = [10.]
    class Clock:
        t = 0.
        def __call__(self): return self.t
    clock = Clock()
    guard = G.Guard(ENABLED, read=lambda: dict(available_gib=level[0]), clock=clock)
    assert guard.start_check()[0] and guard.start_check()[1]['result'] == 'PASS'
    level[0] = 3.9
    ok, evidence = guard.start_check()
    assert not ok and evidence['result'] == 'MEMORY_AVAILABLE_LOW' and evidence['start_min_available_gib'] == 4.0
    def broken(): raise OSError('no /proc')
    assert G.Guard(ENABLED, read=broken).start_check()[0] is False          # unreadable fails closed
    assert G.Guard(dict(ENABLED, start_min_available_gib=None), read=broken).start_check()[0] is True
    watch = guard.preplan_watch()
    assert watch() is False                    # 3.9 GiB: above the 2 GiB preplan limit
    level[0] = 1.5
    assert watch() is False                    # rate-limited: read again only after 0.2 s
    clock.t += .25
    assert watch() is True and watch.tripped['available_gib'] == 1.5
    level[0] = 10.
    clock.t += 1.
    assert watch() is True                     # stays cancelled
    assert G.Guard(dict(ENABLED, preplan_min_available_gib=None)).preplan_watch() is None


def fake_proc(root, processes):
    for pid, (comm, ppid, adj) in processes.items():
        d = root/str(pid); d.mkdir(parents=True)
        (d/'stat').write_text(f'{pid} ({comm}) S {ppid} 1 1 0 -1\n')
        (d/'oom_score_adj').write_text(f'{adj}\n')


def test_planning_oom_order_raises_only_planning_below_this_process(tmp_path):
    fake_proc(tmp_path, {100: ('python', 1, 0),                 # the UI
                         101: ('m710_moveit_wor', 100, 0),      # its planning workers
                         102: ('m710_moveit_wor', 100, 700),    # already higher: never lowered
                         110: ('python', 100, 0),               # the planning process
                         111: ('m710_moveit_wor', 110, 0),      # its workers
                         120: ('python', 100, 0),               # the execution process: untouched
                         200: ('m710_moveit_wor', 1, 0),        # someone else's worker: untouched
                         300: ('msedge', 1, 300)})
    result = G.Guard(ENABLED, proc=str(tmp_path)).planning_oom_order(plan_process_pid=110, root_pid=100)
    adj = {p: int((tmp_path/str(p)/'oom_score_adj').read_text()) for p in (100, 101, 102, 110, 111, 120, 200, 300)}
    assert adj == {100: 0, 101: 500, 102: 700, 110: 500, 111: 500, 120: 0, 200: 0, 300: 300}
    assert result == dict(oom_score_adj=500, processes=4, failed=[])
    assert G.Guard(dict(ENABLED, planning_oom_score_adj=None), proc=str(tmp_path)).planning_oom_order(root_pid=100) is None


def test_memory_gate_refuses_without_touching_the_plan():
    from unloading_sim.workbench.single_carton import runtime
    events = []
    manager = SimpleNamespace(memory_guard=G.Guard(dict(ENABLED, planning_oom_score_adj=None), read=lambda: dict(available_gib=1.2)),
                              journal=lambda **e: events.append(e), plan_process=None)
    with pytest.raises(G.MemoryAvailableLow, match='MEMORY_AVAILABLE_LOW: 可用内存 1.2 GiB < 4.0 GiB'):
        runtime.TaskManager._memory_gate(manager)
    assert [e['kind'] for e in events] == ['memory_guard', 'execution_refused']
    assert events[1]['reason'] == 'MEMORY_AVAILABLE_LOW'
    manager.memory_guard = G.Guard(dict(ENABLED, planning_oom_score_adj=None), read=lambda: dict(available_gib=8.))
    events.clear(); runtime.TaskManager._memory_gate(manager)
    assert [e['kind'] for e in events] == ['memory_guard'] and events[0]['evidence']['result'] == 'PASS'
    manager.memory_guard = None; runtime.TaskManager._memory_gate(manager)   # switch absent: nothing


def test_preplan_is_cancelled_while_memory_is_low(tmp_path):
    from unloading_sim.workbench.single_carton import runtime
    from test_single_carton_observation import observation
    import numpy as np
    level = [1.0]
    calls = []
    class PlanProcess:
        def plan(self, observation, boxes, folder, selected, cancelled, progress, scene, fast_only, deadline=None):
            calls.append(cancelled())
            if cancelled(): raise RuntimeError('CANCELLED')
            return SimpleNamespace(status={})
        def status(self): return {}
    manager = SimpleNamespace(config=dict(record_root=str(tmp_path)), model=SimpleNamespace(tcp=lambda q: np.eye(4)),
                              plan_process=PlanProcess(),
                              memory_guard=G.Guard(ENABLED, read=lambda: dict(available_gib=level[0])))
    head = dict(observation=observation(), task_id='head')
    args = dict(q_start=[0.]*6, boxes=[], scene={}, head=head, batch=dict(batch=1))
    with pytest.raises(RuntimeError, match='MEMORY_GUARD_PREPLAN_CANCELLED: 可用内存 1.0 GiB < 2 GiB'):
        runtime.TaskManager.preplan(manager, [0], **args)
    events = [json.loads(l) for f in tmp_path.glob('*/events.jsonl') for l in f.read_text().splitlines()]
    assert [e['stage'] for e in events if e['kind'] == 'memory_guard'] == ['PREPLAN_CANCELLED']
    level[0] = 8.
    assert runtime.TaskManager.preplan(manager, [0], **args)['task_id']
    manager.memory_guard = None                                   # switch absent: the caller's cancelled only
    assert runtime.TaskManager.preplan(manager, [0], **args, cancelled=lambda: False)['task_id']
    assert calls == [True, False, False]


def _lock_child(queue):
    from unloading_sim.workbench.controlled.memory_lock import ExecutionMemoryLock
    lock = ExecutionMemoryLock(dict(mode='MLOCKALL_ON_FAULT_AND_FILE_MAPPINGS'))
    result = dict(lock.lock())
    import ctypes.util  # noqa: F401  (a module loaded after the lock: its mapping is locked at refresh)
    after = dict(lock.refresh())
    try:
        lock.require(); required = True
    except RuntimeError:
        required = False
    queue.put((result, after, required))


def test_execution_memory_lock_in_a_child_process():
    ctx = mp.get_context('spawn'); queue = ctx.Queue()
    child = ctx.Process(target=_lock_child, args=(queue,)); child.start()
    result, after, required = queue.get(timeout=60); child.join(30)
    assert result['obtained'] is True and required is True, result
    assert result['file_mappings_locked'] > 0 and result['vm_lck_kb'] > 0
    assert after['vm_lck_kb'] >= result['vm_lck_kb'] and after['file_mapping_failures'] == 0
    from unloading_sim.workbench.controlled.memory_lock import ExecutionMemoryLock
    refused = ExecutionMemoryLock(dict(mode='X')); refused.result.update(obtained=False, error='mlockall: no permission')
    with pytest.raises(RuntimeError, match='EXECUTION_MEMORY_LOCK_NOT_OBTAINED'):
        refused.require()
    tight = ExecutionMemoryLock(dict(mode='X')); tight.result.update(obtained=True, headroom_kb=100 * 1024, memlock_limit_kb=4 * 1024 ** 2)
    with pytest.raises(RuntimeError, match='EXECUTION_MEMORY_LOCK_HEADROOM_LOW: 锁定内存余量 100 MiB < 512 MiB'):
        tight.require()
    assert result['headroom_kb'] is None or result['headroom_kb'] >= result['min_headroom_kb']


def test_config_passes_the_lock_to_the_execution_process(tmp_path):
    from unloading_sim.workbench.single_carton.config import load, issues
    example = json.loads(Path('configs/workbench/single_carton.example.json').read_text())
    path = tmp_path/'c.json'
    path.write_text(json.dumps(dict(example, memory_guard=ENABLED)))
    c = load(path)
    assert c['execution']['memory_lock']['mode'] == 'MLOCKALL_ON_FAULT_AND_FILE_MAPPINGS'
    assert not [e for e in issues(c) if e.startswith('memory_guard')]
    path.write_text(json.dumps(dict(example, memory_guard=dict(ENABLED, lock_execution_memory=False))))
    assert 'memory_lock' not in load(path)['execution']
    assert 'memory_lock' not in load(Path('configs/workbench/single_carton.example.json'))['execution']


@pytest.mark.parametrize('obtained', [False, True])
def test_worker_submit_requires_the_memory_lock(tmp_path, monkeypatch, obtained):
    """The real execution worker (thread, fake transport, stand-in lock: the pytest process is never locked)."""
    import threading
    import time
    import unloading_sim.workbench.controlled.service as svc
    from unloading_sim.workbench.controlled import memory_lock
    from test_controlled_execution import prepare, points, LIMITS
    locks = []
    class Lock(memory_lock.ExecutionMemoryLock):
        def lock(self):
            locks.append(self); self.result.update(obtained=obtained, error=None if obtained else 'mlockall: stand-in refusal')
            return self.result
        def refresh(self):
            self.result['refreshed'] = self.result.get('refreshed', 0) + 1; return self.result
    monkeypatch.setattr(memory_lock, 'ExecutionMemoryLock', Lock)
    sent = []
    class FakeTransport:
        def __init__(self, mapping, config):
            self.connected = False; self.capabilities = {}; self.sender = self; self.seq = 0; self.q = [0.]*6; self.stops = 0
        def connect(self, *a): self.connected = True; return self.capabilities
        @property
        def latest(self):
            if not self.connected: return None
            self.seq += 1
            return dict(source='LIVE', sequence=self.seq, received_s=time.monotonic(), q=self.q, velocity=[0.]*6, enabled=True, alarm=False)
        def rm_get_current_tool_frame(self): return 0, dict(name='Fake_tip', payload=1.5)
        def arm(self): pass
        def check_limits(self, p): pass
        def send(self, q): sent.append(q); self.q = q; return 0
        def request_stop(self): self.stops += 1
        def stop_result(self): return 0 if self.stops else None
        def disconnect(self): self.connected = False
    monkeypatch.setattr(svc, 'RealmanTransport', FakeTransport)
    parent, child = mp.Pipe(); stop = threading.Event()
    config = dict(record_root=str(tmp_path), tool_mass_kg=1.5, controller_payload_kg=1.5, memory_lock=dict(mode='MLOCKALL_ON_FAULT_AND_FILE_MAPPINGS'),
                  monitor=dict(dwell_s=.02, jitter_s=.004, max_send_gap_s=.01))
    thread = threading.Thread(target=svc.worker, args=(child, None, config, stop), daemon=True); thread.start()
    ident = [0]
    def call(op, arg=None):
        ident[0] += 1; parent.send((ident[0], op, arg)); assert parent.poll(3); _, ok, value = parent.recv(); return ok, value
    try:
        assert call('connect', ('fake', 8080))[0]
        ok, value = call('submit', dict(prepared=prepare(points(), LIMITS, 10)))
        assert len(locks) == 1 and locks[0].result['refreshed'] == 1
        if not obtained:
            assert not ok and value.startswith('EXECUTION_MEMORY_LOCK_NOT_OBTAINED') and '未发送运动' in value and sent == []
        else:
            assert ok
            controller = json.loads(next(tmp_path.glob('*/controller.json')).read_text())
            assert controller['memory_lock']['obtained'] is True
            ok, _ = call('cancel', value); deadline = time.monotonic() + 2
            while time.monotonic() < deadline and call('feedback')[1]['state'] not in ('CANCELLED', 'SUCCEEDED'):
                time.sleep(.005)
        assert call('close')[0]; thread.join(2)
    finally:
        parent.close(); child.close()
