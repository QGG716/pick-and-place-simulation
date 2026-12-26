"""In-batch preplans in their own planning process (user decision 2026-12-05 "改成独立进程规划").

Field job eb2f57f6 (2026-12-05 17:24): while the next carton was preplanned inside the UI
process (B2, ``lifecycle.plan_cycle_isolated``), the cycle supervisor thread of the same
process did not run for 0.39 s (the preplan's sent-path audits and evidence writing held the
GIL); its live-robot freshness check (``perception.validate_robot``, 0.1 s, unchanged) then
failed and the running approach was stopped. The sender and the robot feedback were on time.

``batch_preplan_process: {mode: SEPARATE_PROCESS, nice, basis}`` (absent = in-process,
unchanged): one resident planning process, started by ``python -m`` (never forked from the
UI), builds its own ``SinglePlanner`` from the same configuration file with its own native
worker pool and runs the unchanged ``plan_cycle_isolated`` there. The UI process only waits
on a socket (the GIL is released while it waits) and keeps the reply as bytes until the plan
is used, which is after the previous cycle is COMPLETE (no cycle is supervised then).

Nothing from the planning process is trusted beyond what an in-process preplan produces:

- the configuration digest of both planners must be equal (``PLAN_PROCESS_CONFIG_MISMATCH``);
- every segment package is issued again by the UI process's own ``Authority`` at promotion:
  same schema and session as at dispatch, the unchanged register() evidence rule (native
  plan PASS, sent path accepted), the digest computed here; the planning process's permit
  list must equal the plan's segments;
- the binding the UI planner computes after adopting the task state must equal every
  package's binding (``PREPLAN_BINDING_MISMATCH``, the adopted state is rolled back);
- the in-process promotion rules: no newer UI planning task since dispatch, the same
  authority session, the planner not closed.

A failure of the planning process is reported (``PLAN_PROCESS_*``) and never falls back to
in-process planning. The planning process imports no device, motion or valve code; it plans
and writes the task's records only.
"""
import argparse
import copy
import gc
import os
import pickle
import socket
import subprocess
import sys
import threading
import time
import traceback
import types
from multiprocessing.connection import Connection
from pathlib import Path

# The planning process reports a deadline itself (PlanningBudgetExhausted); the UI side waits this
# much longer for that reply before it cancels, and as long again before it gives up.
REPLY_GRACE_S = 5.

# Task state copied back with a plan: what the planning task (re)assigned, except resources
# belonging to the process that made them and the bookkeeping PrePlan.promote also keeps.
RESOURCE_KEYS = frozenset({
    'authority', 'task_lock', 'task_generation', 'last_task', 'last_task_context', 'resident', 'record_thread',
    'prepare_holder', 'pool', 'pool_status', 'pool_threads', 'ipc_executors', 'scene_handles', 'client', 'evidence',
    'cleanup_threads', 'cleanup_errors', 'search_thread', 'pool_lock', 'scene_lock', 'build_lock', 'record_commit_lock',
    'task_cancelled', 'deadline', 'deadline_reference', 'complete_plan_path', 'closed', 'prewarm_errors', 'job_cache',
    'record_worker_holder',
    # owner events (mainline 917351e / 99cb6c2): never handed over, like PrePlan.promote's excluded set
    'resident_handback', 'record_start_gate',
    # the UI process's hook to this process (record_only_audits.runner PLAN_PROCESS, round 3 3.2), this process's mark
    'remote_record_audits', 'in_plan_process', 'layered_checks', 'direct_pose_ledgers',
})


def policy(config):
    """batch_preplan_process (absent: None, the in-process preplan unchanged)."""
    value = (config or {}).get('batch_preplan_process')
    if value is None:
        return None
    if not isinstance(value, dict) or set(value) - {'mode', 'nice', 'basis'}:
        raise ValueError('BATCH_PREPLAN_PROCESS_INVALID: {mode: SEPARATE_PROCESS, nice: 0-19, basis}')
    if value.get('mode') != 'SEPARATE_PROCESS' or not str(value.get('basis', '')).strip():
        raise ValueError('BATCH_PREPLAN_PROCESS_INVALID: mode SEPARATE_PROCESS and a basis are required')
    nice = value.get('nice', 0)
    if not isinstance(nice, int) or isinstance(nice, bool) or not 0 <= nice <= 19:
        raise ValueError('BATCH_PREPLAN_PROCESS_NICE_INVALID: an integer 0-19')
    if config.get('planning_module') == 'NATIVE':
        raise ValueError('BATCH_PREPLAN_PROCESS_REQUIRES_PYTHON_PLANNING_FLOW')
    return dict(mode='SEPARATE_PROCESS', nice=nice, basis=value['basis'])


def sweep_policy(config):
    """batch_recheck_sweep (round 3, 2026-12-06; absent = None, the job computes the sweep at the recheck):
    PLAN_PROCESS - the planning process computes batch.plan_sweep of every preplan it makes (the same function,
    plan, robot model and self filter as the job's recheck) and returns it with the plan, so the recheck after the
    previous carton's COMPLETE does not spend ~2 s on it. Requires batch_preplan_process."""
    value = (config or {}).get('batch_recheck_sweep')
    if value is None:
        return None
    if not isinstance(value, dict) or value.get('mode') not in ('JOB', 'PLAN_PROCESS') or set(value) - {'mode', 'basis'}:
        raise ValueError('BATCH_RECHECK_SWEEP_INVALID: {mode: JOB|PLAN_PROCESS, basis}')
    if value['mode'] == 'JOB':
        return None
    if not str(value.get('basis', '')).strip():
        raise ValueError('BATCH_RECHECK_SWEEP_BASIS_REQUIRED')
    if (config or {}).get('batch_preplan_process') is None:
        raise ValueError('BATCH_RECHECK_SWEEP_PLAN_PROCESS_NEEDS_BATCH_PREPLAN_PROCESS')
    return dict(value)


def task_state(task, before):
    """Attributes a finished planning task copy (re)assigned, minus resources; (state, skipped names)."""
    out, skipped = {}, []
    for key, value in task.__dict__.items():
        if key in RESOURCE_KEYS or (key in before and before[key] is value):
            continue
        if isinstance(value, (types.MethodType, types.FunctionType, threading.Thread)):
            skipped.append(key); continue
        try:
            pickle.dumps(value, protocol=pickle.HIGHEST_PROTOCOL)
        except Exception:
            skipped.append(key); continue
        out[key] = value
    return out, sorted(skipped)


class StaticObservation:
    """A picklable observation for offline checks (tools/check_plan_process.py): the planner
    reads q_start, world_tcp_start, frame.stamp/observation_id, robot_sample and metadata()."""

    def __init__(self, q_start, world_tcp_start, frame, robot_sample, meta, world_camera=None, lift_state=None):
        self.q_start, self.world_tcp_start, self.frame = tuple(q_start), world_tcp_start, frame
        self.robot_sample, self.meta, self.world_camera = robot_sample, meta, world_camera
        self.lift_state = lift_state

    def metadata(self):
        return dict(self.meta)


# ---------------------------------------------------------------- planning process side
def serve(conn):
    init = conn.recv()
    try:
        if init.get('nice'):
            os.nice(init['nice'])
        from .. import contracts
        contracts.HOST_SESSION = init['host_session']   # the UI's host session that took the frame
        from . import perception
        perception.HOST_SESSION = init['host_session']
        from .config import load
        from ..ui import URDF, URDF_SHA, load_mapping
        from ..coordinates import Installation, CoordinateModel
        from ..controlled.trajectory import Authority
        from .planner import SinglePlanner
        started = time.monotonic()
        config = load(init['config_path'])
        if init.get('record_root'):
            config['record_root'] = init['record_root']; config['execution']['record_root'] = init['record_root']
        installation = Installation.load(config['execution']['installation'])
        model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
        authority = Authority(init['schema'])
        planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), authority, model)
        if planner.config_digest() != init['config_digest']:
            raise ValueError('PLAN_PROCESS_CONFIG_MISMATCH')
        planner.in_plan_process = True   # record_only_audits.runner PLAN_PROCESS: this process runs its own plans' audits
        planner.build()
        if config.get('resident_workers') is True and hasattr(planner, 'prewarm'):
            warm = planner.prewarm()
            from . import field_layered
            if field_layered.enabled(config) and warm is not None:
                warm.join(240.)
                if warm.is_alive() or planner.resident is None:
                    raise RuntimeError('FIELD_SUCCESSOR_PREWARM_FAILED')
                planner.resident.wait_ready(240.)
        if config.get('site_layout') is not None:
            from .site_layout import prebuild
            from .lift_height import reference_config
            prebuild(reference_config(config), Path(__file__).resolve().parents[4])
        conn.send(('ready', dict(pid=os.getpid(), nice=os.nice(0), build_s=time.monotonic() - started, source=__file__,
                                 digest_method=authority.digest_method)))
    except BaseException as e:
        conn.send(('failed', f'{type(e).__name__}: {e}', traceback.format_exc()))
        return
    lock = threading.Lock(); send_lock = threading.Lock()
    from . import upkeep
    tidy = upkeep.policy(config) is not None
    gate = upkeep.PlanningGate()
    if tidy:
        planner.record_yield = gate.wait
        gc.collect(); gc.freeze()   # the start-up objects live as long as the process: later collections skip them
    cancels = {}; job_scope = [None]
    # batch_recheck_sweep PLAN_PROCESS: the self filter of this process (the UI builds the same one from the
    # same robot description and model), built in the background at start.
    sweeping = sweep_policy(config) is not None
    self_filter = dict(value=None, ready=threading.Event(), error=None)

    def build_self_filter():
        try:
            from .self_filter import RobotSelfFilter
            self_filter['value'] = RobotSelfFilter(planner.init['parameters']['robot_description'], model)
        except BaseException as e:
            self_filter['error'] = f'{type(e).__name__}: {e}'
        finally:
            self_filter['ready'].set()
    if sweeping:
        threading.Thread(target=build_self_filter, daemon=True, name='plan-process-self-filter').start()

    def send(*message, payload=None):
        with send_lock:
            conn.send(message)
            if payload is not None:
                conn.send_bytes(payload)

    def run_warm(lift_state):
        # resident_upkeep: the layout of this height and its file hashes, before the first plan needs them. A plan that
        # starts meanwhile waits for the same load; a failure here is met again, and reported, by that plan.
        started = time.monotonic()
        try:
            from .site_layout import load_layout
            layout = load_layout(planner.site, Path(__file__).resolve().parents[4], lift_state)
            result = dict(hashed=planner.prehash(layout['inputs']), cache=layout['cache']['status'])
        except Exception as e:
            result = dict(error=f'{type(e).__name__}: {e}'[:300])
        send('warmed', dict(result, seconds=time.monotonic() - started))

    def run(request_id, req):
        from .. import timing
        entered = timing.now()
        with gate.planning(), upkeep.collection_suspended(config):
            plan(request_id, req)
        if timing.ENABLED:   # development measurement only: this process has no other place for its spans
            timing.write_later(req['folder']/'timing-plan_process.json', 'plan_process', dict(task_id=req['folder'].name), since=entered)
        if tidy:
            gc.collect()

    def plan(request_id, req):
        cancel = threading.Event(); cancels[request_id] = cancel
        try:
            with lock:
                authority.session = req['session']
                scope = req.get('job_scope')
                if scope != job_scope[0]:
                    if job_scope[0] is not None:
                        planner.job_cache_end('SCOPE_CHANGED')
                    job_scope[0] = scope
                    if scope is not None:
                        planner.job_cache_begin(scope)
                planner.next_drop_obstacle = req.get('next_drop_obstacle')
                before = dict(planner.__dict__)
                started = time.monotonic()
                from . import field_layered
                if field_layered.enabled(config):
                    from .. import timing
                    inputs=req['layer_inputs']
                    def record(**event):
                        if inputs.get('low_budget') is not None:
                            req['deadline']=field_layered.low_preplan_deadline(inputs['low_budget'],req['deadline'],event['targets'])
                            event['planning_deadline_s']=req['deadline']
                        timing.write_json(req['folder']/'field-layered-ticket.json',event,'field-layered-ticket.json')
                    req['boxes'],req['scene'],req['selected']=field_layered.prepare(
                        config,planner.release_policy,req['observation'],req['boxes'],inputs['result'],
                        req['scene'],req['selected'],cancel.is_set,prior=inputs['prior'],removed=inputs['removed'],record=record)
                pre = planner.plan_cycle_isolated(
                    req['observation'], req['boxes'], req['folder'], lambda message: send('progress', request_id, str(message)),
                    req['selected'], cancel.is_set, scene=req['scene'], fast_only=req['fast_only'], deadline=req.get('deadline'))
                planning_s = time.monotonic() - started
                writer = pre.task.evidence
                if writer is not None:
                    writer.close(); writer._thread.join()   # every evidence record is written before the reply
                pre.task.evidence = None
                state, skipped = task_state(pre.task, before)
                reply = dict(plan=pre.plan, state=state, skipped=skipped, plan_ids=sorted(pre.task.authority._plans),
                             session=pre.session, planning_s=planning_s, pid=os.getpid(),
                             lifecycle=dict(pre.status))
                if sweeping:
                    # The recheck's swept voxels of this plan, computed here (record what happened; never a decision).
                    sweep_started = time.monotonic()
                    try:
                        self_filter['ready'].wait(120)
                        if self_filter['value'] is None:
                            raise RuntimeError('PLAN_PROCESS_SELF_FILTER_UNAVAILABLE: ' + str(self_filter['error']))
                        from .batch import plan_sweep
                        reply['sweep'] = plan_sweep(pre.plan, self_filter['value'], model)
                    except Exception as e:
                        reply['sweep_error'] = f'{type(e).__name__}: {e}'[:300]
                    reply['sweep_s'] = time.monotonic() - sweep_started
                payload = pickle.dumps(reply, protocol=pickle.HIGHEST_PROTOCOL)
                preview=None
                if field_layered.enabled(config):
                    field_layered.check_plan(planner,pre.plan)
                    preview=field_layered.route_preview(pre.plan)
                send('done', request_id, len(payload), preview, payload=payload)
                # Afterwards, as an in-process preplan handed over: the permits stay with the UI.
                pre.discard('HANDED_TO_UI_PROCESS'); pre.wait_cleanup()
        except BaseException as e:
            try:
                send('error', request_id, type(e).__name__, str(e), getattr(e, 'evidence', None), traceback.format_exc())
            except Exception:
                pass
        finally:
            cancels.pop(request_id, None)

    def run_record(request_id, meta, payload):
        # record_only_audits.runner PLAN_PROCESS (round 3 task 3.2): the record-only audits of a plan
        # made in the UI process, run here exactly as its dedicated record thread would have run them
        # there (a planner copy with that task's scene world and fingerprint, the same chunk count).
        try:
            started = time.monotonic()
            job = pickle.loads(payload)
            rec = planner.record_runner_copy()
            rec.scene_world, rec.scene_fingerprint = job['scene_world'], job['scene_fingerprint']
            summary = planner.run_dedicated_record_audits(
                rec, job['jobs'], job['digests'], job['folder'], job['name'], job['count'],
                status_extra=dict(runner='PLAN_PROCESS', plan_process_pid=os.getpid(),
                                  transfer=dict(meta, unpickle_s=time.monotonic() - started)))
            send('record_done', request_id, summary)
        except BaseException as e:
            try:
                send('record_error', request_id, type(e).__name__, str(e), None, traceback.format_exc())
            except Exception:
                pass

    while True:
        try:
            message = conn.recv()
            if message[0] == 'record':
                payload = conn.recv_bytes()
        except (EOFError, OSError):
            break
        if message[0] == 'plan':
            threading.Thread(target=run, args=message[1:], daemon=True, name='plan-process-request').start()
        elif message[0] == 'record':
            threading.Thread(target=run_record, args=(message[1], message[2], payload), daemon=True,
                             name='plan-process-record-audits').start()
        elif message[0] == 'warm':
            threading.Thread(target=run_warm, args=(message[1],), daemon=True, name='plan-process-warm').start()
        elif message[0] == 'cancel':
            event = cancels.get(message[1])
            if event is not None:
                event.set()
        elif message[0] == 'close':
            break
    for event in list(cancels.values()):
        event.set()
    try:
        planner.close()
    except Exception:
        pass


def main():
    ap = argparse.ArgumentParser(description='ECO65 batch preplan process (started by the UI, not by hand)')
    ap.add_argument('--fd', type=int, required=True)
    a = ap.parse_args()
    conn = Connection(a.fd)
    try:
        serve(conn)
    finally:
        sys.stdout.flush(); sys.stderr.flush()
        os._exit(0)


# ---------------------------------------------------------------- UI process side
class PlanProcess:
    """The UI side of the resident planning process (started with the task manager)."""

    def __init__(self, config, owner, setting, record_root=None):
        self.owner, self.setting = owner, setting
        if not config.get('config_path'):
            raise ValueError('BATCH_PREPLAN_PROCESS_NEEDS_CONFIG_PATH')
        from .. import contracts
        parent, child = socket.socketpair()
        # The planning process imports exactly this source tree (the UI's), whatever PYTHONPATH says.
        source = str(Path(__file__).resolve().parents[3])
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([source] + [p for p in os.environ.get('PYTHONPATH', '').split(os.pathsep) if p]))
        self.source_tree = source
        self.process = subprocess.Popen([sys.executable, '-m', 'unloading_sim.workbench.single_carton.plan_process',
                                         '--fd', str(child.fileno())], pass_fds=(child.fileno(),), close_fds=True, env=env)
        child.close()
        self.conn = Connection(parent.detach())
        self.send_lock = threading.Lock(); self.ready = threading.Event(); self.info = None; self.error = None
        self.waiters = {}; self.next_id = 0; self.closed = False; self.started_s = time.monotonic()
        from .upkeep import policy as upkeep_policy
        self.keep_warm = upkeep_policy(config) is not None; self.warmed = None
        self.conn.send(dict(config_path=str(config['config_path']), record_root=record_root or config.get('record_root'), nice=setting['nice'],
                            session=owner.authority.session, schema=owner.authority.schema,
                            host_session=contracts.HOST_SESSION, config_digest=owner.config_digest()))
        self.reader = threading.Thread(target=self._read, daemon=True, name='plan-process-reader'); self.reader.start()

    def status(self):
        return dict(mode='SEPARATE_PROCESS', nice=self.setting['nice'], basis=self.setting['basis'],
                    ready=self.ready.is_set() and self.error is None, error=self.error, info=self.info,
                    returncode=self.process.poll())

    def _read(self):
        while True:
            try:
                message = self.conn.recv()
                kind = message[0]
                payload = self.conn.recv_bytes() if kind == 'done' else None   # bytes: unpickled when the plan is used
            except (EOFError, OSError) as e:
                self.error = self.error or f'PLAN_PROCESS_EXITED: {type(e).__name__} (returncode {self.process.poll()})'
                for waiter in list(self.waiters.values()):
                    waiter['error'] = ('PLAN_PROCESS_EXITED', self.error, None, ''); waiter['event'].set()
                self.ready.set()
                return
            if kind == 'ready':
                self.info = dict(message[1], ready_after_s=time.monotonic() - self.started_s); self.ready.set()
            elif kind == 'failed':
                self.error = 'PLAN_PROCESS_START_FAILED: ' + message[1]; self.ready.set()
            elif kind == 'warmed':
                self.info = dict(self.info or {}, layout_warm=message[1])
            elif kind == 'progress':
                waiter = self.waiters.get(message[1])
                if waiter is not None:
                    try:
                        waiter['progress'](message[2])
                    except Exception:
                        pass
            elif kind == 'done':
                waiter = self.waiters.get(message[1])
                if waiter is not None:
                    waiter['preview'] = message[3]
                    waiter['payload'] = payload; waiter['received_s'] = time.monotonic(); waiter['event'].set()
            elif kind == 'record_done':
                waiter = self.waiters.pop(message[1], None)
                if waiter is not None:
                    waiter['summary'] = message[2]; waiter['received_s'] = time.monotonic(); waiter['event'].set()
            elif kind == 'record_error':
                waiter = self.waiters.pop(message[1], None)
                if waiter is not None:
                    waiter['error'] = message[2:]; waiter['event'].set()
            elif kind == 'error':
                waiter = self.waiters.get(message[1])
                if waiter is not None:
                    waiter['error'] = message[2:]; waiter['event'].set()

    def warm(self, lift_state):
        """resident_upkeep: an observation at this height was taken; the planning process loads its layout now, not
        inside its first plan. Never waits and never fails a caller; returns whether a request was sent."""
        if not self.keep_warm or lift_state is None or self.closed or not self.ready.is_set() or self.error is not None:
            return False
        if self.warmed == lift_state:
            return False
        try:
            with self.send_lock:
                self.conn.send(('warm', dict(lift_state)))
        except (OSError, ValueError):
            return False
        self.warmed = dict(lift_state)
        return True

    def plan(self, observation, boxes, folder, selected, cancelled, progress, scene, fast_only, deadline=None, layer_inputs=None):
        owner = self.owner
        if self.closed:
            raise RuntimeError('PLAN_PROCESS_CLOSED')
        while not self.ready.wait(.05):
            if cancelled():
                raise RuntimeError('CANCELLED')
        if self.error is not None or self.info is None:
            raise RuntimeError(self.error or 'PLAN_PROCESS_NOT_READY')
        with owner.task_lock, owner.authority._lock:
            if owner.closed:
                raise RuntimeError('PLANNER_CLOSED')
            owner.task_generation += 1; generation = owner.task_generation
            session = owner.authority.session
            drop = getattr(owner, 'next_drop_obstacle', None)
            owner.next_drop_obstacle = None   # consumed by this task, as lifecycle.run_task
            status = dict(task_id=folder.name, generation=generation, status='RUNNING', process='SEPARATE_PROCESS',
                          plan_process_pid=self.info['pid'], dispatched_s=time.monotonic())
            owner.last_task = status
        cache = getattr(owner, 'job_cache', None)
        scope = (getattr(cache, 'scope', None) or {}).get('id') if cache is not None else None
        waiter = dict(event=threading.Event(), progress=progress, payload=None, error=None)
        with self.send_lock:
            request_id = self.next_id; self.next_id += 1
            self.waiters[request_id] = waiter
            self.conn.send(('plan', request_id, dict(observation=observation, boxes=boxes, folder=folder, selected=selected,
                                                      scene=scene, fast_only=bool(fast_only), deadline=deadline, session=session,
                                                      next_drop_obstacle=drop, job_scope=scope, layer_inputs=layer_inputs)))
        cancel_sent = False
        try:
            while not waiter['event'].wait(.02):
                late = deadline is not None and time.monotonic() > deadline + REPLY_GRACE_S
                if not cancel_sent and (cancelled() or owner.closed or owner.task_generation != generation or late):
                    with self.send_lock:
                        self.conn.send(('cancel', request_id))
                    cancel_sent = True
                if late and time.monotonic() > deadline + 2 * REPLY_GRACE_S:
                    from .planner import PlanningBudgetExhausted
                    status.update(status='INVALIDATED', planning_error='PLAN_PROCESS_NO_REPLY_AFTER_DEADLINE')
                    raise PlanningBudgetExhausted('PLAN_PROCESS_NO_REPLY_AFTER_DEADLINE')
            if waiter['error'] is not None:
                name, text, evidence = waiter['error'][0], waiter['error'][1], waiter['error'][2]
                status.update(status='INVALIDATED', planning_error=f'{name}:{text}')
                if name == 'PlanningBudgetExhausted':
                    from .planner import PlanningBudgetExhausted
                    error = PlanningBudgetExhausted(text)
                elif name in ('RuntimeError', 'PLAN_PROCESS_EXITED'):
                    error = RuntimeError(text)
                else:
                    error = ValueError(text)
                error.evidence = evidence
                raise error
            if cancel_sent:
                status.update(status='INVALIDATED', planning_error='RuntimeError:CANCELLED')
                raise RuntimeError('CANCELLED')
            status.update(status='PREPLANNED', received_s=waiter['received_s'], reply_bytes=len(waiter['payload']))
            pre = ProcessPrePlan(owner, waiter['payload'], session, generation, status)
            pre.preview = waiter.get('preview')
            return pre
        finally:
            self.waiters.pop(request_id, None)

    def record_audits(self, jobs, digests, folder, name, count, scene):
        """record_only_audits.runner PLAN_PROCESS (round 3 task 3.2): hand the record-only audits of a
        plan made in this process to the planning process; returns a handle (wait(), error, status).
        One pickle here (at PLAN_READY, the arm at rest); this process then only waits on a socket."""
        if self.closed:
            raise RuntimeError('PLAN_PROCESS_CLOSED')
        if not self.ready.is_set() or self.error is not None or self.info is None:
            raise RuntimeError(self.error or 'PLAN_PROCESS_NOT_READY')
        started = time.monotonic()
        payload = pickle.dumps(dict(jobs=jobs, digests=digests, folder=folder, name=name, count=count,
                                    scene_world=scene[0], scene_fingerprint=scene[1]), protocol=pickle.HIGHEST_PROTOCOL)
        meta = dict(bytes=len(payload), pickle_s=time.monotonic() - started, ui_pid=os.getpid())
        waiter = dict(event=threading.Event(), progress=lambda _: None, payload=None, error=None, summary=None, kind='record')
        with self.send_lock:
            request_id = self.next_id; self.next_id += 1
            self.waiters[request_id] = waiter
            self.conn.send(('record', request_id, meta))
            self.conn.send_bytes(payload)
        return RecordHandle(waiter, meta)

    def close(self):
        self.closed = True
        try:
            with self.send_lock:
                self.conn.send(('close',))
        except Exception:
            pass
        try:
            self.process.wait(15)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(5)
            except subprocess.TimeoutExpired:
                self.process.kill()


class RecordHandle:
    """The UI side of one record-only audit request in the planning process."""

    def __init__(self, waiter, meta):
        self.waiter, self.meta = waiter, meta

    def wait(self, timeout=None):
        return self.waiter['event'].wait(timeout)

    @property
    def error(self):
        e = self.waiter.get('error')
        return None if e is None else f'{e[0]}: {e[1]}'

    @property
    def summary(self):
        return self.waiter.get('summary')


class _Missing:
    pass


_MISSING = _Missing()


class ProcessPrePlan:
    """lifecycle.PrePlan's interface (plan, promote, discard, wait_cleanup) for a plan made
    in the planning process."""

    def __init__(self, owner, payload, session, generation, status):
        self.owner, self.payload, self.session, self.generation, self.status = owner, payload, session, generation, status
        self.state = 'READY'; self._reply = None; self.thread = None

    @property
    def reply(self):
        if self._reply is None:
            started = time.monotonic()
            self._reply = pickle.loads(self.payload)
            self.status['unpickle_s'] = time.monotonic() - started
            self.status['planning_s'] = self._reply.get('planning_s')
        return self._reply

    @property
    def plan(self):
        return self.reply['plan']

    @property
    def sweep(self):
        """batch_recheck_sweep PLAN_PROCESS: (origin, voxel, grid) of batch.plan_sweep(plan), or None."""
        return self.reply.get('sweep')

    def wait_cleanup(self, timeout=None):
        return True

    def promote(self):
        owner = self.owner
        if self.state != 'READY':
            raise RuntimeError('PREPLAN_NOT_READY:' + self.state)
        reply = self.reply; plan = reply['plan']
        from ..controlled.trajectory import sent_path_accepted
        with owner.task_lock, owner.authority._lock:
            if owner.closed:
                raise RuntimeError('PLANNER_CLOSED')
            if (owner.task_generation != self.generation or owner.authority.session != self.session
                    or reply['session'] != self.session):
                self.discard(); raise RuntimeError('PREPLAN_INVALIDATED')
            packages = [s['package'] for s in plan['segments']]
            if sorted(p['plan_id'] for p in packages) != list(reply['plan_ids']):
                self.discard(); raise RuntimeError('PREPLAN_PERMITS_DIFFER_FROM_SEGMENTS')
            issued = {}
            for package in packages:
                evidence = package.get('evidence') or {}
                if (package.get('schema') != owner.authority.schema or package.get('session') != self.session
                        or evidence.get('native_plan') != 'PASS' or not sent_path_accepted(evidence)):
                    self.discard(); raise ValueError('PREPLAN_PACKAGE_REFUSED:' + str(package.get('plan_id')))
                issued[package['plan_id']] = owner.authority._digest(package)
            saved = {k: owner.__dict__.get(k, _MISSING) for k in reply['state']}
            owner.__dict__.update(copy.copy(reply['state']))
            try:
                binding = owner.binding(); binding_error = None
            except Exception as e:
                binding, binding_error = None, f'{type(e).__name__}: {e}'
            if binding is None or any(p['binding'] != binding for p in packages):
                for k, v in saved.items():
                    if v is _MISSING:
                        owner.__dict__.pop(k, None)
                    else:
                        owner.__dict__[k] = v
                self.discard(); raise ValueError('PREPLAN_BINDING_MISMATCH' + (f': {binding_error}' if binding_error else ''))
            previous = owner.evidence
            owner.authority._plans.clear(); owner.authority._plans.update(issued)
            owner.evidence = None; owner.record_thread = None; owner.deadline = None; owner.deadline_reference = None
            self.state = 'PROMOTED'
            self.status.update(status='PROMOTED', promoted_s=time.monotonic(), permits_issued_by='UI_PROCESS_AUTHORITY',
                               adopted_state=sorted(reply['state']), skipped_state=reply['skipped'])
        if previous is not None:
            threading.Thread(target=previous.close, daemon=True, name='preplan-previous-evidence-close').start()
        # The adopted plan and task state are many new long-lived objects in this process; a full
        # collection now (the previous cycle is COMPLETE, nothing is supervised) keeps the
        # collector from scanning them in a long pass while the next cycle runs (an in-process
        # preplan's leftovers cost 0.10-0.12 s per full collection, tools/check_plan_process.py).
        started = time.monotonic(); gc.collect(); self.status['gc_collect_s'] = time.monotonic() - started
        return plan

    def discard(self, reason='DISCARDED'):
        if self.state != 'READY':
            return
        self.state = reason; self.status['status'] = reason


if __name__ == '__main__':
    main()
