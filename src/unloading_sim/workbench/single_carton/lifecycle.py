"""Task-local planning state and staged permits; late work cannot publish."""
import copy
from contextlib import contextmanager
import threading
import time
import types
from ..controlled.trajectory import Authority

class StagedAuthority(Authority):
    def __init__(self,parent,guard):
        super().__init__(parent.schema)
        self.session=parent.session;self.digest_method=parent.digest_method;self.guard=guard
        # digest_memo: the task registers into its owner's issue-side memo, so the owner's
        # Cycle.ready reuses the package digests (round 2 3.1: the staged copy had none, and
        # Cycle.ready re-read the whole plan). Digests are unchanged; checks never use it.
        self.signing_memo=parent.signing_memo
    def invalidate(self):
        with self._lock:self._plans.clear()
    def register(self,*args,**kwargs):
        self.guard('REGISTER')
        result=super().register(*args,**kwargs)
        self.guard('REGISTER_COMPLETE')
        return result


class PrePlan:
    """A plan made in its own task context while another plan may be executing
    (task 2026-12-03 step 6a, batch pick B2). Nothing of it is visible to the
    owner until ``promote``: its permits stay staged, the owner's permits,
    scene, task world and evidence writer are untouched. ``promote`` publishes
    it exactly as a normal commit would (same session and no newer task);
    ``discard`` drops it."""
    def __init__(self,owner,task,plan,session,generation,status,thread=None):
        self.owner,self.task,self.plan,self.session,self.generation,self.status=owner,task,plan,session,generation,status
        self.state='READY';self.thread=thread
    def wait_cleanup(self,timeout=None):
        """True once the task's workers, records and pool hand-back are done."""
        if self.thread is not None:self.thread.join(timeout)
        return self.thread is None or not self.thread.is_alive()
    def promote(self):
        owner,task=self.owner,self.task
        if self.state!='READY':raise RuntimeError('PREPLAN_NOT_READY:'+self.state)
        with owner.task_lock,owner.authority._lock:
            if owner.closed:raise RuntimeError('PLANNER_CLOSED')
            if owner.task_generation!=self.generation or owner.authority.session!=self.session:
                self.discard();raise RuntimeError('PREPLAN_INVALIDATED')
            # As a normal commit: afterwards only this plan's permits are registered
            # (the session its packages carry is kept, so no rotation here).
            owner.authority._plans.clear();owner.authority._plans.update(task.authority._plans)
            previous=owner.evidence
            # resident_handback stays the owner's: the task copy carries the event of the task before it
            # (already set), which would hide this task's own pending hand-back from the next preplan.
            excluded={'authority','task_lock','task_generation','last_task','last_task_context','resident','record_thread','prepare_holder',
                      'resident_handback'}
            owner.__dict__.update({k:v for k,v in task.__dict__.items() if k not in excluded})
            owner.record_thread=None;owner.deadline=None;owner.deadline_reference=None
            self.state='PROMOTED';self.status['status']='PROMOTED';self.status['promoted_s']=time.monotonic()
        if previous is not None and previous is not owner.evidence:
            threading.Thread(target=previous.close,daemon=True,name='preplan-previous-evidence-close').start()
        return self.plan
    def discard(self,reason='DISCARDED'):
        if self.state!='READY':return
        self.state=reason;self.status['status']=reason
        with self.task.authority._lock:self.task.authority._plans.clear()
        writer=self.task.evidence
        if writer is not None and writer is not getattr(self.owner,'evidence',None):
            threading.Thread(target=writer.close,daemon=True,name='preplan-evidence-close').start()


def pool_handback_wait(site):
    """preplan_pool_handback (round 2 2.4; absent = off): WAIT_FOR_RETURN with timeout_s (0.5-60, default 30)."""
    value=(site or {}).get('preplan_pool_handback')
    if value is None:return 0.
    if not isinstance(value,dict) or value.get('mode') not in ('OFF','WAIT_FOR_RETURN'):raise ValueError('PREPLAN_POOL_HANDBACK_INVALID: OFF|WAIT_FOR_RETURN')
    if value['mode']=='OFF':return 0.
    timeout=value.get('timeout_s',30.)
    if type(timeout) not in (int,float) or not .5<=timeout<=60:raise ValueError('PREPLAN_POOL_HANDBACK_TIMEOUT_INVALID: 0.5-60 s')
    return float(timeout)


# User decision 2026-12-14 "一次正常的'规划不出'之后保留常驻进程池" (field job 38a94eaa: job d47746a3 ended on a
# plan that found no carton, its task closed the resident pool, and the next job's first plan started 13 native
# workers again, 13.3 s of its 22.6 s). ``resident_pool_after_no_plan`` {mode: KEPT_FOR_THE_NEXT_TASK, basis}
# (absent = unchanged: a task that publishes no plan closes the pool). Under it a task of the caller path that
# ended with a planning result that is not a plan (a ValueError, e.g. NO_COMPLETE_FEASIBLE_SINGLE_CARTON_PLAN or
# UNBOUNDED_INSTANCE_GEOMETRY, or PlanningBudgetExhausted) hands its pool back to the owner exactly as an isolated
# preplan does: after its cleanup (every worker reset by end_task, retired ones replaced), only when the pool is
# not closed, its main worker alive, no newer pool owned and the planner open; the owner's other pools (prepare,
# record-only audit worker) stay. A cancelled / invalidated task, a closed planner and any other error close it as
# before. Which errors count as "a normal no plan" is the implementer's reading.
POOL_AFTER_NO_PLAN_MODE='KEPT_FOR_THE_NEXT_TASK'


def pool_after_no_plan(site):
    value=(site or {}).get('resident_pool_after_no_plan')
    if value is None:return None
    if (not isinstance(value,dict) or set(value)-{'mode','basis'} or value.get('mode')!=POOL_AFTER_NO_PLAN_MODE
            or not str(value.get('basis','')).strip()):
        raise ValueError(f'RESIDENT_POOL_AFTER_NO_PLAN_INVALID: {{mode: {POOL_AFTER_NO_PLAN_MODE}, basis}}')
    return dict(mode=POOL_AFTER_NO_PLAN_MODE,basis=str(value['basis']))


def no_plan_error(error):
    """A planning result that is not a plan (resident_pool_after_no_plan), never a cancellation or a worker failure."""
    from .planner import PlanningBudgetExhausted
    return isinstance(error,(ValueError,PlanningBudgetExhausted))


def run_task(owner,observation,boxes,folder,progress,selected,cancelled,scene,deadline,finalize,isolated=False,options=None,*,manual_start=False):
    """One planning task in its own copy of the planner. ``isolated`` (task
    2026-12-03 step 6a): the owner's permits are not revoked, its evidence
    writer is not taken, and the result is a PrePlan published later by
    ``promote``; the worker pool returns to the owner when the task ends.
    With ``isolated`` False everything is unchanged."""
    from .planner import PlanningBudgetExhausted,deterministic_search
    # deterministic_search (round 2 3.4, test only): no wall-clock deadline anywhere in the task.
    if deterministic_search(getattr(owner,'site',None)):deadline=None
    stop=threading.Event();done=threading.Event();settled=threading.Event();returned=threading.Event();outcome={};task=None
    def guard(stage):
        if owner.closed:raise RuntimeError('PLANNER_CLOSED')
        if cancelled() or stop.is_set():raise RuntimeError('CANCELLED')
        if deadline is not None and time.monotonic()>=deadline:
            error=PlanningBudgetExhausted(stage)
            if task is None:
                from .budget import snapshot
                error.evidence=snapshot(types.SimpleNamespace(deadline=deadline,search_counts={}),boxes,[],selected,error)
            raise error
    record_name='manual-start-plan.json' if manual_start else 'complete-plan.json'
    guard('BEFORE_DISPATCH')
    # preplan_pool_handback WAIT_FOR_RETURN (round 2 2.4): an isolated task that just reached PLAN_READY
    # still holds the resident pool until its cleanup (worker reset, record audits on the pool) hands it
    # back; a task starting in that window would start a whole new pool (cold start ~16 s on 0f). Wait
    # for the hand-back instead (bounded), outside the locks the hand-back itself takes.
    handback=getattr(owner,'resident_handback',None);wait_s=pool_handback_wait(getattr(owner,'site',None))
    if wait_s and handback is not None and not handback.is_set():
        from .. import timing as _timing
        limit=wait_s if deadline is None else max(0.,min(wait_s,deadline-time.monotonic()))
        with _timing.span('native.resident_handback_wait'):handback.wait(limit)
    @contextmanager
    def bounded_lock(lock, stage):
        # A concurrent commit/close may own either lock. Waiting is part of the
        # same absolute caller budget; no blocking filesystem work holds them.
        while True:
            guard(stage)
            wait=.005 if deadline is None else max(0.,min(.005,deadline-time.monotonic()))
            if lock.acquire(timeout=wait):break
        try:
            guard(stage)
            yield
        finally:lock.release()
    with bounded_lock(owner.task_lock,'TASK_LOCK'),bounded_lock(owner.authority._lock,'AUTHORITY_LOCK'):
        owner.task_generation+=1;generation=owner.task_generation
        if not isolated:owner.authority.invalidate()
        session=owner.authority.session
        if (owner.site.get('layered_pick') or {}).get('direct_lazy_poses') and not hasattr(owner,'direct_pose_ledgers'):
            owner.direct_pose_ledgers={}
        task=copy.copy(owner)
        # A drop obstacle handed to this task (planner.next_drop_obstacle, decision L)
        # is consumed by it, never left on the owner for a later task.
        if hasattr(owner,'next_drop_obstacle'):owner.next_drop_obstacle=None
        # Transfer pool ownership. No subsequent task can take it until cleanup
        # completed and this task was successfully adopted by the owner
        # (isolated: until the task's cleanup hands it back).
        handback_event=None
        keep_policy=None if isolated else pool_after_no_plan(getattr(owner,'site',None))
        if (isolated or keep_policy is not None) and owner.resident is not None:
            handback_event=owner.resident_handback=threading.Event()
        owner.resident=None
        if isolated:previous_evidence=None
        else:previous_evidence=owner.evidence;owner.evidence=None
        task.authority=StagedAuthority(owner.authority,guard)
        task.task_id=folder.name
        task.complete_plan_path=folder/f'complete-plan.pending-{generation}.json'
        for key in ('pool','pool_status','pool_threads'):setattr(task,key,[])
        for key in ('ipc_executors','search_counts','scene_handles'):setattr(task,key,{})
        task.abandoned=set();task.search_thread=None;task.client=None;task.evidence=None;task.cleanup_threads=[];task.cleanup_errors=[]
        task.record_thread=getattr(owner,'record_thread',None)
        task.fast_only=False;task.in_batch_preplan=False
        for key,value in (options or {}).items():setattr(task,key,value)   # e.g. fast_only for in-batch plans (decision N)
        task.pool_lock=threading.Lock();task.scene_lock=threading.Lock();task.build_lock=threading.RLock()
        task.files=dict(owner.files);task.hash_cache=dict(owner.hash_cache)
        for key,value in owner.__dict__.items():
            if isinstance(value,types.MethodType) and value.__self__ is owner:setattr(task,key,types.MethodType(value.__func__,task))
        owner.last_task=dict(task_id=folder.name,generation=generation,status='RUNNING',worker_requests_finished=False,cleanup_finished=False,
                             resident_pool_at_start=task.resident is not None)
        status=owner.last_task
        owner.last_task_context=task
    def task_progress(message):
        if not stop.is_set() and owner.task_generation==generation and (deadline is None or time.monotonic()<deadline):
            progress(message)
    def run():
        record_locked=False;record_moved=False
        from .upkeep import collection_suspended
        suspended=collection_suspended(owner.site);suspended.__enter__()   # resident_upkeep; ends with the planning
        try:
            guard('BEFORE_DISPATCH')
            runner=task._plan_cycle
            if manual_start:
                from .manual_start import plan_empty
                runner=types.MethodType(plan_empty,task)
            result=runner(observation,boxes,folder,task_progress,selected,
                lambda:stop.is_set() or cancelled() or owner.closed or owner.task_generation!=generation
                       or (bool((owner.site.get('layered_pick') or {}).get('direct_lazy_poses'))
                           and owner.authority.session!=session),scene,deadline)
            guard('PLAN_EVIDENCE_COMPLETE')
            if finalize is not None:finalize(result,guard)
            guard('FINALIZE_COMPLETE')
            # Persist off the caller thread. Serialize record replacement and
            # rollback, including repeated use of the same task folder. A late
            # writer cannot overwrite a newer task's committed record.
            owner.record_commit_lock.acquire();record_locked=True
            guard('COMMIT_RECORD_LOCK')
            task.complete_plan_path.replace(folder/record_name)
            record_moved=True
            guard('COMMIT_RECORD_RENAME')
            outcome['plan']=result
        except BaseException as e:
            outcome['error']=e;status['planning_error']=f'{type(e).__name__}:{e}'
        finally:
            suspended.__exit__(None,None,None)
            done.set()
            status['planning_thread_finished_s']=time.monotonic()
            settled.wait()
            returned.wait()
            try:
                if status['status'] not in ('COMMITTED','PREPLANNED','PROMOTED'):
                    task.authority.invalidate()
                    if record_moved:
                        try:(folder/record_name).replace(task.complete_plan_path)
                        except Exception as error:task.cleanup_errors.append(dict(stage='RECORD_ROLLBACK',error=str(error)))
            finally:
                if record_locked:owner.record_commit_lock.release()
            try:
                if previous_evidence is not None:
                    previous_evidence.close();previous_evidence._thread.join()
                search=task.search_thread
                if search is not None and search.is_alive():search.join()
                for cleanup in task.cleanup_threads:cleanup.join()
                kept=status['status'] in ('COMMITTED','PREPLANNED','PROMOTED')
                # resident_pool_after_no_plan (user decision 2026-12-14): a normal "no plan" hands the pool back.
                keep_pool=(not kept and not isolated and keep_policy is not None and task.resident is not None
                           and no_plan_error(outcome.get('error')) and not owner.closed)
                if keep_policy is not None and not kept and not isolated:
                    status['resident_pool_after_no_plan']=dict(keep_policy,kept=bool(keep_pool),
                                                               error_type=type(outcome.get('error')).__name__)
                if task.resident is not None:
                    if not kept and not isolated and not keep_pool:
                        with task.resident.lock:task.resident.closed=True
                    for worker in (task.resident.thread,task.resident.background):
                        if worker is not None:worker.join()
                if keep_pool and (task.resident.closed or task.resident.main is None or not task.resident.main.alive()):
                    keep_pool=False;status['resident_pool_after_no_plan']['kept']=False
                    status['resident_pool_after_no_plan']['reason']='POOL_CLOSED_OR_MAIN_WORKER_RETIRED'
                if (isolated or keep_pool) and task.resident is not None and not task.resident.closed:
                    # The pool goes back to the owner as soon as this task is done
                    # (a newer pool started meanwhile wins; this one is closed).
                    pool=task.resident;task.resident=None
                    with owner.task_lock:
                        returned_to_owner=owner.resident is None and not owner.closed
                        if returned_to_owner:owner.resident=pool
                    if not returned_to_owner:pool.close()
                    status['pool_returned_to_owner']=returned_to_owner
                    if handback_event is not None:handback_event.set()
                if not kept and isolated:
                    writer=task.evidence;task.evidence=None
                    if writer is not None:writer.close();writer._thread.join()
                if keep_pool:
                    # As an isolated task: only this task's own writer, client and per-task check workers
                    # (task.pool, a fresh list of this task) end; the owner's pools stay.
                    writer=task.evidence;task.evidence=None
                    client,task.client=getattr(task,'client',None),None
                    if client is not None:client.close()
                    task.close_check_pool()
                    if writer is not None:writer.close();writer._thread.join()
                elif not kept and not isolated:
                    if task.resident is not None:
                        clients=task.resident.all()
                        with task.resident.lock:task.resident.closed=True
                        for client in clients:client.close()
                        task.resident=None
                    writer=task.evidence
                    task.close()
                    if writer is not None:writer._thread.join()
                status['worker_requests_finished']=True;status['worker_requests_finished_s']=time.monotonic()
                status['cleanup_errors']=list(task.cleanup_errors)
                status['cleanup_finished']=not task.cleanup_errors
            except Exception as error:status['cleanup_error']=str(error)
            finally:
                if handback_event is not None:handback_event.set()   # returned, closed or failed: never leave a waiter
            status['cleanup_completed_s']=time.monotonic()
            # Reuse this task's thread after rollback and resource cleanup.
            # Starting a writer on the expired caller path can itself wait for
            # startup/GIL scheduling, extending the deadline before IO begins.
            deadline_record=outcome.get('deadline_record')
            if deadline_record is not None:
                try:
                    from .. import timing
                    timing.write_json(folder/'planning-deadline-return.json',deadline_record,'planning-deadline-return.json')
                    status['deadline_record_written_s']=time.monotonic()
                    status['deadline_record_status']='WRITTEN'
                except Exception as error:
                    status['deadline_record_error']=str(error);status['deadline_record_status']='FAILED'
            try:
                from .. import timing
                timing.write_json(folder/'planning-task-lifecycle.json',dict(status),'planning-task-lifecycle.json')
            except Exception as error:status['record_error']=str(error)
    # python_switch_interval_s (2-second planning, 2026-11-23; optional, absent
    # keeps the interpreter default): a shorter GIL switch interval while this
    # task plans, so a thread returning from I/O or a native reply waits less
    # behind the CPU-bound planning threads. Scheduling only; restored on return.
    interval=owner.site.get('python_switch_interval_s') if isinstance(getattr(owner,'site',None),dict) else None
    previous_interval=None
    if interval is not None:
        import sys
        previous_interval=sys.getswitchinterval();sys.setswitchinterval(float(interval))
        status['python_switch_interval_s']=dict(task=float(interval),previous=previous_interval)
    thread=threading.Thread(target=run,daemon=True,name='planning-task-'+folder.name[:8]);thread.start()
    try:
        while not done.is_set():
            guard('TASK_WAIT')
            done.wait(.005 if deadline is None else max(0.,min(.005,deadline-time.monotonic())))
        if 'error' in outcome:raise outcome['error']
        if isolated:
            guard('PREPLAN_READY')
            status['status']='PREPLANNED';settled.set()
            return PrePlan(owner,task,outcome['plan'],session,generation,status,thread)
        guard('PUBLISH')
        with bounded_lock(owner.task_lock,'PUBLISH_TASK_LOCK'),bounded_lock(owner.authority._lock,'PUBLISH_AUTHORITY_LOCK'):
            guard('COMMIT')
            if owner.task_generation!=generation or owner.authority.session!=session:raise RuntimeError('PLAN_INVALIDATED')
            owner.authority._plans.update(task.authority._plans)
            # Only the successful current task may adopt its model/cache/pool.
            excluded={'authority','task_lock','task_generation','last_task','last_task_context','resident_handback'}
            owner.__dict__.update({k:v for k,v in task.__dict__.items() if k not in excluded})
            owner.deadline=None;owner.deadline_reference=None
            status['status']='COMMITTED';settled.set()
            return outcome['plan']
    except BaseException as error:
        stop.set();status['status']='INVALIDATED';settled.set()
        if isinstance(error,PlanningBudgetExhausted) and error.evidence is None:
            if task.search_thread is not None and task.search_thread.is_alive():
                error.where='SEARCH_STEP_RUNNING_AT_DEADLINE'
                error.args=('PLANNING_BUDGET_EXHAUSTED:'+error.where,)
            from .budget import snapshot
            error.evidence=snapshot(task,boxes,list(getattr(task,'task_failures',[])),selected,error,deadline=deadline)
            record=dict(failures=list(getattr(task,'task_failures',[])),planning_budget=error.evidence)
            outcome['deadline_record']=record
            status['deadline_record_status']='PENDING_TASK_CLEANUP'
            error.record_thread=thread
        # Local permits were never visible. Do not globally revoke a newer task.
        raise
    finally:
        if previous_interval is not None:
            import sys
            sys.setswitchinterval(previous_interval)
        status['caller_returned_s']=time.monotonic()
        returned.set()
