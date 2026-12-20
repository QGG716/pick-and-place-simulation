"""Offline observers. No planner outputs, seeds, clock or budgets are replaced."""
from pathlib import Path
import threading
import time
from collections import Counter
from contextlib import contextmanager
from functools import wraps
from unittest.mock import patch
from contextlib import ExitStack

from unloading_sim.workbench.single_carton import geometry, layered_reach, layered_release, pipeline
from unloading_sim.workbench.single_carton.planner import SinglePlanner


@contextmanager
def observe(case,profile_all=False):
    lock = threading.Lock()
    counts = Counter()
    audits = []
    clocks = Counter()
    case['work'] = dict(calls=counts, audit=audits, wall_s=clocks)
    def count(key):
        with lock:
            counts[key] += 1

    with ExitStack() as stack:
        def wrap(obj, name, fn):
            original = getattr(obj, name)
            @wraps(original)
            def call(*a, **kw):
                return fn(original, *a, **kw)
            stack.enter_context(patch.object(obj, name, call))

        def measured(func, *a, **kw):
            key = func.__name__
            count(key)
            t = time.monotonic()
            try:
                return func(*a, **kw)
            finally:
                with lock:
                    clocks[key] += time.monotonic()-t

        for obj, names in [(geometry, ['valid_cups', 'seal_check', 'valid_cups_many']),
                           (layered_reach.Estimate, ['solve']), (layered_release, ['option']),
                           (SinglePlanner, ['endpoint_ik', 'plan_candidate_segments', 'screen_candidate',
                                            'plan_detach_transfer', 'plan_empty_return'])]:
            for name in names:
                wrap(obj, name, measured)

        def segment(func, owner, context, goal, stage, *a, **kw):
            count('segment_'+stage)
            return func(owner, context, goal, stage, *a, **kw)
        wrap(SinglePlanner, 'plan_segment', segment)

        def chunks(func, planner, segment, folder, count):
            started = time.thread_time()
            result = func(planner, segment, folder, count)
            stage = segment['stage']
            if '-record' in segment['record']:
                stage = 'record/'+segment['record'].rsplit('-record',1)[0]
            row = dict(stage=stage, record=segment['record'], states=len(segment['prepared']['collision_path']),
                       cpu_s=time.thread_time()-started, wait_s=0., chunks=len(result[1]), replies=0,
                       completed=False, native_wall_s=0., reused=0,reused_edges=0,started=0,rejected_chunks=0)
            audits.append(row)
            for a, b, _, request, options in result[1]:
                if profile_all and getattr(planner,'layered_checks',None) is not None:
                    # Cost control for the earlier R5 experiment: fingerprint every
                    # scheduled block, including blocks with no possible consumer.
                    options.setdefault('audit_interval',(a,b,row['states'],request.get('sent_path_audit','SAMPLED')))
                lookup[id(request)] = row
            return result
        lookup = {}
        wrap(SinglePlanner, 'sent_check_chunks', chunks)

        def native(func, planner, request, *a, **kw):
            row = lookup.pop(id(request), None) if request.get('op')=='validate' and 'probe_path' in request else None
            if row is None:
                return func(planner, request, *a, **kw)
            with lock:
                row["started"]+=1
            t, cpu = time.monotonic(), time.thread_time()
            try:
                result = func(planner, request, *a, **kw)
                with lock:
                    row['replies'] += 1
                    row['completed'] = row['replies']==row['chunks']
                    row['native_wall_s'] += time.monotonic()-t
                    if (not result.get('native_valid') or not result.get('legacy_intersection_valid')
                            or result.get('path_failure') or result.get('failure')):
                        row['rejected_chunks']+=1
                    if result.get('_identical_audit_reused'):
                        row['reused']+=1
                        row['reused_edges']+=len(request['probe_path'])-1
                return result
            finally:
                with lock:
                    row['cpu_s'] += time.thread_time()-cpu
        wrap(SinglePlanner,'native_call',native)

        def begin(func, audit, *a, **kw):
            result=func(audit,*a,**kw)
            audit.measured_row=lookup[id(audit.chunks[0][3])]
            return result
        wrap(pipeline.SegmentAudit, '__init__', begin)

        def wait(func, audit, *a, **kw):
            t = time.monotonic()
            try:
                return func(audit,*a,**kw)
            finally:
                audit.measured_row['wait_s'] += time.monotonic()-t
        wrap(pipeline.SegmentAudit,'result',wait)
        yield


@contextmanager
def planning_process(record_keys=None):
    """The offline driver owns this planning process. Use its real nice+10 record worker.

    The R3 harness normally runs as a UI without the remote record handler.
    Keep the pool between targets, just as the planning pool is kept. Always
    wait for the historical runner's record drain before releasing the holder.
    """
    original_init,original_close=SinglePlanner.__init__,SinglePlanner.close
    holder=dict(lock=threading.Lock(),pool=None,pools_started=0)
    def init(planner,*args,**kwargs):
        original_init(planner,*args,**kwargs)
        output=Path(planner.site['record_root']).parent
        planner.in_plan_process=(output.parent.name=='main' and
                                 (record_keys is None or output.name in record_keys))
        planner.record_worker_holder=holder
    def close(planner):
        # Isolated promotion deliberately leaves the record thread with the staged
        # task. Drain that thread too, after timing, before changing observation.
        task=getattr(planner,'last_task_context',None)
        if task is not None and not task.wait_record_audits(600.):
            raise TimeoutError('RECORD_AUDIT_DRAIN')
        if planner.record_worker_holder is holder:
            planner.record_worker_holder=None
        return original_close(planner)
    try:
        with patch.object(SinglePlanner,'__init__',init),patch.object(SinglePlanner,'close',close):
            yield
    finally:
        if holder['pool'] is not None:
            holder['pool'].close()
            holder['pool'].wait_closed(60.)
