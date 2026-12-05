"""Multi-target planning (task 2026-12-03 step 5c, user decision 2026-12-05 "这两条都做").

``multi_target_planning={mode: SPECULATIVE_NEXT_TARGETS, k, workers_per_target, basis}``
(absent = off, the target loop is unchanged).

The first target of the order is searched exactly as before, on the task's own
resident pool and nothing else touches that pool, so whenever it is accepted
the plan is the serial plan. While it is searched, the next ``k - 1`` targets of
the same tier are searched speculatively, each in its own copy of the planner
on its own resident pool (``workers_per_target`` processes, reset before every
target like every task start, AGENTS 11-16 3c). A speculative result is used
only when every earlier target of the order failed, and then in order: the
accepted target is still the first one of the order whose plan and audits all
pass. Results of later targets are discarded and recorded.

What can differ from the serial loop when the first target fails: a target
searched speculatively ran on a freshly reset pool of a different size, while
the serial loop would have searched it on the task pool after the earlier
targets' requests. Every decision that does not draw on a worker's random state
(IK, Pilz, the screening order, every audit) is the same; an OMPL search draws on
it, so a target whose search issued an OMPL request may get a different (still
fully audited) path. The evidence records, per target, whether OMPL was
requested. Thresholds, checks and the acceptance rule are unchanged.
PYTHON planning flow with resident workers only.
"""
from __future__ import annotations

import copy
import threading
import time
import types
from pathlib import Path

MODE = 'SPECULATIVE_NEXT_TARGETS'
EVIDENCE = 'multi-target-planning.json'


def policy(site):
    value = (site or {}).get('multi_target_planning')
    if value is None or (isinstance(value, dict) and value.get('mode') == 'OFF'):
        return None
    if not isinstance(value, dict) or value.get('mode') != MODE or set(value) - {'mode', 'k', 'workers_per_target', 'basis'}:
        raise ValueError('MULTI_TARGET_PLANNING_INVALID: mode OFF|' + MODE + ', k, workers_per_target, basis')
    k = value.get('k', 3); workers = value.get('workers_per_target', 4)
    if type(k) is not int or not 2 <= k <= 4:
        raise ValueError('MULTI_TARGET_PLANNING_K_INVALID: 2-4')
    if type(workers) is not int or not 2 <= workers <= 13:
        raise ValueError('MULTI_TARGET_PLANNING_WORKERS_INVALID: 2-13 processes per speculative target')
    if not str(value.get('basis', '')).strip():
        raise ValueError('MULTI_TARGET_PLANNING_BASIS_REQUIRED')
    return dict(mode=MODE, k=k, workers_per_target=workers, basis=str(value['basis']))


def validate(site):
    """Configuration errors (list of str) of multi_target_planning."""
    try:
        setting = policy(site)
    except ValueError as e:
        return [str(e)]
    if setting is None:
        return []
    errors = []
    if site.get('planning_module') == 'NATIVE':
        errors.append('multi_target_planning 仅 PYTHON 规划流程支持')
    if not site.get('resident_workers'):
        errors.append('multi_target_planning 需要 resident_workers（投机目标用各自的常驻进程池）')
    return errors


def sub_site(site, workers):
    """The speculative copy's site: only the worker allocation of its smaller pool differs."""
    out = dict(site, native_check_workers=workers - 1)
    if site.get('pipelined_audits') and site.get('pipelined_audit_mode', 'RESERVED_WORKERS') == 'RESERVED_WORKERS':
        out['pipelined_audit_workers'] = max(1, workers - 3) if workers >= 4 else None
        if out['pipelined_audit_workers'] is None:
            out['pipelined_audits'] = False; out.pop('pipelined_audit_workers')
    return out


class Holder:
    """Speculative pools of one planner (shared by its task copies); one task uses them at a time."""

    def __init__(self):
        self.lock = threading.Lock(); self.pools = []; self.busy = threading.Lock()

    def pools_for(self, planner, setting):
        from .resident import WorkerPool
        from .planner import ROOT
        with self.lock:
            need = setting['k'] - 1
            if self.pools and (len(self.pools) != need or self.pools[0].count != setting['workers_per_target'] - 1):
                for pool in self.pools:
                    pool.close()
                self.pools = []
            if not self.pools:
                logs = Path(planner.site['record_root']) / 'native-workers'; logs.mkdir(parents=True, exist_ok=True)
                command = lambda name: ['env', 'ROS_LOG_DIR=' + str(logs), str(ROOT / 'ros2/m710_moveit_backend/worker.sh')]
                planner.build()
                for _ in range(need):
                    pool = WorkerPool(command, planner.init, setting['workers_per_target'] - 1, logs, binary=planner.binary_transport())
                    pool.start(); self.pools.append(pool)
            return list(self.pools)

    def close(self):
        with self.lock:
            pools, self.pools = self.pools, []
        for pool in pools:
            pool.close()


def prewarm(planner, timeout=240.):
    """Start (and wait for) the speculative pools when the switch is on; None when off."""
    setting = policy(getattr(planner, 'site', None))
    if setting is None:
        return None
    pools = holder(planner).pools_for(planner, setting)
    for pool in pools:
        pool.wait_ready(timeout)
    return len(pools)


def holder(planner):
    h = getattr(planner, 'multi_target_holder', None)
    if h is None:
        h = planner.multi_target_holder = Holder()
    return h


def speculative_copy(planner, pool, setting):
    """A copy of the task planner bound to ``pool``: own clients, scene handles, counters and
    locks; shared read-only model, evidence writer and job cache (as the task's own lanes)."""
    sub = copy.copy(planner)
    sub.site = sub_site(planner.site, setting['workers_per_target'])
    for key in ('ipc_executors', 'search_counts', 'scene_handles', 'fallback_not_started'):
        setattr(sub, key, {})
    sub.abandoned = set(); sub.search_thread = None; sub.cleanup_threads = []; sub.cleanup_errors = []
    sub.pool_lock = threading.Lock(); sub.scene_lock = threading.Lock(); sub.pool_closed = False
    sub.files = dict(planner.files); sub.hash_cache = dict(planner.hash_cache)
    for key, value in planner.__dict__.items():
        if isinstance(value, types.MethodType) and value.__self__ is planner:
            setattr(sub, key, types.MethodType(value.__func__, sub))
    if planner.fast_record is not None:
        sub.fast_record = dict(planner.fast_record, targets=[])
    wait = 240. if planner.deadline is None else max(0., planner.deadline - time.monotonic())
    ready = pool.wait_ready(wait)
    sub.task_start = pool.begin_task(deadline=planner.deadline, cancelled=getattr(planner, 'task_cancelled', lambda: False))
    sub.client = pool.main; sub.pool = pool.checkers(); sub.pool_threads = []; sub.pool_status = pool.snapshot()
    sub.require_mechanism_capabilities(ready)
    return sub


# State a search leaves on the planner that the rest of the plan reads (serial: the accepted target's).
CARRIED = ('q_release', 'release_evidence', 'release_for', 'wrist_reference', '_last_blend')


def count_ompl(sub, entry):
    """Count the OMPL requests ``sub`` dispatches (evidence: where a speculative result may differ)."""
    call = sub.native_call
    entry['ompl_requests'] = 0

    def counted(request, *args, **kwargs):
        if isinstance(request, dict) and request.get('pipeline_id') == 'ompl':
            entry['ompl_requests'] += 1
        return call(request, *args, **kwargs)
    sub.native_call = counted


def iterate(planner, tiers, search_one, retarget, setting, folder, progress, cancelled, failures):
    """Yield (tier, box, found, world) in the order of ``tiers``, like the serial loop.

    ``search_one(owner, tier, box, folder, progress, cancelled, failures)`` runs the serial
    per-target body on ``owner`` and returns (found, world); ``retarget(box)`` is the task's own
    target_world call (its scene state as the serial loop leaves it)."""
    h = holder(planner)
    record = dict(policy=setting, targets=[], scope='SPECULATIVE_RESULTS_USED_ONLY_IN_ORDER_AFTER_EVERY_EARLIER_TARGET_FAILED')
    if not h.busy.acquire(blocking=False):
        record['speculation'] = 'NOT_STARTED_POOLS_BUSY_WITH_AN_EARLIER_TASK'
        pools = []
    else:
        try:
            pools = h.pools_for(planner, setting)
            record['speculation'] = 'STARTED'
        except Exception as error:
            h.busy.release(); pools = []
            record['speculation'] = 'NOT_STARTED:' + str(error)[:300]
    free = list(pools); stop = threading.Event(); spec = {}; lock = threading.Lock()

    def start(index):
        tier, box = tiers[index]; pool = free.pop(0)
        entry = dict(index=index, tier=tier, target=box['id'], pool=pools.index(pool), started_s=time.monotonic(),
                     done=threading.Event(), failures=[])
        sub_folder = folder / ('parallel-target-' + str(box['id'])); sub_folder.mkdir(exist_ok=True)
        entry['folder'] = sub_folder

        def run():
            try:
                sub = speculative_copy(planner, pool, setting)
                count_ompl(sub, entry)
                entry['sub'] = sub; entry['worker_reset'] = sub.task_start
                entry['found'], entry['world'] = search_one(sub, tier, box, sub_folder, lambda _: None,
                                                            lambda: stop.is_set() or cancelled(), entry['failures'])
            except BaseException as error:
                entry['error'] = error
            finally:
                entry['finished_s'] = time.monotonic()
                try:
                    pool.end_task()
                finally:
                    with lock:
                        free.append(pool)
                    entry['done'].set()
        entry['thread'] = threading.Thread(target=run, daemon=True, name='multi-target-' + str(box['id'])[:8])
        spec[index] = entry; entry['thread'].start()

    def row(entry, used):
        out = {k: entry.get(k) for k in ('index', 'tier', 'target', 'pool', 'started_s', 'finished_s')}
        out['worker_reset'] = entry.get('worker_reset')
        out.update(used=used, folder=entry['folder'].name, result=('ERROR:' + type(entry['error']).__name__ + ':' + str(entry['error'])[:300])
                   if 'error' in entry else ('PLAN_FOUND' if entry.get('found') is not None else 'NO_PLAN' if entry['done'].is_set() else 'CANCELLED'),
                   ompl_requests=entry.get('ompl_requests'))
        return out

    try:
        for j, (tier, box) in enumerate(tiers):
            with lock:
                for index in range(j + 1, min(len(tiers), j + setting['k'])):
                    if index not in spec and free and tiers[index][0] == tier and not cancelled():
                        start(index)
            entry = spec.get(j)
            if entry is None:
                found, world = search_one(planner, tier, box, folder, progress, cancelled, failures)
                record['targets'].append(dict(index=j, tier=tier, target=box['id'], used=True, searched_on='TASK_POOL',
                                              result='PLAN_FOUND' if found is not None else 'NO_PLAN'))
            else:
                progress(f'采用并行预先规划的目标 {box["id"]}（前面的目标均无完整计划）')
                while not entry['done'].wait(.01):
                    if cancelled():
                        raise ValueError('CANCELLED')
                if 'error' in entry:
                    raise entry['error']
                sub = entry['sub']
                failures.extend(entry['failures'])
                if box['id'] in sub.search_counts:
                    planner.search_counts[box['id']] = sub.search_counts[box['id']]
                planner.fallback_not_started.update(sub.fallback_not_started)
                if planner.fast_record is not None and sub.fast_record is not None:
                    planner.fast_record['targets'].extend(sub.fast_record['targets'])
                planner.fast_tier = tier == 'FAST'
                found = entry['found']
                if found is not None:
                    # What the serial search would leave on the planner: an attribute the
                    # speculative search never set keeps the task planner's own value.
                    for key in CARRIED:
                        if hasattr(sub, key):
                            setattr(planner, key, getattr(sub, key))
                    # The task's own scene state as the serial loop leaves it (same target world).
                    world = retarget(box)
                else:
                    world = entry['world']
                planner.job_cache_check()
                record['targets'].append(dict(row(entry, True), searched_on='SPECULATIVE_POOL'))
            yield tier, box, found, world
    finally:
        stop.set()
        for index, entry in sorted(spec.items()):
            if not any(t.get('index') == index and t.get('used') for t in record['targets']):
                record['targets'].append(dict(row(entry, False), discarded='AN_EARLIER_TARGET_WAS_ACCEPTED_OR_THE_TASK_ENDED'))
        planner.multi_target_record = record
        try:
            planner.write_evidence(folder / EVIDENCE, record, EVIDENCE, ensure_ascii=False)
        except Exception as error:
            # Round 2 (task 2026-12-05 section 2.9): a failed evidence write is itself recorded, in the
            # same file written directly (and in the plan's multi_target_planning record), never dropped.
            record['evidence_write_error'] = f'{type(error).__name__}: {error}'[:500]
            try:
                from .. import timing
                timing.write_json(folder / EVIDENCE, record, EVIDENCE, ensure_ascii=False)
                record['evidence_written'] = 'DIRECT_AFTER_WRITER_FAILURE'
            except Exception as again:
                record['evidence_written'] = 'FAILED:' + f'{type(again).__name__}: {again}'[:300]
        threads = [e['thread'] for e in spec.values()]

        def release():
            for t in threads:
                t.join()
            if pools:
                h.busy.release()
        threading.Thread(target=release, daemon=True, name='multi-target-release').start()
