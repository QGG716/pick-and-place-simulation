"""CPU affinity of the native planning workers by role (round 3 task 4.2, 2026-12-06; scheduling only).

During planning the 10 reserved audit workers kept all 16 hardware threads of the field PC busy
(i5-12500H: logical CPUs 0-7 are the four performance cores with hyper-threading, 8-15 the eight
efficiency cores); grouped requests slowed each other (scene copy 0.018 -> ~0.07 s per item, loaded
line 0.20 -> 0.52 s). ``cpu_affinity: {mode: P_LANES_E_AUDITS, lane_cpus, audit_cpus, keep_free_cpus,
basis}`` (absent = unchanged, no affinity is set):

- the planning lane workers (pipelined_candidates' ``planning`` workers) run on ``lane_cpus``;
- the reserved audit workers and the record-only audit worker run on ``audit_cpus``;
- ``keep_free_cpus`` are given to no planning worker: the execution process's SCHED_FIFO sender
  stays unpinned (pinning it stalled it 863 ms on 2026-12-01, controlled/service.reserved_cpus) and
  finds those CPUs free of planning load.

The same assignment applies in the planning process (batch_preplan_process), which uses the same
configuration. Every request, its order and its result are unchanged; only where the worker
processes may run. The affinity of every thread of a worker is set (later threads inherit it).
"""
import os

MODE = 'P_LANES_E_AUDITS'


def _cpus(value, name):
    total = os.cpu_count() or 0
    if not isinstance(value, list) or not value or any(type(x) is not int or not 0 <= x < total for x in value) or len(set(value)) != len(value):
        raise ValueError(f'CPU_AFFINITY_{name.upper()}_INVALID: a non-empty list of distinct CPU numbers below {total}')
    return sorted(value)


def policy(config):
    """cpu_affinity (absent: None)."""
    value = (config or {}).get('cpu_affinity')
    if value is None:
        return None
    if not isinstance(value, dict) or value.get('mode') not in ('OFF', MODE) or set(value) - {'mode', 'lane_cpus', 'audit_cpus', 'keep_free_cpus', 'basis'}:
        raise ValueError('CPU_AFFINITY_INVALID: {mode: OFF|' + MODE + ', lane_cpus, audit_cpus, keep_free_cpus, basis}')
    if value['mode'] == 'OFF':
        return None
    if not str(value.get('basis', '')).strip():
        raise ValueError('CPU_AFFINITY_BASIS_REQUIRED')
    lane, audit = _cpus(value.get('lane_cpus'), 'lane_cpus'), _cpus(value.get('audit_cpus'), 'audit_cpus')
    free = _cpus(value['keep_free_cpus'], 'keep_free_cpus') if value.get('keep_free_cpus') else []
    if set(free) & (set(lane) | set(audit)):
        raise ValueError('CPU_AFFINITY_KEEP_FREE_OVERLAPS_A_ROLE')
    return dict(mode=MODE, lane_cpus=lane, audit_cpus=audit, keep_free_cpus=free, basis=value['basis'])


def pin_pid(pid, cpus):
    """Affinity of every thread of process ``pid``; returns the number of threads set."""
    applied = 0
    try:
        tids = [int(t) for t in os.listdir(f'/proc/{pid}/task')]
    except OSError:
        return 0
    for tid in tids:
        try:
            os.sched_setaffinity(tid, cpus); applied += 1
        except OSError:
            pass
    return applied


def _pid(client):
    process = getattr(client, 'process', None)
    return getattr(process, 'pid', None)


def assign(setting, planning=(), auditing=()):
    """Pin the planning (lane) and auditing workers; a record of what was set."""
    if setting is None:
        return None
    rows = []
    for role, workers, cpus in (('lane', planning, setting['lane_cpus']), ('audit', auditing, setting['audit_cpus'])):
        for client in workers:
            pid = _pid(client)
            if pid is None:
                continue
            rows.append(dict(role=role, pid=pid, cpus=cpus, threads=pin_pid(pid, cpus)))
    return dict(mode=setting['mode'], keep_free_cpus=setting['keep_free_cpus'], workers=rows)
