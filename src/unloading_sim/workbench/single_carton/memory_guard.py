"""memory_guard (user decision 2026-12-09 "内存耗尽导致停机这一点，要从软件上加防护"; absent = unchanged).

Field 2026-12-09 14:24 (task b767173e, tree 20261208-bf91403): one 5 ms send call took 2.83 ms > 2 ms
(SDK_SEND_OVERRUN) while the field PC ran out of memory (global OOM 4 s later, 32 GB full, swap 14/16 GB,
page cache ~20 MB); the batch preplan had started with the approach. Feedback and pressure stayed on time.
No monitor threshold changes; this keeps the machine out of that state and the sender out of its reach:

- lock_execution_memory: the execution process locks its memory (controlled/memory_lock.py) and refuses a
  submit when the lock was not obtained (fails closed);
- start_min_available_gib: a cycle does not start (TaskManager.execute) while MemAvailable is below it;
- preplan_min_available_gib: a running batch preplan is cancelled while MemAvailable is below it (the
  batch then ends NEXT_NOT_PLANNED and the next carton is planned at the next observation, arm at rest);
- planning_oom_score_adj: the planning process and every native planning worker get this oom_score_adj
  before a cycle starts, so a global OOM kills planning first, never the UI or the execution process.

Thresholds and the adj are the implementer's values pending user review. Only /proc is read; nothing
here commands the robot, a valve or the system configuration.
"""
import os
import threading
import time

MODES = ('ENABLED', 'DISABLED')
KEYS = {'mode', 'basis', 'lock_execution_memory', 'start_min_available_gib', 'preplan_min_available_gib',
        'planning_oom_score_adj'}
WORKER_COMM = 'm710_moveit_wor'          # /proc/<pid>/comm of m710_moveit_worker (15 characters)
PREPLAN_CHECK_INTERVAL_S = .2
GIB = 1024. ** 3


class MemoryAvailableLow(ValueError):
    """The start gate refused a cycle: nothing was started and the plan is left valid."""


def policy(config):
    """The enabled setting, or None (absent or DISABLED)."""
    value = (config or {}).get('memory_guard')
    if not isinstance(value, dict) or value.get('mode') != 'ENABLED':
        return None
    return dict(value)


def issues(value):
    if value is None:
        return []
    if not isinstance(value, dict) or value.get('mode') not in MODES or set(value) - KEYS:
        return ['memory_guard：mode 为 ENABLED 或 DISABLED，只允许 ' + '/'.join(sorted(KEYS))]
    if value['mode'] == 'DISABLED':
        return []
    errors = []
    if not str(value.get('basis', '')).strip():
        errors.append('memory_guard：需要非空 basis')
    if type(value.get('lock_execution_memory')) is not bool:
        errors.append('memory_guard.lock_execution_memory：true 或 false')
    start, low = value.get('start_min_available_gib'), value.get('preplan_min_available_gib')
    for key, v in (('start_min_available_gib', start), ('preplan_min_available_gib', low)):
        if v is not None and (type(v) not in (int, float) or not 0 < v <= 64):
            errors.append(f'memory_guard.{key}：0 < GiB <= 64（不写 = 不检查）')
    if type(start) in (int, float) and type(low) in (int, float) and low > start:
        errors.append('memory_guard：preplan_min_available_gib 不能大于 start_min_available_gib')
    adj = value.get('planning_oom_score_adj')
    if adj is not None and (type(adj) is not int or not 1 <= adj <= 1000):
        errors.append('memory_guard.planning_oom_score_adj：1..1000 的整数（只能调高，不写 = 不改）')
    return errors


def read_snapshot(meminfo='/proc/meminfo', pressure='/proc/pressure/memory'):
    """MemAvailable / total / swap in GiB, and the memory pressure (PSI) averages when the kernel has them."""
    values = {}
    with open(meminfo) as f:
        for line in f:
            name, _, rest = line.partition(':')
            if name in ('MemTotal', 'MemAvailable', 'SwapTotal', 'SwapFree'):
                values[name] = int(rest.split()[0]) * 1024.
    out = dict(available_gib=values['MemAvailable'] / GIB, total_gib=values['MemTotal'] / GIB,
               swap_used_gib=(values.get('SwapTotal', 0.) - values.get('SwapFree', 0.)) / GIB)
    try:
        with open(pressure) as f:
            for line in f:
                kind, *fields = line.split()
                avg = dict(x.split('=') for x in fields)
                out[f'psi_{kind}_avg10'] = float(avg['avg10'])
    except (OSError, ValueError, KeyError):
        out['psi'] = 'UNAVAILABLE'
    return out


class PreplanWatch:
    """The ``cancelled`` add-on of one preplan: True once MemAvailable fell below the limit."""
    def __init__(self, guard):
        self.guard = guard; self.tripped = None; self.checked = -1e9
    def __call__(self):
        if self.tripped is not None:
            return True
        now = self.guard.clock()
        if now - self.checked < PREPLAN_CHECK_INTERVAL_S:
            return False
        self.checked = now
        try:
            s = self.guard.read()
        except (OSError, KeyError, ValueError):
            return False
        if s['available_gib'] < self.guard.setting['preplan_min_available_gib']:
            self.tripped = s
            return True
        return False


class Guard:
    def __init__(self, setting, read=read_snapshot, clock=time.monotonic, proc='/proc'):
        self.setting, self.read, self.clock, self.proc = setting, read, clock, proc
        self.lock = threading.Lock()

    # -- start gate -------------------------------------------------------------------------
    def start_check(self):
        """(ok, evidence) for starting a cycle now."""
        limit = self.setting.get('start_min_available_gib')
        try:
            s = self.read()
        except (OSError, KeyError, ValueError) as e:
            return limit is None, dict(error=f'{type(e).__name__}: {e}', rule='MEMINFO_UNREADABLE_FAILS_CLOSED')
        ok = limit is None or s['available_gib'] >= limit
        return ok, dict(s, start_min_available_gib=limit, result='PASS' if ok else 'MEMORY_AVAILABLE_LOW')

    # -- preplan yield ----------------------------------------------------------------------
    def preplan_watch(self):
        return None if self.setting.get('preplan_min_available_gib') is None else PreplanWatch(self)

    # -- OOM order ----------------------------------------------------------------------------
    def planning_oom_order(self, plan_process_pid=None, root_pid=None):
        """Raise oom_score_adj of the planning process and of every native planning worker below
        ``root_pid`` (default: this process). Never lowers a value; failures are recorded."""
        adj = self.setting.get('planning_oom_score_adj')
        if adj is None:
            return None
        root = os.getpid() if root_pid is None else root_pid
        parents, comm = {}, {}
        for name in os.listdir(self.proc):
            if not name.isdigit():
                continue
            try:
                with open(f'{self.proc}/{name}/stat') as f:
                    stat = f.read()
                comm[int(name)] = stat[stat.index('(') + 1:stat.rindex(')')]
                parents[int(name)] = int(stat[stat.rindex(')') + 2:].split()[1])
            except (OSError, ValueError, IndexError):
                continue
        def below(pid):
            seen = set()
            while pid in parents and pid not in seen:
                seen.add(pid); pid = parents[pid]
                if pid == root:
                    return True
            return False
        targets = [p for p in comm if p != root and below(p) and (comm[p] == WORKER_COMM or p == plan_process_pid)]
        done, failed = [], []
        for pid in sorted(targets):
            path = f'{self.proc}/{pid}/oom_score_adj'
            try:
                with open(path) as f:
                    now = int(f.read().strip() or 0)
                if now < adj:
                    with open(path, 'w') as f:
                        f.write(str(adj))
                done.append(pid)
            except (OSError, ValueError) as e:
                failed.append(dict(pid=pid, error=f'{type(e).__name__}: {e}'))
        return dict(oom_score_adj=adj, processes=len(done), failed=failed)
