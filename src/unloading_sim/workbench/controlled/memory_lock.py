"""Memory lock of the execution process (memory_guard.lock_execution_memory, user decision 2026-12-09).

Field 2026-12-09 14:24: a 5 ms send call took 2.83 ms while the PC was out of memory (page cache ~20 MB,
OOM 4 s later): the pages the sender needs (interpreter, SDK library, trajectory) can be reclaimed and read
back on the timed path. Here the execution process keeps its pages in RAM:

- mlockall(MCL_CURRENT | MCL_FUTURE | MCL_ONFAULT): every page present now or touched later stays locked
  (ON_FAULT: reserved but untouched memory, e.g. malloc arenas, is not populated);
- every readable file mapping (interpreter, libraries incl. the vendor SDK, mapped files) is locked whole,
  so code that runs only on rare paths (stop) is resident too; mappings added later (the SDK at connect)
  are locked at the next submit.

Within the user's RLIMIT_MEMLOCK (no system change). The kernel counts whole locked mappings against that
limit (VmLck; ~1.4 GB right after the imports on the field PC, mostly reserved and never touched, while
~0.17 GB is resident). A new mapping beyond the limit would fail to allocate, so every submit also requires
MIN_HEADROOM_KB of the limit left. The result is recorded in the controller capabilities; a requested lock
that was not obtained, or too little headroom, refuses the submit (no motion).
"""
import ctypes
import os
import resource

MCL_CURRENT, MCL_FUTURE, MCL_ONFAULT = 1, 2, 4
MAX_FILE_MAPPING_BYTES = 256 * 1024 ** 2
MIN_HEADROOM_KB = 512 * 1024          # implementer's value pending user review


def _libc():
    libc = ctypes.CDLL(None, use_errno=True)
    libc.mlock.argtypes = (ctypes.c_void_p, ctypes.c_size_t)
    libc.mlockall.argtypes = (ctypes.c_int,)
    return libc


def _status(key):
    try:
        with open('/proc/self/status') as f:
            for line in f:
                if line.startswith(key + ':'):
                    return int(line.split()[1])
    except (OSError, ValueError):
        pass
    return None


def file_mappings(maps='/proc/self/maps'):
    """(start, end, path) of the readable file mappings of this process."""
    out = []
    with open(maps) as f:
        for line in f:
            parts = line.split(maxsplit=5)
            if len(parts) < 6:
                continue
            path = parts[5].strip()
            if not path.startswith('/') or path.startswith('/dev/') or path.endswith('(deleted)') or parts[1][0] != 'r':
                continue
            start, end = (int(x, 16) for x in parts[0].split('-'))
            out.append((start, end, path))
    return out


class ExecutionMemoryLock:
    def __init__(self, setting):
        self.setting = dict(setting); self.locked = set(); self.libc = None
        self.result = dict(requested=self.setting.get('mode'), obtained=False)

    def lock(self):
        """mlockall plus the file mappings; returns the record (also kept in ``result``)."""
        try:
            self.libc = _libc()
            if self.libc.mlockall(MCL_CURRENT | MCL_FUTURE | MCL_ONFAULT) != 0:
                err = ctypes.get_errno()
                self.result.update(obtained=False, error=f'mlockall: {os.strerror(err)} (errno {err})')
                return self.result
        except (OSError, AttributeError) as e:
            self.result.update(obtained=False, error=f'{type(e).__name__}: {e}')
            return self.result
        self.result.update(obtained=True, flags='MCL_CURRENT|MCL_FUTURE|MCL_ONFAULT', error=None)
        self.refresh()
        return self.result

    def refresh(self):
        """Lock the file mappings not locked yet (new libraries since the last call)."""
        if not self.result.get('obtained') or self.libc is None:
            return self.result
        added = failed = 0; added_bytes = 0; errors = []
        for start, end, path in file_mappings():
            key = (start, end, path)
            if key in self.locked:
                continue
            size = end - start
            if size > MAX_FILE_MAPPING_BYTES:
                self.locked.add(key); continue
            if self.libc.mlock(ctypes.c_void_p(start), ctypes.c_size_t(size)) == 0:
                added += 1; added_bytes += size
            else:
                failed += 1
                if len(errors) < 5:
                    errors.append(f'{path}: {os.strerror(ctypes.get_errno())}')
            self.locked.add(key)
        soft = resource.getrlimit(resource.RLIMIT_MEMLOCK)[0]
        limit_kb = None if soft == resource.RLIM_INFINITY else soft // 1024
        locked_kb = _status('VmLck')
        self.result.update(file_mappings_locked=self.result.get('file_mappings_locked', 0) + added,
                           file_bytes_locked=self.result.get('file_bytes_locked', 0) + added_bytes,
                           file_mapping_failures=self.result.get('file_mapping_failures', 0) + failed,
                           vm_lck_kb=locked_kb, vm_rss_kb=_status('VmRSS'), memlock_limit_kb=limit_kb,
                           headroom_kb=None if limit_kb is None or locked_kb is None else limit_kb - locked_kb,
                           min_headroom_kb=MIN_HEADROOM_KB)
        if errors:
            self.result['file_mapping_errors'] = errors
        return self.result

    def require(self):
        """Raise (no motion) when the lock was requested and is not held, or its headroom is too small."""
        if not self.result.get('obtained'):
            raise RuntimeError('EXECUTION_MEMORY_LOCK_NOT_OBTAINED: 执行进程内存锁定失败（'
                               + str(self.result.get('error')) + '）；未发送运动')
        headroom = self.result.get('headroom_kb')
        if headroom is not None and headroom < MIN_HEADROOM_KB:
            raise RuntimeError(f'EXECUTION_MEMORY_LOCK_HEADROOM_LOW: 锁定内存余量 {headroom // 1024} MiB < '
                               f'{MIN_HEADROOM_KB // 1024} MiB（上限 {self.result.get("memlock_limit_kb", 0) // 1024} MiB）；未发送运动')
