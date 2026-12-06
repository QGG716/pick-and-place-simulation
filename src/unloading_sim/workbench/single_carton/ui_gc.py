"""Garbage collection in the UI process around a running cycle (round 3 task 3.2, 2026-12-06).

Field job eb2f57f6 (2026-12-05 17:24): the UI-process cycle check did not run for 0.39 s while
the arm moved; full collections of the batch-head planning objects in that process were
measured at 0.10-0.12 s each (tools/check_plan_process.py run5). ``ui_gc: {mode, basis}``
(absent = unchanged, no callback, no collection added):

- RECORD: every collection of this process is recorded (``gc.callbacks``): generation,
  duration, collected, thread, cycle state; the continuous job writes them into its record
  once per round (kind ``ui_gc``).
- COLLECT_FREEZE_BEFORE_CYCLE: RECORD, and before each cycle starts (``TaskManager.execute``,
  the arm at rest at PLAN_READY, before the final checks) one ``gc.collect()`` and then
  ``gc.freeze()``: everything alive then (planner, scene, plan) is moved out of the collected
  generations, so a collection during the motion only scans objects made after the start.
  ``gc.unfreeze()`` at the end of each continuous job (the next cycle start collects them).

Scheduling of the interpreter's own memory management only: no check, threshold, plan or
decision depends on it.
"""
import gc
import os
import threading
import time
from collections import deque

MODES = ('RECORD', 'COLLECT_FREEZE_BEFORE_CYCLE')


def policy(config):
    """ui_gc (absent: None)."""
    value = (config or {}).get('ui_gc')
    if value is None:
        return None
    if not isinstance(value, dict) or set(value) - {'mode', 'basis'} or value.get('mode') not in MODES:
        raise ValueError('UI_GC_INVALID: {mode: ' + '|'.join(MODES) + ', basis}')
    if not str(value.get('basis', '')).strip():
        raise ValueError('UI_GC_BASIS_REQUIRED')
    return dict(value)


def rss_bytes():
    try:
        with open('/proc/self/statm') as f:
            return int(f.read().split()[1]) * os.sysconf('SC_PAGE_SIZE')
    except Exception:
        return None


class GcRecorder:
    """Records this process's collections (bounded); collect_freeze before a cycle."""

    def __init__(self, setting, state=lambda: None, limit=20000):
        self.setting = setting; self.state = state
        self.log = deque(maxlen=limit); self.lock = threading.Lock(); self._start = {}
        self.dropped = 0
        gc.callbacks.append(self._callback)

    def _callback(self, phase, info):
        key = threading.get_ident()
        if phase == 'start':
            self._start[key] = (time.perf_counter(), time.monotonic())
            return
        started = self._start.pop(key, None)
        if started is None:
            return
        try:
            state = self.state()
        except Exception:
            state = None
        with self.lock:
            if len(self.log) == self.log.maxlen:
                self.dropped += 1
            self.log.append(dict(monotonic_s=started[1], generation=info.get('generation'),
                                 duration_s=time.perf_counter() - started[0], collected=info.get('collected'),
                                 uncollectable=info.get('uncollectable'), thread=threading.current_thread().name, cycle_state=state))

    def drain(self):
        with self.lock:
            out = list(self.log); self.log.clear(); dropped, self.dropped = self.dropped, 0
        return out, dropped

    def collect_freeze(self):
        """Before a cycle (arm at rest): one full collection of the unfrozen objects, then freeze."""
        if self.setting['mode'] != 'COLLECT_FREEZE_BEFORE_CYCLE':
            return None
        started = time.perf_counter(); collected = gc.collect(); collect_s = time.perf_counter() - started
        started = time.perf_counter(); gc.freeze(); freeze_s = time.perf_counter() - started
        return dict(mode=self.setting['mode'], collected=collected, collect_s=collect_s, freeze_s=freeze_s,
                    frozen_objects=gc.get_freeze_count(), rss_bytes=rss_bytes())

    def job_end(self):
        if self.setting['mode'] != 'COLLECT_FREEZE_BEFORE_CYCLE':
            return None
        frozen = gc.get_freeze_count(); gc.unfreeze()
        return dict(unfrozen_objects=frozen, rss_bytes=rss_bytes())

    def close(self):
        try:
            gc.callbacks.remove(self._callback)
        except ValueError:
            pass
