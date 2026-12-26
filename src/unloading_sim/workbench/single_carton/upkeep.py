"""Upkeep of the resident planning processes, kept out of the planning itself.

``resident_upkeep: {mode: OUTSIDE_PLANNING, basis}`` (absent = unchanged). Replaying a whole job in the field's order
(13 workers kept, 11 cartons) showed three pieces of work that a single-carton replay never meets, all of them inside
the planning time:

- Python's full garbage collections, 0.1-0.3 s each over the long-lived scene and layout objects. While a plan is made
  automatic collection is suspended; the planning process collects once after its reply, the UI process where it always
  did (``ui_gc``, before each cycle). Objects without reference cycles are freed at once as before.
- The record-only audits of the carton before, in the interpreter that plans the next one. They wait between their
  requests while that process plans. Same audits, same records, later; they were never a decision.
- The layout of a new lift height, loaded and hashed by the planning process inside its first plan. It is loaded when
  the observation of that height is taken; the plan compares it with the scene and stats every file as before.
"""
from contextlib import contextmanager
import gc
import threading

MODE = 'OUTSIDE_PLANNING'
# A record-only audit never waits longer than this for a plan (a preplan ends after 20 s).
YIELD_LIMIT_S = 60.
# A long search (a view where everything fails) gets its automatic collection back after this time: memory stays bounded.
SUSPEND_LIMIT_S = 30.


def policy(config):
    value = (config or {}).get('resident_upkeep')
    if value is None:
        return None
    if (not isinstance(value, dict) or set(value) - {'mode', 'basis'} or value.get('mode') not in ('OFF', MODE)
            or not str(value.get('basis', '')).strip()):
        raise ValueError(f'RESIDENT_UPKEEP_INVALID: {{mode: OFF|{MODE}, basis}}')
    return None if value['mode'] == 'OFF' else dict(value)


_lock = threading.Lock()
_paused = dict(count=0, was_enabled=False, timer=None)


def _limit(timer):
    """SUSPEND_LIMIT_S is over: collection back on while the block goes on."""
    with _lock:
        if _paused['timer'] is timer and _paused['was_enabled']:
            gc.enable()


@contextmanager
def collection_suspended(config):
    """No automatic garbage collection in this process inside the block (nested and concurrent blocks counted)."""
    if policy(config) is None:
        yield
        return
    with _lock:
        if _paused['count'] == 0:
            _paused['was_enabled'] = gc.isenabled(); gc.disable()
            timer = threading.Timer(SUSPEND_LIMIT_S, lambda: _limit(timer)); timer.daemon = True
            _paused['timer'] = timer; timer.start()
        _paused['count'] += 1
    try:
        yield
    finally:
        with _lock:
            _paused['count'] -= 1
            if _paused['count'] == 0:
                _paused['timer'].cancel(); _paused['timer'] = None
                if _paused['was_enabled']:
                    gc.enable()


class PlanningGate:
    """Record-only work of a process waits in ``wait`` while the process plans."""

    def __init__(self):
        self._idle = threading.Condition(); self._plans = 0

    @contextmanager
    def planning(self):
        with self._idle:
            self._plans += 1
        try:
            yield
        finally:
            with self._idle:
                self._plans -= 1; self._idle.notify_all()

    def wait(self, timeout=YIELD_LIMIT_S):
        with self._idle:
            return self._idle.wait_for(lambda: self._plans == 0, timeout)
