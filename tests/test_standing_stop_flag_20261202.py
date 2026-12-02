"""Task P2-8 (2026-12-02): in CONTINUOUS_STANDING a new observation clears the
operator stop flag, as in the button mode. Stand-ins only."""
import threading
from types import SimpleNamespace

import pytest

from unloading_sim.workbench.single_carton.runtime import TaskManager


def manager(active=False):
    m = TaskManager.__new__(TaskManager)
    m.config = dict(observation_mode='CONTINUOUS_STANDING', standing_observation=dict(refresh_s=30, basis='test'))
    m.stop_event = threading.Event(); m.lock = threading.Lock(); m.busy = active
    m.cycle = SimpleNamespace(state='CANCELLED', active=False)
    m.vacuum = SimpleNamespace(holding=False)
    requests = []
    m.standing_observer = SimpleNamespace(request_refresh=lambda: requests.append(1))
    m.standing = m.observation = None; m.boxes = []; m.scene = None; m.phase = 'IDLE'; m.reason = ''
    return m, requests


def test_observe_after_a_stop_clears_the_stop_flag():
    m, requests = manager()
    m.stop_event.set()                                   # the operator pressed stop earlier
    assert m.observe()['state'] == 'STANDING_REFRESH_REQUESTED' and requests == [1]
    assert not m.stop_event.is_set()                     # planning is no longer cancelled at once


def test_job_refresh_also_clears_it():
    m, requests = manager()
    m.stop_event.set()
    m.request_standing_refresh()
    assert not m.stop_event.is_set()


def test_refused_refresh_keeps_the_flag():
    m, requests = manager(active=True)
    m.stop_event.set()
    with pytest.raises(ValueError, match='TASK_ACTIVE_OR_HELD_LOAD'):
        m.observe()
    assert m.stop_event.is_set() and requests == []
