"""User report 2026-12-01 "软件无法关闭…真空板连接不上": the USB serial link dropped
right after a release write while a vacuum claim was held. Reconnecting must be
possible (no valve write), then the operator's release click works. Fake port only."""
import time
from types import SimpleNamespace

import pytest

from test_vacuum_reset_and_camera_correction_20261130 import stopped_task, close
from unloading_sim.workbench.single_carton.vacuum import valve_frame
from unloading_sim.workbench.single_carton.live import SingleBackend as LiveBackend


def drop_link(owner, port):
    original = port.read
    port.read = lambda n: (_ for _ in ()).throw(OSError('device reports readiness to read but returned no data'))
    deadline = time.monotonic() + 2
    while owner.connected and time.monotonic() < deadline:
        time.sleep(.01)
    port.read = original
    assert not owner.connected


def test_relink_keeps_claim_writes_nothing_then_reset_releases():
    m, owner, port, board, events = stopped_task()
    recorded = []
    owner.record = lambda **e: recorded.append(e)
    try:
        drop_link(owner, port)
        writes = len(port.writes)
        owner.connect('/fake')                                   # was VACUUM_TASK_OWNS_CONNECTION
        assert owner.connected and owner.holding and owner.task_id == 'task-1' and owner.inhibited
        assert len(port.writes) == writes                         # reconnecting wrote no valve
        assert recorded[-1]['kind'] == 'vacuum_reconnected_while_claimed'
        time.sleep(.1)
        result = m.vacuum_reset()
        assert result['outcome'] == 'RELEASE_CONFIRMED' and not owner.holding
        assert port.writes[-1] == valve_frame(0x13)
    finally:
        close(owner, board)


def test_backend_allows_only_relinking_a_lost_vacuum_while_held():
    backend = LiveBackend.__new__(LiveBackend)
    calls = []
    backend.states, backend.device_errors, backend.endpoints = {}, {}, {}
    vacuum = SimpleNamespace(holding=True, connected=False)
    backend.manager = SimpleNamespace(active=False, vacuum=vacuum, cycle=SimpleNamespace(state='FAILED'))
    import unloading_sim.workbench.single_carton.live as live
    base = live.SingleBackend.__mro__[1]
    original = base.command
    base.command = lambda self, *a: calls.append(a)
    try:
        backend.command('vacuum', 'connect', '/dev/ttyUSB0')
        assert calls == [('vacuum', 'connect', '/dev/ttyUSB0')]
        for args in (('robot', 'connect', 'h', 1), ('camera', 'connect', ''), ('vacuum', 'disconnect')):
            with pytest.raises(ValueError):
                backend.command(*args)
        vacuum.connected = True
        with pytest.raises(ValueError):
            backend.command('vacuum', 'connect', '/dev/ttyUSB0')
    finally:
        base.command = original
