"""Task P0-1 (2026-12-02): a vacuum board alarm frame must not lock the gripper.

The alarm still stops the running cycle (on_fault) and still refuses a new
claim / suction, but the release path (valve frame + release confirmation) is
not blocked by the latch; an operator can acknowledge the latch while nothing
runs and the arm is still; with 0x22 (gauge fault) latched the reading is not
trusted and only an operator confirmation clears "load may be held".
Fake serial port and fake board only: no hardware, no robot.
"""
import json
import threading
import time
from types import SimpleNamespace

import pytest

from unloading_sim.workbench.reference.vacuum_receive import HEADER, DEVICE
from unloading_sim.workbench.single_carton.runtime import TaskManager
from unloading_sim.workbench.single_carton.vacuum import VacuumOwner, valve_frame
from test_single_carton_vacuum_bench import CONFIG, Port, Board


def alarm_frame(command, parameters=b'\x01'):
    body = bytes((DEVICE, command)) + parameters
    return HEADER + bytes((len(body),)) + body + bytes((sum(body) & 255,))


def inject(owner, port, command):
    with port.lock:
        port.inbox += alarm_frame(command)
    deadline = time.monotonic() + 2
    while command not in owner.observer.alarms and time.monotonic() < deadline:
        time.sleep(.01)
    assert command in owner.observer.alarms


class Service:
    def __init__(self):
        self.state = 'READY'; self.velocity = [0.] * 6
    def feedback(self):
        return dict(state=self.state)
    def snapshot(self):
        return dict(velocity=list(self.velocity))


def manager(owner, tmp_path, cycle_state='FAILED', task_id='task-1'):
    m = TaskManager.__new__(TaskManager)
    m.vacuum = owner; m.config = dict(vacuum=CONFIG, record_root=str(tmp_path)); m.busy = False
    m.lock = threading.Lock(); m.service = Service(); m.vacuum_release_unconfirmed = None; m.task_id = task_id
    m.cycle = SimpleNamespace(state=cycle_state, active=cycle_state not in {'FAILED', 'CANCELLED', 'COMPLETE'}, task_id=task_id)
    events = []; m.journal = SimpleNamespace(error=None); m._reset_record = lambda **e: events.append(e)
    return m, events


@pytest.fixture
def held(tmp_path):
    """A cycle holding a carton: claimed, suction established, board at -80 kPa."""
    port = Port(); owner = VacuumOwner(CONFIG, open_port=lambda p: port); owner.connect('/fake')
    board = Board(owner, port); time.sleep(.1)
    faults = []; recorded = []
    owner.claim('task-1', lambda **e: recorded.append(e), faults.append); owner.establish('task-1')
    time.sleep(.1)
    yield owner, port, board, faults, recorded
    board.stop.set()
    if owner.holding or owner.task_id:
        owner.unclaim(released=True)
    owner.disconnect()


def stop_like_cycle(owner):
    """What Cycle.stop + the confirmed FAILED transition leave behind."""
    owner.inhibit(); owner.unclaim()


def test_alarm_while_held_stops_cycle_then_reset_releases_and_unlocks(held, tmp_path):
    owner, port, board, faults, recorded = held
    inject(owner, port, 0xF1)
    assert any(f.startswith('VACUUM_BOARD_ALARM:') for f in faults)    # the running cycle is stopped as before
    stop_like_cycle(owner)
    assert owner.holding and owner.task_id == 'task-1'
    m, events = manager(owner, tmp_path)
    assert m.vacuum_reset_blockers() == []
    result = m.vacuum_reset()
    assert port.writes[-1] == valve_frame(0x13)                          # the release frame went out despite the latch
    assert result['outcome'] == 'RELEASE_CONFIRMED' and not owner.holding and owner.task_id is None
    assert 0xF1 in owner.observer.alarms                                 # the latch itself is not cleared by a release
    before = [e for e in recorded if e.get('kind') == 'release_pressure_before_valve']
    assert before and 'kpa' in before[-1]['pressure'] and before[-1]['alarms']
    owner.disconnect()                                                   # disconnect is possible again
    assert not owner.connected
    owner.connect('/fake')


def test_release_sequence_not_blocked_by_stale_pressure(held, tmp_path):
    owner, port, board, faults, recorded = held
    stop_like_cycle(owner)
    board.stop.set(); owner.config = dict(CONFIG, max_age_s=.05); time.sleep(.15)
    with pytest.raises(ValueError, match='STALE'):
        owner.pressure()
    with owner.lock:
        owner.inhibited = False
    owner.release('task-1')
    assert port.writes[-1] == valve_frame(0x13)
    before = [e for e in recorded if e.get('kind') == 'release_pressure_before_valve'][-1]
    assert 'STALE' in before['pressure']['error']


def test_gauge_alarm_release_sent_but_only_operator_confirmation_clears(held, tmp_path):
    owner, port, board, faults, recorded = held
    inject(owner, port, 0x22)
    stop_like_cycle(owner)
    m, events = manager(owner, tmp_path)
    assert m.vacuum_operator_confirm_blockers()                          # nothing sent yet: not offered
    result = m.vacuum_reset()
    assert port.writes[-1] == valve_frame(0x13)
    assert result['outcome'] == 'RELEASE_PRESSURE_ERROR' and 'UNTRUSTED' in result['error']
    assert owner.holding                                                 # pressure cannot confirm with 0x22
    assert m.vacuum_operator_confirm_blockers() == []
    out = m.vacuum_operator_confirm_no_load()
    assert not owner.holding and owner.task_id is None and out['holding'] is False
    record = events[-1]
    assert record['kind'] == 'vacuum_operator_confirmed_no_load' and record['operator_click'] is True
    assert record['evidence'] == 'OPERATOR_CONFIRMED_NOT_SENSOR_EVIDENCE'
    assert m.vacuum_operator_confirm_blockers()                          # offered once only


def test_operator_confirmation_not_offered_after_a_pressure_timeout(held, tmp_path):
    owner, port, board, faults, recorded = held
    board.release_kpa = -50.                                             # readable pressure, still vacuum
    stop_like_cycle(owner)
    m, events = manager(owner, tmp_path)
    assert m.vacuum_reset()['outcome'] == 'RELEASE_PRESSURE_TIMEOUT' and owner.holding
    assert m.vacuum_operator_confirm_blockers()
    with pytest.raises(ValueError):
        m.vacuum_operator_confirm_no_load()
    assert owner.holding


def test_latch_refuses_claim_until_acknowledged_and_relatches(tmp_path):
    port = Port(); owner = VacuumOwner(CONFIG, open_port=lambda p: port); owner.connect('/fake')
    board = Board(owner, port); time.sleep(.1)
    try:
        inject(owner, port, 0x23)
        with pytest.raises(ValueError, match='VACUUM_BOARD_ALARM'):
            owner.claim('task-2', lambda **e: None, lambda r: None)
        m, events = manager(owner, tmp_path, cycle_state='COMPLETE')
        assert m.vacuum_alarm_ack_blockers() == []
        out = m.acknowledge_vacuum_alarms()
        assert [a['command'] for a in out['cleared']] == [0x23] and not owner.observer.alarms
        ack = [json.loads(l) for l in (tmp_path / 'vacuum_alarm_acknowledgements.jsonl').read_text().splitlines()]
        assert ack[-1]['operator_click'] is True and ack[-1]['cleared'][0]['name'] == '电机一般报警信息'
        assert 'host_utc_ns' in ack[-1] and events[-1]['kind'] == 'vacuum_alarm_acknowledged'
        assert owner.alarm_history[-1]['acknowledged_s'] is not None     # the history stays visible
        owner.claim('task-2', lambda **e: None, lambda r: None)          # restored
        owner.unclaim()
        inject(owner, port, 0x23)                                        # a new alarm frame latches again
        with pytest.raises(ValueError, match='VACUUM_BOARD_ALARM'):
            owner.claim('task-3', lambda **e: None, lambda r: None)
        assert len(owner.alarm_history) == 2
    finally:
        board.stop.set(); owner.disconnect()


def test_acknowledge_refused_while_running_or_moving(tmp_path):
    port = Port(); owner = VacuumOwner(CONFIG, open_port=lambda p: port); owner.connect('/fake')
    board = Board(owner, port); time.sleep(.1)
    try:
        inject(owner, port, 0xF2)
        m, events = manager(owner, tmp_path, cycle_state='TRANSFER_LOADED')
        assert any('运行' in b for b in m.vacuum_alarm_ack_blockers())
        with pytest.raises(ValueError, match='不能确认报警'):
            m.acknowledge_vacuum_alarms()
        m.cycle = SimpleNamespace(state='COMPLETE', active=False, task_id='x')
        assert any('作业' in b for b in m.vacuum_alarm_ack_blockers(job_running=True))
        with pytest.raises(ValueError, match='不能确认报警'):
            m.acknowledge_vacuum_alarms(job_running=True)
        m.service.velocity = [0., .1, 0., 0., 0., 0.]
        with pytest.raises(ValueError, match='静止'):
            m.acknowledge_vacuum_alarms()
        assert 0xF2 in owner.observer.alarms
    finally:
        board.stop.set(); owner.disconnect()


def test_ui_banner_and_history_text(tmp_path):
    from unloading_sim.workbench.single_carton.ui import alarm_history_lines, vacuum_alarm_text
    port = Port(); owner = VacuumOwner(CONFIG, open_port=lambda p: port); owner.connect('/fake')
    board = Board(owner, port); time.sleep(.1)
    try:
        assert vacuum_alarm_text(owner) is None and alarm_history_lines(owner) == []
        inject(owner, port, 0xF2)
        assert '压力表超压' in vacuum_alarm_text(owner) and '确认真空报警' in vacuum_alarm_text(owner)
        assert '锁存中' in alarm_history_lines(owner)[-1]
        owner.acknowledge_alarms()
        assert vacuum_alarm_text(owner) is None and '已确认' in alarm_history_lines(owner)[-1]
    finally:
        board.stop.set(); owner.disconnect()


def test_tk_texts_stay_inside_the_bmp():
    """Tk 8.6.12 + Xft corrupts its heap measuring emoji outside the BMP; with the two new
    vacuum buttons the continuous window crashed at startup in test_continuous_ui_status."""
    from pathlib import Path
    root = Path(__file__).resolve().parents[1] / 'src/unloading_sim/workbench'
    bad = [(str(f), i) for f in root.rglob('*.py') for i, line in enumerate(f.read_text().splitlines(), 1)
           if any(ord(c) > 0xFFFF for c in line)]
    assert bad == []
