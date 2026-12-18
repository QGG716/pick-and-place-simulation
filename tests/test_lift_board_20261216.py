"""Scissor lift on the vacuum board's serial link (user 2026-12-16), with a fake board: no hardware, no robot.

The fake board speaks the frames of res/电动执行器软件方案1215.docx section 七.
"""
import importlib.util
import json
import struct
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.reference.vacuum_receive import DEVICE, HEADER, FrameParser, TextReportParser
from unloading_sim.workbench.single_carton import lift as L
from unloading_sim.workbench.single_carton import lift_height as H
from unloading_sim.workbench.single_carton.vacuum import VacuumOwner, valve_frame

ROOT = Path(__file__).resolve().parents[1]
VACUUM = dict(grip_below_kpa=-60., hold_below_kpa=-30., release_above_kpa=-10., max_age_s=3.,
              establish_commands=[0x12], release_commands=[0x13])
SETTING = L.settings(dict(lift_control=dict(
    mode=L.MODE, basis='test', target_range_mm=[30, 835], range_basis='test', timing_basis='test', poll_idle_s=.5, poll_moving_s=.1,
    status_max_age_s=.8, progress_timeout_s=2., motion_timeout_s=10., reset_timeout_s=5., arrival_tolerance_mm=5.)))


def frame(command, data=b''):
    body = bytes((DEVICE, command)) + data
    return HEADER + bytes((len(body),)) + body + bytes((sum(body) & 255,))


class Board:
    """The main board: heartbeats and the lift, as the document describes them (``old``: the v04 firmware)."""

    def __init__(self, height=300, speed=400., heartbeat_s=.2, old=False):
        self.height, self.speed, self.old = float(height), speed, old
        self.target, self.state, self.result = int(height), 2, 0
        self.report_finish = self.answer = True
        self.stuck = self.ignore_moves = False
        self.offset = 0            # where a "finished" move really ends
        self.writes, self.inbox, self.lock = [], bytearray(), threading.RLock()
        self.heartbeat_s, self.fail, self.closed = heartbeat_s, False, False
        self.parser = FrameParser(6)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    # serial port side
    def read(self, n):
        time.sleep(.003)
        if self.fail:
            raise OSError('unplugged')
        with self.lock:
            data = bytes(self.inbox[:n])
            del self.inbox[:n]
        return data

    def write(self, data):
        with self.lock:
            self.writes.append((time.monotonic(), bytes(data)))
            for command, parameters in self.parser.feed(bytes(data)):
                self._command(command, parameters)
        return len(data)

    def close(self):
        self.closed = True

    def send(self, data):
        with self.lock:
            self.inbox += data

    # board side
    def _command(self, command, parameters):
        if self.old:
            if command in (0x81, 0x83):
                self.send(frame(command, bytes((2,))))
            return
        if command == 0x83 and self.answer:
            self.send(frame(0x83, bytes((self.state, self.result)) + round(self.height).to_bytes(2, 'big') + self.target.to_bytes(2, 'big')))
        elif command == 0x81 and not self.ignore_moves:
            if self.state != 2:
                self.result = 1
                return
            self.target, self.state = int.from_bytes(parameters, 'big'), 4
        elif command == 0x82 and self.state in (3, 4, 5):
            self._end(9)
        elif command == 0x85:
            self.state, self.until = 1, time.monotonic() + .3

    def _end(self, result):
        self.state, self.result = 2, result
        if self.report_finish:
            self.send(frame(0x84, bytes((result,)) + round(self.height).to_bytes(2, 'big')))

    def _run(self):
        last = time.monotonic()
        beat = last
        while not self.stop.wait(.005):
            now = time.monotonic()
            with self.lock:
                if now - beat >= self.heartbeat_s:
                    beat = now
                    for c in (0x61, 0x62, 0x63, 0x64):
                        self.send(frame(c, struct.pack('<f', -1.)))
                if self.state == 1 and now >= self.until:
                    self.state = 2
                if self.state == 4 and not self.stuck:
                    goal = self.target + self.offset
                    step = self.speed * (now - last)
                    self.height += np.clip(goal - self.height, -step, step)
                    if abs(self.height - goal) < .5:
                        self.height = float(goal)
                        self._end(0 if not self.offset else 8)
            last = now

    def sent(self, command):
        with self.lock:
            return [d for _, d in self.writes if d[4] == command]


class Manager:
    def __init__(self, owner):
        self.vacuum, self.lock, self.busy, self.cycle = owner, threading.Lock(), False, None
        self.stop_event, self.batch_active, self.changed, self.backend = threading.Event(), False, [], None

    @property
    def active(self):
        return self.busy

    def lift_changed(self, reason):
        self.changed.append(reason)


def rig(tmp_path, board, manager=True):
    owner = VacuumOwner(VACUUM, open_port=lambda path: board, lift=SETTING)
    owner.lift.record_root = tmp_path
    if manager:
        owner.lift.manager = Manager(owner)
    owner.connect('/fake')
    return owner, owner.lift


def until(condition, timeout=3.):
    end = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < end, 'timeout'
        time.sleep(.01)


@pytest.fixture
def made():
    items = []
    yield items
    for owner, board in items:
        board.fail = True
        owner.lift.close()
        if owner.thread:
            owner.thread.join(1.)
        board.stop.set()


def start(tmp_path, made, **options):
    board = Board(**options)
    owner, lift = rig(tmp_path, board)
    made.append((owner, board))
    return board, owner, lift


def records(lift):
    return [json.loads(line) for line in (lift.folder / 'events.jsonl').read_text(encoding='utf-8').splitlines()]


# -- frames ------------------------------------------------------------------------------------------------
def test_frames_are_those_of_the_document_and_nothing_else():
    assert L.lift_frame(0x81, 500).hex(' ') == 'ee 16 04 03 81 01 f4 79'
    assert L.lift_frame(0x82).hex(' ') == 'ee 16 02 03 82 85'
    assert L.lift_frame(0x83).hex(' ') == 'ee 16 02 03 83 86'
    assert L.lift_frame(0x85).hex(' ') == 'ee 16 02 03 85 88'
    for bad in [(0x81, 29), (0x81, 836), (0x81, 500.), (0x81, True), (0x81,), (0x82, 1), (0x83, 1), (0x84,), (0x87,), (0x12,), (0x41,), ('81',)]:
        with pytest.raises(ValueError):
            L.lift_frame(*bad)


def test_reports_of_the_document_and_foreign_answers():
    r = L.parse_report(0x83, bytes((2, 0)) + (500).to_bytes(2, 'big') + (505).to_bytes(2, 'big'), 1.)
    assert (r.kind, r.state, r.result, r.current_mm, r.target_mm, r.moving) == ('STATUS', 2, 0, 500, 505, False)
    assert L.parse_report(0x83, bytes((4, 1, 0, 1, 0, 2)), 1.).moving
    f = L.parse_report(0x84, bytes((9, 1, 0xf4)), 1.)
    assert (f.kind, f.result, f.current_mm) == ('FINISHED', 9, 500)
    for command, data in [(0x83, b'\x02'), (0x83, bytes((9, 0, 0, 0, 0, 0))), (0x83, bytes((2, 13, 0, 0, 0, 0))), (0x84, b'\x00\x01'),
                          (0x84, bytes((13, 0, 0)))]:
        assert L.parse_report(command, data, 1.).kind == 'UNSUPPORTED'
    assert L.parse_report(0x81, b'\x00', 1.).kind == 'REPLY'   # undocumented: recorded, never a success


def test_the_parser_takes_the_six_byte_state_only_with_a_lift():
    state = frame(0x83, bytes((2, 0, 1, 0xf4, 1, 0xf4)))
    pressure = frame(0x61, struct.pack('<f', -70.))
    assert [c for c, _ in FrameParser().feed(state + pressure)] == [0x61]
    assert [c for c, _ in FrameParser(6).feed(state + pressure)] == [0x83, 0x61]
    assert FrameParser(6).feed(state[:5]) == []
    text = TextReportParser(6)
    text.feed(state + b'\r\n')
    assert not text.messages or all(b'\x83' not in str(m).encode() for m in text.messages)


@pytest.mark.parametrize('change', [dict(mode='CAN'), dict(basis=' '), dict(target_range_mm=[0, 835]), dict(target_range_mm=[30, 836]),
                                    dict(target_range_mm=[400, 300]), dict(poll_moving_s=0), dict(arrival_tolerance_mm=20), dict(speed=1)])
def test_settings_refuse_what_they_do_not_know(change):
    with pytest.raises(ValueError):
        L.settings(dict(lift_control=dict(SETTING, **change)))


def test_absent_means_absent():
    assert L.settings({}) is None and L.settings(dict(lift_control=dict(mode='DISABLED'))) is None
    board = Board()
    owner = VacuumOwner(VACUUM, open_port=lambda path: board)
    owner.connect('/fake')
    until(lambda: 1 in owner.observer.binary)
    time.sleep(.3)
    assert owner.lift is None and board.writes == []
    with pytest.raises(RuntimeError):
        owner.lift_write(L.lift_frame(0x83))
    owner.disconnect()
    board.stop.set()


# -- link ---------------------------------------------------------------------------------------------------
def test_connecting_only_queries(tmp_path, made):
    board, owner, lift = start(tmp_path, made)
    until(lambda: lift.status is not None)
    time.sleep(.7)
    assert {d[4] for _, d in board.writes} == {0x83} and 2 <= len(board.writes) <= 5
    assert lift.settled_mm == 300 and lift.readiness() == [] and lift.operation_blockers() == []
    assert owner.observer.bad_frames == 0 and owner.pressure()['kpa'] == -1.


def test_old_firmware_gets_no_command_but_the_query(tmp_path, made):
    board, owner, lift = start(tmp_path, made, old=True)
    until(lambda: lift.unsupported)
    with pytest.raises(ValueError, match='旧程序'):
        lift.move(400)
    with pytest.raises(ValueError, match='新协议'):
        lift.stop_now()
    with pytest.raises(ValueError):
        lift.reset_fault()
    assert {d[4] for _, d in board.writes} == {0x83}


def test_no_query_while_a_task_owns_the_valve_and_frames_keep_their_gap(tmp_path, made):
    board, owner, lift = start(tmp_path, made)
    until(lambda: lift.status is not None and 1 in owner.observer.binary)
    owner.claim('task', lambda **e: None, lambda reason: None)
    time.sleep(.05)
    count = len(board.writes)
    time.sleep(1.2)
    assert len(board.writes) == count
    owner.lift_write(L.lift_frame(0x83))
    owner.establish('task')
    (a, _), (b, data) = board.writes[-2:]
    assert data == valve_frame(0x12) and b - a >= L.FRAME_GAP_S - .002
    owner.release('task')
    owner.unclaim(released=True)
    until(lambda: len(board.sent(0x83)) > count + 1)


# -- moves --------------------------------------------------------------------------------------------------
def test_one_move_arrives_by_the_boards_own_report(tmp_path, made):
    board, owner, lift = start(tmp_path, made)
    until(lambda: lift.status is not None)
    outcome = lift.move(400)
    assert outcome['outcome'] == 'ARRIVED' and outcome['current_mm'] == 400
    assert board.sent(0x81) == [L.lift_frame(0x81, 400)] and not board.sent(0x82)
    assert lift.settled_mm == 400 and lift.motion is None and not lift.manager.busy and len(lift.manager.changed) == 1
    kinds = [e['kind'] for e in records(lift)]
    assert kinds[-1] == 'end' and 'lift_command' in kinds and 'start' in kinds
    assert next(e for e in records(lift) if e['kind'] == 'start')['sweep']['status'] == 'NOT_RUN'


def test_a_lost_end_report_is_decided_by_the_state(tmp_path, made):
    board, owner, lift = start(tmp_path, made)
    until(lambda: lift.status is not None)
    board.report_finish = False
    outcome = lift.move(400)
    assert outcome['outcome'] == 'ARRIVED' and '没收到结束上报' in outcome['text']


def test_not_arrived_not_started_and_out_of_range(tmp_path, made):
    board, owner, lift = start(tmp_path, made)
    until(lambda: lift.status is not None)
    board.offset = 9
    outcome = lift.move(400)
    assert outcome['outcome'] == 'NOT_ARRIVED' and '3 次' in outcome['text']
    board.offset, board.ignore_moves = 0, True
    assert lift.move(500)['outcome'] == 'NOT_STARTED'
    sent = len(board.sent(0x81))
    for bad in (20, 900, 400.5, '400'):
        with pytest.raises(ValueError):
            lift.move(bad)
    assert len(board.sent(0x81)) == sent


@pytest.mark.parametrize('how', ['request_stop', 'task_stop', 'stop_now'])
def test_stop_sends_0x82_until_the_board_stands(tmp_path, made, how):
    board, owner, lift = start(tmp_path, made, speed=60.)
    until(lambda: lift.status is not None)
    result = {}
    worker = threading.Thread(target=lambda: result.update(lift.move(700)))
    worker.start()
    until(lambda: lift.status is not None and lift.status.moving)
    assert lift.operation_blockers() and lift.blocking_reason()
    if how == 'task_stop':
        lift.manager.stop_event.set()
    else:
        getattr(lift, how)()
    worker.join(3.)
    assert not worker.is_alive() and result['outcome'] == 'STOPPED' and board.sent(0x82)
    assert board.height < 400 and lift.unknown is None and lift.blocking_reason() is None


def test_a_stuck_lift_is_stopped(tmp_path, made):
    board, owner, lift = start(tmp_path, made)
    until(lambda: lift.status is not None)
    board.stuck = True
    outcome = lift.move(400)
    assert outcome['outcome'] == 'NO_PROGRESS' and board.sent(0x82) and lift.blocking_reason() is None


def test_silence_while_moving_is_unknown_until_two_standing_states(tmp_path, made):
    board, owner, lift = start(tmp_path, made, speed=30.)
    until(lambda: lift.status is not None)
    worker = threading.Thread(target=lambda: lift.move(700))
    worker.start()
    until(lambda: lift.status is not None and lift.status.moving)
    board.answer = board.report_finish = False
    worker.join(9.)
    assert not worker.is_alive() and lift.last_outcome['outcome'] == 'UNKNOWN' and board.sent(0x82)
    assert lift.unknown and '可能仍在运动' in lift.blocking_reason()
    with pytest.raises(ValueError, match='可能仍在运动'):
        lift.move(400)
    with pytest.raises(RuntimeError, match='LIFT_MAY_BE_MOVING'):
        owner.disconnect()
    board.answer = True
    until(lambda: lift.unknown is None)
    assert lift.blocking_reason() is None and board.height < 500


def test_an_unplugged_board_during_a_move_stays_unknown_after_reconnect_until_confirmed(tmp_path, made):
    board, owner, lift = start(tmp_path, made, speed=30.)
    until(lambda: lift.status is not None)
    worker = threading.Thread(target=lambda: lift.move(700))
    worker.start()
    until(lambda: lift.status is not None and lift.status.moving)
    board.fail = True
    worker.join(3.)
    assert not worker.is_alive() and lift.last_outcome['outcome'] == 'UNKNOWN' and '串口断开' in lift.unknown
    board.fail = False
    owner.connect('/fake')
    until(lambda: lift.status is not None)
    assert lift.blocking_reason() and lift.request_stop()   # still moving up: the operator's stop reaches it now
    until(lambda: lift.unknown is None)
    assert board.sent(0x82) and board.height < 600


def test_fault_needs_its_reset_and_clears_the_motor_alarm(tmp_path, made):
    board, owner, lift = start(tmp_path, made)
    until(lambda: lift.status is not None)
    with pytest.raises(ValueError, match='不需要复位'):
        lift.reset_fault()
    board.state, board.result = 7, 4
    board.send(frame(0xF1, bytes(1)))
    until(lambda: lift.status.state == 7 and 0xF1 in owner.observer.alarms)
    with pytest.raises(ValueError, match='故障'):
        lift.move(400)
    with pytest.raises(ValueError):
        owner.pressure()
    outcome = lift.reset_fault()
    assert outcome['outcome'] == 'RESET_DONE' and board.sent(0x85) == [L.lift_frame(0x85)]
    assert 0xF1 not in owner.observer.alarms and owner.pressure()['kpa'] == -1.


def test_interlocks_with_tasks(tmp_path, made):
    board, owner, lift = start(tmp_path, made)
    until(lambda: lift.status is not None and 1 in owner.observer.binary)
    m = lift.manager
    m.busy = True
    with pytest.raises(ValueError, match='进行中'):
        lift.move(400)
    m.busy = False
    owner.claim('task', lambda **e: None, lambda reason: None)
    with pytest.raises(ValueError, match='真空由任务占用'):
        lift.move(400)
    faults = []
    owner.on_fault = faults.append
    board.send(frame(0x84, bytes((0, 1, 0xf4))))   # somebody else moved it during a task
    until(lambda: faults)
    assert faults == ['LIFT_MOVED_DURING_TASK']
    owner.holding = True
    assert '吸具可能持箱' in lift.operation_blockers()
    owner.unclaim(released=True)
    m.backend = SimpleNamespace(joint=SimpleNamespace(raw=dict(velocity=[0, .1, 0, 0, 0, 0])))
    assert '机械臂还在运动' in lift.operation_blockers()
    m.backend = None
    lift.external_blockers = lambda: ['连续作业进行中']
    with pytest.raises(ValueError, match='连续作业'):
        lift.move(400)
    assert not board.sent(0x81)


def test_no_valve_claim_while_the_lift_moves(tmp_path, made):
    board, owner, lift = start(tmp_path, made, speed=60.)
    until(lambda: lift.status is not None)
    worker = threading.Thread(target=lambda: lift.move(400))
    worker.start()
    until(lambda: lift.status is not None and lift.status.moving)
    with pytest.raises(RuntimeError, match='LIFT_NOT_STANDING'):
        owner.claim('task', lambda **e: None, lambda reason: None)
    worker.join(5.)
    assert lift.last_outcome['outcome'] == 'ARRIVED'


# -- height --------------------------------------------------------------------------------------------------
def variant():
    spec = importlib.util.spec_from_file_location('lift_variant', ROOT / 'docs/evidence/20261216_lift_field/make_variant.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    source = mod.W / next(iter(mod.PAIRS))
    if not source.is_file():
        pytest.skip('local field variant not present')
    return mod, json.loads(source.read_text(encoding='utf-8'))


@pytest.fixture
def site(tmp_path):
    mod, before = variant()
    config = mod.lift(before)
    config['site_layout']['lift']['sensor']['calibration_file'] = str(tmp_path / 'calibration.json')
    return config


def test_variant_switches_and_nothing_else(site):
    mod, before = variant()
    after = mod.lift(before)
    assert L.settings(after)['target_range_mm'] == [30, 835] and after['lift_control']['mode'] == L.MODE
    assert H.sensor_source(after) and not H.sensor_source(before) and H.reference_config(before) is before
    assert after['site_layout']['lift']['reference_h_m'] == before['site_layout']['lift']['h_m']
    assert after['vacuum'] == before['vacuum'] and after['release_pose'] == before['release_pose']


def test_without_a_calibration_planning_is_refused_by_name(site):
    assert H.load_calibration(site, ROOT) is None
    assert [e for e in H.issues(site) if '升降高度未标定' in e] and len(H.issues(site)) == 1
    height = H.LiftHeight(site, ROOT)
    assert not height.calibrated and '未标定' in height.describe(300)
    with pytest.raises(ValueError, match='CALIBRATION_REQUIRED'):
        height.for_frame([], 300, 0)
    assert H.issues({k: v for k, v in site.items() if k != 'lift_control'})
    from unloading_sim.workbench.single_carton.site_layout import load_layout
    with pytest.raises(ValueError, match='LIFT_SENSOR_CALIBRATION_REQUIRED'):
        load_layout(site, ROOT)


def report(mm, received_s, state=2):
    return L.parse_report(0x83, bytes((state, 0)) + mm.to_bytes(2, 'big') * 2, received_s)


def test_one_and_two_point_calibration_and_the_frozen_state(site):
    height = H.LiftHeight(site, ROOT)
    with pytest.raises(ValueError, match='整体高度'):
        height.save_calibration(250, 900)
    height.save_calibration(250, 300)
    assert H.load_calibration(site, ROOT) and H.issues(site) == []
    height = H.LiftHeight(site, ROOT)
    assert height.h_m(250) == pytest.approx(-.046, abs=1e-6) and height.h_m(450) == pytest.approx(.154, abs=1e-6)
    ns = int(100e9)
    state, evidence = height.for_frame([report(250, 98.), report(251, 99.2), report(250, 99.9)], 250, ns)
    assert state['h_m'] == -.046 and state['h_interval_m'] == [-.051, -.041] and evidence['window_spread_m'] == pytest.approx(.001)
    later, _ = height.for_frame([report(250, 198.), report(250, 199.9)], 250, int(200e9))
    assert later == state   # no clock in what the static layer is built from: an unchanged height reuses it
    for rows, settled in [([report(250, 99.9)], 250), ([report(250, 90.), report(250, 91.)], 250),
                          ([report(250, 98.), report(260, 99.9)], 260), ([report(250, 98.), report(250, 99.9)], None)]:
        with pytest.raises(ValueError):
            height.for_frame(rows, settled, ns)
    with pytest.raises(ValueError, match='50 mm'):
        height.save_calibration(260, 310, second=True)
    with pytest.raises(ValueError, match='重新量'):
        height.save_calibration(450, 700, second=True)
    height.save_calibration(450, 502, second=True)
    H.load_calibration(site, ROOT)
    two = H.LiftHeight(site, ROOT)
    assert two.h_m(450) == pytest.approx(.156, abs=1e-6) and two.sensor['calibration']['mode'] == 'TWO_POINT'
    with pytest.raises(ValueError, match='OUTSIDE_CALIBRATED_SPAN'):
        two.h_m(500)


def test_static_layer_follows_the_board_and_the_reference_stands_elsewhere(site):
    from unloading_sim.workbench.single_carton.site_layout import load_layout
    reference = H.reference_layout(site, ROOT)
    mod, before = variant()
    fixed = load_layout(dict(before, site_layout=dict(before['site_layout'], roles=mod.ROLES)), ROOT)
    strip = lambda world: [{k: v for k, v in o.items() if 'basis' not in k} for o in world]
    assert strip(reference['world']) == strip(fixed['world'])
    H.LiftHeight(site, ROOT).save_calibration(250, 300)
    H.load_calibration(site, ROOT)
    height = H.LiftHeight(site, ROOT)
    with pytest.raises(ValueError, match='SITE_LIFT_FROZEN_SENSOR_STATE_REQUIRED'):
        load_layout(site, ROOT)   # a plan without the frozen height of its observation is never built
    low = load_layout(site, ROOT, height.canonical(250))
    middle, high = (load_layout(site, ROOT, height.canonical(mm)) for mm in (450, 550))
    assert low['identity']['mechanism']['lift']['h_m'] == pytest.approx(-.046)
    z = lambda layout: next(o for o in layout['world'] if o['id'].endswith('part_356'))['pose'][2][3]
    assert z(high) - z(middle) == pytest.approx(.1, abs=1e-5)
    assert load_layout(site, ROOT, height.canonical(450))['cache']['status'] == 'REUSED'


def test_swept_check_finds_a_robot_part_over_the_belt(site):
    height = H.LiftHeight(site, ROOT)
    height.save_calibration(250, 300)
    H.load_calibration(site, ROOT)
    height = H.LiftHeight(site, ROOT)

    def cube(centre, half):
        n = np.vstack([np.eye(3), -np.eye(3)])
        c = np.asarray(centre, float)
        return dict(equations=np.column_stack([n, -(n @ c) - half]), lower=c - half, upper=c + half)
    belt = next(b for b in height.mechanism.boxes(height.h_m(250), height.h_m(250)) if b['role'] == 'BELT' or '356' in str(b['id']))
    centre = (height.T_base_cad @ np.asarray(belt['pose'], float))[:3, 3]
    over = centre + [0, 0, .12]
    assert H.swept_hit(height.mechanism, height.T_base_cad, height.h_m(250), height.h_m(420), [cube(over, .03)])
    assert H.swept_hit(height.mechanism, height.T_base_cad, height.h_m(250), height.h_m(420), [cube(centre + [0, 0, 1.2], .03)]) is None
    assert H.swept_hit(height.mechanism, height.T_base_cad, 0., .1, []) is None


def test_offline_state_for_old_and_new_records(site):
    mod, before = variant()
    assert H.offline_state(before, ROOT) == (before, None)
    config, state = H.offline_state(site, ROOT)
    assert state['h_m'] == pytest.approx(-.046) and state['offline_replay'] == 'REFERENCE_HEIGHT_RECORD_HAS_NO_READING'
    from unloading_sim.workbench.single_carton.site_layout import load_layout
    assert load_layout(config, ROOT, state)['identity']['mechanism']['lift']['h_m'] == pytest.approx(-.046)
    assert 'calibration' not in site['site_layout']['lift']['sensor']
