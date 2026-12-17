"""Scissor lift on the vacuum board's serial link (user 2026-12-16 "把剪叉升降集成到现场树中").

Protocol: res/电动执行器软件方案1215.docx section 七 (剪叉平台控制消息), the same EE16 frames and the
same port as the vacuum commands. Only four commands can be expressed here: 0x81 set target height,
0x82 stop, 0x83 query, 0x85 fault reset. 0x87 (calibration sweep) has no documented frame and every
conveyor command stays out of reach.

The board firmware before 2026-12-15 used the same codes with other meanings (0x81 enable, 0x83
absolute move). Nothing that can move the lift is therefore sent before this connection has answered
0x83 with the documented six-byte state.

One operator click starts one lift move; nothing here moves the lift on import, start, connect,
observation, planning or preview. Heights in this module are the board's own millimetres
(draw-wire scale); their relation to the site model is ``lift_height``.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import threading
import time
from pathlib import Path
from time import monotonic

from ..reference.vacuum_receive import HEADER, DEVICE

SET_HEIGHT, STOP, QUERY, FINISHED, RESET = 0x81, 0x82, 0x83, 0x84, 0x85
RECEIVED = {SET_HEIGHT, STOP, QUERY, FINISHED, RESET}
# The 0x83 answer carries six data bytes (document: EE 16 08 03 83 ...); the vacuum frames carry at most five.
MAX_PARAMETERS = 6
DOCUMENTED_TARGET_MM = (30, 835)
READY, FAULT = 2, 7
MOVING = {3, 4, 5, 6, 8}
STATES = {0: '上电等待', 1: '电机初始化中', 2: '就绪', 3: '准备运动', 4: '运动中', 5: '到位稳定中',
          6: '停止中', 7: '故障（需故障复位）', 8: '标定扫描中'}
RESULTS = {0: '成功', 1: '忙（正在运动，或尚未初始化完）', 2: '保留', 3: '拉线传感器无数据或中断',
           4: '电机通讯失败或故障', 5: '运动超时', 6: '高度超出标定范围或受电机软限位限制', 7: '高度变化方向与预期相反',
           8: '修正 3 次后仍未到位', 9: '被停止命令中断', 10: '板子未标定高度表', 11: '实测高度与查表偏差超过 50 mm',
           12: '板子标定失败'}
MOTOR_ALARMS = {0xF1, 0x23}
MODE = 'VACUUM_BOARD_SERIAL'
FRAME_GAP_S = .03   # the board splits packets by an idle gap (10 ms in its v04 source)
HYSTERESIS_MM = 2   # a settled height moves only when the reading leaves it by more than this
UNSUPPORTED_POLL_S = 5.   # a board that answers 0x83 in another format is only asked now and then
STANDSTILL_S = 1.   # two non-moving reports at least this far apart confirm an unknown motion has ended


class LiftNotReady(ValueError):
    """The lift height could not be confirmed now; nothing was started and the plan stays valid."""


def settings(config):
    """``lift_control`` (absent or DISABLED: no lift, every other path unchanged)."""
    v = (config or {}).get('lift_control')
    if v is None:
        return None
    if not isinstance(v, dict) or v.get('mode') not in (MODE, 'DISABLED'):
        raise ValueError('LIFT_CONTROL_INVALID: mode ' + MODE + '|DISABLED')
    if v['mode'] == 'DISABLED':
        return None
    allowed = {'mode', 'basis', 'target_range_mm', 'range_basis', 'poll_idle_s', 'poll_moving_s', 'status_max_age_s',
               'progress_timeout_s', 'motion_timeout_s', 'reset_timeout_s', 'arrival_tolerance_mm', 'timing_basis'}
    if set(v) - allowed:
        raise ValueError('LIFT_CONTROL_UNKNOWN_KEY:' + ','.join(sorted(set(v) - allowed)))
    for key in ('basis', 'range_basis', 'timing_basis'):
        if not str(v.get(key, '')).strip():
            raise ValueError('LIFT_CONTROL_BASIS_REQUIRED:' + key)
    r = v.get('target_range_mm')
    if (not isinstance(r, list) or len(r) != 2 or any(type(x) is not int for x in r)
            or not DOCUMENTED_TARGET_MM[0] <= r[0] < r[1] <= DOCUMENTED_TARGET_MM[1]):
        raise ValueError('LIFT_CONTROL_RANGE_INVALID: within 30-835 mm')
    bounds = dict(poll_idle_s=(.5, 5.), poll_moving_s=(.1, 1.), status_max_age_s=(.5, 5.), progress_timeout_s=(2., 60.),
                  motion_timeout_s=(10., 600.), reset_timeout_s=(5., 300.), arrival_tolerance_mm=(1., 5.))
    out = dict(v)
    for key, (lo, hi) in bounds.items():
        if type(v.get(key)) not in (int, float) or not lo <= v[key] <= hi:
            raise ValueError(f'LIFT_CONTROL_VALUE_INVALID:{key} {lo:g}-{hi:g}')
        out[key] = float(v[key])
    return out


def lift_frame(command, target_mm=None):
    """The only lift frames this program can build."""
    if command == SET_HEIGHT:
        if type(target_mm) is not int or not DOCUMENTED_TARGET_MM[0] <= target_mm <= DOCUMENTED_TARGET_MM[1]:
            raise ValueError('LIFT_TARGET_OUTSIDE_DOCUMENTED_RANGE: 30-835 mm')
        body = bytes((DEVICE, command)) + target_mm.to_bytes(2, 'big')
    elif type(command) is int and command in (STOP, QUERY, RESET) and target_mm is None:
        body = bytes((DEVICE, command))
    else:
        raise ValueError('NOT_A_REVIEWED_LIFT_COMMAND')
    return HEADER + bytes((len(body),)) + body + bytes((sum(body) & 255,))


@dataclass(frozen=True)
class LiftReport:
    kind: str            # STATUS | FINISHED | REPLY | UNSUPPORTED
    received_s: float
    raw_hex: str
    command: int
    state: int | None = None
    result: int | None = None
    current_mm: int | None = None
    target_mm: int | None = None

    @property
    def moving(self):
        return self.kind == 'STATUS' and self.state in MOVING

    def text(self):
        if self.kind != 'STATUS':
            return self.kind
        return f'{STATES[self.state]} · 当前 {self.current_mm} mm · 目标 {self.target_mm} mm · 上次结果：{RESULTS[self.result]}'


def parse_report(command, parameters, received_s):
    """A received lift frame; anything the document does not describe is UNSUPPORTED (never guessed)."""
    raw = f'{command:02X}:' + bytes(parameters).hex()
    if command == QUERY:
        if len(parameters) == 6 and parameters[0] in STATES and parameters[1] in RESULTS:
            return LiftReport('STATUS', received_s, raw, command, parameters[0], parameters[1],
                              int.from_bytes(parameters[2:4], 'big'), int.from_bytes(parameters[4:6], 'big'))
        return LiftReport('UNSUPPORTED', received_s, raw, command)
    if command == FINISHED:
        if len(parameters) == 3 and parameters[0] in RESULTS:
            return LiftReport('FINISHED', received_s, raw, command, None, parameters[0], int.from_bytes(parameters[1:3], 'big'))
        return LiftReport('UNSUPPORTED', received_s, raw, command)
    # The document shows no answer to 0x81 / 0x82 / 0x85: recorded only, never read as success.
    return LiftReport('REPLY', received_s, raw, command)


class LiftController:
    """Polling, one supervised move at a time, stop and records. Writes go through ``owner.lift_write``."""

    def __init__(self, setting, owner, clock=monotonic, poll_thread=True):
        self.setting = setting
        self.owner = owner
        self.clock = clock
        self.manager = None
        self.height = None            # lift_height.LiftHeight (site calibration), set by the task manager
        self.external_blockers = lambda: []
        self.on_settled = lambda board_mm: None   # a new settled height (the task manager prepares its static layer)
        self.record_root = None
        self.changed = threading.Condition(threading.RLock())
        self.status = None
        self.verified = False         # this connection answered 0x83 as documented
        self.ever_verified = False
        self.unsupported = None
        self.samples = deque(maxlen=240)
        self.settled_mm = None
        self.finished = None
        self.motion = None            # the operation running now
        self.unknown = None           # why the lift may still be moving although no operation runs
        self.standstill = None
        self.last_outcome = None
        self.message = '未操作'
        self.error = ''
        self.stop_flag = threading.Event()
        self.stop_by = ''
        self.stop_sent_s = None
        self.last_query_s = -1e9
        self._file = None
        self._file_lock = threading.Lock()
        self.folder = None
        self.closing = threading.Event()
        self.thread = None
        if poll_thread:
            self.thread = threading.Thread(target=self._run, daemon=True, name='lift-status')
            self.thread.start()

    # -- link events (serial reader thread) ------------------------------------
    def link_connected(self):
        with self.changed:
            self.status = self.finished = None
            self.verified = False
            self.unsupported = None
            self.samples.clear()
            self.settled_mm = None
            self.standstill = None
            self.last_query_s = -1e9
            self.changed.notify_all()

    def link_lost(self, reason):
        with self.changed:
            moving = (self.motion or {}).get('sent') or (self.status is not None and self.status.moving)
            self.status = None
            self.verified = False
            self.settled_mm = None
            if moving and self.unknown is None:
                self._set_unknown('串口断开：' + str(reason))
            self.changed.notify_all()

    def on_report(self, command, parameters, received_s):
        r = parse_report(command, parameters, received_s)
        fault = settled = None
        with self.changed:
            if r.kind == 'UNSUPPORTED':
                if not self.verified:
                    self.unsupported = ('板子对升降查询 0x83 的应答不是新协议格式（' + r.raw_hex + '）：可能还是旧程序，升降指令已禁用')
            elif r.kind == 'STATUS':
                self.verified = self.ever_verified = True
                self.unsupported = None
                self.status = r
                self.samples.append(r)
                if r.moving:
                    self.settled_mm = None
                    self.standstill = None
                else:
                    if r.state == READY and (self.settled_mm is None or abs(r.current_mm - self.settled_mm) > HYSTERESIS_MM):
                        self.settled_mm = settled = r.current_mm
                    if self.unknown is not None and self.motion is None:
                        self._standstill(r)
            elif r.kind == 'FINISHED':
                self.finished = r
            if (r.kind == 'FINISHED' or r.moving) and self.motion is None and self.owner.task_id is not None:
                fault = 'LIFT_MOVED_DURING_TASK'
            if r.kind != 'STATUS' or self.motion is not None:
                self.record(kind='received', report=r.kind, raw_hex=r.raw_hex, state=r.state, result=r.result,
                            current_mm=r.current_mm, target_mm=r.target_mm, received_s=r.received_s)
            self.changed.notify_all()
        if fault:
            self.owner.on_fault(fault)
        if settled is not None:
            self.on_settled(settled)

    def _standstill(self, r):
        first = self.standstill
        if first is None or abs(first.current_mm - r.current_mm) > HYSTERESIS_MM:
            self.standstill = r
        elif r.received_s - first.received_s >= STANDSTILL_S:
            self.record(kind='unknown_motion_resolved', previous=self.unknown, current_mm=r.current_mm, state=r.state)
            self.unknown = None
            self.standstill = None
            self.message = f'已核实升降停住：{r.current_mm} mm（{STATES[r.state]}）'

    def _set_unknown(self, reason):
        self.unknown = str(reason)
        self.standstill = None
        self.record(kind='motion_unknown', reason=self.unknown)

    # -- background polling and stop -------------------------------------------
    def _run(self):
        while not self.closing.wait(.02):
            try:
                self._step()
                self.error = ''
            except Exception as e:
                self.error = f'{type(e).__name__}: {e}'
                self.closing.wait(.2)

    def _step(self):
        now = self.clock()
        if not self.owner.connected:
            return
        if self.stop_flag.is_set():
            self._stop_step(now)
        if self._poll_due(now):
            self._write(QUERY)
            self.last_query_s = self.clock()

    def _busy_link(self):
        return self.motion is not None or self.unknown is not None or self.stop_flag.is_set() or (
            self.status is not None and self.status.moving)

    def _poll_due(self, now):
        busy = self._busy_link()
        # A cycle or bench test owns the valve and waits for the pressure heartbeats: only listen then.
        if self.owner.task_id is not None and not busy:
            return False
        interval = self.setting['poll_moving_s' if busy else 'poll_idle_s']
        if self.unsupported and not self.verified:
            interval = UNSUPPORTED_POLL_S
        if now - self.last_query_s < interval:
            return False
        return self._quiet(now)

    def _quiet(self, now):
        """Keep queries away from the board's once-a-second pressure heartbeats."""
        stamps = [s.stamp.received_monotonic_ns / 1e9 for s in list(self.owner.observer.binary.values())]
        if not stamps:
            return True
        since = now - max(stamps)
        return .06 <= since <= .8 or since > 1.5

    def _write(self, command, target_mm=None):
        data = lift_frame(command, target_mm)
        sent = self.owner.lift_write(data)
        if command != QUERY:
            self.record(kind='lift_command', command=command, target_mm=target_mm, frame_hex=data.hex(), sent_s=sent)
        return sent

    def request_stop(self, by='OPERATOR_STOP'):
        """Never blocks and never releases anything: the status thread sends 0x82 while the lift may be moving."""
        motion = self.motion
        if motion is not None:
            motion['stop'] = True
        if motion is not None or self.unknown is not None or (self.status is not None and self.status.moving):
            self.stop_by = by
            self.stop_flag.set()
            return True
        return False

    def _stop_step(self, now):
        if not (self.verified or self.ever_verified):
            return
        r = self.status
        if (self.stop_sent_s is not None and r is not None and r.received_s > self.stop_sent_s + .1 and not r.moving):
            self.stop_flag.clear()
            self.stop_sent_s = None
            return
        if self.stop_sent_s is None or now - self.stop_sent_s >= .3:
            self.stop_sent_s = self._write(STOP)

    def stop_now(self):
        """The panel's own stop button: one 0x82 even when the lift is believed to stand."""
        if not self.owner.connected:
            raise ValueError('主控板未连接，停止指令发不出去；如升降仍在动请按现场急停')
        if not self.ever_verified:
            raise ValueError('板子还没按新协议应答过，不发送停止指令；如升降在动请按现场急停')
        if not self.request_stop('PANEL_STOP_BUTTON'):
            self._write(STOP)
        self.message = '已发送停止升降指令'

    # -- reading ----------------------------------------------------------------
    def status_age_s(self):
        return None if self.status is None else self.clock() - self.status.received_s

    def query(self, timeout_s=1.5):
        """A status received after this call, or None."""
        start = self.clock()
        next_send = start
        while True:
            now = self.clock()
            with self.changed:
                if self.status is not None and self.status.received_s > start:
                    return self.status
                if now - start > timeout_s or not self.owner.connected:
                    return None
            if now >= next_send and (self._quiet(now) or now - start > .5):
                self._write(QUERY)
                self.last_query_s = self.clock()
                next_send = self.clock() + .3
            with self.changed:
                self.changed.wait(.02)

    def readiness(self):
        """Why the lift is not a confirmed standing lift now (empty: it is)."""
        if not self.owner.connected:
            return ['升降主控板未连接']
        if self.unknown is not None:
            return ['升降可能仍在运动（' + self.unknown + '）']
        if self.motion is not None:
            return ['升降操作进行中']
        if self.unsupported and not self.verified:
            return [self.unsupported]
        if self.status is None or not self.verified:
            return ['还没收到升降状态']
        if self.status.state != READY:
            return ['升降' + STATES[self.status.state]]
        return []

    def blocking_reason(self):
        """Why no task, observation, planning or robot motion may start now (None: allowed)."""
        if self.motion is not None:
            return '升降操作进行中'
        if self.unknown is not None:
            return '升降可能仍在运动（' + self.unknown + '）'
        if self.status is not None and self.status.moving:
            return '升降' + STATES[self.status.state]
        return None

    def confirmed_height(self, timeout_s=1.5):
        """Settled height (board mm) confirmed by a fresh query, for the execute gate."""
        age = self.status_age_s()
        r = self.status if age is not None and age <= .5 else self.query(timeout_s)
        b = self.readiness()
        if r is None:
            raise LiftNotReady('LIFT_STATUS_STALE: 升降高度没有新的应答；未发送任何运动指令')
        if b:
            raise LiftNotReady('LIFT_NOT_READY: ' + '、'.join(b) + '；未发送任何运动指令')
        with self.changed:
            return self.settled_mm, r

    # -- operator operations (blocking; the UI runs them in a worker thread) -----
    def operation_blockers(self, reset=False):
        b = []
        m = self.manager
        if m is None:
            return ['升降未接入任务管理']
        ready = self.readiness()
        if reset and self.owner.connected and self.verified and self.unknown is None and self.motion is None:
            alarmed = MOTOR_ALARMS & set(self.owner.observer.alarms)
            ready = [] if (self.status is not None and self.status.state == FAULT) or alarmed else ['升降没有故障，不需要复位']
        b += ready
        age = self.status_age_s()
        if not ready and (age is None or age > self.setting['status_max_age_s']):
            b.append('升降状态已过期')
        if m.active:
            b.append('任务或运动操作进行中')
        if getattr(m, 'batch_active', False):
            b.append('批量抓放进行中')
        if m.cycle is not None and m.cycle.state == 'STOP_UNCONFIRMED':
            b.append('机械臂停止未确认')
        if self.owner.holding:
            b.append('吸具可能持箱')
        elif self.owner.task_id is not None:
            b.append('真空由任务占用')
        robot = self._robot_moving()
        if robot:
            b.append(robot)
        b += list(self.external_blockers() or [])
        return b

    def _robot_moving(self):
        joint = getattr(getattr(self.manager, 'backend', None), 'joint', None)
        raw = getattr(joint, 'raw', None) or {}
        velocity = raw.get('velocity')
        if velocity is None or len(velocity) != 6:
            return None
        return '机械臂还在运动' if max(abs(float(v)) for v in velocity) > .0087 else None   # 0.5 deg/s, as the resets

    def move(self, target_mm):
        """One operator-confirmed move to ``target_mm`` (board scale). Blocks until it has ended."""
        lo, hi = self.setting['target_range_mm']
        if type(target_mm) is not int or not lo <= target_mm <= hi:
            raise ValueError(f'目标高度须为 {lo}–{hi} mm 的整数')
        return self._operate('move', target_mm)

    def reset_fault(self):
        """One operator-confirmed 0x85 (fault reset and re-initialisation; the board may move the motor)."""
        return self._operate('reset', None)

    def _operate(self, kind, target_mm):
        blockers = self.operation_blockers(reset=kind == 'reset')
        if blockers:
            raise ValueError('不能操作升降：' + '、'.join(blockers))
        self._reserve()
        try:
            with self.changed:
                self.stop_flag.clear()
                self.stop_sent_s = None
                self.stop_by = ''
                self.finished = None
                self.motion = dict(kind=kind, target_mm=target_mm)
            self._open(kind)
            started = self.query()
            if started is None or (kind == 'move' and started.state != READY):
                return self._finish('NOT_SENT', '升降状态没有新的应答或不在就绪，指令未发送', started)
            sweep = self._sweep(started.current_mm, target_mm) if kind == 'move' else dict(status='NOT_RUN', reason='故障复位')
            self.record(kind='start', operation=kind, target_mm=target_mm, board=started.text(), sweep=sweep, setting=self.setting,
                        operator_click=True, robot_motion='NONE', valve_commands='NONE', physical_result='NOT_RUN')
            if sweep['status'] == 'ROBOT_IN_THE_WAY':
                return self._finish('REFUSED', '升降扫过的空间里有机械臂或吸具（' + sweep['reason'] + '），指令未发送', started)
            self.manager.lift_changed('升降已操作，之前的观测与计划作废')
            self.message = f'升降运动中：{started.current_mm} → {target_mm} mm' if kind == 'move' else '升降故障复位中'
            # From here the lift may move: a failed write or a lost link leaves the motion unknown. A stop requested
            # after this check is seen by _supervise, which sends 0x82.
            self.motion['sent'] = True
            if self.motion.get('stop') or self.manager.stop_event.is_set():
                self.motion['sent'] = False
                return self._finish('NOT_SENT', '已请求停止，指令未发送', started)
            sent = self._write(SET_HEIGHT, target_mm) if kind == 'move' else self._write(RESET)
            outcome, text = self._supervise(kind, sent, started, target_mm)
            return self._finish(outcome, text, self.status)
        except Exception as e:
            with self.changed:
                if self.motion is not None and self.motion.get('sent'):
                    self._set_unknown(f'{type(e).__name__}: {e}')
            self._finish('ERROR', f'{type(e).__name__}: {e}', self.status)
            raise
        finally:
            with self.changed:
                self.motion = None
                self.changed.notify_all()
            self._close_record()
            self.manager.busy = False

    def _reserve(self):
        m = self.manager
        with m.lock:
            if m.busy or (m.cycle is not None and m.cycle.active):
                raise ValueError('任务或运动操作进行中，不能操作升降')
            if self.owner.holding or self.owner.task_id is not None:
                raise ValueError('吸具可能持箱或真空由任务占用，不能操作升降')
            m.stop_event.clear()
            m.busy = True

    def _sweep(self, current_mm, target_mm):
        if self.height is None or not self.height.calibrated:
            return dict(status='NOT_RUN', reason='升降高度未标定，不能核对机械臂是否挡住')
        try:
            return self.height.sweep_check(current_mm, target_mm, self.manager)
        except Exception as e:
            return dict(status='NOT_RUN', reason=f'{type(e).__name__}: {e}')

    def _supervise(self, kind, sent, started, target_mm):
        """Follow the board until the motion has ended. Success needs the board's own state, never the write."""
        c = self.setting
        limit = c['motion_timeout_s'] if kind == 'move' else c['reset_timeout_s']
        seen_moving = False
        progress = (sent, started.current_mm)
        stopping = None
        while True:
            with self.changed:
                self.changed.wait(.05)
                r = self.status if self.status is not None and self.status.received_s > sent else None
                f = self.finished if self.finished is not None and self.finished.received_s > sent else None
                lost = self.unknown
            now = self.clock()
            if lost is not None:
                return 'UNKNOWN', '升降可能仍在运动（' + lost + '）。请看现场，必要时按急停'
            if r is not None:
                seen_moving = seen_moving or r.moving
                if abs(r.current_mm - progress[1]) >= HYSTERESIS_MM:
                    progress = (now, r.current_mm)
            last = sent if r is None else r.received_s
            if stopping is None:
                if self.motion.get('stop') or self.manager.stop_event.is_set():
                    stopping = ('STOPPED', '升降已按停止指令停住')
                elif now - last > c['status_max_age_s']:
                    stopping = ('STATUS_LOST', '升降运动中收不到状态，已发停止指令')
                elif seen_moving and now - progress[0] > c['progress_timeout_s']:
                    stopping = ('NO_PROGRESS', f"高度 {c['progress_timeout_s']:g} s 没有变化，已发停止指令")
                elif now - sent > limit:
                    stopping = ('TIMEOUT', f'升降 {limit:g} s 内没有结束，已发停止指令')
                if stopping is not None:
                    self.stop_by = self.stop_by or stopping[0]
                    self.stop_flag.set()
                    stopping += (now,)
                    self.record(kind='stop_requested', reason=stopping[0], by=self.stop_by)
            else:
                ended = r is not None and not r.moving and self.stop_sent_s is None and not self.stop_flag.is_set() and r.received_s > stopping[2]
                if ended:
                    return stopping[0], stopping[1] + f'（{r.current_mm} mm）'
                if now - stopping[2] > 5.:
                    with self.changed:
                        self._set_unknown('发出停止指令后没有得到停住的状态')
                    return 'UNKNOWN', '已发停止指令，但没有得到停住的状态。请看现场，必要时按急停'
                continue
            if r is None or r.moving:
                continue
            # The board has ended: its 0x84 report, or (report lost) a standing state after motion was seen.
            if f is None and not seen_moving and now - sent < 2.:
                continue
            if f is not None and r.received_s <= f.received_s:
                continue   # a state received after the report decides the height
            if kind == 'reset':
                if r.state == READY:
                    cleared = self._clear_motor_alarms()
                    return 'RESET_DONE', '故障复位完成，升降就绪' + ('；已清除电机报警' if cleared else '')
                if r.state == FAULT and now - sent > 3.:
                    return 'RESET_FAILED', '复位后仍是故障：' + RESULTS[r.result]
                continue
            result = r.result if f is None else f.result
            evidence = '' if f is not None else '（没收到结束上报，按状态查询判定）'
            error = abs(r.current_mm - target_mm)
            if r.state == READY and result == 0 and error <= c['arrival_tolerance_mm'] and (seen_moving or f is not None or error <= HYSTERESIS_MM):
                return 'ARRIVED', f'升降到位：{r.current_mm} mm（目标 {target_mm} mm）' + evidence
            if f is None and not seen_moving:
                return 'NOT_STARTED', '板子没有开始运动：' + RESULTS[r.result]
            return 'NOT_ARRIVED', f'升降没有到位：{RESULTS[result]}，停在 {r.current_mm} mm（目标 {target_mm} mm）' + evidence

    def _clear_motor_alarms(self):
        """The motor alarm latch (0xF1 / 0x23) of the observer ends with a confirmed fault reset."""
        alarms = self.owner.observer.alarms
        cleared = [k for k in MOTOR_ALARMS if k in alarms]
        for k in cleared:
            alarms.pop(k, None)
        if cleared:
            self.record(kind='motor_alarm_latch_cleared', commands=cleared, basis='0x85 acknowledged by state READY')
        return cleared

    def _finish(self, outcome, text, status):
        self.message = text
        self.last_outcome = dict(outcome=outcome, text=text, current_mm=None if status is None else status.current_mm,
                                 at_wall=time.time(), physical_result='LIFT_MOVE_RECORD_NOT_CYCLE_ACCEPTANCE')
        self.record(kind='end', **self.last_outcome)
        return self.last_outcome

    # -- records -----------------------------------------------------------------
    def _open(self, kind):
        root = self.record_root
        if root is None:
            return
        name = time.strftime('%Y%m%d-%H%M%S') + f'-{int(time.time() * 1000) % 1000:03d}-{kind}'
        self.folder = Path(root) / 'lift' / name
        self.folder.mkdir(parents=True)
        with self._file_lock:
            self._file = open(self.folder / 'events.jsonl', 'a', buffering=1)

    def record(self, **event):
        event.setdefault('t_monotonic_s', self.clock())
        event.setdefault('t_wall', time.time())
        with self._file_lock:
            if self._file is not None:
                self._file.write(json.dumps(event, ensure_ascii=False, default=str) + '\n')

    def _close_record(self):
        with self._file_lock:
            if self._file is not None:
                self._file.close()
                self._file = None

    # -- display -----------------------------------------------------------------
    def summary(self):
        """One line for the status bar."""
        if not self.owner.connected:
            return '未连接'
        if self.unknown is not None:
            return '⚠ 可能仍在运动'
        if self.status is None or not self.verified:
            return '应答不是新协议' if self.unsupported else '等待状态'
        return f'{STATES[self.status.state]} {self.status.current_mm} mm'

    def status_text(self):
        lines = ['状态：' + (self.status.text() if self.status is not None else self.summary())]
        age = self.status_age_s()
        if age is not None:
            lines[0] += f' · {age:.1f} s 前'
        if self.height is not None:
            lines.append(self.height.describe(self.settled_mm))
        lines.append('操作：' + self.message)
        if self.unknown is not None:
            lines.append('⚠ 升降可能仍在运动：' + self.unknown)
        if self.unsupported and not self.verified:
            lines.append(self.unsupported)
        if self.error:
            lines.append('通信：' + self.error)
        if self.folder is not None:
            lines.append('记录：' + str(self.folder / 'events.jsonl'))
        return '\n'.join(lines)

    def close(self):
        self.closing.set()
        if self.thread is not None:
            self.thread.join(.3)
        self._close_record()
