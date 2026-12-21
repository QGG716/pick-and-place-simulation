"""Single owner for the common-valve board; no writes on connect/disconnect.

Only reference suction/release and six valve commands are expressible. Conveyor,
threshold writes and independent cup commands are intentionally absent.

With ``lift`` (lift_control, user 2026-12-16) the same port also carries the scissor
lift: ``lift.LiftController`` builds its four frames and writes them through
``lift_write``; a query is sent while nothing owns the valve. Absent: unchanged.
"""
import threading
from time import monotonic,sleep as _sleep
from ..backend import DeviceRequestRejected
from ..devices import VacuumObserver
from ..reference.vacuum_receive import HEADER,DEVICE,BAUD


def valve_frame(command):
    if type(command)!=int or command not in {0x12,0x13,0x51,0x52,0x53,0x54,0x55,0x56}:raise ValueError('NOT_A_REVIEWED_VALVE_COMMAND')
    body=bytes((DEVICE,command))
    return HEADER+bytes((len(body),))+body+bytes((sum(body)&255,))


def opener(path):
    import serial
    import subprocess
    # A previously launched GUI may predate pyserial exclusive locking. Detect
    # an existing opener as well; never steal its incoming heartbeat bytes.
    used=subprocess.run(['fuser',str(path)],capture_output=True,timeout=2)
    if used.returncode==0 and used.stdout.strip():raise RuntimeError('SERIAL_IN_USE_CLOSE_OTHER_WORKBENCH_FIRST')
    port=serial.Serial(port=None,baudrate=BAUD,timeout=.025,write_timeout=.1,exclusive=True)
    port.dtr=False;port.rts=False;port.port=path;port.open();return port


def pressure_gate(owner,config,phase,sent_s,clock=monotonic,poll_s=.02,sleep=None):
    """Gripper pressure gate after a valve sequence sent at ``sent_s`` (the Cycle rule).

    ``phase`` 'grip' waits for <= grip_below_kpa, 'release' for >= release_above_kpa,
    held for the phase dwell on fresh heartbeats received after the valve, within
    the phase timeout. Returns (outcome, detail); raises on stale / alarm / disconnect.
    """
    import time as _time
    sleep=sleep or _time.sleep
    gripping=phase=='grip';stable=None;last=None;first=None;extreme=None
    while True:
        if owner.inhibited:return 'STOPPED_BY_OPERATOR',dict(first_qualifying_s=first,extreme_kpa=extreme)
        now=clock()
        if now-sent_s>config[phase+'_timeout_s']:return phase.upper()+'_PRESSURE_TIMEOUT',dict(first_qualifying_s=first,extreme_kpa=extreme)
        p=owner.pressure()
        if p['received_s']>sent_s and p['received_s']!=last:
            last=p['received_s'];kpa=p['kpa']
            extreme=kpa if extreme is None else (min(extreme,kpa) if gripping else max(extreme,kpa))
            met=kpa<=config['grip_below_kpa'] if gripping else kpa>=config['release_above_kpa']
            if not met:stable=None
            else:
                if stable is None:stable=p['received_s']
                if first is None:first=p['received_s']
                if p['received_s']-stable>=config[phase+'_dwell_s']:
                    return phase.upper()+'_CONFIRMED',dict(first_qualifying_s=first,confirmed_s=p['received_s'],
                        first_after_valve_s=first-sent_s,confirmed_after_valve_s=p['received_s']-sent_s,
                        pressure_kpa=kpa,extreme_kpa=extreme)
        sleep(poll_s)


# User decision 2026-12-16 ("现场树要把“每箱等压力的 6–7 s”给省掉，确认成功、判压力和判释放都要做得很快，不用担心箱子没吸住、
# 没释放的问题" and "本轮吸附的任何问题，都不能影响下一轮的计划"): vacuum.pressure_record_only {mode: RECORD_ONLY_SHORT_DWELL,
# grip_dwell_s, release_dwell_s, basis}. The valve commands are sent as before; after the valve frames the arm waits at
# rest for at most {grip,release}_dwell_s (a fresh heartbeat that meets the reviewed threshold ends the wait earlier) and goes
# on whatever the pressure says: no grip failure, no holding-loss stop, no release timeout. Every reading is recorded and
# the cycle's result never claims a pressure-confirmed carton. Absent = the reviewed pressure gate.
# With this option alone, link loss, stale heartbeat and valve write failures still stop.
# External removal below is a separate commissioning option. Motor alarms always stop.
PRESSURE_RECORD_ONLY_MODE='RECORD_ONLY_SHORT_DWELL'
PRESSURE_RECORD_ONLY_MIN_DWELL_S,PRESSURE_RECORD_ONLY_MAX_DWELL_S=.2,2.
GAUGE_ALARMS=frozenset({0xF2,0x22})


# 2026-12-21 job 386e712b. Channel 1 returned bytes 00007ac4 before grip,
# throughout transfer and after release. This value proves neither grip nor release.
INVALID_GAUGE_KPA = -1000.0


def pressure_record_only(config):
    """The validated ``vacuum.pressure_record_only`` of a vacuum block, or None (absent: the reviewed gate)."""
    value=(config or {}).get('pressure_record_only')
    if value is None:return None
    dwells=[value.get(k) for k in ('grip_dwell_s','release_dwell_s')] if isinstance(value,dict) else []
    if (not isinstance(value,dict) or set(value)-{'mode','grip_dwell_s','release_dwell_s','basis'} or value.get('mode')!=PRESSURE_RECORD_ONLY_MODE
            or any(type(d) not in (int,float) or not PRESSURE_RECORD_ONLY_MIN_DWELL_S<=d<=PRESSURE_RECORD_ONLY_MAX_DWELL_S for d in dwells)
            or not str(value.get('basis','')).strip()):
        raise ValueError(f'PRESSURE_RECORD_ONLY_INVALID: {{mode: {PRESSURE_RECORD_ONLY_MODE}, grip_dwell_s, release_dwell_s '
                         f'{PRESSURE_RECORD_ONLY_MIN_DWELL_S:g}-{PRESSURE_RECORD_ONLY_MAX_DWELL_S:g}, basis}}')
    return dict(mode=PRESSURE_RECORD_ONLY_MODE,grip_dwell_s=float(value['grip_dwell_s']),release_dwell_s=float(value['release_dwell_s']),
                basis=str(value['basis']))


DEBUG_REMOVAL = 'DEBUG_EXTERNAL_CARTON_REMOVAL'
GAUGE_ERRORS = frozenset({'FRESH_CHECKED_GRIPPER_PRESSURE_REQUIRED',
                          'GRIPPER_PRESSURE_FROM_PREVIOUS_SESSION', 'GRIPPER_PRESSURE_STALE',
                          'REAL_FRESH_GRIPPER_PRESSURE_REQUIRED'})


def debug_removal(config):
    """Only a commissioned debug run with external removal may ignore vacuum faults."""
    value = (config or {}).get('debug_carton_removal')
    if value is None:
        return False
    if (not isinstance(value,dict) or set(value)!={'mode','basis'} or value.get('mode')!=DEBUG_REMOVAL
            or not isinstance(value['basis'],str) or not value['basis'].strip() or pressure_record_only(config) is None):
        raise ValueError('DEBUG_EXTERNAL_REMOVAL_REQUIRES_RECORD_ONLY_AND_BASIS')
    return True


class VacuumOwner:
    def __init__(self,config,open_port=opener,clock=monotonic,lift=None):
        self.record_only=pressure_record_only(config)
        self.debug_enabled=debug_removal(config)
        self.debug_claim=False
        self.config=config;self.clock=clock;self.observer=VacuumObserver(open_port,lift=lift is not None)
        self.connected=False;self.task_id=None;self.holding=False;self.inhibited=True
        self.stop_event=threading.Event();self.lock=threading.RLock();self.thread=None
        self.record=lambda **kw:None;self.on_fault=lambda reason:None;self.monitor_holding=False
        self.last_error='';self.sequence=0;self.min_received_s=0.;self.path=None
        self.lift=None;self.last_write_s=None
        if lift is not None:
            from .lift import LiftController
            self.lift=LiftController(lift,self,clock)
    def connect(self,path):
        with self.lock:
            if self.connected:raise RuntimeError('VACUUM_ALREADY_CONNECTED')
            # User report 2026-12-01 (软件无法关闭；真空板连接不上): the USB serial
            # link dropped right after a release write while a claim/hold was
            # open, and every recovery (release, reset, close) needed the link.
            # Reconnecting writes no valve: the claim and holding flag are kept,
            # writes stay inhibited until an operator release click re-arms them.
            reclaimed=self.task_id
            self.observer.connect(path);self.connected=True;self.inhibited=True;self.stop_event.clear()
            self.path=str(path);self.last_error=''   # an earlier loss is not this connection's
            if self.lift is not None:self.lift.link_connected()
            if reclaimed is not None:
                try:self.record(kind='vacuum_reconnected_while_claimed',task_id=reclaimed,holding=self.holding,
                                valve_commands='NONE',writes='INHIBITED_UNTIL_OPERATOR_RELEASE_CLICK')
                except Exception:pass
            self.thread=threading.Thread(target=self._read,daemon=True,name='vacuum-feedback-watchdog');self.thread.start()
    def _read(self):
        try:
            while not self.stop_event.is_set():
                events=self.observer.read()
                for kind,sample in events:
                    if kind=='pressure':
                        self.sequence+=1
                        self.record(kind='pressure',channel=sample.channel,kpa=sample.kpa,
                            received_s=sample.stamp.received_monotonic_ns/1e9,integrity=sample.integrity,
                            raw_hex=sample.raw_hex,sequence=self.sequence)
                    if kind=='alarm':
                        if self.record_only is not None and not self._stopping_alarms():
                            self.record(kind='vacuum_gauge_alarm_recorded',name=sample['name'],parameters=sample['parameters'],rule=self.record_only['mode'])
                        else:self.on_fault('VACUUM_BOARD_ALARM:'+sample['name'])
                    if kind=='lift' and self.lift is not None:self.lift.on_report(*sample)
                if self.monitor_holding:
                    try:
                        p=self.pressure()
                        if p['kpa']>self.config['hold_below_kpa']:raise RuntimeError('GRIPPER_PRESSURE_LOST')
                    except Exception as e:self.on_fault(str(e))
        except Exception as e:
            self.last_error=str(e);self.connected=False
            if self.debug_claim and self.lift is None:
                self.record(kind='debug_vacuum_fault',phase='link',reason=str(e))
            else:
                self.on_fault('VACUUM_CONNECTION_LOST:'+str(e))
        finally:
            self.observer.disconnect();self.connected=False
            if self.lift is not None:self.lift.link_lost(self.last_error or '已断开')
    def lift_write(self,data):
        """One frame built by lift.lift_frame on the shared link; never a valve command. Returns the send time."""
        with self.lock:
            if self.lift is None or not self.connected:raise RuntimeError('LIFT_LINK_NOT_CONNECTED')
            self._frame_gap();start=self.clock();port=self.observer._port
            if port is None:raise RuntimeError('LIFT_LINK_NOT_CONNECTED')
            self.last_write_s=start;count=port.write(data)
            if count!=len(data):raise RuntimeError('LIFT_PARTIAL_WRITE')
            return start
    def _frame_gap(self):
        """With a lift on the link two frames are never closer than the board's packet gap (no lift: no wait)."""
        if self.lift is None or self.last_write_s is None:return
        from .lift import FRAME_GAP_S
        left=FRAME_GAP_S-(self.clock()-self.last_write_s)
        if 0<left<=FRAME_GAP_S:_sleep(left)
    def _stopping_alarms(self):
        """The latched board alarms that stop; with pressure_record_only a pressure-gauge alarm does not."""
        return set(self.observer.alarms)-(GAUGE_ALARMS if self.record_only is not None else frozenset())
    def pressure(self):
        sample=self.observer.gauges().get(1)
        if not self.connected or sample is None or sample.integrity!='CHECKED_BINARY':raise ValueError('FRESH_CHECKED_GRIPPER_PRESSURE_REQUIRED')
        received=sample.stamp.received_monotonic_ns/1e9
        if received<self.min_received_s:raise ValueError('GRIPPER_PRESSURE_FROM_PREVIOUS_SESSION')
        if not 0<=self.clock()-received<=self.config['max_age_s']:raise ValueError('GRIPPER_PRESSURE_STALE')
        if self._stopping_alarms():raise ValueError('VACUUM_BOARD_ALARM')
        return dict(kpa=sample.kpa,received_s=received,source='LIVE',integrity=sample.integrity,channel='gripper')
    def check_shared_board(self):
        # The lift and the valves share a serial link. Gauge status cannot
        # establish that the lift motor is stationary or the link is healthy.
        if self.lift is not None and not self.connected:
            raise ValueError('LIFT_LINK_NOT_CONNECTED')
        if self._stopping_alarms():
            raise ValueError('VACUUM_BOARD_ALARM')

    def claim(self,task_id,record,on_fault,*,debug=False):
        with self.lock:
            if self.task_id is not None:raise RuntimeError('VACUUM_TASK_ACTIVE')
            if self.lift is not None and self.lift.blocking_reason():raise RuntimeError('LIFT_NOT_STANDING: '+self.lift.blocking_reason())
            if debug:
                if not self.debug_enabled:
                    raise ValueError('DEBUG_VACUUM_CONFIG_MISMATCH')
                self.check_shared_board()
                record(kind='debug_external_carton_removal',pressure_gate=False,valve_commands='ATTEMPT',
                       basis=self.config['debug_carton_removal']['basis'],gauge_alarms=sorted(set(self.observer.alarms)&GAUGE_ALARMS))
            else:
                self.pressure()
            self.debug_claim=debug
            self.task_id=task_id;self.inhibited=False;self.record=record;self.on_fault=on_fault
    def reset_after_visual_check(self,task_id):
        # Only for an already stopped task after the independent visual check.
        with self.lock:
            if not self.debug_enabled or not self.holding or not task_id or task_id!=self.task_id:
                raise RuntimeError('DEBUG_RESET_REQUIRES_OWN_HELD_TASK')
            self.check_shared_board()
            self.debug_claim=True
            self.inhibited=False
            try:
                sent=self.release(task_id)
                self.check_shared_board()
                if self.inhibited:raise RuntimeError('VACUUM_STOPPED')
                self.unclaim(released=True)
                return sent
            finally:
                self.inhibit()
    def establish(self,task_id):self._sequence(task_id,'establish_commands')
    def release(self,task_id):return self._sequence(task_id,'release_commands')
    def _sequence(self,task_id,key):
        with self.lock:
            if task_id!=self.task_id or self.inhibited:raise RuntimeError('VACUUM_WRITE_NOT_OWNED_OR_STOPPING')
            if self.debug_claim:self.check_shared_board()
            else:self.pressure()
            success=True
            if key=='establish_commands':self.holding=True
            else:self.monitor_holding=False
            for cmd in self.config[key]:
                if self.inhibited:raise RuntimeError('VACUUM_STOPPED')
                self._frame_gap();data=valve_frame(cmd);start=self.last_write_s=self.clock()
                if self.inhibited:raise RuntimeError('VACUUM_STOPPED')
                try:
                    port=self.observer._port
                    if port is None:raise OSError('VACUUM_PORT_UNAVAILABLE')
                    count=port.write(data)
                except (OSError,TimeoutError) as exc:
                    if not self.debug_claim:raise
                    self.check_shared_board()
                    self.record(kind='debug_vacuum_fault',phase=key,reason=str(exc),command=cmd,frame_hex=data.hex())
                    success=False
                    continue
                self.record(kind='valve_command',command=cmd,frame_hex=data.hex(),sent_s=start,
                            returned_s=self.clock(),bytes_written=count)
                if count!=len(data):
                    if not self.debug_claim:raise RuntimeError('VACUUM_PARTIAL_WRITE')
                    self.check_shared_board()
                    self.record(kind='debug_vacuum_fault',phase=key,reason='VACUUM_PARTIAL_WRITE',command=cmd,bytes_written=count)
                    success=False
            return success
    def inhibit(self):
        # No automatic close/vent writes. Already-held load keeps its valve state.
        self.inhibited=True
        self.debug_claim=False
    def unclaim(self,released=False):
        with self.lock:
            self.debug_claim=False
            if released:self.holding=False
            if self.holding:return
            self.inhibited=True;self.monitor_holding=False;self.task_id=None
            self.record=lambda **kw:None;self.on_fault=lambda reason:None
    def disconnect(self):
        if self.task_id or self.holding:raise RuntimeError('VACUUM_TASK_OR_HELD_LOAD_REQUIRES_LOCAL_HANDLING')
        if self.lift is not None and self.lift.blocking_reason() and self.connected:raise RuntimeError('LIFT_MAY_BE_MOVING: '+self.lift.blocking_reason())
        self.inhibit();self.stop_event.set()
        if self.thread:self.thread.join(.3)
        self.observer.disconnect();self.connected=False


class VacuumView:
    """Existing observation UI uses the same owner, never a second serial reader."""
    def __init__(self,owner):self.owner=owner
    @property
    def connected(self):return self.owner.connected
    @property
    def alarms(self):return self.owner.observer.alarms
    @property
    def bad_frames(self):return self.owner.observer.bad_frames
    def connect(self,path):
        # User report 2026-12-16 ("点了“结束作业”后，就再也点不了“开始作业”"): a click on 连接真空板 while the board was
        # connected raised VACUUM_ALREADY_CONNECTED, the device worker took that for a broken transport and closed the
        # working link. As for the robot: the same port again is a no-op, another port is a refused request.
        owner=self.owner
        if owner.connected:
            if owner.path is not None and str(path)!=owner.path:
                raise DeviceRequestRejected(f'真空板仍连接 {owner.path}；切换串口前请先断开。')
            return dict(already_connected=True)
        return owner.connect(path)
    def disconnect(self):return self.owner.disconnect()
    def read(self):return []
    def gauges(self):return self.owner.observer.gauges()
