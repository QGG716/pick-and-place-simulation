"""Single owner for the common-valve board; no writes on connect/disconnect.

Only reference suction/release and six valve commands are expressible. Conveyor,
threshold writes and independent cup commands are intentionally absent.
"""
import threading
from collections import deque
from time import monotonic
from ..devices import VacuumObserver
from ..reference.vacuum_receive import HEADER,DEVICE,BAUD


# Task P0-1 (2026-12-02): 0x22 (压力表异常状态) makes the gauge reading
# untrusted: the release confirmation cannot use it while it is latched.
UNTRUSTED_READING_ALARMS=frozenset({0x22})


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
        # Release confirmation reads past a latched alarm (except 0x22), task P0-1.
        p=owner.release_pressure() if not gripping and hasattr(owner,'release_pressure') else owner.pressure()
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


class VacuumOwner:
    def __init__(self,config,open_port=opener,clock=monotonic):
        self.config=config;self.clock=clock;self.observer=VacuumObserver(open_port)
        self.connected=False;self.task_id=None;self.holding=False;self.inhibited=True
        self.stop_event=threading.Event();self.lock=threading.RLock();self.thread=None
        self.record=lambda **kw:None;self.on_fault=lambda reason:None;self.monitor_holding=False
        self.last_error='';self.sequence=0;self.min_received_s=0.
        # Alarm history for the operator display (task P0-1); kept across reconnects.
        self.alarm_history=deque(maxlen=100)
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
                        self._note_alarm(sample)
                        self.on_fault('VACUUM_BOARD_ALARM:'+sample['name'])
                if self.monitor_holding:
                    try:
                        p=self.pressure()
                        if p['kpa']>self.config['hold_below_kpa']:raise RuntimeError('GRIPPER_PRESSURE_LOST')
                    except Exception as e:self.on_fault(str(e))
        except Exception as e:
            self.last_error=str(e);self.connected=False;self.on_fault('VACUUM_CONNECTION_LOST:'+str(e))
        finally:self.observer.disconnect();self.connected=False
    def _note_alarm(self,sample):
        """One history entry per latch; repeated frames of a latched alarm are counted."""
        received=sample['stamp'].received_monotonic_ns/1e9
        for entry in reversed(self.alarm_history):
            if entry['command']==sample.get('command') and entry['acknowledged_s'] is None:
                entry['frames']+=1;entry['last_s']=received;return
        entry=dict(command=sample.get('command'),name=sample['name'],parameters=sample['parameters'],
                   first_s=received,last_s=received,frames=1,acknowledged_s=None)
        self.alarm_history.append(entry)
        try:self.record(kind='vacuum_board_alarm_latched',**entry)
        except Exception:pass
    def _reading(self,allow_alarm):
        sample=self.observer.gauges().get(1)
        if not self.connected or sample is None or sample.integrity!='CHECKED_BINARY':raise ValueError('FRESH_CHECKED_GRIPPER_PRESSURE_REQUIRED')
        received=sample.stamp.received_monotonic_ns/1e9
        if received<self.min_received_s:raise ValueError('GRIPPER_PRESSURE_FROM_PREVIOUS_SESSION')
        if not 0<=self.clock()-received<=self.config['max_age_s']:raise ValueError('GRIPPER_PRESSURE_STALE')
        latched=set(self.observer.alarms)
        if latched and not allow_alarm:raise ValueError('VACUUM_BOARD_ALARM')
        if latched&UNTRUSTED_READING_ALARMS:raise ValueError('VACUUM_GAUGE_ALARM_READING_UNTRUSTED')
        return dict(kpa=sample.kpa,received_s=received,source='LIVE',integrity=sample.integrity,channel='gripper',
                    alarms_latched=sorted(latched))
    def pressure(self):
        """Fresh checked gripper pressure with no latched alarm (claim, suction, holding)."""
        return self._reading(False)
    def release_pressure(self):
        """Release confirmation (task P0-1): a fresh CHECKED_BINARY reading is usable
        while an alarm is latched, except 0x22 (gauge fault: reading untrusted)."""
        return self._reading(True)
    def acknowledge_alarms(self):
        """Clear the latched alarms (operator acknowledgement); returns what was cleared.
        The caller checks that nothing runs and the arm is still."""
        with self.lock:
            cleared=self.observer.acknowledge_alarms();now=self.clock()
            for entry in self.alarm_history:
                if entry['acknowledged_s'] is None and entry['command'] in cleared:entry['acknowledged_s']=now
            return [dict(command=c,name=a['name'],parameters=a['parameters'],received_s=a['stamp'].received_monotonic_ns/1e9)
                    for c,a in sorted(cleared.items())]
    def claim(self,task_id,record,on_fault):
        with self.lock:
            if self.task_id is not None:raise RuntimeError('VACUUM_TASK_ACTIVE')
            self.pressure();self.task_id=task_id;self.inhibited=False;self.record=record;self.on_fault=on_fault
    def establish(self,task_id):self._sequence(task_id,'establish_commands')
    def release(self,task_id):self._sequence(task_id,'release_commands')
    def _sequence(self,task_id,key):
        with self.lock:
            if task_id!=self.task_id or self.inhibited:raise RuntimeError('VACUUM_WRITE_NOT_OWNED_OR_STOPPING')
            if key=='establish_commands':
                self.pressure();self.holding=True
            else:
                # Task P0-1: a latched alarm or a stale reading never blocks the
                # release frames; the reading (or its error) is recorded.
                try:before=self.release_pressure()
                except Exception as e:before=dict(error=str(e))
                self.record(kind='release_pressure_before_valve',pressure=before,
                            alarms=[a['name'] for a in self.observer.alarms.values()],precondition='NONE')
                self.monitor_holding=False
            for cmd in self.config[key]:
                if self.inhibited:raise RuntimeError('VACUUM_STOPPED')
                data=valve_frame(cmd);start=self.clock()
                count=self.observer._port.write(data)
                self.record(kind='valve_command',command=cmd,frame_hex=data.hex(),sent_s=start,
                            returned_s=self.clock(),bytes_written=count)
                if count!=len(data):raise RuntimeError('VACUUM_PARTIAL_WRITE')
    def inhibit(self):
        # No automatic close/vent writes. Already-held load keeps its valve state.
        self.inhibited=True
    def unclaim(self,released=False):
        with self.lock:
            if released:self.holding=False
            if self.holding:return
            self.inhibited=True;self.monitor_holding=False;self.task_id=None
            self.record=lambda **kw:None;self.on_fault=lambda reason:None
    def disconnect(self):
        if self.task_id or self.holding:raise RuntimeError('VACUUM_TASK_OR_HELD_LOAD_REQUIRES_LOCAL_HANDLING')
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
    def connect(self,path):return self.owner.connect(path)
    def disconnect(self):return self.owner.disconnect()
    def read(self):return []
    def gauges(self):return self.owner.observer.gauges()
