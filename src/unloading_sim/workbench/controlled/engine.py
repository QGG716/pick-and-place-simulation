"""Deterministic motion supervisor. SDK success is never arrival evidence."""
from dataclasses import dataclass, asdict
import math
import uuid
import numpy as np
from .start_policy import start_limits

TERMINAL={'SUCCEEDED','CANCELLED','FAILED','STOP_UNCONFIRMED'}


class SubmissionRejected(ValueError, RuntimeError):
    """Definitive pre-motion refusal: the timed sender never accepted this package.

    Raised only where no point can have been sent for it (host-side permit or
    observation checks, or an explicit reply from the execution process).
    Timeouts and IPC failures are unknown outcomes and never use this type.
    """

@dataclass(frozen=True)
class MonitorConfig:
    start_rad: float=.0001745329252  # 0.01 degree: quiet-state repeat noise allowance
    tracking_rad: float=.05235987756  # 3 degrees, sustained for tracking_dwell_s
    tracking_dwell_s: float=.10
    arrival_rad: float=.00872664626
    stopped_rad_s: float=.00872664626
    feedback_timeout_s: float=.10
    dwell_s: float=.4
    completion_timeout_s: float=5.
    stop_timeout_s: float=2.
    jitter_s: float=.002
    max_send_gap_s: float=.009
    def __post_init__(self):
        if any(not math.isfinite(v) or v<=0 for v in asdict(self).values()):raise ValueError('INVALID_MONITOR_CONFIG')
        if self.max_send_gap_s>.010 or self.jitter_s>=.005:raise ValueError('HIGH_FOLLOW_TIMING_UNSUPPORTED')

# The reviewed defaults are the loosest values a field configuration may use.
# A larger value of these delays or widens a fault/arrival decision; a smaller
# dwell shortens the stationary evidence. Field files may only tighten them.
LOOSER_WHEN_LARGER=('start_rad','tracking_rad','tracking_dwell_s','arrival_rad','stopped_rad_s',
                    'feedback_timeout_s','completion_timeout_s','stop_timeout_s','jitter_s','max_send_gap_s')
LOOSER_WHEN_SMALLER=('dwell_s',)
# User decision 2026-12-11 (with motion_limits at half the rated speed; field records of tree 20261210-0ad9b02
# measured the feedback 17-32 ms behind the command at its receipt, p95 up to 72 ms, max 125 ms, so 3 degrees of
# plain tracking error would stop every fast segment): ``tracking_lag_allowance {mode: ALONG_PATH_WITHIN_LAG,
# max_lag_s, basis}`` (absent = unchanged). The tracking error is the smallest deviation of the measured joints
# from the commands sent within max_lag_s before the feedback receipt (the arm may trail along its own path);
# the 3 degree / 0.10 s rule then applies unchanged to that deviation. max_lag_s 0.15 is the implementer's value.
TRACKING_LAG_MODES=('ALONG_PATH_WITHIN_LAG',)
TRACKING_LAG_MAX_S=.2


def tracking_lag_settings(value):
    """Validated ``tracking_lag_allowance`` -> {mode, max_lag_s, basis} or None (plain tracking error, unchanged)."""
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode') not in TRACKING_LAG_MODES or set(value)-{'mode','max_lag_s','basis'}
            or type(value.get('max_lag_s')) not in (int,float) or not 0<value['max_lag_s']<=TRACKING_LAG_MAX_S
            or not str(value.get('basis','')).strip()):
        raise ValueError('TRACKING_LAG_ALLOWANCE_INVALID: {mode: ALONG_PATH_WITHIN_LAG, max_lag_s 0-0.2, basis}')
    return dict(mode=value['mode'],max_lag_s=float(value['max_lag_s']),basis=str(value['basis']))

# User decision 2026-12-14 "到位规则'0.5°、持续 0.4 s'取消" (field jobs of tree 20261214-fbe072a at half the rated
# speed: the arm trailed the last command by up to 1.3 deg and every segment end waited 0.6-1.0 s for 0.5 deg held
# stationary for 0.4 s): ``arrival_rule {mode: LAST_COMMAND_SENT_TRACKING, basis}`` (absent = unchanged). A segment
# ends SUCCEEDED at the first fresh feedback received after its last command was sent, the tracking monitor (3 deg /
# 0.10 s, with tracking_lag_allowance) passing up to it; no position bound to the goal, no stationary speed, no dwell.
# The controller keeps holding that last command. A following segment whose first point is that command (planner
# chain, 1e-7 rad) may then start while the arm still closes on it: within the tracking bound, no stationary check.
# Every other start (0.01 / 0.02 deg, stationary, hard cap) and every stop rule (stationary dwell 0.4 s after the
# stop reply) are unchanged. Implementer's reading of "取消".
ARRIVAL_RULE_MODE='LAST_COMMAND_SENT_TRACKING'


def arrival_rule_settings(value):
    """Validated ``arrival_rule`` -> {mode, basis} or None (the reviewed arrival rule, unchanged)."""
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode')!=ARRIVAL_RULE_MODE or set(value)-{'mode','basis'}
            or not str(value.get('basis','')).strip()):
        raise ValueError('ARRIVAL_RULE_INVALID: {mode: '+ARRIVAL_RULE_MODE+', basis}')
    return dict(mode=value['mode'],basis=str(value['basis']))

# User decision 2026-12-14 "一是1-5都改" (item 2, "接近和接触合成一段，预接触点不停车"): ``segment_chain {mode:
# APPROACH_THEN_CONTACT_QUEUED, basis}`` (single-carton cycle; absent = unchanged). The contact segment, planned and
# audited exactly as before (its own stage rules, records and permit), is handed to the execution process together
# with the approach, before the motion starts (no package crosses the pipe while the sender runs), and queued here.
# Its first point is the approach's last command (1e-7 rad). When that last command has been sent, the approach ends
# (result SUCCEEDED, CHAINED_TO_THE_QUEUED_SEGMENT, no arrival wait) and the contact's next point is due one period
# after it: one uninterrupted command stream, the arm passing the precontact point at the planned zero velocity with
# no wait and no submission gap. Every monitor, the tracking rule and every stop rule apply to both; a stop drops the
# queued segment. Joined at rest as the 12-02 at-rest join (no rounded corner: geometry and audits unchanged).
CHAIN_MODE='APPROACH_THEN_CONTACT_QUEUED'


def segment_chain_settings(value):
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode')!=CHAIN_MODE or set(value)-{'mode','basis'}
            or not str(value.get('basis','')).strip()):
        raise ValueError('SEGMENT_CHAIN_INVALID: {mode: '+CHAIN_MODE+', basis}')
    return dict(mode=CHAIN_MODE,basis=str(value['basis']))

# A following segment may start from the command the controller still holds
# only when its first point is that command (planner chains to 1e-7 rad).
CONTINUATION_RAD=1e-7


def field_monitor_config(values):
    """Monitor thresholds from a field configuration file: never looser than reviewed."""
    values=dict(values or {});reviewed=MonitorConfig()
    unknown=set(values)-set(asdict(reviewed))
    if unknown:raise ValueError('UNKNOWN_MONITOR_FIELDS:'+','.join(sorted(unknown)))
    config=MonitorConfig(**values)
    looser=[k for k in LOOSER_WHEN_LARGER if getattr(config,k)>getattr(reviewed,k)]
    looser+=[k for k in LOOSER_WHEN_SMALLER if getattr(config,k)<getattr(reviewed,k)]
    if looser:raise ValueError('MONITOR_THRESHOLDS_LOOSER_THAN_REVIEWED:'+','.join(looser))
    if config.dwell_s>=config.stop_timeout_s:raise ValueError('MONITOR_DWELL_MUST_FIT_STOP_TIMEOUT')
    return config

def send_timing_settings(value):
    if value is None:
        return None
    if (not isinstance(value, dict) or value.get('mode') != 'RECORD_ONLY'
            or not isinstance(value.get('basis'), str) or not value['basis'].strip()):
        raise ValueError('INVALID_SEND_TIMING_POLICY')
    return dict(value)


class Supervisor:
    def __init__(self, io, clock, record, config=MonitorConfig(), tracking_lag=None, arrival_rule=None, send_timing=None):
        self.io,self.clock,self.record,self.c=io,clock,record,config
        self.send_timing=send_timing_settings(send_timing)
        self.arrival=arrival_rule_settings(arrival_rule)
        self.lag=tracking_lag_settings(tracking_lag);self.q_path=None;self.lag_steps=0
        self.state='READY';self.task_id=None;self.reason='';self.last_seq=None
        self.start_time=None;self.last_send=None;self.last_feedback=None
        self.start_q=None
        self.command=None;self.actual=None;self.error=None;self.index=0
        self.stable_since=None;self.excess_since=None;self.stop_time=None
        self.stop_target=None;self.stop_ack=False;self.stop_reply_seen=False;self.sent=False
        # Last command of a task that SUCCEEDED with every send accepted: the
        # controller is still holding exactly this target. Cleared by any stop,
        # failure, new task, connection change or unknown outcome.
        self.hold_command=None
        self.queued=None   # segment_chain: the next segment, started at this one's last command
    def emit(self, kind, **values):self.record(dict(kind=kind,monotonic_s=self.clock(),task_id=self.task_id,**values))
    def reset_continuity(self):self.hold_command=None
    def fresh(self, sample):
        return sample is not None and sample.get('source')=='LIVE' and isinstance(sample.get('received_s'),(int,float)) and math.isfinite(sample['received_s']) and isinstance(sample.get('sequence'),int) and 0<=self.clock()-sample['received_s']<=self.c.feedback_timeout_s and len(sample.get('q',[]))==6 and np.isfinite(sample['q']).all()
    def submit(self, prepared, sample, task_id=None, then=None):
        if self.state not in {'READY','SUCCEEDED','CANCELLED','FAILED'}:raise RuntimeError('TASK_ACTIVE_OR_STOP_UNCONFIRMED')
        lock=prepared.get('execution_lock')
        if then is not None:
            # segment_chain: the queued segment must continue this one's last command at the same period.
            nxt=then['prepared']
            if nxt.get('execution_lock') is not None:lock=nxt['execution_lock']
            if (len(nxt['points'])<2 or nxt['period_s']!=prepared['period_s']
                    or np.max(abs(np.asarray(nxt['points'][0]['q'],float)-np.asarray(prepared['points'][-1]['q'],float)))>CONTINUATION_RAD):
                raise ValueError('CHAINED_SEGMENT_NOT_CONTINUOUS')
        if lock is not None:
            # Fail closed on any lock marker, even a malformed one.
            self.emit('submit_refused',reason='EXECUTION_LOCKED_BY_USER',execution_lock=lock)
            raise ValueError('EXECUTION_LOCKED_BY_USER')
        if not self.fresh(sample):raise ValueError('FRESH_FEEDBACK_REQUIRED')
        if sample.get('alarm') or not sample.get('enabled',False):raise ValueError('CONTROLLER_NOT_READY')
        first=np.asarray(prepared['points'][0]['q'],float)
        # A chained segment begins at the command the controller already holds,
        # so its first send is no step even though the loaded arm rests within
        # the arrival tolerance of it. Any other start must match measured q.
        continuing=(self.state=='SUCCEEDED' and self.hold_command is not None and
                    np.max(abs(first-np.asarray(self.hold_command,float)))<=CONTINUATION_RAD)
        waived=(not continuing and isinstance(prepared.get('start_joint_check'),dict) and
                prepared['start_joint_check'].get('status')=='START_JOINT_CHECK_DISABLED_BY_USER' and
                bool(prepared['start_joint_check'].get('basis')))
        tolerance,hard_cap=start_limits(prepared.get('start_joint_check'))
        # arrival_rule LAST_COMMAND_SENT_TRACKING: a continuation may start while the arm closes on the held command.
        closing=continuing and self.arrival is not None
        limit=(self.c.tracking_rad if closing else self.c.arrival_rad) if continuing else (tolerance if 'start_joint_check' in prepared else self.c.start_rad)
        start_error=float(np.max(abs(np.asarray(sample['q'])-first)))
        if not continuing and start_error>hard_cap:raise ValueError('START_CHANGED_REPLAN_REQUIRED')
        if start_error>limit and not waived:raise ValueError('START_CHANGED_REPLAN_REQUIRED')
        if not closing and not self.stationary(sample):raise ValueError('START_NOT_STATIONARY')
        if self.lag is not None:
            # Commands as one array for the lag window (built before the first send, not in the timed tick).
            self.q_path=np.asarray([p['q'] for p in prepared['points']],float)
            self.lag_steps=max(0,int(round(self.lag['max_lag_s']/prepared['period_s'])))
        self.io.arm() if hasattr(self.io,'arm') else None
        self.task_id=task_id or uuid.uuid4().hex;self.prepared=prepared;self.index=0
        self.start_q=list(sample['q']);self.hold_command=None
        self.state='PREPARING';self.reason='';self.stable_since=self.excess_since=self.last_send=None
        self.last_seq=None;self.stop_time=None;self.stop_ack=False;self.stop_reply_seen=False;self.sent=False
        self.start_time=self.clock()+prepared['period_s']*2
        self.emit('accepted',monitor=asdict(self.c),send_timing=self.send_timing,**({} if self.lag is None else dict(tracking_lag_allowance=self.lag)),
                  start_feedback=sample,start_error_rad=start_error,start_limit_rad=limit,
                  **({} if self.arrival is None else dict(arrival_rule=self.arrival)),
                  start_rule=('CONTINUES_HELD_COMMAND_WHILE_THE_ARM_CLOSES_ON_IT' if closing else
                              'CONTINUES_HELD_COMMAND_OF_PREVIOUS_SUCCEEDED_SEGMENT') if continuing else
                  'USER_DISABLED_START_JOINT_CHECK' if waived else 'MEASURED_STATIONARY_START',
                  start_joint_check=prepared.get('start_joint_check'))
        if then is not None:
            self.queued=dict(then)
            self.emit('chained_segment_queued',chained_task_id=then['task_id'],rule=CHAIN_MODE,
                      points=len(then['prepared']['points']),send_duration_s=then['prepared'].get('send_duration_s'))
        self.state='EXECUTING';return self.task_id
    def _chain(self):
        """segment_chain: the last command of this segment was sent; the queued segment continues at the next period."""
        q=self.queued;self.queued=None;prev=self.task_id;pts=self.prepared['points'];last_due=self.start_time+pts[-1]['t']
        self.emit('result',state='SUCCEEDED',segment_end_rule='CHAINED_TO_THE_QUEUED_SEGMENT_NO_ARRIVAL_WAIT',
                  chained_to=q['task_id'],last_send_s=self.last_send,
                  goal_error_rad=None if self.actual is None else (np.asarray(self.actual,float)-np.asarray(pts[-1]['q'],float)).tolist())
        self.record({'_file':q['handle']})   # the record writer switches to the queued segment's events file here
        self.task_id=q['task_id'];self.prepared=q['prepared'];nxt=self.prepared['points']
        self.start_time=last_due-nxt[0]['t'];self.index=1;self.stable_since=None
        if self.lag is not None:
            self.q_path=np.asarray([p['q'] for p in nxt],float)
            self.lag_steps=max(0,int(round(self.lag['max_lag_s']/self.prepared['period_s'])))
        self.emit('accepted',monitor=asdict(self.c),send_timing=self.send_timing,**({} if self.lag is None else dict(tracking_lag_allowance=self.lag)),
                  **({} if self.arrival is None else dict(arrival_rule=self.arrival)),
                  start_rule='CHAINED_AFTER_THE_PREVIOUS_SEGMENT_LAST_COMMAND',chained_from=prev,
                  first_point_due_s=self.start_time+nxt[1]['t'],start_feedback=None,start_error_rad=None)
    def stationary(self,s):
        v=s.get('velocity')
        return v is not None and len(v)==6 and np.isfinite(v).all() and np.max(abs(np.asarray(v)))<=self.c.stopped_rad_s
    def stop(self, reason, cancelled=False):
        self.hold_command=None
        if self.queued is not None:
            q=self.queued;self.queued=None
            self.emit('chained_segment_dropped',chained_task_id=q['task_id'],reason=reason)
            self.record({'_queued_dropped':dict(handle=q['handle'],task_id=q['task_id'],reason=reason)})
        if self.state in TERMINAL or self.state in {'READY','STOPPING'}:return
        self.reason=reason;self.state='STOPPING';self.stop_time=self.clock();self.stable_since=None;self.last_seq=None
        self.stop_target='CANCELLED' if cancelled else 'FAILED';self.stop_ack=False;self.stop_reply_seen=False
        self.emit('stop_requested',reason=reason)
        self.io.request_stop()  # independent channel; must return immediately
    def cancel(self):self.stop('OPERATOR_SOFTWARE_STOP',True)
    def after_inflight_stop(self):
        # A call already in the vendor library may return after an independent
        # stop was issued. Reassert stop only after that call has left the SDK;
        # discard earlier stop evidence and require a new reply + feedback dwell.
        self.stop_time=self.clock();self.stable_since=None;self.last_seq=None
        self.stop_ack=False;self.stop_reply_seen=False
        self.emit('stop_reasserted_after_inflight_send')
        self.io.request_stop()
    def after_inflight_send(self):
        """A vendor call returned after a stop: re-request it, keep any latch."""
        if self.state=='STOPPING':self.after_inflight_stop()
        else:
            self.emit('stop_reasserted_after_inflight_send',state=self.state)
            self.io.request_stop()
    def expire_stalled_stop(self):
        """Watchdog path while the timed thread is blocked inside a vendor call.

        Without it a hung send keeps STOPPING forever, since only tick() applies
        the stop timeout. A send that returns later still re-requests the stop.
        """
        if self.state=='STOPPING' and self.clock()-self.stop_time>=self.c.stop_timeout_s:
            self.state='STOP_UNCONFIRMED';self.hold_command=None
            self.emit('result',state=self.state,reason=self.reason,timed_thread_stalled=True)
    def tick(self,sample):
        if self.state in TERMINAL or self.state in {'READY','PREPARING'}:return
        now=self.clock()
        # Record only (user 2026-12-18 "可以，改完建新树"): the previous tick, named when a send is late.
        previous_tick,self.last_tick_s=getattr(self,'last_tick_s',None),now
        ack=self.io.stop_result()
        if ack is not None and self.state=='STOPPING' and not self.stop_reply_seen:
            self.stop_reply_seen=True;self.stop_ack=ack==0;self.emit('stop_return',return_code=ack,transport=getattr(self.io,'stop_api','FAKE_SDK'))
        fresh=self.fresh(sample)
        new=fresh and sample.get('sequence')!=self.last_seq
        if new:
            self.last_seq=sample['sequence'];self.last_feedback=sample['received_s'];self.actual=sample['q']
            self.emit('feedback',sample=sample,feedback_age_s=now-sample['received_s'])
        if self.state=='STOPPING':
            if new and sample['received_s']>=self.stop_time and self.stationary(sample):
                if self.stable_since is None:self.stable_since=sample['received_s']
                if self.stop_ack and sample['received_s']-self.stable_since>=self.c.dwell_s:
                    self.state=self.stop_target;self.emit('result',state=self.state,reason=self.reason);return
            elif not fresh or (new and not self.stationary(sample)):self.stable_since=None
            if now-self.stop_time>=self.c.stop_timeout_s:
                self.state='STOP_UNCONFIRMED';self.emit('result',state=self.state,reason=self.reason)
            return
        if not fresh:self.stop('FEEDBACK_EXPIRED');return
        if sample.get('alarm') or not sample.get('enabled',False):self.stop('CONTROLLER_ALARM_OR_DISABLED');return
        elapsed=now-self.start_time;pts=self.prepared['points'];period=self.prepared['period_s']
        if new and self.last_send is not None:
            # Compare to the command at feedback receipt, not a later GUI time.
            k=max(0,min(self.index-1,int(max(0,sample['received_s']-self.start_time)/period)))
            if self.lag is None:
                self.error=(np.asarray(sample['q'])-pts[k]['q']).tolist()
                self.emit('tracking',error_rad=self.error,command_index=k)
            else:
                # tracking_lag_allowance: the nearest command sent within max_lag_s before this receipt.
                q=np.asarray(sample['q'],float);lo=max(0,k-self.lag_steps)
                window=q-self.q_path[lo:k+1];j=int(np.argmin(np.max(np.abs(window),axis=1)))
                self.error=window[j].tolist()
                self.emit('tracking',error_rad=self.error,command_index=k,matched_index=lo+j,plain_error_rad=window[-1].tolist())
            if max(abs(x) for x in self.error)>self.c.tracking_rad:
                if self.excess_since is None:self.excess_since=now
                if now-self.excess_since>=self.c.tracking_dwell_s:self.stop('TRACKING_ERROR');return
            else:self.excess_since=None
        if self.index<len(pts):
            due=self.start_time+pts[self.index]['t']
            # Deadline and gap are judged at the vendor call itself, after the
            # feedback/record work above, not at the start of this tick.
            begin=self.clock()
            if begin<due:return
            # Late sends remain ordered and spaced; never burst to catch up.
            if self.send_timing and self.last_send is not None and begin-self.last_send<period-1e-9:return
            if begin-due>self.c.jitter_s or (self.last_send is not None and begin-self.last_send>self.c.max_send_gap_s):
                # Record only: how late, and how long the timed thread had not run (thresholds unchanged).
                self.emit('send_deadline_detail',index=self.index,due_s=due,begin_s=begin,late_s=begin-due,
                          jitter_limit_s=self.c.jitter_s,gap_since_last_send_s=None if self.last_send is None else begin-self.last_send,
                          max_send_gap_s=self.c.max_send_gap_s,since_previous_tick_s=None if previous_tick is None else now-previous_tick,
                          start_time_s=self.start_time)
                if self.send_timing is None:
                    self.stop('SEND_DEADLINE_MISSED');return
            p=pts[self.index]
            try:code=self.io.send(p['q'])
            except Exception as e:
                self.emit('send_exception',error=str(e))
                if self.state in {'STOPPING','STOP_UNCONFIRMED'}:self.after_inflight_send()
                else:self.stop('SDK_SEND_EXCEPTION')
                return
            end=self.clock();self.last_send=begin;self.sent=True;self.command=p['q']
            self.emit('send',index=self.index,due_s=due,sent_s=begin,returned_s=end,jitter_s=begin-due,q_rad=p['q'],sdk_code=code)
            self.index+=1
            if self.state in {'STOPPING','STOP_UNCONFIRMED'}:self.after_inflight_send();return
            if code!=0:self.stop('SDK_SEND_ERROR');return
            if end-begin>self.c.jitter_s:
                if self.send_timing is None:
                    self.stop('SDK_SEND_OVERRUN');return
                self.emit('sdk_send_overrun_record_only',duration_s=end-begin,limit_s=self.c.jitter_s)
            # segment_chain: the queued segment takes over right at this last send (next point due one period later).
            if self.index==len(pts) and self.queued is not None and self.state=='EXECUTING':self._chain()
        elif self.queued is not None and self.state=='EXECUTING':
            self._chain()
        elif self.arrival is not None:
            # arrival_rule LAST_COMMAND_SENT_TRACKING (user decision 2026-12-14): every command sent, the tracking
            # monitor passed this fresh sample received after the last send; no goal bound, speed or dwell.
            if new and sample['received_s']>=self.last_send and self.state=='EXECUTING':
                self.state='SUCCEEDED';self.hold_command=list(pts[-1]['q'])
                goal=np.asarray(sample['q'],float)-np.asarray(pts[-1]['q'],float)
                self.emit('result',state=self.state,arrival_rule=self.arrival['mode'],segment_end_s=sample['received_s'],
                          last_send_s=self.last_send,goal_error_rad=goal.tolist(),velocity_rad_s=list(sample.get('velocity') or []))
                return
            if elapsed>self.prepared['send_duration_s']+self.c.completion_timeout_s:self.stop('ARRIVAL_TIMEOUT')
        else:
            if new and sample['received_s']>=self.last_send and self.stationary(sample) and max(abs(np.asarray(sample['q'])-pts[-1]['q']))<=self.c.arrival_rad:
                if self.stable_since is None:self.stable_since=sample['received_s']
                if sample['received_s']-self.stable_since>=self.c.dwell_s and self.state=='EXECUTING':
                    self.state='SUCCEEDED';self.hold_command=list(pts[-1]['q'])
                    self.emit('result',state=self.state,arrival_rule_satisfied_s=sample['received_s'],arrival_stable_since_s=self.stable_since,arrival_dwell_s=self.c.dwell_s);return
            elif new:self.stable_since=None
            if elapsed>self.prepared['send_duration_s']+self.c.completion_timeout_s:self.stop('ARRIVAL_TIMEOUT')
    def feedback(self,sample):
        goal=self.prepared['points'][-1]['q'] if hasattr(self,'prepared') else None
        return dict(task_id=self.task_id,state=self.state,reason=self.reason,command_q=self.command,
                    start_q=self.start_q,
                    goal_q=goal,goal_error_rad=None if goal is None or sample is None else (np.asarray(sample['q'])-goal).tolist(),
                    actual_q=None if sample is None else sample['q'],tracking_error_rad=self.error,
                    feedback_age_s=None if sample is None else self.clock()-sample['received_s'],
                    sent_points=self.index,total_points=len(self.prepared['points']) if hasattr(self,'prepared') else 0,
                    arrival_confirmed=self.state=='SUCCEEDED',stop_confirmed=self.state in {'CANCELLED','FAILED'},
                    **({} if self.queued is None else dict(queued_task_id=self.queued['task_id'])),
                    **({} if self.arrival is None else dict(arrival_rule=self.arrival['mode'])))
