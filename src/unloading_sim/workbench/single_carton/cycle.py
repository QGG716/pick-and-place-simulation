"""Deterministic single-task state machine; tests inject robot, pressure and clock."""
import threading
from contextlib import nullcontext
from time import monotonic
import numpy as np
from ..controlled.engine import SubmissionRejected,MonitorConfig
from ..controlled.trajectory import digest
from ..controlled.start_policy import start_limits
from .perception import validate_robot
from . import cycle_structure
from .vacuum import pressure_record_only, INVALID_GAUGE_KPA, debug_removal, GAUGE_ERRORS
from .. import timing

TERMINAL={'COMPLETE','FAILED','CANCELLED','STOP_UNCONFIRMED'}
MOVEMENTS=cycle_structure.LEGACY_MOVEMENTS
# START_RELEASE_SEPARATE (user decision 2026-11-22) adds a loaded transfer to
# q_release, the release there, an empty withdraw and the empty return.
ALL_MOVEMENTS=set(cycle_structure.LEGACY_MOVEMENTS)|set(cycle_structure.SEPARATE_MOVEMENTS)|set(cycle_structure.STAGE_MOVEMENTS.values())
# DETACH_TRANSFER_LOADED: detach and transfer as one segment (loaded_motion, 2026-12-02).
LOADED_MOVEMENTS={'DETACH','RETURN_LOADED','TRANSFER_LOADED','DETACH_TRANSFER_LOADED'}
# The motion supervisor already proved arrival within this bound (field files
# may only tighten it). The loaded rest error at q_start is judged by the same
# bound; 0.01 degree applies only to the measured stationary first start.
AT_START_RAD=MonitorConfig().arrival_rad
# User decision 2026-11-24 ("需要不带吸附的空载运动" / "完整轨迹，不吸附"):
# every planned segment runs with no vacuum claim, valve command or pressure
# gate; the carton is not carried. Never physical acceptance.
DRY_RUN_MODE='FULL_TRAJECTORY_NO_VACUUM'
DRY_RUN_RESULT='DRY_RUN_NO_VACUUM_TRAJECTORY_COMPLETE_NOT_PHYSICAL_ACCEPTANCE'


def dry_run_policy(config):
    """The validated ``dry_run_no_vacuum`` policy, or None (absent/DISABLED)."""
    value=(config or {}).get('dry_run_no_vacuum')
    if value is None:return None
    if not isinstance(value,dict) or value.get('mode') not in ('DISABLED',DRY_RUN_MODE):raise ValueError('DRY_RUN_NO_VACUUM_POLICY_INVALID')
    if value['mode']=='DISABLED':return None
    if not str(value.get('basis','')).strip():raise ValueError('DRY_RUN_NO_VACUUM_BASIS_REQUIRED')
    return dict(mode=DRY_RUN_MODE,basis=str(value['basis']))


# User decision 2026-12-01 ("以后若是吸附不成功，只记录但不停下，把完整的流程走完"):
# a grip pressure timeout is recorded instead of stopping. The implementer's
# safe reading (pending user review): the valve is released at once and the
# release rule (>= release_above_kpa for the dwell) must hold at the contact
# pose before the cycle continues, so nothing is carried with a weak vacuum;
# the remaining segments run with the tool empty, the release at the release
# pose is sent as planned and the round completes without a carried carton.
# A release that is not confirmed still stops with load_may_be_held.
GRIP_FAILURE_MODE='RECORD_RELEASE_AND_CONTINUE_EMPTY'
# User decision L 2026-12-03 ("清空等待挪到'下一轮转运段开始前'"): with a
# ``transfer_gate`` (set by the continuous job in USER_CONFIRMED_SELF_CLEARING
# with wait_position BEFORE_TRANSFER) the segment that carries into the release
# region is not submitted before the gate's remaining time reaches zero; the arm
# waits at rest at the previous segment's end (the detach end, or the contact
# pose when detach and transfer are one segment) with the holding monitor on.
GATED_MOVEMENTS={'TRANSFER_LOADED','DETACH_TRANSFER_LOADED'}
WAIT_RECEIVER='WAIT_RECEIVER_CLEAR'
GRIP_FAILED_RESULT='CYCLE_COMPLETE_GRIP_NOT_CONFIRMED_NOTHING_CARRIED'
# vacuum.pressure_record_only (user decision 2026-12-16, see vacuum.py): the valve dwell replaces the pressure gate.
# The attachment is assumed, never confirmed; the round completes with this result, never PHYSICAL_CYCLE_COMPLETE.
ASSUMED_STATE='ATTACHMENT_ASSUMED'
RECORD_ONLY_RESULT='CYCLE_COMPLETE_PRESSURE_RECORDED_NOT_GATED'
# User decision 2026-12-09 ("先解决问题一，前箱释放完，直接去下一箱", after field job 86949658):
# with an ``after_release`` decider (set by the continuous job, batch.next_carton_start
# RELEASE_POSE_DIRECT) the arm waits empty at rest at the release pose after the release
# confirmation. The decider answers DIRECT (the round completes there; the next carton's
# approach, planned from this release pose, starts from here), RETURN (the planned empty
# return runs as before) or WAIT. A grip-failed round always returns. None = unchanged.
WAIT_NEXT='WAIT_NEXT_CARTON_AT_RELEASE'
DIRECT_END='RELEASE_POSE_DIRECT_TO_NEXT_CARTON'
WITHDRAW_END='WITHDRAW_END_DIRECT_TO_NEXT_CARTON'
NEXT_ACTIONS=('DIRECT','RETURN','WAIT')


def grip_failure_policy(config):
    """The validated ``grip_failure_policy``, or None (absent/STOP: the unchanged stop)."""
    value=(config or {}).get('grip_failure_policy')
    if value is None:return None
    if not isinstance(value,dict) or value.get('mode') not in ('STOP',GRIP_FAILURE_MODE):raise ValueError('GRIP_FAILURE_POLICY_INVALID: STOP|'+GRIP_FAILURE_MODE)
    if value['mode']=='STOP':return None
    if not str(value.get('basis','')).strip():raise ValueError('GRIP_FAILURE_POLICY_BASIS_REQUIRED')
    return dict(mode=GRIP_FAILURE_MODE,basis=str(value['basis']))


def plan_digest_function(method):
    """Canonical JSON (default) or the canonical tree digest (structured_plan_digest)."""
    if method in (None,'CANONICAL_JSON_SHA256'):return digest
    if method=='CANONICAL_TREE_SHA256':
        from ..plan_digest import tree_digest
        return tree_digest
    raise ValueError('UNKNOWN_PLAN_DIGEST_METHOD')


class ReleasePosePending(ValueError):
    """The final command was sent, but measured FK does not yet allow release."""


class Cycle:
    def __init__(self,robot,vacuum,config,record,contact_check,release_check,clock=monotonic,physical_io=False,dry_run=None,grip_failure=None):
        self.robot,self.vacuum,self.config,self.record=robot,vacuum,config,record
        self.contact_check,self.release_check,self.clock=contact_check,release_check,clock
        self.state='IDLE';self.reason='';self.task_id=None;self.motion_id=None;self.plan=None
        self.lock=threading.RLock();self.stable_since=None;self.last_pressure=None;self.entered=clock()
        self.cancelled=False;self.physical_complete=False;self.last_feedback=None;self.plan_hash=None;self.plan_digest=digest
        self.stop_requested=threading.Event()
        self.physical_io=physical_io
        # dry_run_no_vacuum: the vacuum owner is never claimed, so no valve
        # write is possible (its writes require the claim); pressure unused.
        self.dry_run=dry_run
        self.vacuum_after_s=0.
        self.grip_failure=grip_failure;self.grip_failed=False;self.grip_failure_evidence=None
        self.hardware_motion='NOT_STARTED'
        # Operator-cycle release at the returned start, kept apart from any stop.
        self.release_attempted=False;self.release_sent=False
        self.movements=MOVEMENTS;self.q_release=None;self.release_confirmed=False;self.legacy_release=None
        self.release_segment=cycle_structure.release_index(cycle_structure.LEGACY_STAGES)
        # Receiver gate (decision L) and post-release rest samples (decision Q);
        # None keeps every transition and RPC unchanged.
        self.transfer_gate=None;self.gate_index=None;self.release_s=None
        self.rest_samples=None;self.on_transition=None
        # Direct start of the next carton from the release pose (2026-12-09); None = unchanged.
        self.after_withdraw=None;self.field_rolling=False;self.release_pose_wait=None
        self.after_release=None;self.ended_at=None;self.q_end=None;self.next_decision=None
        # arrival_rule LAST_COMMAND_SENT_TRACKING (user decision 2026-12-14 "到位规则取消"): a segment ends at its last
        # command with the arm still closing on it, so the at-end / at-rest guards below (release pose, return
        # start, waits there) use the tracking bound the motion monitor held up to that end (3 deg) instead of 0.5 deg.
        self.arrival_rule=(config or {}).get('arrival_rule')
        self.at_end_rad=MonitorConfig().tracking_rad if self.arrival_rule else AT_START_RAD
        # pressure_heartbeat_rule (user decision 2026-12-14 "吸盘压力读快一点"): the dwell of the pressure rule.
        rule=(config or {}).get('pressure_heartbeat_rule')
        self.dwell_override=None if not rule else float(rule['min_span_s'])
        # segment_chain APPROACH_THEN_CONTACT_QUEUED (user decision 2026-12-14 item 2): the approach and the contact are
        # submitted together, the contact queued behind the approach in the execution process (engine.CHAIN_MODE).
        self.chain=(config or {}).get('segment_chain');self.chained_id=None
        self.record_only=pressure_record_only(config);self.pressure_seen={}
        self.debug_removal=debug_removal(config)
        self.last_gauge_fault=None
    def _dwell(self,prefix):
        """The pressure rule's span: the reviewed {grip,release}_dwell_s, or pressure_heartbeat_rule.min_span_s."""
        return self.config[prefix+'_dwell_s'] if self.dwell_override is None else self.dwell_override
    def _see_pressure(self,pressure,phase):
        """pressure_record_only evidence: the fresh readings of one phase (grip / hold / release), never a decision."""
        seen=self.pressure_seen.setdefault(phase,dict(readings=0,min_kpa=None,max_kpa=None,last_kpa=None,last_received_s=None))
        if pressure is None or pressure['received_s']<=self.vacuum_after_s or pressure['received_s']==seen['last_received_s']:return
        kpa=float(pressure['kpa']);seen['readings']+=1;seen['last_kpa'],seen['last_received_s']=kpa,pressure['received_s']
        if kpa==INVALID_GAUGE_KPA:seen['invalid_readings']=seen.get('invalid_readings',0)+1
        seen['min_kpa']=kpa if seen['min_kpa'] is None else min(seen['min_kpa'],kpa)
        seen['max_kpa']=kpa if seen['max_kpa'] is None else max(seen['max_kpa'],kpa)
    def pressure_evidence(self):
        """What the recorded readings say afterwards (pressure_record_only), or None with the reviewed gate.

        held: a reading at or below grip_below_kpa after the grip valve and none above hold_below_kpa while carrying;
        released: the last reading after the release valve at or above release_above_kpa. None: no heartbeat in the phase."""
        if self.record_only is None:return None
        grip,hold=self.pressure_seen.get('grip') or {},self.pressure_seen.get('hold') or {}
        lows=[x['min_kpa'] for x in (grip,hold) if x.get('readings')]
        held=None if not lows else (min(lows)<=self.config['grip_below_kpa'] and not (hold.get('readings') and hold['max_kpa']>self.config['hold_below_kpa']))
        out=self.pressure_seen.get('release') or {}
        released=None if not out.get('readings') else out['last_kpa']>=self.config['release_above_kpa']
        if grip.get('invalid_readings') or hold.get('invalid_readings'):held=None
        if out.get('invalid_readings'):released=None
        return dict(rule=self.record_only['mode'],held=held,released=released,grip_below_kpa=self.config['grip_below_kpa'],hold_below_kpa=self.config['hold_below_kpa'],
                    release_above_kpa=self.config['release_above_kpa'],**{k:dict(v) for k,v in self.pressure_seen.items()})
    def _read_pressure(self):
        if self.debug_removal:
            self.vacuum.check_shared_board()
        try:
            p=self._rpc('pressure',self.vacuum.pressure)
            if (not p or p.get('source')!='LIVE' or p.get('channel')!='gripper'
                    or p.get('integrity')!='CHECKED_BINARY'
                    or not 0<=self.clock()-p.get('received_s',-1)<=self.config['max_age_s']
                    or not isinstance(p.get('kpa'),(float,int,np.number)) or not np.isfinite(p['kpa'])):
                raise ValueError('REAL_FRESH_GRIPPER_PRESSURE_REQUIRED')
        except ValueError as exc:
            reason=str(exc)
            if not self.debug_removal or reason not in GAUGE_ERRORS:
                raise
            if reason!=self.last_gauge_fault:
                self.record(kind='debug_vacuum_fault',phase=self.state,reason=reason)
                self.last_gauge_fault=reason
            return None
        self.last_gauge_fault=None
        return p

    def _record_only_dwell(self,q,pressure,now,gripping):
        """Valve dwell without a pressure gate: True when the arm may go on."""
        phase='grip' if gripping else 'release';self._see_pressure(pressure,phase)
        fresh=pressure if pressure is not None and pressure['received_s']>self.vacuum_after_s else None
        met=fresh is not None and fresh['kpa']!=INVALID_GAUGE_KPA and (fresh['kpa']<=self.config['grip_below_kpa'] if gripping else fresh['kpa']>=self.config['release_above_kpa'])
        waited=now-self.vacuum_after_s
        if not met and waited<self.record_only[phase+'_dwell_s']:return False
        self.record(kind='pressure_not_gated',phase=phase,cycle_task_id=self.task_id,threshold_met=bool(met),waited_after_valve_s=waited,
                    pressure=fresh,rule=self.record_only,q_actual=q.tolist())
        return True
    def _complete(self,**details):
        """A round that carried (or is taken to have carried) its carton."""
        if self.record_only is not None:
            self.transition('COMPLETE',result=RECORD_ONLY_RESULT,pressure_evidence=self.pressure_evidence(),**details);return
        self.physical_complete=self.physical_io
        self.transition('COMPLETE',result='PHYSICAL_CYCLE_COMPLETE' if self.physical_io else 'FAKE_DEVICE_CYCLE_COMPLETE',**details)
    @property
    def active(self):return self.state not in TERMINAL|{'IDLE','PLAN_READY'}
    def transition(self,state,**details):
        now=self.clock();self.record(kind='stage',previous=self.state,state=state,elapsed_s=now-self.entered,**details)
        self.state=state;self.entered=now;self.stable_since=None;self.last_pressure=None
        if self.on_transition is not None:
            try:self.on_transition(self,state)
            except Exception:pass
    def ready(self,task_id,plan,digest_memo=None):
        with self.lock:
            if self.active or self.vacuum.holding or self.state=='STOP_UNCONFIRMED':raise ValueError('TASK_ACTIVE_OR_LOAD_HELD')
            policy=cycle_structure.from_plan(plan.get('cycle_structure'))
            stages=cycle_structure.stages(policy)
            if plan.get('full_path_validated') is not True or len(plan.get('segments',[]))!=len(stages):raise ValueError('FULL_PATH_REQUIRED')
            if [s['stage'] for s in plan['segments']]!=list(stages):raise ValueError('INVALID_STAGE_CHAIN')
            end=lambda k:np.asarray(plan['segments'][k]['package']['prepared']['points'][-1]['q'])
            # An approach planned again from the actual joints (batch recheck, task 2026-12-03 6d)
            # keeps the round's return: it is checked against the originally planned start.
            q_round=np.asarray((plan.get('approach_replanned') or {}).get('q_planned_start',plan['q_start']),float)
            # The loaded segment ending at the release: transfer, or detach_transfer (loaded_motion).
            loaded=cycle_structure.release_index(stages)
            # release_pose TOOL_DOWN_SAME_POSITION (user decision 2026-11-26):
            # the four-segment loaded return ends at the planned q_release; the
            # carton is released there and the round ends there.
            down=plan.get('release_pose') if policy is None else None
            if down is not None:
                from .release_pose import policy as release_policy
                release_policy(dict(release_pose={k:down.get(k) for k in ('mode','basis')}))
                if plan.get('q_release') is None or np.max(abs(np.asarray(plan['q_release'])-np.asarray(down['q_release'])))>1e-12:
                    raise ValueError('RELEASE_POSE_Q_RELEASE_MISMATCH')
                if not ((down.get('evidence') or {}).get('check') or {}).get('valid'):raise ValueError('RELEASE_POSE_FK_NOT_VERIFIED')
                if np.max(abs(end(-1)-np.asarray(plan['q_release'])))>1e-7:raise ValueError('RETURN_NOT_Q_RELEASE')
            elif cycle_structure.returns_to_observation(policy):
                # return_to OBSERVATION_START_KEEP_J1: the round ends at the
                # observation arm with q_start's J1 (re-derived here).
                spec=plan.get('observation_return') or {}
                if spec.get('observation_start_q_deg') is None or plan.get('q_return') is None:raise ValueError('OBSERVATION_RETURN_NOT_RECORDED')
                q_j1=q_round
                if spec.get('j1_rad') is not None:
                    # A carton planned from the previous release pose (batch next_carton_start
                    # RELEASE_POSE_DIRECT, 2026-12-09) returns with the batch head's J1 (recorded).
                    if spec.get('j1_rule')!=cycle_structure.BATCH_HEAD_J1_RULE:raise ValueError('OBSERVATION_RETURN_J1_RULE_UNKNOWN')
                    q_j1=np.array(q_round,float).copy();q_j1[0]=float(spec['j1_rad'])
                expected=cycle_structure.observation_return(q_j1,spec['observation_start_q_deg'])
                if np.max(abs(np.asarray(plan['q_return'],float)-expected))>1e-9:raise ValueError('Q_RETURN_NOT_OBSERVATION_ARM_WITH_START_J1')
                if np.max(abs(end(-1)-expected))>1e-7:raise ValueError('RETURN_NOT_Q_RETURN')
            elif np.max(abs(end(-1)-q_round))>1e-7:raise ValueError('RETURN_NOT_Q_START')
            q_release=None
            if policy is not None and cycle_structure.release_from_pose(policy):
                # OBSERVATION_RELEASE_SEPARATE: R is the planned tool-down release
                # (release_pose record, FK-checked), not derived from q_start.
                rp=plan.get('release_pose') or {}
                from .release_pose import policy as release_policy
                release_policy(dict(release_pose={k:rp.get(k) for k in ('mode','basis')}))
                if plan.get('q_release') is None or rp.get('q_release') is None or np.max(abs(np.asarray(plan['q_release'])-np.asarray(rp['q_release'])))>1e-12:
                    raise ValueError('RELEASE_POSE_Q_RELEASE_MISMATCH')
                if not ((rp.get('evidence') or {}).get('check') or {}).get('valid'):raise ValueError('RELEASE_POSE_FK_NOT_VERIFIED')
                q_release=np.asarray(plan['q_release'],float)
                if np.max(abs(end(loaded)-q_release))>1e-7:raise ValueError('TRANSFER_NOT_AT_Q_RELEASE')
                for k in range(len(stages)-1):
                    nxt=np.asarray(plan['segments'][k+1]['package']['prepared']['points'][0]['q'])
                    if np.max(abs(end(k)-nxt))>1e-7:raise ValueError('SEGMENT_CHAIN_DISCONTINUOUS')
            elif policy is not None:
                q_release=cycle_structure.release_q(policy,q_round)
                if plan.get('q_release') is None or np.max(abs(np.asarray(plan['q_release'])-q_release))>1e-7:raise ValueError('Q_RELEASE_NOT_DERIVED_FROM_Q_START')
                if np.max(abs(end(loaded)-q_release))>1e-7:raise ValueError('TRANSFER_NOT_AT_Q_RELEASE')
                for k in range(len(stages)-1):
                    nxt=np.asarray(plan['segments'][k+1]['package']['prepared']['points'][0]['q'])
                    if np.max(abs(end(k)-nxt))>1e-7:raise ValueError('SEGMENT_CHAIN_DISCONTINUOUS')
            self.movements=cycle_structure.movements(policy);self.q_release=q_release;self.release_confirmed=False
            self.release_segment=loaded;self.release_pose_wait=None
            self.legacy_release=None if down is None else np.asarray(plan['q_release'],float)
            # structured_plan_digest: the plan names its digest method; the method
            # read here is the one start() uses again (never re-read from the plan).
            self.plan_digest=plan_digest_function(plan.get('plan_digest_method'))
            # digest_memo (2026-11-23): the issuing side may reuse the subtree digests of
            # the packages just registered; start() always re-reads the whole plan.
            memo=digest_memo if plan.get('plan_digest_method')=='CANONICAL_TREE_SHA256' else None
            self.task_id=task_id;self.plan=plan;self.plan_hash=self.plan_digest(plan) if memo is None else self.plan_digest(plan,memo)
            self.physical_complete=False;self.grip_failed=False;self.grip_failure_evidence=None
            self.stop_requested.clear();self.hardware_motion='NOT_STARTED'
            self.release_attempted=False;self.release_sent=False
            self.gate_index=None;self.release_s=None
            self.ended_at=None;self.q_end=None;self.next_decision=None;self.chained_id=None
            self.transition('PLAN_READY')
    def start(self):
        with self.lock:
            if self.state!='PLAN_READY':raise ValueError('PLAN_NOT_READY_OR_TASK_ACTIVE')
            if self.plan_digest(self.plan)!=self.plan_hash:raise ValueError('PLAN_CHANGED')
            # A plan whose early segments assume the previous drop still occupied
            # (receiver_drop_assumption) runs only behind the receiver gate.
            if self.plan.get('receiver_drop_assumption') and self.transfer_gate is None:raise ValueError('RECEIVER_GATE_REQUIRED')
            q=validate_robot(self._rpc('snapshot',self.robot.snapshot),self.clock())
            start_error=float(np.rad2deg(np.max(abs(q-self.plan['q_start']))))
            policy=self.plan.get('start_joint_check') or dict(enabled=True)
            tolerance,hard_cap=start_limits(policy)
            self.record(kind='start_joint_check',q_live=q.tolist(),q_start=list(self.plan['q_start']),
                        max_difference_deg=start_error,limit_deg=float(np.rad2deg(tolerance)) if policy['enabled'] else None,policy=policy)
            if start_error>np.rad2deg(hard_cap):
                self.transition('FAILED',reason='START_CHANGED_REPLAN_REQUIRED');raise ValueError('START_CHANGED_REPLAN_REQUIRED')
            if policy['enabled'] and start_error>np.rad2deg(tolerance):
                self.transition('FAILED',reason='START_CHANGED_REPLAN');raise ValueError('START_CHANGED_REPLAN')
            if self.dry_run is None:
                opts={'debug':True} if self.debug_removal else {}
                self.vacuum.claim(self.task_id,self.record,lambda r:self.stop(r),**opts)
            else:self.record(kind='dry_run_no_vacuum',policy=self.dry_run,vacuum_claimed=False,valve_commands='NONE',pressure_gates='NOT_APPLIED')
            self.cancelled=False;self.reason=''
            try:self._motion(0)
            except Exception as e:self.stop(str(e));raise
    def _motion(self,index):
        ticket=self.robot.submission_ticket()
        if self.state=='STOPPING' or self.stop_requested.is_set():raise ValueError('STOPPING')
        self.transition(self.movements[index])
        chain=(self.chain is not None and index==0 and len(self.movements)>1 and self.movements[0]=='APPROACH'
               and self.movements[1]=='CONTACT' and hasattr(self.robot,'submit_chain'))
        try:
            with timing.span('cycle.submit',segment=index):
                if chain:
                    self.motion_id,self.chained_id=self.robot.submit_chain(self.plan['segments'][0]['package'],
                                                                           self.plan['segments'][1]['package'],cancel_ticket=ticket)
                else:self.motion_id=self.robot.submit(self.plan['segments'][index]['package'],cancel_ticket=ticket)
        except SubmissionRejected as e:
            self.record(kind='motion_rejected_before_start',cycle_task_id=self.task_id,segment=index,
                        reason=str(e),segment_motion='NOT_STARTED')
            if index==0:
                # The first segment was refused before acceptance: this cycle sent
                # no point and wrote no valve, so no stop is awaiting feedback.
                # Later segments still prove stationarity through STOPPING.
                self.stop_requested.set();self.vacuum.inhibit();self.vacuum.unclaim()
                self.reason=str(e);self.transition('FAILED',reason=self.reason,hardware_motion='NOT_STARTED',
                                                   valve_commands_sent=False,stop_feedback_required=False)
            raise
        self.hardware_motion='SUBMITTED'
        self.record(kind='motion_task',cycle_task_id=self.task_id,motion_task_id=self.motion_id,segment=index)
        if chain:self.record(kind='motion_task_queued',cycle_task_id=self.task_id,motion_task_id=self.chained_id,segment=1,
                             rule=self.chain['mode'],basis=self.chain['basis'])
    def _advance(self,index):
        """Submit segment ``index``; the transfer waits for the receiver gate first (decision L)."""
        if self.transfer_gate is not None and self.movements[index] in GATED_MOVEMENTS:
            remaining=float(self.transfer_gate['remaining_s']())
            if remaining>0:
                self.gate_index=index
                self.transition(WAIT_RECEIVER,next_segment=index,remaining_s=remaining,gate=self.transfer_gate.get('evidence'))
                return
            self.record(kind='receiver_gate_open',next_segment=index,remaining_s=remaining,waited_s=0.,gate=self.transfer_gate.get('evidence'))
        self._motion(index)
    def gate_remaining_s(self):
        if self.state!=WAIT_RECEIVER or self.transfer_gate is None:return None
        return max(0.,float(self.transfer_gate['remaining_s']()))
    def end_q(self):
        """Where the planned round ends: the observation arm (return_to), the
        tool-down release of the four-segment cycle, or q_start."""
        plan=self.plan or {}
        if self.ended_at==WITHDRAW_END:return np.asarray(self.q_end,float)
        if self.ended_at==DIRECT_END:return np.asarray(self.q_release,float)   # the arm stays at the release pose
        if plan.get('q_return') is not None:return np.asarray(plan['q_return'],float)
        if self.q_release is None and getattr(self,'legacy_release',None) is not None:return self.legacy_release
        return np.asarray((plan.get('approach_replanned') or {}).get('q_planned_start',plan['q_start']),float)
    def release_q(self):
        if self.q_release is not None:return self.q_release
        down=getattr(self,'legacy_release',None)
        return (self.plan.get('approach_replanned') or {}).get('q_planned_start',self.plan['q_start']) if down is None else down
    def stop(self,reason='OPERATOR_SOFTWARE_STOP',cancelled=False):
        # Signal first, without waiting for a status RPC or the coordinator lock.
        self.stop_requested.set();self.vacuum.inhibit();self.robot.request_stop()
        with self.lock:
            if self.state in TERMINAL or self.state=='STOPPING':return
            if self.state in {'IDLE','PLAN_READY'}:
                self.cancelled=cancelled;self.reason=reason;self.transition('CANCELLED' if cancelled else 'FAILED',reason=reason);return
            self.cancelled=cancelled;self.reason=reason;self.transition('STOPPING',reason=reason,load_may_be_held=self.vacuum.holding,
                valve_state_not_changed_by_stop=True,automatic_release_sent=False,
                cycle_release_command_attempted=self.release_attempted,cycle_release_command_sent=self.release_sent)
    def _rpc(self,name,call):
        """Measurement only: time one supervisor call; identical call when disabled."""
        if not timing.ENABLED:return call()
        self._tick_rpcs=getattr(self,'_tick_rpcs',0)+1
        with timing.aggregated('cycle.rpc',name):return call()
    def _released(self,q,pressure):
        """After the release rule (the reviewed pressure rule, or the pressure_record_only dwell)."""
        assumed=self.record_only is not None
        if self.q_release is not None:
            # Separate cycle: the carton is released at q_release;
            # withdraw and return empty before the round completes.
            self.vacuum.unclaim(released=True);self.release_confirmed=True;self.release_s=self.clock()
            self.record(kind='release_assumed_at_release_pose' if assumed else 'release_confirmed_at_release_pose',cycle_task_id=self.task_id,
                        release_pressure=pressure,q_actual=q.tolist())
            if self.after_release is not None and self.movements[self.release_segment+1]=='RETURN_EMPTY':
                # 2026-12-09: empty at rest here until the job decides (direct to the next carton or the return).
                self.transition(WAIT_NEXT,next_segment=self.release_segment+1,grip_failed=self.grip_failed);return
            self._motion(self.release_segment+1)
        else:
            self.vacuum.unclaim(released=True);self.release_s=self.clock()
            if self.grip_failed:
                self.transition('COMPLETE',result=GRIP_FAILED_RESULT,release_pressure=pressure,grip_failure=self.grip_failure_evidence);return
            self._complete(release_pressure=pressure)
    def refresh_stop_confirmation(self):
        """Reconcile a terminal stop with fresh controller feedback; never resume."""
        if self.state != 'STOP_UNCONFIRMED':
            return False
        try:
            status = self._rpc('feedback', self.robot.feedback)
            sample = self._rpc('snapshot', self.robot.snapshot)
            validate_robot(sample, self.clock())
            velocity = np.asarray(sample.get('velocity'), float)
            if (status.get('task_id') != (self.last_feedback or {}).get('task_id')
                    or not status.get('task_id') or not status.get('stop_confirmed')
                    or status.get('state') not in {'FAILED', 'CANCELLED'}
                    or velocity.shape != (6,) or not np.isfinite(velocity).all()
                    or np.max(abs(velocity)) > np.deg2rad(.5)):
                return False
        except Exception:
            return False
        self.last_feedback = status
        self.vacuum.unclaim()
        self.transition('CANCELLED' if self.cancelled else 'FAILED',
                        reason=self.reason, stop_confirmed=True,
                        recovery='FRESH_HEALTHY_CONTROLLER_CONFIRMED_STOP',
                        sample=sample)
        return True

    def tick(self):
        if not timing.ENABLED:return self._tick()
        # Fixed-size aggregates only: a 50 Hz tick must not grow retained state.
        state=self.state;self._tick_rpcs=0;start=timing.now()
        try:return self._tick()
        finally:
            timing.aggregate('cycle.tick',state,timing.now()-start)
            timing.aggregate('cycle.rpc_per_tick',state,float(self._tick_rpcs))
    def _tick(self):
        if self.state in TERMINAL|{'IDLE','PLAN_READY'}:return
        now=self.clock()
        try:
            status=self._rpc('feedback',self.robot.feedback);self.last_feedback=status
            self.record(kind='robot_status',feedback=status)
            if self.state=='STOPPING':
                # A previous arrival confirmation also proves a stationary arm
                # during vacuum dwell; it is rechecked against current real q.
                sample=self._rpc('snapshot',self.robot.snapshot);now=self.clock();q=validate_robot(sample,now)
                stopped=status.get('stop_confirmed') or (status.get('arrival_confirmed') and np.max(abs(np.asarray(sample['velocity'])))<=np.deg2rad(.5))
                if stopped:
                    self.vacuum.unclaim();self.transition('CANCELLED' if self.cancelled else 'FAILED',reason=self.reason,stop_confirmed=True)
                elif status.get('state')=='STOP_UNCONFIRMED' or now-self.entered>2.:
                    self.transition('STOP_UNCONFIRMED',reason=self.reason,stop_confirmed=False)
                return
            sample=self._rpc('snapshot',self.robot.snapshot);now=self.clock();q=validate_robot(sample,now)
            pressure=None if self.dry_run else self._read_pressure()
            now=self.clock()
            if self.stop_requested.is_set():return
            if status['state'] in {'FAILED','CANCELLED','STOP_UNCONFIRMED'}:raise ValueError('ROBOT_'+status['state']+':'+str(status.get('reason')))
            if self.rest_samples is not None and self.release_s is not None:self.rest_samples.append(dict(sample))
            if self.record_only is not None:
                if self.state in LOADED_MOVEMENTS or self.state==WAIT_RECEIVER:self._see_pressure(pressure,'hold')
                elif self.release_sent and self.state!='RELEASE':self._see_pressure(pressure,'release')
            elif (pressure is not None and (self.state in LOADED_MOVEMENTS or (self.state==WAIT_RECEIVER and self.vacuum.monitor_holding))
                    and pressure['kpa']>self.config['hold_below_kpa'] and not self.grip_failed):raise ValueError('GRIPPER_PRESSURE_LOST')
            if self.state in ALL_MOVEMENTS:
                if self.state=='APPROACH' and self.chained_id is not None and status.get('task_id')==self.chained_id:
                    # segment_chain: the execution process went on with the queued contact at the approach's last command.
                    self.motion_id,self.chained_id=self.chained_id,None
                    self.transition('CONTACT',chained=True,motion_task_id=self.motion_id)
                if status.get('task_id')!=self.motion_id:raise ValueError('ROBOT_TASK_ID_CHANGED')
                if status.get('state')!='SUCCEEDED' or not status.get('arrival_confirmed'):return
                if self.state=='APPROACH':self._motion(1)
                elif self.state=='CONTACT':
                    self.contact_check(q,self.plan)
                    if self.dry_run:
                        self.record(kind='dry_run_vacuum_skipped',phase='grip',q_actual=q.tolist());self._advance(2)
                    else:
                        self.transition('ESTABLISH_VACUUM');self.vacuum.establish(self.task_id)
                        self.vacuum_after_s=self.clock()
                elif self.state=='WITHDRAW_EMPTY' and self.after_withdraw is not None and (
                        not self.physical_io or getattr(self,'field_rolling',False)):
                    end=self.plan['segments'][self.release_segment+1]['package']['prepared']['points'][-1]['q']
                    if not self.release_confirmed or self.vacuum.holding or np.max(abs(q-end))>self.at_end_rad:
                        raise ValueError('WITHDRAW_END_NOT_CONFIRMED')
                    self.transition(WAIT_NEXT,next_segment=self.release_segment+2,after_withdraw=True)
                elif self.state in ('DETACH','WITHDRAW_EMPTY'):self._advance(self.movements.index(self.state)+1)
                elif self.state=='RETURN_EMPTY':
                    # Separate cycle: back at the start (or the observation arm,
                    # return_to) after a confirmed release.
                    if np.max(abs(q-self.end_q()))>self.at_end_rad:raise ValueError('RETURN_START_NOT_CONFIRMED')
                    if not self.release_confirmed:raise ValueError('RELEASE_NOT_CONFIRMED_BEFORE_RETURN')
                    if self.dry_run:self.transition('COMPLETE',result=DRY_RUN_RESULT,q_returned=q.tolist());return
                    if self.grip_failed:
                        self.transition('COMPLETE',result=GRIP_FAILED_RESULT,q_returned=q.tolist(),grip_failure=self.grip_failure_evidence);return
                    self._complete(q_returned=q.tolist())
                else:
                    if np.max(abs(q-self.release_q()))>self.at_end_rad:
                        raise ValueError('RETURN_START_NOT_CONFIRMED' if self.q_release is None else 'RELEASE_POSE_NOT_CONFIRMED')
                    # LAST_COMMAND_SENT_TRACKING permits a trailing arm. Keep monitoring
                    # feedback, pressure and stops on every tick until the release FK passes.
                    if self.release_pose_wait is not None and now-self.release_pose_wait>=self.config['release_timeout_s']:
                        raise ValueError('RELEASE_POSE_FEEDBACK_TIMEOUT')
                    try:
                        self.release_check(q,self.plan)
                    except ReleasePosePending as exc:
                        if self.release_pose_wait is None:
                            self.release_pose_wait=now
                            self.record(kind='waiting_for_release_pose',reason=str(exc),q_actual=q.tolist())
                        return
                    if self.stop_requested.is_set():return
                    if self.dry_run:
                        self.record(kind='dry_run_vacuum_skipped',phase='release',q_actual=q.tolist())
                        if self.q_release is not None:self.release_confirmed=True;self._motion(self.release_segment+1)
                        else:self.transition('COMPLETE',result=DRY_RUN_RESULT,q_returned=q.tolist())
                        return
                    self.transition('RELEASE');self.release_attempted=True
                    self.release_sent=self.vacuum.release(self.task_id) is not False
                    if not self.release_sent and not self.debug_removal:
                        raise RuntimeError('VACUUM_RELEASE_WRITE_FAILED')
                    self.record(kind='cycle_release_command_sent' if self.release_sent else 'debug_release_write_failed',
                                cycle_task_id=self.task_id,q_actual=q.tolist())
                    self.vacuum_after_s=self.clock()
            elif self.state==WAIT_RECEIVER:
                # At rest at the previous segment's end until the receiver gate opens.
                end=np.asarray(self.plan['segments'][self.gate_index-1]['package']['prepared']['points'][-1]['q'],float)
                if np.max(abs(q-end))>self.at_end_rad:raise ValueError('ROBOT_MOVED_WHILE_WAITING_FOR_RECEIVER')
                remaining=float(self.transfer_gate['remaining_s']())
                if remaining>0:return
                self.record(kind='receiver_gate_open',next_segment=self.gate_index,remaining_s=remaining,
                            waited_s=now-self.entered,gate=self.transfer_gate.get('evidence'))
                self._motion(self.gate_index)
            elif self.state==WAIT_NEXT:
                # Empty, valve released and confirmed, at rest at the release pose (2026-12-09).
                withdrew=self.movements[self.release_segment+1]=='WITHDRAW_EMPTY'
                expected=(self.plan['segments'][self.release_segment+1]['package']['prepared']['points'][-1]['q']
                          if withdrew else self.release_q())
                if np.max(abs(q-expected))>self.at_end_rad:raise ValueError('ROBOT_MOVED_WHILE_WAITING_AT_RELEASE')
                if self.vacuum.holding or not self.release_confirmed:raise ValueError('RELEASE_NOT_CONFIRMED')
                decide=self.after_withdraw if withdrew else self.after_release
                try:decision=dict(decide(self,q) or {})
                except Exception as e:
                    # A stale scene, height, authorization or pressure signal can
                    # invalidate BOTH choices. Only an explicit RETURN is safe here.
                    if getattr(self,'guarded_layer_link',False):raise
                    decision=dict(action='RETURN',reason=f'DECISION_ERROR:{type(e).__name__}:{e}'[:300])
                action=decision.get('action')
                if action not in NEXT_ACTIONS:decision=dict(decision,action='RETURN',reason='DECISION_INVALID:'+str(action));action='RETURN'
                if action=='DIRECT' and self.grip_failed:decision=dict(decision,action='RETURN',reason='GRIP_FAILED_ALWAYS_RETURNS');action='RETURN'
                if action=='WAIT':return
                self.next_decision=dict(decision,waited_s=now-self.entered,q_actual=q.tolist())
                if action=='DIRECT':
                    self.ended_at=WITHDRAW_END if withdrew else DIRECT_END;self.q_end=q.copy()
                    self._complete(ended_at=self.ended_at,q_ended=q.tolist(),next_carton=self.next_decision)
                    return
                self.record(kind='next_carton_start_decision',cycle_task_id=self.task_id,**self.next_decision)
                self._motion(self.release_segment+(2 if withdrew else 1))
            elif self.state=='GRIP_FAILED_RELEASE':
                # Grip not confirmed (record-and-continue): the release rule must
                # hold at the contact pose before anything moves.
                self.contact_check(q,self.plan)
                if now-self.entered>self.config['release_timeout_s']:raise ValueError('GRIP_FAILED_RELEASE_PRESSURE_TIMEOUT')
                if pressure['received_s']<=self.vacuum_after_s or pressure['received_s']==self.last_pressure:return
                self.last_pressure=pressure['received_s']
                if pressure['kpa']<self.config['release_above_kpa']:self.stable_since=None;return
                if self.stable_since is None:self.stable_since=pressure['received_s']
                if pressure['received_s']-self.stable_since>=self._dwell('release'):
                    with getattr(self.vacuum,'lock',None) or nullcontext():self.vacuum.holding=False
                    self.grip_failure_evidence=dict(self.grip_failure_evidence or {},release_pressure=pressure,
                                                    release_first_qualifying_s=self.stable_since)
                    self.record(kind='grip_failed_release_confirmed',cycle_task_id=self.task_id,release_pressure=pressure,
                                q_actual=q.tolist(),continues_with='DETACH_EMPTY_TOOL_NOTHING_CARRIED')
                    self._advance(2)
            elif self.state in {'ESTABLISH_VACUUM','RELEASE'}:
                gripping=self.state=='ESTABLISH_VACUUM';prefix='grip' if gripping else 'release'
                if gripping:self.contact_check(q,self.plan)
                elif np.max(abs(q-self.release_q()))>self.at_end_rad:raise ValueError('ROBOT_MOVED_DURING_RELEASE')
                if self.record_only is not None:
                    if not self._record_only_dwell(q,pressure,now,gripping):return
                    if gripping:self.transition(ASSUMED_STATE,pressure=pressure,rule=self.record_only['mode']);self._advance(2)
                    else:self._released(q,pressure)
                    return
                if now-self.entered>self.config[prefix+'_timeout_s']:
                    if gripping and self.grip_failure is not None:
                        last=pressure if pressure['received_s']>self.vacuum_after_s else None
                        self.grip_failed=True
                        self.grip_failure_evidence=dict(reason='GRIP_PRESSURE_TIMEOUT',policy=self.grip_failure,
                                                        last_pressure=last,grip_below_kpa=self.config['grip_below_kpa'],
                                                        timeout_s=self.config['grip_timeout_s'],q_actual=q.tolist())
                        self.record(kind='grip_failure_recorded',cycle_task_id=self.task_id,**self.grip_failure_evidence)
                        self.transition('GRIP_FAILED_RELEASE',reason='GRIP_PRESSURE_TIMEOUT_RECORDED_NOT_STOPPED')
                        self.vacuum.release(self.task_id)
                        self.record(kind='grip_failed_release_command_sent',cycle_task_id=self.task_id,q_actual=q.tolist())
                        self.vacuum_after_s=self.clock();return
                    raise ValueError(prefix.upper()+'_PRESSURE_TIMEOUT')
                if pressure['received_s']<=self.vacuum_after_s or pressure['received_s']==self.last_pressure:return
                self.last_pressure=pressure['received_s']
                met=pressure['kpa']<=self.config['grip_below_kpa'] if gripping else pressure['kpa']>=self.config['release_above_kpa']
                if not met:self.stable_since=None;return
                if self.stable_since is None:self.stable_since=pressure['received_s']
                if pressure['received_s']-self.stable_since>=self._dwell(prefix):
                    self.record(kind='pressure_rule_satisfied',phase=prefix,valve_completed_s=self.vacuum_after_s,
                                first_qualifying_s=self.stable_since,pressure_received_s=pressure['received_s'],
                                rule_dwell_s=self._dwell(prefix),
                                **({} if self.dwell_override is None else dict(pressure_heartbeat_rule=self.config['pressure_heartbeat_rule'])))
                    if gripping:
                        self.transition('ATTACHMENT_CONFIRMED',pressure=pressure)
                        self.vacuum.monitor_holding=True;self._advance(2)
                    else:self._released(q,pressure)
        except Exception as e:
            if self.state=='STOPPING':
                if now-self.entered>2.:self.transition('STOP_UNCONFIRMED',reason=str(e),stop_confirmed=False)
            else:self.stop(str(e))
    def status(self):
        return dict(task_id=self.task_id,state=self.state,reason=self.reason,holding=self.vacuum.holding,
                    dry_run_no_vacuum=None if self.dry_run is None else self.dry_run['mode'],
                    grip_failed=self.grip_failed,grip_failure_policy=None if self.grip_failure is None else self.grip_failure['mode'],
                    hardware_motion=self.hardware_motion,cycle_release_command_attempted=self.release_attempted,
                    cycle_structure=((self.plan or {}).get('cycle_structure') or {}).get('mode'),
                    release_confirmed=self.release_confirmed,release_confirmed_monotonic_s=self.release_s,
                    **({} if self.record_only is None else dict(pressure_evidence=self.pressure_evidence())),
                    receiver_gate_remaining_s=self.gate_remaining_s(),
                    **({} if self.after_release is None and self.after_withdraw is None and self.ended_at is None else
                       dict(ended_at=self.ended_at,next_carton=self.next_decision)),
                    cycle_release_command_sent=self.release_sent,
                    **({'debug_external_removal':True} if self.debug_removal else {}),
                    physical_result='PHYSICAL_CYCLE_COMPLETE' if self.physical_complete else 'NOT_COMPLETE',
                    receiver_qualification=(self.plan or {}).get('release',{}).get('status'),support_confirmed=False,
                    robot=self.last_feedback,stage_elapsed_s=self.clock()-self.entered)
