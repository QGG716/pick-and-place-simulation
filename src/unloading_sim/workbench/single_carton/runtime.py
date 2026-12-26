"""Task-bound observation, native planning, pre-execution recheck and records."""
from dataclasses import asdict
from pathlib import Path
from queue import SimpleQueue,Empty
from types import SimpleNamespace
import json
import threading
import time
import uuid
import numpy as np
from .config import issues,pre_execute_visual_recheck,execution_lock,start_joint_check,plan_validity,observation_mode,scene_build
from .cycle import Cycle,TERMINAL
from .geometry import candidate_contact_check,contact_candidates,seal_check
from .size_policy import neighbor_depth_bound,size_policy,mark_incomplete_scene,NO_PRIOR_POLICIES
from .perception import make_detector,freeze,reconstruct,unchanged,target_unchanged,same_session_start_and_camera
from .memory_guard import MemoryAvailableLow
from .. import timing


class Journal:
    def __init__(self,folder,task_id):
        self.folder=folder;self.task_id=task_id;self.events=SimpleQueue();self.error=None
        self.post_lock=threading.Lock();self.closed=False
        self.thread=threading.Thread(target=self._write,daemon=True,name='single-carton-records');self.thread.start()
    def __call__(self,**event):
        self.events.put(dict(task_id=self.task_id,host_monotonic_s=time.monotonic(),host_utc_ns=time.time_ns(),**event))
    def _write(self):
        try:
            with (self.folder/'events.jsonl').open('a',buffering=1) as f:
                while True:
                    event=self.events.get()
                    if event is None:break
                    if isinstance(event,threading.Event):
                        f.flush();event.set();continue
                    if callable(event):event();continue
                    f.write(json.dumps(event,allow_nan=False)+'\n')
        except Exception as e:
            with self.post_lock:self.error=str(e)
            # Accepted writes must finish with an observable error if the
            # journal dies before dispatching them, rather than wait forever.
            while True:
                try:pending=self.events.get_nowait()
                except Empty:break
                if isinstance(pending,timing.WriteReceipt):pending.fail(ValueError('TASK_RECORD_UNAVAILABLE:'+self.error))
    def defer(self,write):
        # Only queue operations hold this lock. Never wait for disk IO or
        # start a thread on a planning caller that has exhausted its budget.
        with self.post_lock:
            if self.closed or self.error or not self.thread.is_alive():
                raise ValueError('TASK_RECORD_UNAVAILABLE:'+str(self.error))
            self.events.put(write)
    def flush(self,timeout=120,cancelled=lambda:False):
        done=threading.Event();self.events.put(done);end=time.monotonic()+timeout
        while True:
            if cancelled():raise ValueError('CANCELLED')
            if self.error or not self.thread.is_alive():raise ValueError('TASK_RECORD_UNAVAILABLE:'+str(self.error))
            if done.is_set():return
            left=end-time.monotonic()
            if left<=0:raise ValueError('TASK_RECORD_FLUSH_TIMEOUT')
            done.wait(min(.01,left))
    def close(self):
        with self.post_lock:
            if not self.closed:self.closed=True;self.events.put(None)
        self.thread.join(2)


def flush_task_records(manager):
    """One startup barrier covers observation, planning and task journal writes."""
    try:
        for writer in (getattr(manager,'evidence',None),getattr(manager.planner,'evidence',None),manager.journal):
            if writer is not None:writer.flush(timeout=120,cancelled=manager.stop_event.is_set)
    except Exception as error:
        raise ValueError('TASK_RECORD_UNAVAILABLE_NO_MOTION:'+str(error)) from error


def actual_lip_policy(config):
    """``actual_contact_lip_penetration`` (user decision 2026-11-30 "只记录不拒绝"): REJECT or RECORD_ONLY."""
    value=(config or {}).get('actual_contact_lip_penetration') or {}
    return value.get('mode','REJECT')


def actual_contact_decision(tcp,candidate,config):
    """Measured contact FK check (seal coverage + permitted-lip penetration).

    RECORD_ONLY (code default, user decision 2026-11-30 "只记录不拒绝"; field
    c409f612: the edge lip reached 0.48 mm past the face plane after a 0.3 mm /
    0.1 deg static arrival offset, the sealing cups were valid): the lip result
    is recorded and no longer decides; the seal coverage, gap and normal of the
    sealing cups still decide, followed by the unchanged pressure gate. REJECT
    keeps the previous combined decision. Planning keeps the 0.4 mm guard.
    """
    face=candidate['face']
    seal=seal_check(tcp,face,candidate['rings_tcp'],candidate['suction_normal_tcp'])
    check=candidate_contact_check(tcp,candidate,seal=seal)
    mode=actual_lip_policy(config)
    lip=check['terminal_lip_contact']
    lip['policy']=mode
    if mode=='RECORD_ONLY':
        lip['decides']=False
        lip['record']='RECORD_ONLY_NOT_A_DECISION'+('' if lip['valid'] else '_BEYOND_0_4_MM_GUARD')
        check['seal_valid']=bool(seal['valid']);check['valid']=bool(seal['valid'])
    else:
        lip['decides']=True;check['seal_valid']=bool(seal['valid'])
    # actual_contact_seal (user decision 2026-12-01 "按建议改": "接触位密封检查
    # （0.4 mm）改为只记录、不停机"; field ca7aee32 stopped at a 0.435 mm FK gap
    # while the cups were deliberately pressed 10 mm into the measured face):
    # RECORD_ONLY records the seal result and no longer decides; the pressure
    # gate and grip_failure_policy follow. Field configuration only (a check
    # disablement is never a code default); planning keeps every seal rule.
    seal_mode=actual_seal_policy(config)
    check['seal_policy']=seal_mode
    if seal_mode=='RECORD_ONLY':
        check['seal_decides']=False
        check['seal_record']='RECORD_ONLY_NOT_A_DECISION'+('' if seal['valid'] else '_SEAL_RULE_NOT_MET')
        check['valid']=True if mode=='RECORD_ONLY' else bool(lip['valid'])
    return check


def actual_seal_policy(config):
    """``actual_contact_seal`` (user decision 2026-12-01): REJECT (absent) or RECORD_ONLY."""
    value=(config or {}).get('actual_contact_seal') or {}
    return value.get('mode','REJECT')

REJECTED_CONTACT_FILE='rejected-contact-evidence.json'


def rejected_contact_after_plan_ready(config):
    """rejected_contact_evidence (task 2026-12-03 step 4e; absent = JOINED_BEFORE_SCENE, unchanged)."""
    value=(config or {}).get('rejected_contact_evidence')
    if value is None:return False
    if not isinstance(value,dict) or value.get('mode') not in ('JOINED_BEFORE_SCENE','AFTER_PLAN_READY_FILE'):
        raise ValueError('REJECTED_CONTACT_EVIDENCE_INVALID: JOINED_BEFORE_SCENE|AFTER_PLAN_READY_FILE')
    if value['mode']=='JOINED_BEFORE_SCENE':return False
    if not str(value.get('basis','')).strip():raise ValueError('REJECTED_CONTACT_EVIDENCE_BASIS_REQUIRED')
    return True


REJECTED_CONTACT_WRITERS=('UI_THREAD','CHILD_PROCESS')


def rejected_contact_writer(config):
    """rejected_contact_evidence.writer (round 3 task 3.2; absent = UI_THREAD, unchanged). CHILD_PROCESS:
    after PLAN_READY one child of the rejected-contact pool computes every face and writes the file;
    the UI process only hands the faces over (no wait, no records, no JSON here). Never a decision."""
    value=((config or {}).get('rejected_contact_evidence') or {}).get('writer')
    if value is None:return 'UI_THREAD'
    if not isinstance(value,dict) or value.get('mode') not in REJECTED_CONTACT_WRITERS:
        raise ValueError('REJECTED_CONTACT_EVIDENCE_WRITER_INVALID: '+'|'.join(REJECTED_CONTACT_WRITERS))
    if value['mode']=='CHILD_PROCESS':
        if not str(value.get('basis','')).strip():raise ValueError('REJECTED_CONTACT_EVIDENCE_WRITER_BASIS_REQUIRED')
        if not rejected_contact_after_plan_ready(config):raise ValueError('REJECTED_CONTACT_EVIDENCE_WRITER_CHILD_NEEDS_AFTER_PLAN_READY_FILE')
        if int((config or {}).get('rejected_contact_check_processes') or 0)<=0:
            raise ValueError('REJECTED_CONTACT_EVIDENCE_WRITER_CHILD_NEEDS_REJECTED_CONTACT_CHECK_PROCESSES')
    return value['mode']


def live_inference_paused(config):
    """live_inference_during_cycle (task 2026-12-03 step 4a; absent = RUNNING, unchanged)."""
    value=(config or {}).get('live_inference_during_cycle')
    if value is None:return False
    if not isinstance(value,dict) or value.get('mode') not in ('RUNNING','PAUSED'):raise ValueError('LIVE_INFERENCE_DURING_CYCLE_INVALID: RUNNING|PAUSED')
    if value['mode']=='RUNNING':return False
    if not str(value.get('basis','')).strip():raise ValueError('LIVE_INFERENCE_DURING_CYCLE_BASIS_REQUIRED')
    return True


def released_drop_object(plan,task_id):
    """The released carton the plan's empty return was planned with (its drop
    envelope), as an obstacle record for the next plan; None when absent."""
    for segment in (plan or {}).get('segments') or ():
        evidence=(segment.get('package') or {}).get('evidence') or {}
        carton=((evidence.get('released_carton') or {}).get('released_carton'))
        if isinstance(carton,dict) and carton.get('size') is not None and carton.get('pose') is not None:
            return dict(object=dict(id='previous-release-'+str(task_id)[:12],size=list(carton['size']),pose=carton['pose'],
                                    category='released_carton'),
                        source_task_id=task_id,source_object_id=carton.get('id'),
                        basis='USER_DECISION_L_2026_12_03_PREVIOUS_DROP_ENVELOPE_UNTIL_THE_TRANSFER_GATE_SAME_AS_ITS_RETURN_WORLD')
    return None


# Forced close (user 2026-12-15 "任何时候界面都应该能退出"): an active cycle gets this long to stop after the software stop.
FORCED_CLOSE_STOP_WAIT_S=3.


class TaskManager:
    def __init__(self,backend,service,vacuum,planner,model,calibration,config,notify=lambda *a:None):
        from . import layered
        if (config.get('layered_pick') or {}).get('mode') == layered.FIELD:
            layered.settings(config)
        elif (config.get('layered_pick') or {}).get('mode') not in (None,'OFF'):
            raise ValueError('LAYERED_PICK_OFFLINE_ONLY')
        self.backend,self.service,self.vacuum,self.planner=backend,service,vacuum,planner
        self.model,self.calibration,self.config,self.notify=model,calibration,config,notify
        # stationary_rule (user decision 2026-12-14): this process's stationary position range (absent: 0.02 deg).
        from .perception import configure_stationary
        configure_stationary(config)
        self.detector=None;self.cycle=None;self.observation=None;self.plan=None;self.boxes=[];self.result=None
        self.rejected=[]  # unresolved detections of the current observation (continuous job target order)
        self.scene=None;self.self_filter=None
        self.task_id=None;self.folder=None;self.journal=None;self.phase='IDLE';self.reason='';self.reset=None
        self.stop_event=threading.Event();self.closing=threading.Event();self.busy=False;self.lock=threading.Lock()
        # Job wake-ups (decision 3c 2026-12-03): notified on every cycle transition
        # and standing install/drop; waiters keep their own conditions.
        self.changed=threading.Condition()
        # The latest release pressure confirmation of this process (decision L):
        # monotonic time, task id and the drop envelope its empty return used.
        self.last_release=None
        # Batch pick (task 2026-12-03 step 6): the plan validity origin of a promoted
        # in-batch plan (B5: 120 s from its planning, the batch frame at most 300 s, B3).
        self.plan_validity_origin_s=None;self.batch_frame_limit_s=None;self.batch_active=False
        self.evidence=None  # observation evidence writer (async_evidence only)
        self.thread=threading.Thread(target=self._monitor,daemon=True,name='single-carton-supervisor');self.thread.start()
        # resident_workers: start and initialise the native workers in the
        # background as soon as the entry starts (no motion or valve command).
        if (config or {}).get('resident_workers') is True and hasattr(planner,'prewarm'):planner.prewarm()
        # batch_preplan_process (user decision 2026-12-05 "改成独立进程规划"; absent = in-process, unchanged):
        # in-batch preplans run in one resident planning process of their own (plan_process).
        self.plan_process=None
        from .plan_process import policy as plan_process_policy
        setting=plan_process_policy(config or {})
        if setting is not None:
            from .plan_process import PlanProcess
            self.plan_process=PlanProcess(config,planner,setting)
            # record_only_audits.runner PLAN_PROCESS (round 3 task 3.2): the record-only audits of a
            # plan made here (batch head) run in the planning process; this process only sends them.
            from .planner import record_audit_runner
            if record_audit_runner(config or {})=='PLAN_PROCESS':planner.remote_record_audits=self.plan_process.record_audits
        # Scissor lift on the vacuum board's link (lift_control, user 2026-12-16; absent = unchanged): the board's
        # height, its relation to the site model and the interlocks with every task operation.
        self.lift=getattr(vacuum,'lift',None)
        if self.lift is not None:
            from .lift_height import LiftHeight,sensor_source
            self.lift.record_root=(config or {}).get('record_root')
            if sensor_source(config):self.lift.height=LiftHeight(config,Path(__file__).resolve().parents[4])
            self.lift.manager=self;self.lift.on_settled=self._prebuild_lift_layer
        # memory_guard (user decision 2026-12-09; absent = unchanged): start gate, preplan yield, OOM order.
        from .memory_guard import policy as memory_guard_policy,Guard as MemoryGuard
        guard_setting=memory_guard_policy(config or {})
        self.memory_guard=None if guard_setting is None else MemoryGuard(guard_setting)
        # ui_gc (round 3 task 3.2; absent = unchanged): collections of this process recorded, and
        # optionally one collection + freeze before each cycle starts (arm at rest).
        from .ui_gc import policy as ui_gc_policy
        gc_setting=ui_gc_policy(config or {})
        self.gc_recorder=None
        if gc_setting is not None:
            from .ui_gc import GcRecorder
            self.gc_recorder=GcRecorder(gc_setting,state=lambda:getattr(getattr(self,'cycle',None),'state',None))
        # observation_mode / scene_build (user decision 2026-11-25; defaults unchanged).
        self.standing=None;self.standing_hold=None;self.standing_observer=None;self._standing_issues=None;self.standing_count=0
        self.prewarm_lock=threading.Lock();self.precompute_lock=threading.Lock();self.scene_pool=None;self.prewarm_error=None
        self.contact_pool=None
        mode=observation_mode(config or {})
        if mode['mode']=='CONTINUOUS_STANDING':
            from .standing import StandingObserver
            self.standing_observer=StandingObserver(self,mode)
        if mode['mode']=='CONTINUOUS_STANDING' or scene_build(config or {})=='SPLIT_PARALLEL':self._observation_prewarm()
        # Site STEP static layer: built once at startup, reused by every task.
        self.layout_prebuild=None
        if (config or {}).get('site_layout') is not None:self._layout_prebuild()
    def _layout_prebuild(self):
        def run():
            from .site_layout import prebuild
            from .lift_height import reference_config
            started=time.monotonic()
            try:self.layout_prebuild=dict(status='READY',**prebuild(reference_config(self.config),Path(__file__).resolve().parents[4]))
            except Exception as e:self.layout_prebuild=dict(status='FAILED',error=f'{type(e).__name__}: {e}')
            self.layout_prebuild['elapsed_s']=time.monotonic()-started
        threading.Thread(target=run,daemon=True,name='site-layout-prebuild').start()
    @property
    def active(self):return self.busy or (self.cycle is not None and self.cycle.active)
    # -- scissor lift (lift_control, user 2026-12-16) ---------------------------
    def lift_for_frame(self,frame_ns):
        """(lift state, evidence, missing) for a frame received at ``frame_ns``. The plan's static layer stands at
        this height; a lift that is moving, unread, not calibrated or just moved gives no observation."""
        lift=getattr(self,'lift',None)
        if lift is None or lift.height is None:return None,None,None
        reasons=lift.readiness()
        if reasons:return None,None,'等待升降停稳：'+reasons[0]
        with lift.changed:reports,settled=list(lift.samples),lift.settled_mm
        try:state,evidence=lift.height.for_frame(reports,settled,frame_ns)
        except ValueError as e:
            from .lift_height import reason_text
            return None,None,'等待升降高度：'+reason_text(e)
        return state,evidence,None
    def lift_height_changed(self,observation):
        """Why ``observation`` no longer fits the lift (None: it does, or nothing new is known)."""
        lift=getattr(self,'lift',None);state=getattr(observation,'lift_state',None)
        if lift is None or state is None:return None
        if lift.blocking_reason():return lift.blocking_reason()
        settled=lift.settled_mm
        if settled is None or round(state['reading_m']*1000)==settled:return None
        return f"升降高度已从 {state['reading_m']*1000:.0f} mm 变为 {settled} mm，重新观测"
    def _prebuild_lift_layer(self,board_mm):
        """A new standing height: build its static layer in the background (~2 s), so the next observation finds it."""
        if self.lift.height is None or not self.lift.height.calibrated:return
        try:state=self.lift.height.canonical(board_mm)
        except ValueError:return   # named by lift_for_frame
        def build():
            from .site_layout import prebuild
            try:prebuild(self.config,Path(__file__).resolve().parents[4],state)
            except Exception as e:self.layout_prebuild=dict(status='FAILED',error=f'{type(e).__name__}: {e}',lift_board_mm=board_mm)
        threading.Thread(target=build,daemon=True,name='lift-layer-prebuild').start()
    def lift_display_state(self):
        """The settled height as a scene state for the 3D view (None: no lift, moving, unread or not calibrated)."""
        lift=getattr(self,'lift',None)
        if lift is None or lift.height is None or not lift.height.calibrated or lift.settled_mm is None:return None
        try:return lift.height.canonical(lift.settled_mm)
        except ValueError:return None
    def lift_changed(self,reason):
        """Before a lift command: the observation, plan and reset path stand on a scene that ends now."""
        with self.lock:
            self.planner.authority.invalidate();self.plan=None;self.cycle=None;self.reset=None
            self.standing=None;self.observation=None;self.result=None;self.boxes=[];self.rejected=[];self.scene=None
            self.phase='IDLE';self.reason=reason
        self.notify_changed()
    def _lift_gate(self):
        """No cycle starts unless the board confirms now that the lift stands at the plan's frozen height."""
        lift=getattr(self,'lift',None)
        if lift is None or lift.height is None:return
        state=getattr(self.observation,'lift_state',None)
        if state is None:raise ValueError('LIFT_HEIGHT_NOT_IN_THE_OBSERVATION: 请重新观测规划')
        from .lift import LiftNotReady
        try:settled,report=lift.confirmed_height()
        except LiftNotReady as e:
            self.journal(kind='execution_refused',reason=str(e));raise
        self.journal(kind='lift_gate',plan_reading_mm=state['reading_m']*1000,settled_mm=settled,board=report.text(),raw_hex=report.raw_hex)
        if settled is None or round(state['reading_m']*1000)!=settled:
            raise ValueError(f"LIFT_HEIGHT_CHANGED_REPLAN: 计划按升降 {state['reading_m']*1000:.0f} mm，现在 {settled} mm；未发送任何运动指令")
    # -- standing observation (observation_mode=CONTINUOUS_STANDING) ------------
    def vision(self):return getattr(self.backend,'vision',None)
    def start_standing(self):
        """Start the standing observation thread (after the continuous vision has started)."""
        if self.standing_observer is not None:self.standing_observer.start()
    def standing_status(self):
        return None if self.standing_observer is None else self.standing_observer.status
    def standing_config_issues(self):
        # The configuration is fixed until restart (a saved change requires one).
        if self._standing_issues is None:self._standing_issues=list(issues(self.config))
        return self._standing_issues
    def standing_pause_reason(self,force=False):
        """Why no standing observation may be taken or installed now (None: allowed)."""
        if self.standing_hold:return self.standing_hold
        if self.closing.is_set():return '正在关闭'
        if self.busy:return '任务操作进行中'
        if getattr(self,'lift',None) is not None and self.lift.blocking_reason():return self.lift.blocking_reason()
        if self.vacuum.holding:return '吸具可能持箱'
        if self.reset is not None:return '复位计划待确认'
        c=self.cycle
        if c is not None:
            if c.active:return '循环运行中'
            if c.state=='STOP_UNCONFIRMED':return '停止未确认'
            # A stopped cycle keeps its q_start for the operator reset until the
            # operator asks for a new observation (which gives that reset up).
            if c.state in ('FAILED','CANCELLED') and not force:return '循环已停止，可复位回本次起点；点“立即重新观测”则放弃本次复位'
            if c.state=='PLAN_READY':
                try:remaining=self.plan_remaining_s()
                except ValueError:remaining=0.
                if remaining>0:return '计划就绪，等待执行'
        if self.phase=='RESETTING':return '复位进行中'
        return None
    def install_standing(self,standing,forced=False):
        """Atomically make ``standing`` the task observation, unless anything forbids it now."""
        with self.lock:
            if self.standing_pause_reason(force=forced) is not None:return False
            if standing.observation.generation!=self.backend.observation_generation:return False
            if self.lift_height_changed(standing.observation):return False   # the lift moved while this was built
            old=self.journal
            self.planner.authority.invalidate();self.plan=None;self.cycle=None;self.result=None
            self.journal=None;self.folder=None;self.task_id=None
            self.observation=standing.observation;self.result=standing.result;self.boxes=standing.boxes;self.rejected=list(standing.rejected)
            self.scene=standing.scene;self.phase=standing.phase;self.reason=standing.reason
            standing.installed_monotonic_s=time.monotonic()
            self.standing_count+=1;standing.standing_id=self.standing_count
            self.standing=standing
        self.notify_changed()
        self._display_resume_after_install()
        if old is not None:old.close()
        self.notify('capture',standing.observation)
        self.notify('observation',(standing.observation,standing.result,standing.boxes))
        return True
    def drop_standing(self,reason):
        with self.lock:
            if self.busy or self.standing is None or self.observation is not self.standing.observation:return
            self.standing=None;self.observation=None;self.result=None;self.boxes=[];self.scene=None
            self.phase='IDLE';self.reason=reason
        self.notify_changed()
    def notify_changed(self):
        with self.changed:self.changed.notify_all()
    def after_cycle_mode(self):
        try:return (observation_mode(self.config or {}).get('after_cycle') or {}).get('mode','AFTER_COMPLETE')
        except ValueError:return 'AFTER_COMPLETE'
    def rest_since_release(self):
        """(cutoff_ns, samples) for the standing gate after a completed cycle (after_cycle, decision Q), else None."""
        if self.after_cycle_mode()!='RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE':return None
        c=self.cycle
        if c is None or c.state!='COMPLETE' or getattr(c,'release_s',None) is None or getattr(c,'rest_samples',None) is None:return None
        return int(c.release_s*1e9),list(c.rest_samples)
    def _cycle_transition(self,cycle,state):
        """Cycle listener: release bookkeeping (decision L), capture at COMPLETE (decision Q), job wake-up (3c)."""
        if getattr(cycle,'release_s',None) is not None and (self.last_release or {}).get('task_id')!=cycle.task_id:
            drop=released_drop_object(cycle.plan,cycle.task_id)
            from . import field_layered
            if field_layered.enabled(self.config):
                try:drop=field_layered.landing_obstacle(cycle.plan,drop)
                except (KeyError,ValueError):drop=None  # no planning until the receiver gate has cleared
            self.last_release=dict(monotonic_s=cycle.release_s,task_id=cycle.task_id,drop=drop)
        # live_inference_during_cycle PAUSED (step 4a): no display-frame inference while the arm moves.
        if live_inference_paused(self.config):
            vision=self.vision()
            if vision is not None and hasattr(vision,'pause'):
                if getattr(cycle,'active',False):
                    self.display_resume_pending=False;vision.pause('运动中暂停实时检测')
                elif not self.batch_active:self._resume_display(after_complete=state=='COMPLETE')   # a batch resumes at its end (4a)
        if (state=='COMPLETE' and self.standing_observer is not None and
                self.after_cycle_mode()=='RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE'):
            self.standing_observer.request_refresh()
        self.notify_changed()
    # Round 2 (task 2026-12-05 section 2.5): after a COMPLETE the next standing observation (the
    # batch-head frame) is inferred right away; display inference resumes only once that
    # observation is installed (or a cycle moves again, which pauses it anyway), so the two never
    # compete for the model. Without a standing observer, or after a stop, it resumes at once.
    # A fallback resumes it after DISPLAY_RESUME_FALLBACK_S if no observation was installed.
    DISPLAY_RESUME_FALLBACK_S=60.
    def _resume_display(self,after_complete=False):
        vision=self.vision()
        if vision is None or not hasattr(vision,'resume'):return
        if after_complete and self.standing_observer is not None:
            self.display_resume_pending=True;self.display_resume_serial=getattr(self,'display_resume_serial',0)+1
            serial=self.display_resume_serial
            def fallback():
                if getattr(self,'display_resume_pending',False) and self.display_resume_serial==serial and not self.active:
                    self.display_resume_pending=False;vision.resume()
            timer=threading.Timer(self.DISPLAY_RESUME_FALLBACK_S,fallback);timer.daemon=True;timer.start()
            return
        self.display_resume_pending=False;vision.resume()
    def _display_resume_after_install(self):
        if getattr(self,'display_resume_pending',False) and live_inference_paused(self.config):
            self.display_resume_pending=False
            vision=self.vision()
            if vision is not None and hasattr(vision,'resume'):vision.resume()
    def request_standing_refresh(self):
        """Operator: take a new standing observation now (never while a load may be held or a stop is unconfirmed)."""
        if self.standing_observer is None:raise ValueError('STANDING_OBSERVATION_NOT_CONFIGURED')
        if self.active or self.vacuum.holding or (self.cycle and self.cycle.state=='STOP_UNCONFIRMED'):
            raise ValueError('TASK_ACTIVE_OR_HELD_LOAD')
        with self.lock:
            self.standing=None;self.observation=None;self.boxes=[];self.scene=None;self.phase='OBSERVING'
            self.reason='已请求立即重新观测；等待停稳取景'
        self.standing_observer.request_refresh()
        return dict(state='STANDING_REFRESH_REQUESTED')
    def _bind_standing(self):
        """Planning entry: bind the installed standing observation to a new task record."""
        s=self.standing;settings=observation_mode(self.config)
        try:
            if s is None or self.observation is not s.observation:raise ValueError('STANDING_OBSERVATION_NOT_READY: 常驻观测尚未就绪')
            if s.observation.generation!=self.backend.observation_generation:raise ValueError('OBSERVATION_INVALIDATED')
            moved=self.lift_height_changed(s.observation)
            if moved:raise ValueError('LIFT_HEIGHT_CHANGED: '+moved)
            from .perception import validate_robot
            from .standing import joint_offset_deg
            q=validate_robot(self.service.snapshot(),time.monotonic());offset=joint_offset_deg(q,s.observation.q_start)
            rebind=settings.get('start_rebind');rebound=None
            if offset>settings['joint_drift_deg']:
                if rebind is None or offset>rebind['max_drift_deg']:
                    raise ValueError(f'STANDING_OBSERVATION_ROBOT_MOVED: 机械臂已离开常驻观测起点 {offset:.4f}°')
                # start_rebind LIVE_JOINTS_AT_BIND (user decision 2026-12-07 "重点不是回到观测点，重点是
                # 尽快开展下一轮观测和规划"): the task starts from the fresh live joints; the frame,
                # q_capture and camera pose stay those of the exposure (as a batch preplan's q_start).
                from dataclasses import replace
                original=s.observation.q_start
                s.observation=replace(s.observation,q_start=tuple(map(float,q)),
                                      world_tcp_start=tuple(map(tuple,np.asarray(self.model.tcp(np.asarray(q,float)),float))))
                self.observation=s.observation
                rebound=dict(mode=rebind['mode'],max_drift_deg=rebind['max_drift_deg'],basis=rebind['basis'],
                             offset_deg=offset,q_start_frame=list(map(float,original)),q_start_bound=list(map(float,q)),
                             q_capture=list(map(float,s.observation.q_capture)),
                             camera_pose='UNCHANGED_FRAME_Q_CAPTURE_AND_WORLD_CAMERA')
            age=s.receipt_age_s()
            if not np.isfinite(age) or age<0 or age>=plan_validity(self.config)['seconds']:raise ValueError('STANDING_OBSERVATION_EXPIRED')
        except Exception:
            self.standing=None;raise
        self._new_task_records()
        self.save_observation(s.observation,'observation')
        s.records.write(self.write_record,self.write_npz)
        for path in s.records.tracked:self.planner.track(path)
        self.journal(kind='standing_observation',mode='CONTINUOUS_STANDING',standing_id=s.standing_id,
            observation_id=s.observation.frame.observation_id,receipt_age_at_bind_s=age,joint_offset_at_bind_deg=offset,
            build_s=s.build_s,refresh_s=settings['refresh_s'],basis=settings['basis'],forced=s.extra.get('forced',False),
            gate='perception.FreezeGate (same as the operator observe button)',physical_result='NOT_RUN',
            **({} if rebound is None else dict(start_rebind=rebound)))
        self.journal(kind='perception',duration_s=s.build_s,observation_id=s.observation.frame.observation_id,boxes=len(s.boxes),rejected=s.rejected)
        self.rejected_contact_faces=s.extra.get('rejected_contact_faces')
        self.journal_camera_correction()
        timing.write_later(self.folder/'timing-observe.json','observe',dict(task_id=self.task_id,final_phase=s.phase,
            observation_mode='CONTINUOUS_STANDING'),since=s.started_timing_s)
        self.standing=None
        return s
    def write_standing_diagnostic(self,standing,reason,error=None,state='STANDING_OBSERVATION_NOT_PLANNABLE'):
        """A standing build that cannot be planned keeps its inputs in its own record (also the frame a continuous
        job ended at, state JOB_STOP_FRAME, 2026-12-11). Returns the record's task id."""
        task_id=uuid.uuid4().hex;folder=Path(self.config['record_root'])/task_id;folder.mkdir(parents=True)
        def write_json(name,value,**options):timing.write_json(folder/name,value,name,**options)
        def write_npz(name,arrays):np.savez_compressed(folder/name,**arrays)
        o=standing.observation
        write_json('observation.json',o.metadata(),indent=2)
        write_npz('observation.npz',dict(rgb=o.frame.rgb,depth=o.frame.depth))
        standing.records.write(write_json,write_npz)
        write_json('result.json',dict(task_id=task_id,state=state,phase=standing.phase,
            reason=reason,evidence=getattr(error,'evidence',None),observation_mode='CONTINUOUS_STANDING',
            physical_result='NOT_RUN'),indent=2)
        return task_id
    def progress(self,text):self.notify('progress',text)
    def _enter(self):
        with self.lock:
            if self.active or self.vacuum.holding or (self.cycle and self.cycle.state=='STOP_UNCONFIRMED'):raise ValueError('TASK_ACTIVE_OR_HELD_LOAD')
            if getattr(self,'lift',None) is not None and self.lift.blocking_reason():raise ValueError('LIFT_NOT_STANDING: '+self.lift.blocking_reason())
            self.busy=True
    def save_observation(self,observation,name):
        timing.write_json(self.folder/(name+'.json'),observation.metadata(),name+'.json',indent=2)
        if self.evidence is not None:
            self.evidence.write_npz(self.folder/(name+'.npz'),dict(rgb=observation.frame.rgb,depth=observation.frame.depth),name+'.npz')
            return
        with timing.span('disk.write',file=name+'.npz'):
            np.savez_compressed(self.folder/(name+'.npz'),rgb=observation.frame.rgb,depth=observation.frame.depth)
    def write_record(self,name,value,**options):
        """Observation evidence: through the async writer when enabled, else written now."""
        if self.evidence is not None:self.evidence.write_json(self.folder/name,value,name,**options)
        else:timing.write_json(self.folder/name,value,name,**options)
    def evidence_flush(self):
        """async_evidence: every observation record on disk, or refuse (no motion without records)."""
        if self.evidence is not None:self.evidence.flush(timeout=120)
    def _new_task_records(self):
        """A new task id, folder, journal and (async_evidence) writer; closes the previous ones."""
        if self.journal:self.journal.close()
        self.journal=None;self.folder=None
        self.task_id=uuid.uuid4().hex;folder=Path(self.config['record_root'])/self.task_id;folder.mkdir(parents=True)
        self.folder=folder;self.journal=Journal(folder,self.task_id)
        if self.evidence is not None:self.evidence.close();self.evidence=None
        if self.config.get('async_evidence') is True:
            from .evidence import EvidenceWriter
            self.evidence=EvidenceWriter('observation-evidence')
        timing.write_json(folder/'result.json',dict(task_id=self.task_id,physical_result='NOT_RUN'),'result.json')
    def write_npz(self,name,arrays):
        if self.evidence is not None:
            self.evidence.write_npz(self.folder/name,arrays,name)
        else:
            with timing.span('disk.write',file=name):
                np.savez_compressed(self.folder/name,**arrays)
    def _observation_prewarm(self):
        """Background, no device access: planner build, self filter and (SPLIT_PARALLEL) the scene child."""
        def run():
            try:
                with self.prewarm_lock:
                    self.planner.build()
                    if self.self_filter is None and self.config.get('site'):
                        from .self_filter import RobotSelfFilter
                        self.self_filter=RobotSelfFilter(self.planner.init['parameters']['robot_description'],self.model)
                    self._scene_precompute()
                    self._rejected_contact_pool()
                    self._box_recovery_pool()
                    from .box_recovery_options import native as box_native
                    if box_native(self.config):
                        # round 4: this process's own load + self-test (serial path and the identity record).
                        from .perception_native import load as load_perception
                        load_perception()
            except Exception as e:
                self.prewarm_error=f'{type(e).__name__}: {e}'
        threading.Thread(target=run,daemon=True,name='observation-prewarm').start()
    def _scene_precompute(self):
        """The resident SPLIT_PARALLEL child (created once), or None for SEQUENTIAL / no site."""
        if scene_build(self.config)!='SPLIT_PARALLEL' or not self.config.get('site'):return None
        with self.precompute_lock:
            if self.scene_pool is None:
                self.planner.build()
                from .scene_precompute import ScenePrecompute
                self.scene_pool=ScenePrecompute(self.planner.init['parameters']['robot_description'],self.model)
            return self.scene_pool
    def _box_recovery_pool(self):
        """box_recovery_processes > 0 (round 2 3.2): the resident children (created once), else None."""
        from .box_recovery_pool import settings as box_processes,BoxRecoveryPool,transport as box_transport
        processes=box_processes(self.config)
        if processes<=0:return None
        with self.precompute_lock:
            if getattr(self,'box_pool',None) is None:
                from .box_recovery_options import native as box_native
                self.box_pool=BoxRecoveryPool(processes,transport=box_transport(self.config),native=box_native(self.config))
            return self.box_pool
    def _rejected_contact_pool(self):
        """rejected_contact_check_processes > 0: the resident children (created once), else None."""
        processes=int(self.config.get('rejected_contact_check_processes') or 0)
        if processes<=0 or not self.config.get('site'):return None
        with self.precompute_lock:
            if self.contact_pool is None:
                self.planner.build()
                from .rejected_contact import RejectedContactPool
                self.contact_pool=RejectedContactPool(self.planner.source['tool'],self.config['topology'],
                                                      self.config.get('contact_search'),processes)
            return self.contact_pool
    def submit_scene_precompute(self,observation):
        pool=self._scene_precompute()
        if pool is None:return None
        return pool.submit(observation.frame,observation.world_camera,observation.q_capture,self.config['site'])
    def perceive(self,observation,result,target,record,record_npz,track,cancelled,progress,precomputed=None):
        """Box recovery and the same-frame site scene (identical in both observation modes).

        ``target`` receives .boxes and .scene as soon as each exists; records go
        through ``record``/``record_npz``; planner file tracking through ``track``.
        """
        if cancelled() or observation.generation!=self.backend.observation_generation:raise ValueError('OBSERVATION_INVALIDATED')
        progress('本次同帧检测 / 分割已完成；恢复箱体与实测接触面')
        pool=None
        try:pool=self._box_recovery_pool()
        except Exception as error:progress(f'箱体恢复子进程不可用，改在本线程串行计算：{error}')
        from .box_recovery_options import options as box_options
        recovery_options=box_options(self.config)   # round 3 5.2/5.3 (absent: unchanged)
        from .stacked_mask_split import split_result
        # stacked_mask_split (user decision 2026-12-17 "方案 1：按接缝切开"): a mask over two stacked cartons is cut at
        # their seam before the recovery; the cut result is this observation's result from here on (target.result).
        with timing.span('observe.stacked_mask_split'):
            split,split_records=split_result(result,observation,self.config.get('geometry'))
        if split is not result:
            result=split;target.result=split
        if split_records:record('stacked-mask-split.json',dict(observation_id=observation.frame.observation_id,splits=split_records))
        with timing.span('observe.reconstruct',parallel=pool is not None):
            try:
                target.boxes,rejected=reconstruct(observation,result,self.config.get('geometry'),
                    (self.config.get('site') or {}).get('workspace_bounds_m'),pool=pool,options=recovery_options)
            except Exception as error:
                from concurrent.futures.process import BrokenProcessPool
                if pool is None or not isinstance(error,BrokenProcessPool):raise
                # A broken child is replaced for the next observation; this one is recovered serially.
                with self.precompute_lock:self.box_pool=None
                target.boxes,rejected=reconstruct(observation,result,self.config.get('geometry'),
                    (self.config.get('site') or {}).get('workspace_bounds_m'),options=recovery_options)
        # Persist the verified same-frame inference before scene/model work.
        # A later scene failure must not lose the original masks or require
        # another inference just to diagnose the failed frozen observation.
        with timing.span('observe.records_inference'):   # round 4 2.1: measurement only
            record('detections.json',dict(observation_id=observation.frame.observation_id,
                detections=result.detections,provenance=getattr(result,'provenance','EXISTING_DETECTOR_OUTPUT')))
            record_npz('segmentation.npz',{f'mask_{i}':m for i,m in enumerate(result.masks)})
        if self.config.get('site'):
            from .site_scene import build_scene
            from .self_filter import RobotSelfFilter
            clear=self.config['site']['unknown_policy']=='USER_CONFIRMED_CLEAR'
            progress('构建同帧现场碰撞场景：保留邻物及实测障碍；'+
                     ('未观测区域采用用户已清空确认' if clear else '未知区域保留为障碍'))
            with timing.span('observe.planner_build'):self.planner.build()
            # The rejected faces' diagnostic contact candidates (never a decision)
            # start now beside the scene build and are joined before site-scene.json.
            geometry=self.config.get('geometry') or {}
            faces=[(item,(item.get('evidence') or {}).get('observed_face')) for item in rejected] if size_policy(geometry) in NO_PRIOR_POLICIES else []
            faces=[(item,face) for item,face in faces if face]
            contact_checks=None
            deferred=rejected_contact_after_plan_ready(self.config)
            if deferred and faces:
                # rejected_contact_evidence AFTER_PLAN_READY_FILE (task 2026-12-03 step 4e): never a decision,
                # computed after PLAN_READY into its own file; nothing joins it here.
                target.rejected_contact_faces=[(int(item['detection_index']),dict(face)) for item,face in faces]
                faces=[]
            if faces:
                pool=None
                try:pool=self._rejected_contact_pool()
                except Exception as error:progress(f'被拒检测附带接触证据子进程不可用，改在本线程计算：{error}')
                if pool is not None:
                    with timing.span('observe.rejected_contact_submit',faces=len(faces)):
                        contact_checks=[pool.submit(face) for _,face in faces]
            if self.self_filter is None:
                with timing.span('observe.self_filter_construct'):
                    self.self_filter=RobotSelfFilter(self.planner.init['parameters']['robot_description'],self.model)
            # Mixed sizes use the user's site-wide maximum, never an older
            # carton's size prior. Unresolved objects are static shadows.
            geometry=self.config.get('geometry') or {}
            neighbor_depth=neighbor_depth_bound(geometry)
            pre=None
            if precomputed is not None:
                with timing.span('observe.scene_precompute_wait'):
                    try:pre=precomputed.result()
                    except Exception as error:
                        # A broken child is replaced for the next observation; this one fails closed.
                        from concurrent.futures.process import BrokenProcessPool
                        if isinstance(error,BrokenProcessPool):
                            with self.precompute_lock:self.scene_pool=None
                        raise ValueError(f'SCENE_PRECOMPUTE_FAILED:{type(error).__name__}:{error}') from error
            site=self.config['site']
            if self.config.get('site_layout') is not None:
                # Static STEP layer: built once per process (prebuilt at startup), reused here.
                from .site_layout import load_layout,replaced_volumes
                if getattr(self,'plan_process',None) is not None:self.plan_process.warm(getattr(observation,'lift_state',None))
                with timing.span('observe.site_layout_cached'):
                    layout=load_layout(self.config,Path(__file__).resolve().parents[4],getattr(observation,'lift_state',None))
                volumes=replaced_volumes(layout,self.config['site_layout'])
                if volumes:site=dict(site,layout_replaced_volumes=volumes)
            # scene_build_implementation (round 3 5.5; absent = PYTHON): read by build_scene from its site dict.
            if self.config.get('scene_build_implementation'):site=dict(site,scene_build_implementation=self.config['scene_build_implementation'])
            with timing.span('observe.build_scene'):
                target.scene=build_scene(observation,result,target.boxes,site,self.self_filter,
                    neighbor_depth_m=neighbor_depth,
                    unresolved_cartons=rejected if size_policy(geometry) in NO_PRIOR_POLICIES else (),geometry=geometry,
                    precomputed=pre)
            from .site_layout import merge_registered_layout
            with timing.span('observe.merge_layout'):   # round 4 2.1: measurement only
                target.scene=merge_registered_layout(target.scene,observation,result,self.config,
                    SimpleNamespace(track=track),self.self_filter,record)
            if size_policy(geometry) in NO_PRIOR_POLICIES:
                with timing.span('observe.mark_incomplete'):mark_incomplete_scene(target.scene,geometry,rejected)   # round 4 2.1
                from .rejected_contact import check
                with timing.span('observe.rejected_contact_join',faces=len(faces),parallel=contact_checks is not None):
                    for k,(item,face) in enumerate(faces):
                        if contact_checks is not None:
                            try:checked=contact_checks[k].result()
                            except Exception as error:
                                # A broken child is replaced for the next observation; this one is computed here.
                                from concurrent.futures.process import BrokenProcessPool
                                if isinstance(error,BrokenProcessPool):
                                    with self.precompute_lock:self.contact_pool=None
                                checked=check(face,self.planner.source['tool'],self.config['topology'],self.config.get('contact_search'))
                        else:checked=check(face,self.planner.source['tool'],self.config['topology'],self.config.get('contact_search'))
                        item['evidence']['contact_candidate_check']=checked
            if deferred and getattr(target,'rejected_contact_faces',None):
                target.scene['rejected_contact_evidence']=dict(status='PENDING_AFTER_PLAN_READY',file=REJECTED_CONTACT_FILE,
                    detections=[i for i,_ in target.rejected_contact_faces],scope='OBSERVED_CONTACT_GEOMETRY_ONLY_NOT_A_PLAN')
            if self.config.get('grip_face_policy') is not None:
                # grip_face_policy (2026-12-13): a carton whose measured top is at or below max_top_z_m is gripped on its
                # top, one above it on its front; the scene is built before (as the offline --top-grip rebinding).
                from .top_grip import apply_grip_face_policy
                from .site_scene import _valid_world_points
                from .geometry import rigid as _rigid
                with timing.span('observe.grip_face_policy'):
                    _,_,valid_px,world_px=_valid_world_points(observation.frame,_rigid(observation.world_camera))
                    target.boxes,grip_records=apply_grip_face_policy(target.boxes,self.config['grip_face_policy'],world_px,valid_px,result.masks)
                target.scene['grip_face_policy']=dict(records=grip_records,basis=self.config['grip_face_policy']['basis'])
            if cancelled() or observation.generation!=self.backend.observation_generation:raise ValueError('OBSERVATION_INVALIDATED')
            with timing.span('observe.record_scene'):record('site-scene.json',target.scene)   # round 4 2.1: measurement only
        geometry_record=dict(boxes=target.boxes,rejected=rejected,detections=result.detections)
        from .box_recovery_options import native as box_native
        if box_native(self.config):
            # box_recovery_implementation NATIVE_LIBRARY (round 4): the C++ library this frame's boxes came from.
            from .perception_native import identity
            geometry_record['box_recovery_native']=identity()
        with timing.span('observe.record_geometry'):record('geometry.json',geometry_record,indent=2)   # round 4 2.1
        return rejected
    def classify(self,boxes,rejected,scene):
        """(phase, reason) after perception, or the same refusal as before."""
        if not boxes:
            reason=(f'可规划目标 {len(boxes)} 箱，{len(rejected)} 箱保留可见面及隐藏体积约束；未使用尺寸先验。'
                '当前 RGB-D 尚不能为待抓目标给出完整带载包络，接触候选仍已保存；不要求所有邻箱先测出完整尺寸。\n'+
                '\n'.join(f"编号 {r['detection_index']}：{r['reason']}" for r in rejected))
            return 'GEOMETRY_UNRESOLVED',reason
        if rejected and not self.config.get('site'):
            labels=dict(BOX_THICKNESS_UNOBSERVED_SHOW_SIDE='已有可见面，后方厚度未测出，请露出侧面',
                BOX_ENVELOPE_CLIPPED_BY_IMAGE='箱体被画面边缘截断',
                BOX_FAR_BOUNDARY_OCCLUDED_SHOW_SIDE_EDGE='侧面边界被前方物体遮挡',
                VISIBLE_FACE_INSUFFICIENT_BOUNDARY_COVERAGE='可见面边界不完整',
                MASK_MIXED_NEIGHBOR_OR_NONCUBOID='掩码可能混入邻箱或不是完整箱体')
            reasons=[]
            for x in rejected:
                dimensions=(np.asarray(x['evidence']['measured_face_size_m'])*1000).round(1).tolist() if x.get('evidence') else None
                reasons.append(f"编号 {x['detection_index']}：{labels.get(x['reason'],x['reason'])}"+(f'；已测面 {dimensions} mm' if dimensions else ''))
            raise ValueError('不限制固定箱型；本次完整碰撞包络尚未确定：\n'+'\n'.join(reasons))
        reason=(f'可规划目标 {len(boxes)} 箱；未恢复邻箱以保守阴影保留，工作范围外检测已单独忽略。' if rejected else '')
        if any(r.get('status')=='APPLIED' for r in (scene or {}).get('confirmed_stack_support',[])):
            reason+=' 已按现场确认的叠放关系约束下箱支撑体，未将其包络尺寸冒充实测箱尺寸。'
        return 'TARGET_READY',reason
    def observe(self):
        if observation_mode(self.config or {})['mode']=='CONTINUOUS_STANDING':
            # The button asks for an immediate new standing observation (same gate and steps).
            return self.request_standing_refresh()
        self._enter();self.stop_event.clear();self.planner.authority.invalidate();self.plan=None;self.cycle=None
        self.observation=None;self.result=None;self.boxes=[];self.rejected=[];self.scene=None;self.reason=''
        self.rejected_contact_faces=None
        entered=timing.now()
        try:
            self._new_task_records()
            missing=issues(self.config)
            if missing:raise ValueError('缺少现场参数：\n'+'\n'.join(missing))
            self.phase='OBSERVING';started=time.monotonic();self.progress('等待机械臂停稳，锁定 q_start 与同帧 RGB-D')
            with timing.span('observe.freeze'):
                self.observation=freeze(self.backend,self.service,self.model,self.calibration,
                                        cancelled=self.stop_event.is_set,progress=self.progress)
            self.notify('capture',self.observation)
            # SPLIT_PARALLEL: the mask-independent scene part starts now, beside inference.
            precomputed=self.submit_scene_precompute(self.observation)
            self.save_observation(self.observation,'observation')
            self.progress('q_start 与原始 RGB-D 已锁定；等待本次冻结帧的检测 / 分割')
            vision=getattr(self.backend,'vision',None)
            if vision:
                with timing.span('observe.vision_infer_frozen'):
                    self.result=vision.infer_frozen(self.observation.frame,self.observation.generation,
                                                  self.stop_event.is_set,progress=self.progress)
            else:
                with timing.span('observe.detector_detect'):
                    if self.detector is None:self.detector=make_detector(**self.config['detector'])
                    self.result=self.detector.detect(self.observation.frame)
            rejected=self.perceive(self.observation,self.result,self,self.write_record,self.write_npz,lambda path:self.planner.track(path),
                                   self.stop_event.is_set,self.progress,precomputed)
            self.rejected=list(rejected)
            self.journal(kind='perception',duration_s=time.monotonic()-started,observation_id=self.observation.frame.observation_id,boxes=len(self.boxes),rejected=rejected)
            self.journal_camera_correction()
            self.notify('observation',(self.observation,self.result,self.boxes))
            self.phase,self.reason=self.classify(self.boxes,rejected,self.scene)
            if self.phase=='GEOMETRY_UNRESOLVED':
                self.journal(kind='geometry_unresolved',reason=self.reason,physical_result='NOT_RUN')
                self.progress(self.reason)
                return
            timing.add('observe.entry_to_target_ready',entered,timing.now()-entered)
        except Exception as e:self.reject(e);raise
        finally:
            self.busy=False
            if self.folder:timing.write_later(self.folder/'timing-observe.json','observe',dict(task_id=self.task_id,final_phase=self.phase),since=entered)
    def prepare_plan(self,selected=None):
        self._enter();entered=timing.now();self.plan_validity_origin_s=None
        from .upkeep import collection_suspended
        suspended=collection_suspended(self.config);suspended.__enter__()   # resident_upkeep; ends with the planning
        try:
            if observation_mode(self.config or {})['mode']=='CONTINUOUS_STANDING':
                with timing.span('prepare_plan.bind_standing'):self._bind_standing()
            if self.phase!='TARGET_READY' or self.observation is None:
                raise ValueError('请先完成有效观测；'+(self.reason or '点击准备观测并提供足够密封的实测可见面'))
            if self.observation.generation!=self.backend.observation_generation:raise ValueError('OBSERVATION_INVALIDATED')
            self.phase='PLANNING';start=time.monotonic();self.approach_deadline=None
            from . import field_layered
            boxes,scene=self.boxes,self.scene
            if field_layered.enabled(self.config):
                self.progress('分层抓取：核对实测带高、抓面和释放区域')
                field_layered.require_live_height(self)
                boxes,scene,selected=field_layered.prepare(
                    self.config,self.planner.release_policy,self.observation,boxes,self.result,scene,
                    selected,self.stop_event.is_set,record=self.journal)
                start=time.monotonic()
            # Optional unified planning deadline: one absolute monotonic time
            # from this entry; absent keeps every request and timeout unchanged.
            budget=self.config.get('planning_deadline_s')
            deadline=None if budget is None else (start if field_layered.enabled(self.config) else entered)+float(budget)
            prepared_cycle={}
            journal=self.journal;task_id=self.task_id
            observation=self.observation;generation=observation.generation
            def finish(plan,guard):
                guard('CYCLE_READY')
                if field_layered.enabled(self.config):
                    journal(kind='field_plan_checked',release=field_layered.check_plan(self.planner,plan))
                def pending_record(**event):
                    if event.get('state')=='PLAN_READY':event=dict(event,state='PREPARED_PENDING_COMMIT')
                    journal(**event)
                from .cycle import dry_run_policy,grip_failure_policy
                cycle=Cycle(self.service,self.vacuum,self.config['vacuum'],pending_record,self.check_contact,self.check_release,physical_io=True,
                            dry_run=dry_run_policy(self.config),grip_failure=grip_failure_policy(self.config))
                with timing.span('prepare_plan.cycle_ready'):cycle.ready(task_id,plan,digest_memo=getattr(self.planner,'digest_memo',lambda:None)())
                cycle.on_transition=self._cycle_transition
                if self.after_cycle_mode()=='RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE':
                    from collections import deque
                    cycle.rest_samples=deque(maxlen=100)
                guard('TASK_EVIDENCE')
                for writer in (getattr(self,'evidence',None),journal):
                    if writer is not None:
                        remaining=120 if deadline is None else max(0.,deadline-time.monotonic())
                        writer.flush(timeout=remaining,cancelled=self.stop_event.is_set)
                guard('READY_TO_PUBLISH')
                if generation!=self.backend.observation_generation:raise ValueError('PLAN_INVALIDATED')
                cycle.record=journal;prepared_cycle['cycle']=cycle
            with timing.span('prepare_plan.plan_cycle'):
                self.plan=self.planner.plan_cycle(observation,boxes,self.folder,self.progress,selected,self.stop_event.is_set,
                                                  scene=scene,finalize=finish,**({} if deadline is None else dict(deadline=deadline)))
            if self.stop_event.is_set() or generation!=self.backend.observation_generation:raise ValueError('PLAN_INVALIDATED')
            if deadline is not None and time.monotonic()>=deadline:
                from .planner import PlanningBudgetExhausted
                raise PlanningBudgetExhausted('PLAN_READY_PUBLICATION')
            self.cycle=prepared_cycle['cycle']
            self.phase='PLAN_READY'
            self._rejected_contact_after_plan_ready()
            timing.add('prepare_plan.entry_to_plan_ready',entered,timing.now()-entered)
            self.journal(kind='planning',duration_s=time.monotonic()-start,full_path='PASS')
            self.notify('plan',self.plan)
        except Exception as e:self.reject(e,background=True);raise
        finally:
            suspended.__exit__(None,None,None)
            self.busy=False
            timing.add('prepare_plan.entry_to_return',entered,timing.now()-entered)
            outcome='PLANNING_BUDGET_EXHAUSTED' if 'PLANNING_BUDGET_EXHAUSTED' in self.reason else ('CANCELLED' if self.stop_event.is_set() else self.phase)
            if self.folder:
                self.planning_timing_write=timing.write_later(self.folder/'timing-prepare_plan.json','prepare_plan',
                    dict(task_id=self.task_id,final_phase=self.phase,outcome=outcome),since=entered,
                    dispatch=getattr(self.journal,'defer',None))
    def execute(self):
        self._enter();self.execute_entered=timing.now();timing.add('execute.entry',self.execute_entered,0.)
        try:
            lock=execution_lock(getattr(self,'config',None) or {}) or (getattr(self,'plan',None) or {}).get('execution_lock')
            if lock:
                if self.journal:self.journal(kind='execution_refused',reason='EXECUTION_LOCKED_BY_USER',execution_lock=lock)
                raise ValueError('EXECUTION_LOCKED_BY_USER: 执行已锁定（'+str(lock.get('basis'))+'）；未发送任何运动指令')
            if not self.cycle or self.cycle.state!='PLAN_READY':raise ValueError('PLAN_NOT_READY')
            # No cycle starts without its task record or with a revoked observation.
            if self.journal is None or self.journal.error or not self.journal.thread.is_alive():
                raise ValueError('TASK_RECORD_UNAVAILABLE_NO_MOTION:'+str(getattr(self.journal,'error','')))
            # async_evidence: every observation and plan record must be on disk first.
            flush_task_records(self)
            if self.observation.generation!=self.backend.observation_generation:raise ValueError('OBSERVATION_INVALIDATED')
            recheck=pre_execute_visual_recheck(self.config)
            recheck_timing=timing.span('execute.pre_execute_recheck',enabled=recheck['enabled']);recheck_timing.__enter__()
            if recheck['enabled']:
                self.progress('停稳重新取景：核对目标、场景、起点及版本')
                current=freeze(self.backend,self.service,self.model,self.calibration,
                               cancelled=self.stop_event.is_set,progress=self.progress)
                # Keep the new frame even when the comparison rejects it.
                self.save_observation(current,'pre_execute_observation')
                if recheck['scope']=='TARGET_ONLY':
                    same_session_start_and_camera(self.observation,current,max_joint_rad=np.deg2rad(start_joint_check(self.config)['tolerance_deg']))
                    check=dict(status='PASS',scope='TARGET_ONLY',basis=recheck['basis'],whole_scene_comparison='SKIPPED_BY_CONFIGURATION')
                else:check=unchanged(self.observation,current,max_joint_rad=np.deg2rad(start_joint_check(self.config)['tolerance_deg']))
                # Target-local check prevents a small target movement being diluted
                # by unchanged background pixels in the whole-view scene test.
                mask=self.result.masks[self.plan['target']['detection_index']]
                target_unchanged(self.observation,current,mask)
                self.journal(kind='pre_execute_recheck',evidence=check)
            else:
                # User instruction: no visual re-capture. The operator is
                # responsible for an unchanged target and scene since planning.
                self.progress('执行前画面复核已按用户要求关闭；核对会话、版本及实时起点关节后启动')
                self.journal(kind='pre_execute_recheck',evidence=recheck)
            recheck_timing.__exit__(None,None,None)
            with timing.span('execute.binding'):self.planner.binding()
            hashed=getattr(self.planner,'binding_evidence',None)
            if hashed is not None:self.journal(kind='binding_hash',evidence={k:v for k,v in hashed.items() if k!='files'},
                                               files=[(r['file'],r['status']) for r in hashed['files']])
            if self.stop_event.is_set():raise ValueError('CANCELLED')
            if self.observation.generation!=self.backend.observation_generation:raise ValueError('OBSERVATION_INVALIDATED')
            flush_task_records(self)
            self._memory_gate()
            from . import field_layered
            if field_layered.enabled(self.config):
                field_layered.require_live_height(self)
                field_layered.check_plan(self.planner,self.plan)
                if (self.plan.get('receiver_drop_assumption') or {}).get('conditional_detach'):
                    gate=self.cycle.transfer_gate
                    previous=self.plan['receiver_drop_assumption']['previous_drop']
                    if (gate is None or gate['evidence']['source_task_id']!=previous['source_task_id']
                            or not gate['remaining_s']()<=0):
                        raise ValueError('MISSING_OR_CLOSED_PREVIOUS_RECEIVER_GATE')
            else:self._lift_gate()
            # ui_gc COLLECT_FREEZE_BEFORE_CYCLE (round 3 task 3.2): the arm is at rest (PLAN_READY);
            # one collection, then everything alive is frozen out of the collected generations.
            recorder=getattr(self,'gc_recorder',None)
            if recorder is not None:
                with timing.span('execute.ui_gc'):collected=recorder.collect_freeze()
                if collected is not None:self.journal(kind='ui_gc_collect_freeze',**collected)
            # Disk barriers may block across a device/session transition. Order
            # the final check and startup against all backend generation writes.
            with self.backend.observation_lock:
                if self.stop_event.is_set():raise ValueError('CANCELLED')
                if self.observation.generation!=self.backend.observation_generation:raise ValueError('OBSERVATION_INVALIDATED')
                with self.planner.authority._lock:
                    for segment in self.plan['segments']:
                        self.planner.authority.verify(segment['package'],self.plan['binding'])
                # submit still claims its permit atomically; a revocation after
                # verification is refused there. Never hold its lock across IO.
                if self.stop_event.is_set():raise ValueError('CANCELLED')
                if self.plan_remaining_s()<0:raise ValueError('PLAN_EXPIRED_REPLAN')
                with timing.span('execute.cycle_start'):self.cycle.start()
                self.phase=self.cycle.state
        except Exception as e:
            from .lift import LiftNotReady
            if isinstance(e,(MemoryAvailableLow,LiftNotReady)):raise   # nothing started; the plan stays valid for a retry
            self.planner.authority.invalidate()
            if self.cycle and self.cycle.active:self.cycle.stop(str(e))
            else:self.reject(e)
            raise
        finally:self.busy=False
    def _memory_gate(self):
        """memory_guard (user decision 2026-12-09): planning first in a global OOM, and no cycle start
        while MemAvailable is below start_min_available_gib (arm at rest, nothing sent)."""
        guard=getattr(self,'memory_guard',None)
        if guard is None:return
        if guard.setting.get('planning_oom_score_adj') is not None:
            # The /proc walk takes ~9 ms (field PC): off the cycle-start path, recorded when done.
            process=getattr(getattr(self,'plan_process',None),'process',None);journal=self.journal
            def order():
                try:result=guard.planning_oom_order(plan_process_pid=getattr(process,'pid',None))
                except OSError as e:result=dict(error=f'{type(e).__name__}: {e}')
                try:journal(kind='memory_guard',stage='PLANNING_OOM_ORDER',planning_oom_order=result)
                except Exception:pass
            threading.Thread(target=order,daemon=True,name='memory-guard-oom-order').start()
        ok,evidence=guard.start_check()
        self.journal(kind='memory_guard',stage='CYCLE_START',evidence=evidence,basis=guard.setting.get('basis'))
        if ok:return
        self.journal(kind='execution_refused',reason='MEMORY_AVAILABLE_LOW',evidence=evidence)
        available=evidence.get('available_gib')
        raise MemoryAvailableLow('MEMORY_AVAILABLE_LOW: 可用内存 '+('未知' if available is None else f'{available:.1f} GiB')
                                 +f' < {guard.setting.get("start_min_available_gib")} GiB；请先关闭不用的程序（浏览器、飞书等）再执行'
                                 '（计划仍有效）；未发送任何运动指令')
    def vacuum_reset_blockers(self):
        """Why the operator's vacuum reset may not run now (empty: allowed)."""
        b=[];c=self.cycle
        if self.active or self.busy:b.append('任务或运动操作进行中')
        if c is None or c.state not in {'FAILED','CANCELLED'}:b.append('只在任务停止已确认（失败/已取消）后可用')
        if not self.vacuum.holding:b.append('吸具不处于可能持箱状态')
        elif c is not None and self.vacuum.task_id!=getattr(c,'task_id',None):b.append('真空不归本任务占用')
        return b
    def vacuum_reset(self,*,confirmed_empty_task=None):
        """Operator vacuum reset after a stopped task left "load may be held" (user request 2026-11-30
        "真空系统吸附出问题时，要添加复位按钮").

        One explicit operator click (after a confirmation dialog): the configured
        release commands are sent for the stopped task's own vacuum claim and the
        unchanged release gate (>= release_above_kpa on fresh heartbeats for the
        dwell, within the timeout) decides. Confirmed: the held-load latch is
        cleared, so exit, vacuum test and the reset to the start become available.
        In external-removal mode only, confirmed visual inspection of this
        stopped task replaces pressure evidence. Never automatic, no motion.
        """
        blockers=self.vacuum_reset_blockers()
        if blockers:raise ValueError('不能真空复位：'+'、'.join(blockers))
        from .vacuum import pressure_gate,debug_removal
        task_id=self.cycle.task_id;config=self.config['vacuum']
        debug=debug_removal(config)
        if debug and (not task_id or task_id!=confirmed_empty_task):
            raise ValueError('关泵调试复位须单独确认当前任务的吸具空载')
        self.busy=True
        try:
            try:before=self.vacuum.pressure()
            except Exception as e:before=dict(error=str(e))
            self._reset_record(kind='vacuum_reset_start',operator_click=True,pressure_before=before,
                               release_commands=config['release_commands'],robot_motion='NONE')
            if debug:
                try:sent=self.vacuum.reset_after_visual_check(task_id)
                except Exception as exc:
                    self._reset_record(kind='vacuum_reset_result',outcome='DEBUG_RESET_BLOCKED',error=str(exc))
                    raise
                result=dict(outcome='OPERATOR_CONFIRMED_EMPTY',holding=self.vacuum.holding,
                            task_id=task_id,valve_write_ok=sent,pressure_required=False)
                self._reset_record(kind='vacuum_reset_result',**result)
                return result
            with self.vacuum.lock:self.vacuum.inhibited=False  # this operator click re-arms the stopped task's own claim
            try:self.vacuum.release(task_id)
            except Exception as e:
                self.vacuum.inhibit();self._reset_record(kind='vacuum_reset_result',outcome='RELEASE_NOT_SENT',error=str(e))
                raise ValueError('释放指令未发送：'+str(e))
            sent=time.monotonic()
            try:outcome,detail=pressure_gate(self.vacuum,config,'release',sent)
            except Exception as e:outcome,detail='RELEASE_PRESSURE_ERROR',dict(error=str(e))
            if outcome=='RELEASE_CONFIRMED':self.vacuum.unclaim(released=True)
            else:self.vacuum.inhibit()
            self._reset_record(kind='vacuum_reset_result',outcome=outcome,holding=self.vacuum.holding,**detail)
            return dict(outcome=outcome,holding=self.vacuum.holding,**detail)
        finally:self.busy=False
    def _reset_record(self,**event):
        try:
            if self.journal is not None and not self.journal.error:self.journal(**event)
        except Exception:pass
    def reset_plan(self):
        """Operator reset after a stop (user decision 2026-11-24): plan only.

        Allowed only after this task's cycle ended FAILED/CANCELLED (stop
        confirmed by feedback), with no load possibly held, the arm enabled,
        alarm-free and stationary. Plans a new audited empty path back to the
        frozen q_start (``SinglePlanner.plan_reset``); nothing moves here.
        """
        self._enter()
        try:
            self.reset=None
            if self.plan is None or self.folder is None:raise ValueError('RESET_REQUIRES_A_PLANNED_TASK')
            if self.cycle is None or self.cycle.state not in {'FAILED','CANCELLED'}:
                raise ValueError('RESET_ONLY_AFTER_A_CONFIRMED_STOP: 当前状态 '+str(self.cycle.state if self.cycle else self.phase))
            if self.vacuum.holding:raise ValueError('吸具可能仍持箱：不允许复位，请现场处置')
            status=self.service.feedback()
            if status.get('state') not in {'READY','SUCCEEDED','CANCELLED','FAILED'}:raise ValueError('ROBOT_NOT_IDLE:'+str(status.get('state')))
            from .perception import validate_robot
            sample=self.service.snapshot();q=validate_robot(sample,time.monotonic())
            if np.max(abs(np.asarray(sample.get('velocity',[1.]*6),float)))>np.deg2rad(.5):raise ValueError('ROBOT_NOT_STATIONARY')
            q_start=np.asarray(self.plan['q_start'],float)
            if np.max(abs(q-q_start))<=np.deg2rad(.01):raise ValueError('已在起点，无需复位')
            self.stop_event.clear()
            self.progress('复位：从实测关节规划回到本任务起点 q_start（完整碰撞审计）')
            self.reset=self.planner.plan_reset(q,self.plan,self.folder,self.progress,self.stop_event.is_set)
            self._reset_record(kind='reset_plan',stages=self.reset['stages'],q_now=self.reset['q_now'],q_start=self.reset['q_start'],
                               duration_s=self.reset['duration_s'],physical_result='NOT_RUN')
            return dict(stages=self.reset['stages'],duration_s=self.reset['duration_s'],
                        max_joint_offset_deg=float(np.rad2deg(np.max(abs(q-q_start)))))
        except Exception as e:
            self._reset_record(kind='reset_rejected',reason=str(e));raise
        finally:self.busy=False
    def move_plan(self):
        """Move to the configured observation start (user decision 2026-11-25):
        plan only. Allowed with no running cycle, no load possibly held, the arm
        enabled, alarm-free and stationary, after this session's latest task
        was observed and planned (its frozen scene is used). The motion runs
        only through reset_execute after the operator confirms."""
        self._enter()
        try:
            self.reset=None
            from .config import observation_start
            goal=observation_start(self.config)
            if goal is None:raise ValueError('配置中没有 observation_start（观测起点关节角）')
            if self.cycle is not None and self.cycle.state not in {'FAILED','CANCELLED','COMPLETE'}:
                raise ValueError('循环未结束，不能移动：当前状态 '+str(self.cycle.state))
            if self.observation is None or self.folder is None or not self.boxes:
                raise ValueError('请先“准备观测”并“规划所选箱”一次（失败也可），再移到观测起点')
            if self.vacuum.holding:raise ValueError('吸具可能仍持箱：不允许移动，请现场处置')
            status=self.service.feedback()
            if status.get('state') not in {'READY','SUCCEEDED','CANCELLED','FAILED'}:raise ValueError('ROBOT_NOT_IDLE:'+str(status.get('state')))
            from .perception import validate_robot
            sample=self.service.snapshot();q=validate_robot(sample,time.monotonic())
            if np.max(abs(np.asarray(sample.get('velocity',[1.]*6),float)))>np.deg2rad(.5):raise ValueError('ROBOT_NOT_STATIONARY')
            target=np.deg2rad(goal['q_deg'])
            if np.max(abs(q-target))<=np.deg2rad(.01):raise ValueError('已在观测起点，无需移动')
            box=next((b for b in self.boxes if b['id']==getattr(self.planner,'task_target_id',None)),self.boxes[0])
            self.stop_event.clear()
            self.progress('移到观测起点：从实测关节规划（完整碰撞审计），确认后才运动')
            self.reset=self.planner.plan_move_to(q,target,box,self.folder,self.progress,self.stop_event.is_set)
            self._reset_record(kind='move_plan',q_now=self.reset['q_now'],goal=self.reset['q_start'],
                               duration_s=self.reset['duration_s'],basis=goal['basis'],physical_result='NOT_RUN')
            return dict(stages=self.reset['stages'],duration_s=self.reset['duration_s'],goal_deg=goal['q_deg'],
                        q_now_deg=np.rad2deg(q).round(2).tolist(),max_joint_offset_deg=float(np.rad2deg(np.max(abs(q-target)))))
        except Exception as e:
            self._reset_record(kind='move_rejected',reason=str(e));raise
        finally:self.busy=False
    def reset_execute(self):
        """Operator-confirmed execution of the reset plan, segment by segment."""
        self._enter()
        try:
            reset,self.reset=getattr(self,'reset',None),None
            if not reset or reset.get('kind')=='MOVE_TO_GEMINI_START':raise ValueError('RESET_PLAN_REQUIRED')
            if self.vacuum.holding:raise ValueError('吸具可能仍持箱：不允许复位')
            if reset['binding']!=self.planner.binding():raise ValueError('RESET_PLAN_BINDING_CHANGED')
            self.stop_event.clear();self.phase='RESETTING'
            for k,segment in enumerate(reset['segments']):
                if self.stop_event.is_set():raise ValueError('CANCELLED')
                ticket=self.service.submission_ticket()
                task=self.service.submit(segment['package'],cancel_ticket=ticket)
                self._reset_record(kind='reset_motion',segment=k,stage=segment['stage'],motion_task_id=task)
                self.progress(f"复位第 {k+1}/{len(reset['segments'])} 段（{segment['stage']}）执行中")
                while True:
                    time.sleep(.02)
                    status=self.service.feedback()
                    if status.get('task_id')!=task:raise ValueError('ROBOT_TASK_ID_CHANGED')
                    if status.get('state')=='SUCCEEDED' and status.get('arrival_confirmed'):break
                    if status.get('state') in {'FAILED','CANCELLED','STOP_UNCONFIRMED'}:
                        raise ValueError('RESET_STOPPED:'+str(status.get('state'))+':'+str(status.get('reason')))
            from .perception import validate_robot
            q=validate_robot(self.service.snapshot(),time.monotonic())
            error=float(np.rad2deg(np.max(abs(q-np.asarray(reset['q_start'])))))
            self._reset_record(kind='reset_complete',q_actual=q.tolist(),max_error_deg=error,physical_result='NOT_RUN')
            if reset.get('kind')=='MOVE_TO_OBSERVATION_START':
                self.phase='AT_OBSERVATION_START';self.reason=f'已到观测起点（最大关节偏差 {error:.3f}°）；请重新准备观测'
                return dict(state='AT_OBSERVATION_START',max_error_deg=error)
            self.phase='RESET_AT_START';self.reason=f'已复位到起点（最大关节偏差 {error:.3f}°）；请重新准备观测'
            return dict(state='RESET_AT_START',max_error_deg=error)
        except Exception as e:
            self.phase='FAILED';self.reason='复位失败：'+str(e)
            self._reset_record(kind='reset_failed',reason=str(e));raise
        finally:
            self.planner.authority.invalidate();self.busy=False
    def journal_camera_correction(self):
        """Record the temporary camera field correction used by this task (none: nothing)."""
        fix=(getattr(getattr(self,'calibration',None),'raw',None) or {}).get('field_correction')
        if fix:self.journal(kind='camera_extrinsics_field_correction',correction=fix)
    def plan_remaining_s(self):
        if self.observation is None:return 0.
        age=time.monotonic()-self.observation.frame.stamp.received_monotonic_ns/1e9
        if not np.isfinite(age) or age<0:raise ValueError('PLAN_EXPOSURE_CLOCK_INVALID')
        if getattr(self,'plan_validity_origin_s',None) is not None:
            # A promoted in-batch plan (B5): 120 s from its own planning, and its
            # batch frame no older than the batch limit (B3, 300 s).
            plan_age=time.monotonic()-self.plan_validity_origin_s
            return min(plan_validity(self.config)['seconds']-plan_age,self.batch_frame_limit_s-age)
        return plan_validity(self.config)['seconds']-age
    def _rejected_contact_after_plan_ready(self):
        """rejected_contact_evidence AFTER_PLAN_READY_FILE (step 4e): the same records as before, in their own file."""
        faces,self.rejected_contact_faces=getattr(self,'rejected_contact_faces',None),None
        if not faces or self.folder is None:return None
        folder=self.folder;tool=self.planner.source['tool'];topology=self.config['topology'];search=self.config.get('contact_search')
        if rejected_contact_writer(self.config)=='CHILD_PROCESS':
            # Round 3 task 3.2: computed and written by one pool child; this process does not wait.
            try:
                pool=self._rejected_contact_pool()
                if pool is None:raise RuntimeError('REJECTED_CONTACT_POOL_UNAVAILABLE')
                self.rejected_contact_future=pool.write_file(faces,folder/REJECTED_CONTACT_FILE)
            except Exception as e:
                self.rejected_contact_future=None
                timing.write_json(folder/REJECTED_CONTACT_FILE,dict(status='NOT_WRITTEN_CHILD_PROCESS_UNAVAILABLE',records=[],
                    detections=[i for i,_ in faces],error=f'{type(e).__name__}: {e}'[:300],writer='CHILD_PROCESS',
                    scope='OBSERVED_CONTACT_GEOMETRY_ONLY_NOT_A_PLAN'),REJECTED_CONTACT_FILE,ensure_ascii=False)
            self.rejected_contact_thread=None
            return self.rejected_contact_future
        def run():
            from .rejected_contact import check
            records=[];started=time.monotonic()
            pool=None
            try:pool=self._rejected_contact_pool()
            except Exception:pool=None
            for index,face in faces:
                try:
                    checked=pool.submit(face).result() if pool is not None else check(face,tool,topology,search)
                except Exception:
                    checked=check(face,tool,topology,search)
                records.append(dict(detection_index=index,contact_candidate_check=checked))
            timing.write_json(folder/REJECTED_CONTACT_FILE,dict(status='WRITTEN_AFTER_PLAN_READY',records=records,wall_s=time.monotonic()-started,
                scope='OBSERVED_CONTACT_GEOMETRY_ONLY_NOT_A_PLAN'),REJECTED_CONTACT_FILE,ensure_ascii=False)
        thread=threading.Thread(target=run,daemon=True,name='rejected-contact-evidence');thread.start()
        self.rejected_contact_thread=thread
        return thread
    # -- batch pick (task 2026-12-03 step 6) ------------------------------------
    def batch_begin(self,frame_limit_s):
        """Hold the standing observation (it would revoke the batch's permits) for the batch."""
        with self.lock:
            self.batch_active=True;self.standing_hold='批量抓放进行中';self.batch_frame_limit_s=float(frame_limit_s)
    def batch_end(self):
        with self.lock:
            self.batch_active=False;self.standing_hold=None;self.plan_validity_origin_s=None
        if live_inference_paused(self.config):self._resume_display(after_complete=True)
        self.notify_changed()
    def preplan(self,selected,*,q_start,boxes,scene,head,batch,cancelled=lambda:False,progress=lambda _:None,deadline=None,
                return_j1_rad=None):
        """Plan a later carton of the batch in its own task (folder, journal, permits,
        planner context) while the current cycle may run. Nothing current is touched.
        ``head`` = dict(observation, task_id); the observation is the batch frame with
        q_start replaced by the start of this carton (the previous carton's q_return, or with
        ``return_j1_rad`` its planned release pose: batch next_carton_start RELEASE_POSE_DIRECT,
        user decision 2026-12-09, the empty return then keeps that J1)."""
        from dataclasses import replace
        task_id=uuid.uuid4().hex;folder=Path(self.config['record_root'])/task_id;folder.mkdir(parents=True)
        journal=Journal(folder,task_id);started=time.monotonic()
        observation=replace(head['observation'],q_start=tuple(map(float,q_start)),
                            world_tcp_start=tuple(map(tuple,np.asarray(self.model.tcp(np.asarray(q_start,float)),float))),
                            **({} if return_j1_rad is None else dict(return_j1_rad=float(return_j1_rad))))
        meta=dict(observation.metadata(),batch=batch,batch_head_task_id=head['task_id'],
                  q_start_rule=batch.get('start_rule','PREVIOUS_CARTON_Q_RETURN' if return_j1_rad is None else 'PREVIOUS_CARTON_Q_RELEASE_DIRECT'))
        timing.write_json(folder/'observation.json',meta,'observation.json',indent=2)
        timing.write_json(folder/'result.json',dict(task_id=task_id,physical_result='NOT_RUN'),'result.json')
        timing.write_json(folder/'site-scene.json',scene,'site-scene.json')
        journal(kind='batch_preplan',batch=batch,batch_head_task_id=head['task_id'],observation_id=observation.frame.observation_id,
                deadline_remaining_s=None if deadline is None else deadline-time.monotonic(),
                q_start=list(map(float,q_start)),selected=list(selected),boxes=[b['id'] for b in boxes],
                predicted_scene=scene.get('batch_prediction'),physical_result='NOT_RUN')
        # memory_guard (user decision 2026-12-09): the preplan is cancelled while MemAvailable is low.
        guard=getattr(self,'memory_guard',None)
        watch=None if guard is None else guard.preplan_watch()
        if watch is not None:
            outer=cancelled
            cancelled=lambda:outer() or watch()
        try:
            from .planner import fast_planning
            # In-batch plans use the fast tier only (decision N): no slow fallback inside a batch.
            fast_only=fast_planning(self.config) is not None
            from . import field_layered
            extra={}
            if field_layered.enabled(self.config):
                if self.plan_process is None or not batch.get('taken') or deadline is None:
                    raise ValueError('FIELD_ROLLING_NEEDS_BOUNDED_PROCESS')
                removed=[b for b in head['boxes'] if b['id'] in batch['taken']]
                prior=self.plan['target']
                if prior['id']!=batch['taken'][-1] or head['observation'].lift_state!=observation.lift_state:
                    raise ValueError('PREPLAN_PREDECESSOR_CHANGED')
                from types import SimpleNamespace
                masks=SimpleNamespace(masks=head['result'].masks,
                    observation_id=getattr(head['result'],'observation_id',observation.frame.observation_id))
                extra['layer_inputs']=dict(prior=prior,removed=removed,result=masks)
                count=max(1,len(batch.get('remaining',selected)))
                if self.config['layered_pick'].get('full_successor_budget'):
                    # field_layered.prepare keeps only the first eligible successor: nothing to share the time with.
                    count=1
                from .layered import low_detach
                if low_detach(self.config['layered_pick'],prior) is not None:
                    # The worker knows which successors already failed the release
                    # precheck. Keep the original absolute batch deadline here.
                    extra['layer_inputs']['low_budget']=(started,count)
                else:
                    deadline=started+(deadline-started)/count
            if self.plan_process is not None:
                # batch_preplan_process SEPARATE_PROCESS: the same task in the planning process; this
                # process only waits on its socket (no GIL held) while a cycle may be supervised here.
                pre=self.plan_process.plan(observation,boxes,folder,selected,cancelled,progress,scene,fast_only,deadline=deadline,**extra)
                journal(kind='batch_preplan_process',status=dict(pre.status),process=self.plan_process.status())
            else:
                pre=self.planner.plan_cycle_isolated(observation,boxes,folder,progress,selected,cancelled,scene=scene,
                                                     fast_only=fast_only,deadline=deadline)
        except Exception as e:
            if watch is not None and watch.tripped is not None:
                s=watch.tripped;limit=guard.setting['preplan_min_available_gib']
                journal(kind='memory_guard',stage='PREPLAN_CANCELLED',evidence=dict(s,preplan_min_available_gib=limit),
                        basis=guard.setting.get('basis'))
                error=RuntimeError(f'MEMORY_GUARD_PREPLAN_CANCELLED: 可用内存 {s["available_gib"]:.1f} GiB < {limit:g} GiB，'
                                   '下一箱留到下一次观测再规划')
                journal(kind='rejected',reason=str(error),physical_result='NOT_RUN');journal.close()
                raise error from e
            journal(kind='rejected',reason=str(e),evidence=getattr(e,'evidence',None),physical_result='NOT_RUN');journal.close()
            raise
        journal(kind='planning',duration_s=time.monotonic()-started,full_path='PASS',scope='BATCH_PREPLAN_STAGED_NOT_PUBLISHED')
        return dict(task_id=task_id,folder=folder,journal=journal,preplan=pre,observation=observation,boxes=boxes,scene=scene,
                    plan_ready_s=time.monotonic(),batch=batch,deadline=deadline)
    def replan_approach(self,q_now):
        """6d item 6: the promoted plan's approach again from the actual joints (planner.plan_approach_from)."""
        self._enter()
        try:
            c=self.cycle
            if c is None or c.state!='PLAN_READY':raise ValueError('APPROACH_REPLAN_NEEDS_A_READY_PLAN')
            until=getattr(self,'approach_deadline',None)
            def cancelled():
                return self.stop_event.is_set() or (until is not None and time.monotonic()>=until)
            if cancelled():raise ValueError('NO_APPROACH_REPLAN_BUDGET')
            plan=self.planner.plan_approach_from(q_now,self.plan,self.folder,self.progress,cancelled)
            if cancelled():
                self.planner.authority.invalidate()
                raise ValueError('APPROACH_REPLAN_TIMEOUT')
            from .cycle import dry_run_policy,grip_failure_policy
            cycle=Cycle(self.service,self.vacuum,self.config['vacuum'],self.journal,self.check_contact,self.check_release,physical_io=True,
                        dry_run=dry_run_policy(self.config),grip_failure=grip_failure_policy(self.config))
            with timing.span('prepare_plan.cycle_ready'):cycle.ready(self.task_id,plan,digest_memo=getattr(self.planner,'digest_memo',lambda:None)())
            cycle.on_transition=self._cycle_transition
            if self.after_cycle_mode()=='RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE':
                from collections import deque
                cycle.rest_samples=deque(maxlen=100)
            with self.lock:self.plan=plan;self.cycle=cycle
            self.journal(kind='approach_replanned_from_actual_joints',q_now=list(map(float,q_now)),
                         evidence=plan.get('approach_replanned'))
            return plan
        finally:self.busy=False
    def discard_preplan(self,handle,reason):
        try:handle['preplan'].discard(reason)
        finally:
            try:handle['journal'](kind='batch_preplan_discarded',reason=reason);handle['journal'].close()
            except Exception:pass
    def promote_preplan(self,handle):
        """Make a staged in-batch plan the current task (after the previous cycle COMPLETE)."""
        self._enter()
        try:
            c=self.cycle
            if c is not None and c.state!='COMPLETE':raise ValueError('PREVIOUS_CYCLE_NOT_COMPLETE:'+str(c.state))
            if handle['observation'].generation!=self.backend.observation_generation:raise ValueError('OBSERVATION_INVALIDATED')
            pre=handle['preplan']
            from . import field_layered
            if field_layered.enabled(self.config):
                if self.lift_height_changed(handle['observation']):
                    raise ValueError('HEIGHT_CHANGED_REOBSERVE_REPLAN')
                field_layered.check_plan(self.planner,pre.plan)
            with timing.span('batch.promote'):plan=pre.promote()
            journal=handle['journal']
            from .cycle import dry_run_policy,grip_failure_policy
            cycle=Cycle(self.service,self.vacuum,self.config['vacuum'],journal,self.check_contact,self.check_release,physical_io=True,
                        dry_run=dry_run_policy(self.config),grip_failure=grip_failure_policy(self.config))
            with timing.span('prepare_plan.cycle_ready'):cycle.ready(handle['task_id'],plan,digest_memo=getattr(self.planner,'digest_memo',lambda:None)())
            cycle.on_transition=self._cycle_transition
            if self.after_cycle_mode()=='RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE':
                from collections import deque
                cycle.rest_samples=deque(maxlen=100)
            old=self.journal
            with self.lock:
                self.task_id=handle['task_id'];self.folder=handle['folder'];self.journal=journal
                self.observation=handle['observation'];self.boxes=list(handle['boxes']);self.scene=handle['scene']
                self.plan=plan;self.cycle=cycle;self.phase='PLAN_READY';self.reason=''
                self.plan_validity_origin_s=handle['plan_ready_s']
                self.approach_deadline=handle.get('deadline') if field_layered.enabled(self.config) else None
            if old is not None and old is not journal:old.close()
            journal(kind='batch_promoted',batch=handle['batch'],plan_age_s=time.monotonic()-handle['plan_ready_s'],
                    **({'plan_process':dict(pre.status)} if getattr(pre,'payload',None) is not None else {}))
            self.notify('plan',plan)
            return plan
        except Exception as e:
            try:handle['journal'](kind='batch_promote_refused',reason=str(e))
            except Exception:pass
            raise
        finally:self.busy=False
    def check_contact(self,q,plan):
        check=actual_contact_decision(self.model.tcp(q),plan['candidate'],getattr(self,'config',None))
        self.journal(kind='actual_contact_fk',q_actual=q.tolist(),seal=check)
        if not check['valid']:raise ValueError('ACTUAL_CONTACT_POSE_NOT_SEALED')
    def check_release(self,q,plan):
        b=plan['binding']['physical_cycle'];result=self.planner.release_check(q,np.asarray(b['attachment']),plan['target'],b.get('release_world',[]))
        from . import field_layered
        if field_layered.enabled(getattr(self,'config',None)):
            if self.lift_height_changed(self.observation):
                raise ValueError('HEIGHT_CHANGED_REOBSERVE_REPLAN')
            result['field_layered']=field_layered.release_geometry(self.planner,plan,q)
        self.journal(kind='actual_return_release_pose',q_actual=q.tolist(),check=result)
    def reject(self,error,background=False):
        self.reason=str(error);self.phase='FAILED';self.planner.authority.invalidate()
        evidence=getattr(error,'evidence',None)
        if self.journal:self.journal(kind='rejected',reason=self.reason,evidence=evidence,physical_result='NOT_RUN')
        if self.folder:
            path=self.folder/'result.json'
            record=dict(task_id=self.task_id,state='REJECTED',reason=self.reason,evidence=evidence,physical_result='NOT_RUN')
            def write():
                try:path.write_text(json.dumps(record,indent=2))
                except Exception as failure:self.rejection_record_error=str(failure)
            if background:
                dispatch=getattr(self.journal,'defer',None)
                if dispatch is not None:
                    self.rejection_record_thread=timing.dispatch_write(write,dispatch)
                    if self.rejection_record_thread.error is not None:self.rejection_record_error=str(self.rejection_record_thread.error)
                else:
                    self.rejection_record_thread=threading.Thread(target=write,daemon=True,name='planning-rejection-record')
                    self.rejection_record_thread.start()
            else:path.write_text(json.dumps(record,indent=2))
        self.notify('error',self.reason)
    def clear_stop_request(self):
        """The operator starts something new (job start, plan click): an earlier stop no longer cancels it.
        In CONTINUOUS_STANDING mode no observe step clears the flag, so every job after a stop ended
        NO_COMPLETE_PLAN: CANCELLED (field jobs 14347a97, 162ea07a, 2026-12-16). Called only at that click,
        never inside a round: a stop pressed from then on stays set. Returns whether a stop was pending."""
        with self.lock:
            if self.active or self.vacuum.holding or (self.cycle and self.cycle.state=='STOP_UNCONFIRMED'):raise ValueError('TASK_ACTIVE_OR_HELD_LOAD')
            pending=self.stop_event.is_set();self.stop_event.clear()
            return pending
    def stop(self):
        self.stop_event.set()
        if self.cycle:self.cycle.stop_requested.set()
        self.service.request_stop();self.planner.authority.invalidate();self.vacuum.inhibit()
        # A lift that may be moving is stopped by its own thread (0x82); never blocks here.
        if getattr(self,'lift',None) is not None:self.lift.request_stop()
        # A Cycle tick may currently hold its lock across an IPC read. Signal
        # immediately; the independent supervisor performs the locked transition.
        # Tk must not wait for either this lock or inference completion.
    def _monitor(self):
        # This thread is the cycle's only ticker: it must survive any error.
        # A failure stops an active cycle (never releasing a load) and the next
        # iteration keeps ticking so the stop can still be confirmed or latched.
        saved=[None];last_error=None
        while not self.closing.wait(.02):
            try:self._monitor_once(saved);last_error=None
            except Exception as e:
                message=f'SUPERVISOR_ERROR:{type(e).__name__}:{e}'
                try:
                    c=self.cycle
                    if c and c.state not in TERMINAL:c.stop(message)
                except Exception:pass
                if message!=last_error:
                    last_error=message
                    try:self.notify('error','任务监视线程异常（已停止当前循环并继续监视）：'+message)
                    except Exception:pass
    def _monitor_once(self,saved):
        c=self.cycle
        if c and self.stop_event.is_set() and c.state not in TERMINAL|{'STOPPING'}:
            c.stop(cancelled=True)
        if c and c.active and not self.busy:
            try:
                # Any session transition, camera included, stops the cycle
                # (user confirmed 2026-11-13 that a camera fault aborts loaded
                # motion too). The stop never releases a held load.
                if self.observation.generation!=self.backend.observation_generation:
                    c.stop('CONNECTION_OR_CONFIG_CHANGED')
                if self.journal.error or not self.journal.thread.is_alive():c.stop('LOG_WRITE_FAILED:'+str(self.journal.error))
                for writer in (getattr(self,'evidence',None),getattr(self.planner,'evidence',None)):
                    if writer is not None and not writer.alive:c.stop('LOG_WRITE_FAILED:'+str(writer.error))
            except Exception as e:c.stop(f'SUPERVISOR_ERROR:{type(e).__name__}:{e}')
            c.tick();self.phase=c.state;self.reason=c.reason
        if c and c.state=='STOP_UNCONFIRMED' and not self.busy:
            if c.refresh_stop_confirmation():
                self.phase=c.state
                self.reason='历史停机原因（控制器已恢复，停止已确认）：'+c.reason
        self._save_result(c,saved)
    def _save_result(self,c,saved):
        """Write each terminal cycle state once; saved[0] holds the last written key."""
        if c and c.state in TERMINAL and saved[0]!=(self.task_id,c.state):
            saved[0]=(self.task_id,c.state);status=c.status()
            try:
                (self.folder/'result.json').write_text(json.dumps(status,indent=2))
                self.notify('result',status)
            except Exception as e:c.stop('RESULT_WRITE_FAILED:'+str(e))
            # Measurement only: this cycle's spans, written after it is terminal.
            timing.write_later(self.folder/'timing-execute.json','execute',dict(task_id=self.task_id,final_state=c.state),
                               since=getattr(self,'execute_entered',None))
    def close_hazards(self):
        """Why closing now ends the software supervision of a cycle or a held load (empty: nothing)."""
        out=[]
        if self.cycle and self.cycle.state=='STOP_UNCONFIRMED':out.append('机械臂停止未确认（控制器报警或没有实测停止反馈）')
        elif self.cycle and self.cycle.active:out.append(f'本轮循环还在进行（{self.cycle.state}），退出前先发软件停止')
        if self.vacuum.holding:out.append('吸具可能仍持箱：退出不会释放真空，阀门保持当前状态')
        if getattr(self,'lift',None) is not None and self.lift.blocking_reason():
            out.append(self.lift.blocking_reason()+'：退出前先发停止升降；停住前请看现场')
        return out

    def close(self,force=False):
        """``force`` (user 2026-12-15 "任何时候界面都应该能退出"): the operator confirmed closing with close_hazards();
        the software stop is still sent first, an active cycle gets up to FORCED_CLOSE_STOP_WAIT_S to stop, then the
        process closes without releasing the vacuum, moving the arm or confirming the stop (recorded in the task)."""
        hazards=self.close_hazards()
        self.stop()
        if hazards and force:
            deadline=time.monotonic()+FORCED_CLOSE_STOP_WAIT_S
            lift=getattr(self,'lift',None)
            while ((self.cycle and self.cycle.active) or (lift is not None and lift.blocking_reason())) and time.monotonic()<deadline:time.sleep(.05)
            hazards=self.close_hazards()
            try:
                if self.journal:self.journal(kind='forced_close',hazards=hazards,cycle_state=self.cycle.state if self.cycle else None,
                                             vacuum_holding=bool(self.vacuum.holding),valve_state_not_changed=True,
                                             basis='用户 2026-12-15 "任何时候界面都应该能退出"; the operator confirmed closing')
            except Exception:pass
        elif self.cycle and (self.cycle.active or self.cycle.state=='STOP_UNCONFIRMED'):raise ValueError('等待实测停止确认，连接暂时保留')
        elif self.vacuum.holding:raise ValueError('吸具可能仍持箱：保持真空，请现场确认后点“⟲ 真空复位（释放）”，窗口暂时保留')
        elif getattr(self,'lift',None) is not None and self.lift.blocking_reason():raise ValueError(self.lift.blocking_reason()+'：已发停止升降，等它停住再关闭')
        self.closing.set();self.thread.join(.3)
        if getattr(self,'lift',None) is not None:self.lift.close()
        if self.standing_observer is not None:self.standing_observer.close()
        if self.scene_pool is not None:self.scene_pool.close()
        if getattr(self,'contact_pool',None) is not None:self.contact_pool.close()
        if getattr(self,'box_pool',None) is not None:self.box_pool.close()
        if self.journal:self.journal.close()
        if self.evidence is not None:self.evidence.close();self.evidence=None
        if getattr(self,'plan_process',None) is not None:self.plan_process.close()
        if getattr(self,'gc_recorder',None) is not None:self.gc_recorder.close()
        self.planner.close()
        if force:self.service.close(force=True)
        else:self.service.close()
