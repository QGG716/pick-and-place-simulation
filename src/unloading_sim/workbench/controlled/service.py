"""Separate execution process: GUI/inference/planning cannot hold its GIL."""
import json
import multiprocessing as mp
from pathlib import Path
from queue import SimpleQueue
import signal
import threading
import time
import uuid
from .engine import Supervisor,MonitorConfig,TERMINAL,SubmissionRejected
from .transport import RealmanTransport,payload_matches
from .trajectory import expected_controller_payload
from .. import timing


def check_send_thread_progress(engine, elapsed):
    late = engine.state == 'EXECUTING' and elapsed > .02
    if late:
        if getattr(engine, 'send_timing', None) is None:
            engine.stop('SEND_THREAD_STALLED')
        elif not getattr(engine, '_send_stall_recorded', False):
            engine.emit('send_thread_stalled_record_only', elapsed_s=elapsed, limit_s=.02)
    engine._send_stall_recorded = late


def read_controller_payload(transport,mass):
    """Called only by the owner while idle, never on the timed sending thread."""
    code,tool=transport.sender.rm_get_current_tool_frame()
    result=dict(sdk_code=code,tool=tool,matches=code==0 and payload_matches(tool,mass),
                required_kg=mass,received_s=time.monotonic())
    transport.capabilities['payload_check']=result
    return result


def payload_error(result):
    if result['sdk_code']:
        return f"CONTROLLER_TOOL_QUERY_FAILED: 工具负载读取失败，SDK 返回 {result['sdk_code']}；未发送运动。"
    tool=result['tool'] if isinstance(result['tool'],dict) else {}
    mass_code=f"{result['required_kg']:g}".replace('.','_')
    return (f"CONTROLLER_PAYLOAD_MUST_MATCH_{mass_code}_KG: 控制器当前工具 {tool.get('name','—')} 的负载为 "
            f"{tool.get('payload','未知')} kg，需要 {result['required_kg']:g} kg。请在控制器中选择/设置本次确认的控制器负载，"
            '然后点击“刷新工具负载（只读）”并重新规划。5 kg 是机械臂额定能力。未发送运动。')


SENDER_REALTIME_PRIORITY=20


def sender_realtime(setting=None):
    """Ask SCHED_FIFO for the calling (sender) thread; fall back to the normal
    class and say so. Returns the record stored in the controller capabilities."""
    import os
    setting=setting or {}
    if setting.get('mode')=='DISABLED':
        return dict(requested='NONE',obtained='SCHED_OTHER',reason='DISABLED_BY_CONFIGURATION')
    priority=int(setting.get('priority',SENDER_REALTIME_PRIORITY))
    record=dict(requested='SCHED_FIFO',priority=priority)
    try:
        os.sched_setscheduler(0,os.SCHED_FIFO,os.sched_param(priority))
        record.update(obtained='SCHED_FIFO')
    except (PermissionError,OSError,AttributeError,ValueError) as error:
        record.update(obtained='SCHED_OTHER',error=f'{type(error).__name__}: {error}',
                      hint='grant rtprio (e.g. /etc/security/limits.d) to the field user and log in again')
    try:record['policy_now']=int(os.sched_getscheduler(0))
    except Exception:pass
    return record


# Helper threads of the execution process (user request 2026-12-01 "SEND_DEADLINE_MISSED
# ... 必须要根治"; field ee697260 / ab7f5e7b: the SCHED_FIFO sender did not run for
# 8.4 ms and 7.8 ms after a punctual send while the normal-priority UDP
# receiver of the same process ran - the sender waited for the interpreter
# lock held by a normal-priority thread that the scheduler had preempted for
# other processes, a priority inversion the 0.5 ms switch interval cannot
# end). Every Python thread of this process that can hold that lock runs
# SCHED_FIFO below the sender, so no normal process can preempt the holder;
# and the process runs on CPUs reserved for it (the UI process and its other
# children leave them). No system change, no threshold change.
HELPER_REALTIME_PRIORITY=10
EXECUTION_CPU_COUNT=2
MIN_CPUS_FOR_RESERVATION=8


def thread_realtime(role,setting=None):
    """SCHED_FIFO (HELPER_REALTIME_PRIORITY) for the calling helper thread; the record says what was obtained."""
    import os
    setting=setting or {}
    if setting.get('mode')=='DISABLED':return dict(role=role,requested='NONE',obtained='SCHED_OTHER',reason='DISABLED_BY_CONFIGURATION')
    priority=int(setting.get('priority',HELPER_REALTIME_PRIORITY))
    if not 1<=priority<SENDER_REALTIME_PRIORITY:raise ValueError('HELPER_REALTIME_PRIORITY_MUST_BE_BELOW_THE_SENDER')
    record=dict(role=role,requested='SCHED_FIFO',priority=priority)
    try:
        os.sched_setscheduler(0,os.SCHED_FIFO,os.sched_param(priority));record['obtained']='SCHED_FIFO'
    except (PermissionError,OSError,AttributeError,ValueError) as error:
        record.update(obtained='SCHED_OTHER',error=f'{type(error).__name__}: {error}')
    return record


def reserved_cpus(setting=None):
    """The CPUs reserved for the execution process (the last EXECUTION_CPU_COUNT), or None."""
    import os
    # Off unless a configuration asks for it (mode RESERVED): the 2026-12-01
    # benchmark (tools/sender_stall_bench.py) stalled the pinned sender once
    # for 863 ms - confined to two CPUs the real-time scheduler cannot move a
    # waiting FIFO thread off a CPU busy in non-preemptible kernel work
    # (PREEMPT_VOLUNTARY; pm_runtime_work hogged CPUs >10 ms hundreds of times).
    setting=setting or {}
    if setting.get('mode','DISABLED')!='RESERVED':return None
    count=int(setting.get('count',EXECUTION_CPU_COUNT))
    total=os.cpu_count() or 0
    if total<MIN_CPUS_FOR_RESERVATION or not 1<=count<=total//4:return None
    return set(range(total-count,total))


def _set_process_affinity(cpus):
    """Affinity of every existing thread of this process (threads created later inherit it)."""
    import os
    applied=0
    for tid in [int(t) for t in os.listdir('/proc/self/task')]:
        try:os.sched_setaffinity(tid,cpus);applied+=1
        except OSError:pass
    return applied


def pin_execution_process(setting=None):
    """The execution process onto its reserved CPUs (called first in worker())."""
    import os
    cpus=reserved_cpus(setting)
    if cpus is None:return dict(mode='NOT_RESERVED',cpus=sorted(os.sched_getaffinity(0)),cpu_count=os.cpu_count())
    try:threads=_set_process_affinity(cpus);return dict(mode='RESERVED',cpus=sorted(os.sched_getaffinity(0)),threads=threads,cpu_count=os.cpu_count())
    except OSError as error:return dict(mode='FAILED',error=str(error),cpus=sorted(os.sched_getaffinity(0)))


def leave_execution_cpus(setting=None):
    """The UI process (called first in the entries' main) leaves the reserved
    CPUs to the execution process; its later threads and children inherit."""
    import os
    cpus=reserved_cpus(setting)
    if cpus is None:return dict(mode='NOT_RESERVED',cpus=sorted(os.sched_getaffinity(0)))
    rest=set(range(os.cpu_count()))-cpus
    try:threads=_set_process_affinity(rest);return dict(mode='UI_LEAVES_RESERVED',reserved=sorted(cpus),cpus=sorted(os.sched_getaffinity(0)),threads=threads)
    except OSError as error:return dict(mode='FAILED',error=str(error))


SENDER_SWITCH_INTERVAL_S=.0005


def sender_switch_interval(setting=None):
    """Interpreter thread switch interval of the execution process.

    The timed sender shares this process with the record writer and the
    feedback receiver; with the interpreter default of 5 ms a woken sender may
    wait that long for the lock held by another thread (field 2026-11-26 task
    121c71bb: the sender woke 2.6 ms late after 4672 of 7000 loaded-return
    points, SEND_DEADLINE_MISSED; jitter otherwise <= 0.7 ms). 0.5 ms, as the
    planning process uses since 2026-11-23 (python_switch_interval_s). No
    monitor threshold changes."""
    import sys
    value=SENDER_SWITCH_INTERVAL_S if setting is None else float(setting)
    if not 1e-4<=value<=5e-3:raise ValueError('SENDER_SWITCH_INTERVAL_OUT_OF_RANGE: 1e-4 .. 5e-3 s')
    previous=sys.getswitchinterval();sys.setswitchinterval(value)
    return dict(requested_s=value,obtained_s=sys.getswitchinterval(),previous_s=previous)


class GcGuard:
    """Garbage collection kept out of the timed send (field 2026-11-26 task
    37188dbb: after sending point 726 the sender loop did nothing for 5.7 ms,
    SEND_DEADLINE_MISSED with the 0.5 ms switch interval in force; a full
    collection over this process with the loaded trajectory takes 2.6-3.9 ms
    even in a bare process). Before the send starts: one full collection, and
    after the engine accepted the package every object then alive is frozen
    (gc.freeze), so the collections during the motion scan only the few new
    objects. When the task ends: unfreeze and collect while idle. Pauses
    during the motion are measured and reported (gc_summary event)."""
    def __init__(self):
        import gc
        self.gc=gc;self.frozen=False;self.active=False;self._start=None;self.stats=None
        gc.callbacks.append(self._callback)
    def _callback(self,phase,info):
        if not self.active:return
        now=time.perf_counter()
        if phase=='start':self._start=now;return
        if self._start is None:return
        pause=(now-self._start)*1000.;self._start=None
        s=self.stats;s['collections']+=1;s['by_generation'][str(info.get('generation'))]=s['by_generation'].get(str(info.get('generation')),0)+1
        if pause>s['max_pause_ms']:s.update(max_pause_ms=pause,max_pause_generation=info.get('generation'))
    def before_send(self):
        started=time.perf_counter();self.gc.collect()
        self.stats=dict(collections=0,by_generation={},max_pause_ms=0.,max_pause_generation=None,
                        pre_send_full_collection_ms=(time.perf_counter()-started)*1000.)
    def sending(self):
        self.gc.freeze();self.frozen=True;self.active=True
        self.stats['frozen_objects']=self.gc.get_freeze_count()
    def finished(self):
        self.active=False;summary=dict(self.stats or {})
        if self.frozen:
            self.gc.unfreeze();self.frozen=False
            started=time.perf_counter();self.gc.collect();summary['post_task_full_collection_ms']=(time.perf_counter()-started)*1000.
        return summary


FEEDBACK_CAUGHT_UP_AGE_S=.006   # one 5 ms feedback period + 1 ms
FEEDBACK_CATCH_UP_MAX_WAIT_S=.2


def wait_feedback_caught_up(transport,stop_event,clock=time.monotonic,sleep=time.sleep):
    """Before a segment is accepted, wait until the feedback receiver has caught up after the pre-send collection.

    Field 2026-12-18 (jobs 2e231a91 and 1aa48a9, tree 20261218-5c8b63bd-all): the full collection before each
    send held this process 36-57 ms; the receiver then worked off the queued UDP packets just when the first
    command was due (accept + 2 periods), the timed thread did not run for ~4 ms and the empty return stopped
    SEND_DEADLINE_MISSED with no point sent. Here the clock of the segment starts only once the latest processed
    sample is at most FEEDBACK_CAUGHT_UP_AGE_S old (the arm is at rest; nothing is sent meanwhile). After
    FEEDBACK_CATCH_UP_MAX_WAIT_S the submit goes on unchanged and the engine's own freshness rules decide.
    No monitor threshold changes (user 2026-12-18 "可以，改完建新树")."""
    started=clock();age=None
    while True:
        sample=getattr(transport,'latest',None);now=clock()
        if sample is not None and isinstance(sample.get('received_s'),(int,float)):
            age=now-sample['received_s']
            if 0<=age<=FEEDBACK_CAUGHT_UP_AGE_S:
                return dict(rule='FEEDBACK_CAUGHT_UP',waited_s=now-started,feedback_age_s=age,age_limit_s=FEEDBACK_CAUGHT_UP_AGE_S)
        if now-started>=FEEDBACK_CATCH_UP_MAX_WAIT_S or stop_event.is_set():
            return dict(rule='NOT_CAUGHT_UP_WITHIN_THE_WAIT_ENGINE_RULES_DECIDE',waited_s=now-started,feedback_age_s=age,
                        age_limit_s=FEEDBACK_CAUGHT_UP_AGE_S,max_wait_s=FEEDBACK_CATCH_UP_MAX_WAIT_S)
        sleep(.0005)


def motion_task_dir(config,package,task_id):
    """The record folder of one submitted segment (the execution process creates it)."""
    root=Path(config['record_root'])
    if package.get('schema')=='eco65_single_carton_segment_v1':
        cycle_id=package['binding']['physical_cycle']['task_id']
        if len(cycle_id)!=32 or any(x not in '0123456789abcdef' for x in cycle_id):raise ValueError('INVALID_CYCLE_TASK_ID')
        root=root/cycle_id/'motion'
    return root/task_id


# User decision 2026-12-14 "一是1-5都改" (item 3; field tree 20261214-fbe072a: the execution process serialised each
# 6-14 MB segment package with indent before the motion started, 0.2-0.7 s per segment start):
# ``trajectory_package_record {mode: BACKGROUND_IN_UI_PROCESS, basis}`` (absent = unchanged). The execution process
# no longer writes trajectory-package.json before the engine accepts the segment; after its acceptance the UI process
# writes the same bytes (json indent 2, allow_nan False) in one low-priority background thread, streamed (no long
# interpreter-lock hold), into a .partial file renamed when complete, plus trajectory-package-record.json (times,
# bytes). Not in the execution process: its helper threads run SCHED_FIFO below the sender to avoid priority
# inversion (2026-12-01), and a 14 MB dump there would share the sender's interpreter lock during the motion.
# A failed write refuses every later submit (PACKAGE_RECORD_WRITE_FAILED), as the record writer does.
PACKAGE_RECORD_MODE='BACKGROUND_IN_UI_PROCESS'


def package_record_settings(value):
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode')!=PACKAGE_RECORD_MODE or set(value)-{'mode','basis'}
            or not str(value.get('basis','')).strip()):
        raise ValueError('TRAJECTORY_PACKAGE_RECORD_INVALID: {mode: '+PACKAGE_RECORD_MODE+', basis}')
    return dict(mode=PACKAGE_RECORD_MODE,basis=str(value['basis']))


class PackageRecordWriter:
    """One background thread of the UI process writing accepted segment packages (trajectory_package_record)."""
    def __init__(self):
        import queue
        self.queue=queue.SimpleQueue();self.error=None;self.pending=0;self.lock=threading.Lock()
        self.thread=threading.Thread(target=self._run,daemon=True,name='package-record');self.thread.start()
    def put(self,task_dir,package):
        with self.lock:self.pending+=1
        self.queue.put((Path(task_dir),package,time.monotonic()))
    def _run(self):
        import os
        try:os.setpriority(os.PRIO_PROCESS,threading.get_native_id(),19)
        except (OSError,AttributeError):pass
        while True:
            item=self.queue.get()
            if item is None:return
            task_dir,package,queued=item;started=time.monotonic()
            try:
                partial=task_dir/'trajectory-package.json.partial'
                with open(partial,'w') as handle:json.dump(package,handle,indent=2,allow_nan=False)
                size=partial.stat().st_size;os.replace(partial,task_dir/'trajectory-package.json')
                (task_dir/'trajectory-package-record.json').write_text(json.dumps(dict(
                    mode=PACKAGE_RECORD_MODE,queued_monotonic_s=queued,started_monotonic_s=started,
                    written_monotonic_s=time.monotonic(),write_s=time.monotonic()-started,bytes=size)))
            except Exception as error:
                self.error=f'{type(error).__name__}: {error}'
                try:(task_dir/'trajectory-package-record.json').write_text(json.dumps(dict(mode=PACKAGE_RECORD_MODE,error=self.error)))
                except Exception:pass
            finally:
                with self.lock:self.pending-=1
    def close(self,timeout=30.):
        self.queue.put(None);self.thread.join(timeout)


def worker(pipe, mapping, config, stop_event, cancel_epoch=None):
    pinned=pin_execution_process(config.get('execution_cpus'))
    switch=sender_switch_interval(config.get('sender_switch_interval_s'))
    gc_guard=GcGuard()
    # memory_guard.lock_execution_memory (user decision 2026-12-09; absent = unchanged): this process's
    # pages stay in RAM; a requested lock that was not obtained refuses every submit.
    memory_lock=None
    if config.get('memory_lock'):
        from .memory_lock import ExecutionMemoryLock
        memory_lock=ExecutionMemoryLock(config['memory_lock']);memory_lock.lock()
    transport=RealmanTransport(mapping,config);transport.external_stop=stop_event;events=SimpleQueue();record_file=None
    if memory_lock is not None:transport.capabilities['memory_lock']=memory_lock.result
    transport.capabilities['sender_switch_interval']=switch
    transport.capabilities['execution_cpus']=pinned
    scheduling=transport.capabilities.setdefault('thread_scheduling',{})
    transport.thread_realtime=lambda role:scheduling.__setitem__(role,thread_realtime(role,config.get('helper_realtime')))
    transport.thread_realtime('command_loop')
    def write_records():
        nonlocal record_file
        transport.thread_realtime('record_writer')
        while True:
            msg=events.get()
            if msg is None:return
            if '_file' in msg:
                # Opened synchronously by the submit path before the engine
                # accepts the package; a failure there rejects the submit.
                try:
                    if record_file:record_file.close()
                except Exception:pass
                record_file=msg['_file']
            elif '_queued_dropped' in msg:
                # segment_chain: the queued segment never started (a stop before the chain point).
                d=msg['_queued_dropped']
                try:
                    d['handle'].write(json.dumps(dict(kind='result',state='CANCELLED',reason='CHAINED_SEGMENT_DROPPED:'+str(d['reason']),
                                                      task_id=d['task_id'],hardware_motion='NOT_STARTED',monotonic_s=time.monotonic()))+'\n')
                    (Path(d['handle'].name).parent/'result.json').write_text(json.dumps(dict(task_id=d['task_id'],state='CANCELLED',
                        reason='CHAINED_SEGMENT_DROPPED:'+str(d['reason']),hardware_motion='NOT_STARTED'),indent=2))
                    d['handle'].close()
                except Exception:pass
            elif '_timing' in msg:
                # Measurement only (ECO65_TIMING=1): submit steps of this task,
                # written by this record thread after the engine accepted it.
                try:Path(msg['_timing']['task_dir'],'submit-timing.json').write_text(json.dumps(msg['_timing'],default=str))
                except Exception:pass
            elif record_file:
                try:
                    record_file.write(json.dumps(msg,allow_nan=False)+'\n')
                    if msg['kind']=='result':
                        (Path(record_file.name).parent/'result.json').write_text(json.dumps(msg,indent=2))
                except Exception:engine.stop('LOG_WRITE_FAILED')
    writer=threading.Thread(target=write_records,daemon=True);writer.start()
    # tracking_lag_allowance (user decision 2026-12-11, engine.tracking_lag_settings); absent = plain tracking error.
    lag=config.get('tracking_lag_allowance')
    # arrival_rule (user decision 2026-12-14 "到位规则取消", engine.arrival_rule_settings); absent = the reviewed arrival rule.
    arrival=config.get('arrival_rule')
    engine=Supervisor(transport,time.monotonic,events.put,MonitorConfig(**config.get('monitor',{})),
                      **({} if config.get('send_timing') is None else dict(send_timing=config['send_timing'])),
                      **({} if lag is None else dict(tracking_lag=lag)),**({} if arrival is None else dict(arrival_rule=arrival)))
    closing=threading.Event();last_tick=time.monotonic()
    def run():
        nonlocal last_tick
        # Real-time priority for the timed sender thread where the system
        # grants it (AGENTS 2026-11-16 section 4: no system change, report the
        # class obtained). Field 2026-11-26 task 3ffe1c25: one >2 ms stall of
        # the normal-priority sender stopped the loaded return
        # (SEND_DEADLINE_MISSED; p99 jitter otherwise 0.6 ms). Thresholds unchanged.
        transport.capabilities['sender_scheduling']=sender_realtime(config.get('sender_realtime'))
        while not closing.is_set():
            try:
                if stop_event.is_set():engine.cancel()
                engine.tick(transport.latest)
            except Exception as e:engine.stop('SUPERVISOR_ERROR:'+str(e))
            last_tick=time.monotonic()
            # No backlog loop: at most one command per tick.
            time.sleep(.0005)
    thread=threading.Thread(target=run,daemon=True,name='timed-canfd');thread.start()
    active_package=None
    try:
        while True:
            if stop_event.is_set():
                engine.cancel()
            # Independent watchdog still requests stop if a vendor call stalls,
            # and latches STOP_UNCONFIRMED when the stop timeout passes while
            # the timed thread cannot run tick() itself.
            check_send_thread_progress(engine,time.monotonic()-last_tick)
            if engine.state=='STOPPING' and time.monotonic()-last_tick>.02:engine.expire_stalled_stop()
            if gc_guard.active and engine.state in TERMINAL:
                events.put(dict(kind='gc_summary',engine_state=engine.state,**gc_guard.finished()))
            if not pipe.poll(.01):continue
            ident,op,arg=pipe.recv()
            received=time.monotonic();lap=timing.Laps('child.submit.') if op=='submit' else None
            attempt_dir=None;attempt_id=None;chained=None
            try:
                if op=='connect':
                    if engine.state=='STOP_UNCONFIRMED':raise RuntimeError('STOP_UNCONFIRMED_REQUIRES_LOCAL_INTERVENTION')
                    engine.reset_continuity();value=transport.connect(*arg)
                elif op=='snapshot':value=transport.latest
                elif op=='feedback':value=dict(engine.feedback(transport.latest),connected=transport.connected,capabilities=transport.capabilities)
                elif op=='check_payload':
                    if not transport.connected:raise RuntimeError('DISCONNECTED')
                    if engine.state not in {'READY','SUCCEEDED','CANCELLED','FAILED'}:raise RuntimeError('TASK_ACTIVE_OR_STOP_UNCONFIRMED')
                    value=read_controller_payload(transport,expected_controller_payload(config))
                elif op=='submit':
                    sent=arg.get('timing_sent_monotonic')
                    ticket=arg.get('cancel_epoch');deferred=bool(arg.get('defer_package_record'));chain=arg.get('chain');arg=arg.get('package',arg)
                    if not transport.connected:raise RuntimeError('DISCONNECTED')
                    if engine.state not in {'READY','SUCCEEDED','CANCELLED','FAILED'}:raise RuntimeError('TASK_ACTIVE_OR_STOP_UNCONFIRMED')
                    task_id=uuid.uuid4().hex
                    task_dir=motion_task_dir(config,arg,task_id);task_dir.mkdir(parents=True)
                    attempt_dir,attempt_id=task_dir,task_id
                    lap('mkdir')
                    if timing.ENABLED and not deferred:
                        dumping=time.monotonic();text=json.dumps(arg,indent=2,allow_nan=False);dumps_s=time.monotonic()-dumping
                        writing=time.monotonic();(task_dir/'trajectory-package.json').write_text(text)
                        timing.add('child.submit.trajectory_package_json_dumps',dumping,dumps_s,bytes=len(text))
                        timing.add('child.submit.trajectory_package_json_write',writing,time.monotonic()-writing,bytes=len(text))
                        lap.t=time.monotonic()
                    elif deferred:pass  # trajectory_package_record BACKGROUND_IN_UI_PROCESS: written by the UI process after acceptance
                    else:(task_dir/'trajectory-package.json').write_text(json.dumps(arg,indent=2,allow_nan=False))
                    (task_dir/'task.json').write_text(json.dumps({'task_id':task_id,'directory':str(task_dir),
                                                                  **({} if not deferred else dict(trajectory_package=PACKAGE_RECORD_MODE))}))
                    lap('task_json_write')
                    transport.check_limits(arg['prepared'])
                    lap('check_limits')
                    if memory_lock is not None:
                        memory_lock.refresh();memory_lock.require()   # libraries loaded since (the SDK at connect)
                        lap('memory_lock')
                    if cancel_epoch is not None:
                        with cancel_epoch.get_lock():
                            if ticket!=cancel_epoch.value:raise RuntimeError('SUBMISSION_CANCELLED_BEFORE_MOTION')
                            stop_event.clear()
                    else:stop_event.clear()
                    lap('cancel_epoch_check')
                    # No active sender while this bounded TCP query occurs.
                    payload=read_controller_payload(transport,expected_controller_payload(config))
                    lap('controller_payload_query')
                    transport.capabilities['submit_tool_frame']=payload['tool']
                    (task_dir/'controller.json').write_text(json.dumps(transport.capabilities,indent=2))
                    lap('controller_json_write')
                    if not payload['matches']:raise RuntimeError(payload_error(payload))
                    if stop_event.is_set():raise RuntimeError('SUBMISSION_CANCELLED_BEFORE_MOTION')
                    # A task without its event record never starts.
                    then=None
                    if chain is not None:
                        # segment_chain (user decision 2026-12-14 item 2): the contact segment, prepared here before the
                        # motion starts and queued in the engine behind the approach (engine.CHAIN_MODE).
                        chained_id=uuid.uuid4().hex;chained_dir=motion_task_dir(config,chain,chained_id);chained_dir.mkdir(parents=True)
                        chained=(chained_dir,chained_id,None)
                        if not deferred:(chained_dir/'trajectory-package.json').write_text(json.dumps(chain,indent=2,allow_nan=False))
                        (chained_dir/'task.json').write_text(json.dumps({'task_id':chained_id,'directory':str(chained_dir),'chained_after':task_id,
                                                                         **({} if not deferred else dict(trajectory_package=PACKAGE_RECORD_MODE))}))
                        transport.check_limits(chain['prepared'])
                        (chained_dir/'controller.json').write_text(json.dumps(dict(transport.capabilities,
                            submit_tool_frame_rule='CHECKED_AT_THE_CHAINED_PREDECESSOR_SUBMIT',chained_after=task_id),indent=2))
                        try:chained_handle=open(chained_dir/'events.jsonl','a',buffering=1)
                        except OSError as error:raise RuntimeError('LOG_OPEN_FAILED_NO_MOTION:'+str(error)) from error
                        chained=(chained_dir,chained_id,chained_handle)
                        then=dict(prepared=chain['prepared'],task_id=chained_id,handle=chained_handle)
                        lap('chained_segment_prepared')
                    try:handle=open(task_dir/'events.jsonl','a',buffering=1)
                    except OSError as error:raise RuntimeError('LOG_OPEN_FAILED_NO_MOTION:'+str(error)) from error
                    events.put({'_file':handle})
                    lap('events_file_open')
                    if stop_event.is_set():raise RuntimeError('SUBMISSION_CANCELLED_BEFORE_MOTION')
                    gc_guard.before_send()
                    caught_up=wait_feedback_caught_up(transport,stop_event)
                    if stop_event.is_set():raise RuntimeError('SUBMISSION_CANCELLED_BEFORE_MOTION')
                    value=engine.submit(arg['prepared'],transport.latest,task_id,then=then);active_package=arg
                    if chain is not None:value=[task_id,chained_id];chained=None
                    gc_guard.sending()
                    events.put(dict(kind='start_after_feedback_caught_up',monotonic_s=time.monotonic(),task_id=task_id,**caught_up))
                    lap('engine_submit')
                    if timing.ENABLED:
                        # Only this submit's own spans: never serialize unrelated spans here.
                        spans,overhead=timing.recorder.take(since=received)
                        events.put({'_timing':dict(schema='eco65_timing_v1',phase='child_submit',task_id=task_id,task_dir=str(task_dir),
                            clock='time.monotonic',parent_sent_monotonic_s=sent,child_received_monotonic_s=received,
                            pipe_transfer_s=None if sent is None else received-sent,first_send_due_monotonic_s=engine.start_time,
                            measurement_overhead_s=overhead,events=spans)})
                elif op=='cancel':
                    if arg!=engine.task_id:raise ValueError('UNKNOWN_TASK')
                    engine.cancel();value=None
                elif op in ('disconnect','close'):
                    if engine.state not in TERMINAL|{'READY'}:
                        engine.cancel();raise RuntimeError('STOPPING_WAIT_FOR_FEEDBACK')
                    if engine.state=='STOP_UNCONFIRMED':raise RuntimeError('STOP_UNCONFIRMED_KEEP_CONNECTION_AND_USE_LOCAL_STOP')
                    engine.reset_continuity();transport.disconnect();value=None
                    if op=='close':pipe.send((ident,True,value));break
                else:raise ValueError('UNKNOWN_OPERATION')
                pipe.send((ident,True,value))
            except Exception as e:
                if attempt_dir is not None and engine.task_id!=attempt_id:
                    (attempt_dir/'result.json').write_text(json.dumps(dict(task_id=attempt_id,state='REJECTED',reason=str(e),hardware_motion='NOT_STARTED')))
                if chained is not None:
                    try:
                        if chained[2] is not None:chained[2].close()
                        (chained[0]/'result.json').write_text(json.dumps(dict(task_id=chained[1],state='REJECTED',reason=str(e),hardware_motion='NOT_STARTED')))
                    except Exception:pass
                pipe.send((ident,False,str(e)))
    except (EOFError,BrokenPipeError,KeyboardInterrupt) as e:
        if isinstance(e,KeyboardInterrupt):
            # Terminal Ctrl-C reaches the whole process group. Stop the active
            # segment and wait for feedback; a repeated Ctrl-C must not skip it.
            signal.signal(signal.SIGINT,signal.SIG_IGN)
            engine.stop('TERMINAL_INTERRUPT_SOFTWARE_STOP',True)
        else:engine.cancel()
        deadline=time.monotonic()+engine.c.stop_timeout_s+.2
        while engine.state not in TERMINAL|{'READY'} and time.monotonic()<deadline:time.sleep(.01)
    finally:
        closing.set();thread.join(.2)
        # Never close transport while a vendor send or stop is still running.
        if not thread.is_alive() and engine.state!='STOP_UNCONFIRMED':transport.disconnect()
        events.put(None);writer.join(1)
        if record_file:record_file.close()


class ExecutionService:
    def __init__(self,mapping,config,authority,binding):
        self.mapping,self.config,self.authority,self.binding=mapping,config,authority,binding
        self.process=None;self._lock=threading.Lock();self._cache={'state':'DISCONNECTED','connected':False};self._id=0
        self._poisoned=False;self._active_id=None
        self.package_record=package_record_settings(config.get('trajectory_package_record'))
        self._package_writer=None
    def _call(self,op,arg=None):
        with self._lock:
            if self._poisoned:raise RuntimeError('IPC_FAILED_STOP_UNCONFIRMED_NO_RECONNECT')
            if self.process is None:
                if op!='connect':raise RuntimeError('DISCONNECTED')
                ctx=mp.get_context('spawn');self.pipe,child=ctx.Pipe()
                self.stop_event=ctx.Event()
                self.cancel_epoch=ctx.Value('Q',0)
                self.process=ctx.Process(target=worker,args=(child,self.mapping,self.config,self.stop_event,self.cancel_epoch),daemon=False);self.process.start();child.close()
            self._id+=1;ident=self._id
            if timing.ENABLED:
                if op=='submit' and isinstance(arg,dict):arg=dict(arg,timing_sent_monotonic=time.monotonic())
                with timing.aggregated('ipc.pipe_send',op):self.pipe.send((ident,op,arg))
            else:self.pipe.send((ident,op,arg))
            waiting=timing.now()
            if not self.pipe.poll(10):
                # Advance the cancel epoch too: a submit still inside its
                # pre-motion checks compares the epoch and would otherwise
                # clear a bare stop flag and start after this timeout.
                self._poisoned=True;self.request_stop();self.authority.invalidate()
                raise RuntimeError('EXECUTION_PROCESS_TIMEOUT_STOP_STATUS_UNKNOWN')
            got,ok,value=self.pipe.recv()
            timing.aggregate('ipc.wait_and_receive_reply',op,timing.now()-waiting)
            if got!=ident:raise RuntimeError('IPC_SEQUENCE_ERROR')
            # An explicit submit reply of failure is raised before engine
            # acceptance in the child: nothing was sent for that package.
            if not ok:raise (SubmissionRejected if op=='submit' else RuntimeError)(value)
            return value
    def connect(self,host,port):
        self.authority.invalidate();return self._call('connect',(host,port))
    def snapshot(self):return self._call('snapshot')
    def check_payload(self):return self._call('check_payload')
    def submission_ticket(self):
        return self.cancel_epoch.value if hasattr(self,'cancel_epoch') else None
    def submit(self,trajectory,*,cancel_ticket=None):
        # Source files rehashed here, immediately before the child rechecks start.
        ticket=self.submission_ticket() if cancel_ticket is None else cancel_ticket
        if trajectory.get('schema')=='eco65_single_carton_segment_v1':
            from ..contracts import HOST_SESSION
            observation=trajectory.get('binding',{}).get('physical_cycle',{}).get('observation',{})
            stamp=observation.get('stamp',{})
            if (stamp.get('source')!='LIVE' or stamp.get('host_session')!=HOST_SESSION or
                    observation.get('robot_sample',{}).get('source')!='LIVE'):
                self.authority.invalidate()
                raise SubmissionRejected('SINGLE_CARTON_REPLAY_OR_FOREIGN_OBSERVATION_REJECTED')
        # Consume even rejected starts: an old preview can never be retried.
        try:
            if timing.ENABLED:
                with timing.span('service.submit.binding_rehash'):binding=self.binding()
                with timing.span('service.submit.authority_claim'):self.authority.claim(trajectory,binding)
            else:self.authority.claim(trajectory,self.binding())
        except Exception as e:raise SubmissionRejected(str(e)) from e
        if self.package_record is None:
            with timing.span('service.submit.ipc'):task=self._call('submit',dict(package=trajectory,cancel_epoch=ticket))
            self._active_id=task;return task
        if self._package_writer is not None and self._package_writer.error:
            raise SubmissionRejected('PACKAGE_RECORD_WRITE_FAILED: '+self._package_writer.error)
        with timing.span('service.submit.ipc'):
            task=self._call('submit',dict(package=trajectory,cancel_epoch=ticket,defer_package_record=True))
        self._active_id=task
        if self._package_writer is None:self._package_writer=PackageRecordWriter()
        self._package_writer.put(motion_task_dir(self.config,trajectory,task),trajectory)
        return task
    def submit_chain(self,first,second,*,cancel_ticket=None):
        """segment_chain (engine.CHAIN_MODE): two consecutive segments in one submission, the second queued behind the
        first in the execution process. Both are claimed (permits consumed) before; returns [first_id, second_id]."""
        ticket=self.submission_ticket() if cancel_ticket is None else cancel_ticket
        for trajectory in (first,second):
            if trajectory.get('schema')=='eco65_single_carton_segment_v1':
                from ..contracts import HOST_SESSION
                observation=trajectory.get('binding',{}).get('physical_cycle',{}).get('observation',{})
                stamp=observation.get('stamp',{})
                if (stamp.get('source')!='LIVE' or stamp.get('host_session')!=HOST_SESSION or
                        observation.get('robot_sample',{}).get('source')!='LIVE'):
                    self.authority.invalidate()
                    raise SubmissionRejected('SINGLE_CARTON_REPLAY_OR_FOREIGN_OBSERVATION_REJECTED')
        try:
            binding=self.binding()
            for trajectory in (first,second):self.authority.claim(trajectory,binding)
        except Exception as e:raise SubmissionRejected(str(e)) from e
        deferred=self.package_record is not None
        if deferred and self._package_writer is not None and self._package_writer.error:
            raise SubmissionRejected('PACKAGE_RECORD_WRITE_FAILED: '+self._package_writer.error)
        with timing.span('service.submit.ipc'):
            ids=self._call('submit',dict(package=first,chain=second,cancel_epoch=ticket,**({} if not deferred else dict(defer_package_record=True))))
        self._active_id=ids[0]
        if deferred:
            if self._package_writer is None:self._package_writer=PackageRecordWriter()
            for trajectory,task in zip((first,second),ids):self._package_writer.put(motion_task_dir(self.config,trajectory,task),trajectory)
        return list(ids)
    def feedback(self,task_id=None):
        try:self._cache=self._call('feedback')
        except (RuntimeError,EOFError,BrokenPipeError,OSError) as e:
            self.request_stop();self._poisoned=True;self.authority.invalidate()
            self._cache=dict(state='STOP_UNCONFIRMED',task_id=self._active_id,connected=False,reason=str(e),feedback_age_s=None,arrival_confirmed=False,stop_confirmed=False)
        if task_id and self._cache['task_id']!=task_id:raise ValueError('UNKNOWN_TASK')
        if self._cache.get('task_id') and self._cache.get('task_id')!=self._active_id and self._cache.get('state')=='EXECUTING':
            self._active_id=self._cache['task_id']   # segment_chain: the queued segment is the active one now
        return self._cache
    def cancel(self,task_id):
        if task_id!=self._active_id:raise ValueError('UNKNOWN_TASK')
        self.request_stop()
    def request_stop(self):
        # Dedicated signal: never waits on the GUI/status RPC lock.
        if self.process is not None:
            if hasattr(self,'cancel_epoch'):
                with self.cancel_epoch.get_lock():
                    self.cancel_epoch.value+=1;self.stop_event.set()
            else:self.stop_event.set()
    def disconnect(self):self._call('disconnect');self.authority.invalidate()
    def close(self,force=False):
        """``force`` (user 2026-12-15 "任何时候界面都应该能退出", operator-confirmed): when the execution process refuses to
        close (a stop not yet confirmed, an engine still stopping) or does not answer, the stop signal is set again and
        the process is ended (terminate, then kill); no command beyond the software stop is sent."""
        if self.process is not None:
            if not force:
                self._call('close');self.process.join(2);self.process=None;self.authority.invalidate()
            else:
                try:self._call('close');self.process.join(2)
                except Exception:
                    try:self.request_stop()
                    except Exception:pass
                    self.process.join(2)
                for end in (self.process.terminate,self.process.kill):
                    if not self.process.is_alive():break
                    end();self.process.join(2)
                self.process=None;self.authority.invalidate()
        if self._package_writer is not None:self._package_writer.close();self._package_writer=None
