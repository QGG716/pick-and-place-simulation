"""One staged, non-executable successor for an offline layered cycle."""
from copy import copy
from pathlib import Path
from types import SimpleNamespace
import threading
import time
import numpy as np

from . import batch, cycle_structure, layered_job as job, layered_lift as ll
from .config import plan_validity
from .runtime import released_drop_object
from ..continuous.job import target_order, settings
from ..controlled.start_policy import start_limits
from ..controlled.trajectory import digest


def durations(plan):
    return {s['stage']:s['package']['prepared']['send_duration_s'] for s in plan['segments']}


def compare(a, direct, baseline):
    """The comparison plan is a scalar cost reference, never a motion permit."""
    common = sum(a.values())-a['return_empty']
    withdrawal = a.get('withdraw',0.)
    back = sum(a.values()) + sum(baseline.values())
    joined = common + sum(direct.values())
    return dict(return_pair_s=back,direct_pair_s=joined,saving_s=back-joined,
                return_between_s=withdrawal+a['return_empty']+baseline['approach'],
                direct_between_s=withdrawal+direct['approach'],
                route='DIRECT' if joined<back else 'RETURN')


class ReceiverGate:
    """Only a FakeBoard uses elapsed time as simulated feedback."""
    def __init__(self, board, released, delay, valid, cancelled, timeout):
        if not isinstance(board,ll.FakeBoard) or released is None or not np.isfinite(delay) or delay<0:
            raise ValueError('INVALID_SIMULATED_CLEARANCE')
        self.board,self.valid,self.cancelled = board,valid,cancelled
        self.opens = released+delay
        self.timeout = timeout
        self.evidence = dict(simulation_only=True,release_confirmed_s=released,
                             assumed_clear_s=self.opens,wait_before_grip_s=0.,checks=[])

    def remaining(self):
        if self.cancelled() or self.board.locks.stopped:
            raise ValueError('CANCELLED')
        if not self.valid():
            raise ValueError('RECEIVER_FEEDBACK_INVALID')
        left=max(0.,self.opens-self.board.now)
        self.evidence['checks'].append(dict(now_s=self.board.now,remaining_s=left))
        return left

    def before_grip(self):
        if self.board.locks.holding or not self.board.locks.stationary:
            raise ValueError('RECEIVER_WAIT_REQUIRES_EMPTY_STOP')
        start=self.board.now
        while True:
            left=self.remaining()
            if left<=0:break
            if self.board.now-start+left>self.timeout:
                raise ValueError('RECEIVER_CLEAR_TIMEOUT_BEFORE_SUCTION')
            self.board.now+=min(.1,left)
        self.evidence['wait_before_grip_s']+=self.board.now-start


def start_action(expected, actual, policy):
    expected,actual = np.asarray(expected),np.asarray(actual)
    if expected.shape!=(6,) or actual.shape!=(6,):
        raise ValueError('INVALID_START_FEEDBACK')
    difference = np.max(abs(expected-actual))
    tolerance,cap = start_limits(policy)
    if not np.isfinite(difference) or difference>cap:
        raise ValueError('START_HARD_CAP_EXCEEDED')
    return 'REPLAN_FROM_ACTUAL_JOINTS' if difference>tolerance else 'NONE'


def confirmed(cycle):
    evidence=cycle.pressure_evidence()
    return bool(cycle.release_confirmed and cycle.release_sent and not cycle.grip_failed and
                not cycle.vacuum.holding and cycle.release_s is not None and
                evidence and evidence['held'] is True and evidence['released'] is True)


class LayerLink:
    """One independent predicted scene. The owner keeps A's audited return until selection."""
    def __init__(self, root, key, reference, *, feedback_valid=lambda:True, clear_delay=None):
        self.root,self.key,self.reference=Path(root),key,reference
        self.feedback_valid,self.delay=feedback_valid,clear_delay
        self.stop=threading.Event()
        self.ready=threading.Event()
        self.pre=None
        self.thread=None
        self.rows=[]
        self.evidence=dict(route='RETURN',wait_plan_s=0.,overlap_wall_s=0.,gate=None)
        self.attempted=False

    def arm(self, planner, plan, board, confirm, case, session, observation, boxes, scene, head, obs, height, log, cancelled):
        if not isinstance(board,ll.FakeBoard) or not planner.site['layered_pick'].get('direct_layer_pair'):
            raise ValueError('SIMULATED_LAYER_LINK_ONLY')
        self.planner,self.board,self.a,self.confirm=planner,board,plan,confirm
        self.scene,self.boxes,self.session,self.height=scene,boxes,session,height
        self.log,self.observation,self.obs,self.head=log,observation,obs,head
        self.case=case
        case['link']=self.evidence
        self.job=settings(planner.site)
        self.cancelled=lambda:cancelled() or self.stop.is_set() or board.locks.stopped
        self.prediction_cancelled=lambda: (self.cancelled() or self.auth!=planner.authority.session or
            board.generation!=self.generation or self.mm!=board.mm or
            time.monotonic()-self.frame_started>self.job['batch']['frame_validity_s'])
        self.generation,self.mm,self.auth=board.generation,board.mm,planner.authority.session
        self.identity=digest([scene,boxes,observation.frame.observation_id])
        self.frame_started=session.frame_started
        self.q=list(plan['segments'][-2]['package']['prepared']['points'][-1]['q'])
        self.drop=released_drop_object(plan,case['key'])
        self.evidence.update(start_at=plan['segments'][-2]['stage'],q=list(self.q),a_motion=durations(plan))
        # No shared I/O, confirmation, elevation, or permit mutation on the planning thread.
        self.snapshot=SimpleNamespace(mm=board.mm,events=[],control=board.control,generation=board.generation)
        self.began=time.monotonic()
        self.launch()

    def launch(self):
        self.thread=threading.Thread(target=self._predict,name='offline-next-layer-carton')
        self.thread.start()

    def motion(self, seconds):
        # Pace the simulated execution only while planning is still in flight.
        # The actual intersection of the two time intervals is measured, not inferred.
        t=time.monotonic()
        end=t+seconds
        while not self.ready.is_set() and time.monotonic()<end:
            if self.cancelled():raise ValueError('CANCELLED')
            self.ready.wait(min(.05,max(0.,end-time.monotonic())))
        self.evidence['overlap_wall_s']+=max(0.,min(time.monotonic(),getattr(self,'finished',float('inf')))-t)

    def _predict(self):
        try:
            self.predict()
        except Exception as exc:
            self.evidence['discard']=f'{type(exc).__name__}: {exc}'[:700]
        finally:
            self.finished=time.monotonic()
            self.evidence['preplan_wall_s']=self.finished-self.began
            self.ready.set()

    def predict(self):
        if self.prediction_cancelled():raise ValueError('CANCELLED_OR_INVALIDATED')
        if not self.drop:
            raise ValueError('NO_LANDING_ENVELOPE')
        cfg=self.planner.site
        setting=cfg['layered_pick']
        camera=np.asarray(self.obs['T_world_camera'])[:3,3]
        policy=self.job['batch']
        scene,boxes,prediction=batch.predicted_scene(self.scene,self.boxes,[self.a['target']['id']],camera,
            hidden_behind=policy.get('hidden_behind_taken'),taken_pieces=policy.get('taken_carton_pieces'))
        import json
        rejected=json.loads((self.head/'geometry.json').read_text()).get('rejected',[])
        order=target_order(boxes,rejected,self.job['target_order'],camera)
        layers=order['layers']
        if not layers or abs(layers[0]['top_m']-self.case['height']['top_m'])>.05:
            self.evidence['discard']='LAYER_CHANGE_OR_EMPTY'
            return
        ids=[i for i in layers[0]['order'] if i not in self.session.failed]
        if not ids:
            self.evidence['discard']='NO_ELIGIBLE_SUCCESSOR'
            return
        budget=min(20.,policy.get('preplan_budget',{}).get('max_s',20.))/len(ids)
        self.evidence.update(queue=ids,budget_s=budget,source_frame=self.observation.frame.observation_id)
        for target in ids:
            box=next(b for b in boxes if b['detection_index']==target)
            faces,details=job.frozen_faces(self.head,self.obs,box,setting)
            m=details['height']
            if not faces or m['layer']!=self.case['height']['layer'] or abs(m['top_m']-self.case['height']['top_m'])>.05:
                raise ValueError('REOBSERVE_OR_LAYER_CHANGE')
            if m['layer']=='UPPER' and setting.get('upper_followup_transverse'):
                m['upper_followup_transverse']=True
            if m['layer']=='LOWER':
                if (setting.get('refresh_hidden_top') and not any(f['grip_face']=='top' for f in faces)
                        and any(abs(job.front_top_edge(b)[1]-job.front_top_edge(box)[1])<.05 and
                                job.front_top_edge(b)[2]>m['top_m']+.05 for b in self.session.removed+[self.a['target']])):
                    raise ValueError('HIDDEN_TOP_REOBSERVE')
                if m['bottom_rest_m'] is None:
                    raise ValueError('BOTTOM_REOBSERVE')
                margins=[job.release_margin(f,self.height.sensor['uncertainty_m'],cfg['pair_clearance']['clearance_m']) for f in faces]
                if setting.get('low_belt_transfer') and all(v['remaining_m']<=0 for v in margins):
                    self.evidence.setdefault('pending',[]).append(dict(target=target,reason='BOTTOM_ENVELOPE',margins=margins))
                    continue
            break
        else:
            self.evidence['discard']='BOTTOM_ENVELOPE_REOBSERVE'
            return
        self.box=box
        state=self.height.canonical(self.mm)
        self.evidence['target']=target
        self.row=row=dict(key=self.key,task=self.case['task'],job=self.case['job'],round=self.case['round'],
            sha256=self.case['sha256'],target=target,queue=ids,budget=budget,preplan=True,q_start=self.q,
            frozen_lift=state,physical_acceptance='NOT_RUN',chain_prediction=prediction,
            chain_start_source='AUDITED_WITHDRAW' if self.a['segments'][-2]['stage']=='withdraw' else 'AUDITED_RELEASE',
            layered_configuration=setting,**details)
        if 'recorded_refresh' in self.case:row['recorded_refresh']=self.case['recorded_refresh']
        frozen=SimpleNamespace(**vars(self.observation))
        frozen.q_start=tuple(self.q)
        frozen.world_tcp_start=self.planner.coordinate_model.tcp(self.q).tolist()
        frozen.return_j1_rad=float(self.a['q_return'][0])
        frozen.lift_state=state
        frozen.metadata=lambda:dict(self.observation.metadata(),q_start=self.q,lift_state=state)
        projected=copy(self.session)
        projected.events=[]
        projected.select(faces,boxes,setting['upper_from_m'])
        obs,rebound,rebuilt,ticket=job.prepare(self.planner,frozen,boxes,scene,box,faces,self.height,
                                              self.snapshot,row,self.prediction_cancelled,projected,predict=True)
        self.ticket=ticket
        self.projection=rebuilt
        self.expected_scene=digest(rebuilt)
        self.next_inputs=scene,boxes
        self.plan_next(obs,rebound,rebuilt,target,budget,m)

    def plan_next(self,obs,rebound,rebuilt,target,budget,m):
        self.reference_motion=self.reference(self.case,self.row)
        if not self.reference_motion:
            raise ValueError('NO_SAME_SCENE_RETURN_COST')
        self.solve_next(obs,rebound,rebuilt,target,budget,m)
        self.evidence['comparison']=compare(durations(self.a),durations(self.pre.plan),self.reference_motion)

    def solve_next(self,obs,rebound,rebuilt,target,budget,m):
        cfg,row=self.planner.site,self.row
        self.folder=self.root/self.key/'plan'
        self.folder.mkdir(parents=True)
        self.plan_start=time.monotonic()
        self.deadline=self.plan_start+budget
        self.attempted=True
        cycle=dict(cfg['cycle_structure'])
        if m.get('upper_followup_transverse'):
            cycle.update(withdraw='LIN_OFF_RELEASED_CARTON',withdraw_basis='OFFLINE_YZ_CLEAR_THE_RELEASED_FRONT_BEFORE_EMPTY_RETURN')
        self.pre=self.planner.plan_cycle_isolated(obs,rebound,self.folder,self.log,[target],self.prediction_cancelled,
            scene=rebuilt,deadline=self.deadline,layer_drop=dict(self.drop,offline_layer_pair=True),
            layer_cycle=cycle_structure.settings(dict(cycle_structure=cycle)))
        row['motion_planning_s']=time.monotonic()-self.plan_start
        row['planning_s']=time.monotonic()-self.began
        row['preparation_s']=self.plan_start-self.began
        b=self.pre.plan
        self.evidence.update(b_motion=durations(b),condition=b['receiver_drop_assumption'],
                             planning_s=row['motion_planning_s'])
        if self.prediction_cancelled() or time.monotonic()>=self.deadline:
            raise TimeoutError('STALE_PREPLAN')

    def check_live(self):
        if self.cancelled() or self.auth!=self.planner.authority.session:
            raise RuntimeError('CANCELLED_OR_INVALIDATED')
        if (self.board.generation!=self.generation or self.board.mm!=self.mm or
                digest([self.scene,self.boxes,self.observation.frame.observation_id])!=self.identity):
            raise RuntimeError('SCENE_OR_HEIGHT_CHANGED')
        if not self.board.locks.stationary or self.board.locks.holding:
            raise RuntimeError('NOT_STATIONARY_AND_EMPTY')
        if (time.monotonic()-self.frame_started>self.job['batch']['frame_validity_s'] or
                time.monotonic()-self.began>self.job['plan_validity_s']):
            raise RuntimeError('FRAME_OR_PLAN_EXPIRED')
    def live(self):
        self.check_live()
        self.confirm()

    def decide(self,cycle,q):
        self.live()
        if not confirmed(cycle):
            raise ValueError('RELEASE_OR_PRESSURE_UNCONFIRMED')
        action=start_action(self.q,q,self.a.get('start_joint_check'))
        self.release=cycle.release_s
        if not self.ready.is_set():
            t=time.monotonic()
            while not self.ready.is_set() and time.monotonic()<getattr(self,'deadline',t):
                if self.prediction_cancelled():raise ValueError('CANCELLED_OR_INVALIDATED')
                self.ready.wait(min(.05,max(0.,self.deadline-time.monotonic())))
            elapsed=time.monotonic()-t
            self.evidence['wait_plan_s']+=elapsed
            self.board.now+=elapsed
        self.live()
        if not self.ready.is_set() or not self.pre or self.evidence.get('discard'):
            if action!='NONE':raise ValueError('RETURN_START_CHANGED')
            return dict(action='RETURN',reason=self.evidence.get('discard','NOT_READY'))
        if self.evidence['comparison']['route']!='DIRECT':
            if action!='NONE':raise ValueError('RETURN_START_CHANGED')
            return dict(action='RETURN',reason='PAIR_NOT_FASTER')
        self.validate()
        action=start_action(self.pre.plan['q_start'],q,self.pre.plan.get('start_joint_check'))
        self.evidence.update(route='DIRECT',start_action=action)
        return dict(action='DIRECT',start_action=action,successor=self.key)

    def validate(self):
        now=time.monotonic()
        if (now-self.frame_started>self.job['batch']['frame_validity_s'] or
                now-self.plan_start>min(plan_validity(self.planner.site)['seconds'],self.job['plan_validity_s'])):
            raise ValueError('FRAME_OR_PLAN_EXPIRED')
        b=self.pre.plan
        physical=b['binding']['physical_cycle']
        if (self.pre.state!='READY' or self.planner.task_generation!=self.pre.generation or
                digest(physical['site_scene'])!=self.expected_scene or digest(self.projection)!=self.expected_scene or
                b['target']['id']!=self.ticket['target'] or not b['full_path_validated'] or
                not np.allclose(b['q_return'],self.a['q_return'],atol=1e-7,rtol=0) or
                any(s['package']['evidence']['sent_path_collision']!='PASS' for s in b['segments'])):
            raise ValueError('PREDICTED_PLAN_CHANGED')

    def finish(self):
        simulation=self.case['simulation']
        if not simulation['release_confirmed'] or simulation['may_hold'] or not simulation['pressure']['released']:
            raise ValueError('RELEASE_OR_PRESSURE_UNCONFIRMED')
        clearing=self.job['receiver_clearing']
        gate=ReceiverGate(self.board,simulation['release_s'],
            clearing['clearing_time_s'] if self.delay is None else self.delay,
            self.feedback_valid,self.cancelled,self.job['plan_validity_s'])
        self.evidence['gate']=gate.evidence
        if self.evidence['route']!='DIRECT' or not simulation['ended_at']:
            self.evidence.update(route='RETURN',discard=(simulation.get('decision') or {}).get('reason','RETURN'))
            gate.before_grip()  # no pending drop is silently lost before the next lift
            return
        self.live()
        self.validate()
        q=np.asarray(simulation['q_end'])
        action=start_action(self.pre.plan['q_start'],q,self.pre.plan.get('start_joint_check'))
        b=self.pre.promote()
        if action=='REPLAN_FROM_ACTUAL_JOINTS':
            if time.monotonic()>=self.deadline:
                raise TimeoutError('NO_APPROACH_REPLAN_BUDGET')
            b=self.planner.plan_approach_from(q,b,self.folder,self.log,
                    lambda:self.cancelled() or time.monotonic()>=self.deadline)
            if time.monotonic()>=self.deadline:
                raise TimeoutError('APPROACH_REPLAN_TIMEOUT')
            revised=compare(durations(self.a),durations(b),self.reference_motion)
            if revised['route']!='DIRECT':
                raise ValueError('REPLANNED_PAIR_NOT_FASTER')
            self.evidence['comparison']=revised
        self.live()
        self.row.update(q_start=q.tolist(),feedback={'reading_m':self.mm/1000})
        start=self.board.now
        job.run_cycle(self.planner,b,self.board,self.confirm,self.row,gate=gate,actual_start=q)
        sim=self.row['simulation']
        if not sim['release_confirmed'] or sim['may_hold'] or not sim['pressure']['released']:
            raise ValueError('NEXT_RELEASE_UNCONFIRMED')
        self.row.update(status='PLAN_READY',candidate=b['candidate_index'],seals=len(b['candidate']['active_ids']),
            stages=[(s['stage'],s['package']['evidence']['sent_path_collision']) for s in b['segments']],
            release=b['release'],grip=b['target']['grip_face'],q_release=b['q_release'],
            elapsed_s=time.monotonic()-self.began,total_virtual_s=self.board.now-start)
        self.session.q=sim['q_end']
        self.session.taken.add(self.box['id'])
        self.session.removed.append(self.box)
        self.rows.append(self.row)
        self.evidence['executed']=True
        final=ReceiverGate(self.board,sim['release_s'],clearing['clearing_time_s'],self.feedback_valid,
                           self.cancelled,self.job['plan_validity_s'])
        final.before_grip()
        self.evidence['gate_after_b']=final.evidence

    def close(self):
        self.stop.set()
        if self.thread is not None:self.thread.join()
        if self.pre is not None:
            self.pre.wait_cleanup(120.)
            self.pre.discard()
        if hasattr(self,'folder') and (self.folder/'complete-plan.json').exists():
            (self.folder/'complete-plan.json').rename(self.folder/'complete-plan-NOT-EXECUTABLE.json')
