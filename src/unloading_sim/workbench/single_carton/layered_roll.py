"""One-box lookahead for the offline layered session. No files containing reference plans."""
import time
import numpy as np

from . import layered_job as job
from .config import plan_validity
from ..continuous.job import settings
from .layered_link import LayerLink, ReceiverGate, confirmed, durations, start_action
from ..controlled.trajectory import digest


def travel_bound(start, goal, limits, scale):
    """Independent rest-to-rest joint minima. Obstacles and slower retiming can only add time."""
    _, _, v, a = limits.arrays()
    d = abs(np.asarray(goal, float)-np.asarray(start, float))
    if d.shape != (6,) or not np.isfinite(d).all() or not 1 <= scale <= 100:
        raise ValueError('NO_RELIABLE_APPROACH_BOUND')
    return float(scale*np.max(np.where(d <= v*v/a, 2*np.sqrt(d/a), d/v+v/a)))


def cadence(direct, back, *, empty, clear=0., direct_ready=0., back_ready=0.,
            direct_feedback=0., back_feedback=0., common_before=0., common_after=0.):
    """A release/withdrawal already happened. B's clearance gate is before grip.

    A's return can overlap planning. Approach and contact may overlap clearance.
    Durations shared by the routes (including all B pressure and board checks)
    cancel only outside of the max() or once clearance is known to be satisfied.
    """
    def line(parts, first, ready, feedback):
        if not parts or not {'approach','contact','return_empty'} <= parts.keys():
            raise ValueError('INCOMPLETE_ROUTE_ESTIMATE')
        if not all(np.isfinite(t) and t >= 0 for t in
                   (first, ready, feedback, clear, common_before, common_after, *parts.values())):
            raise ValueError('UNKNOWN_ROUTE_COST')
        grip = max(first, ready)+feedback+common_before+parts['approach']+parts['contact']
        hold = max(0., clear-grip)
        return dict(stages_s=parts, empty_s=first, ready_s=ready, uncovered_s=max(0., ready-first),
                    feedback_s=feedback, clear_wait_s=hold, grip_s=grip+hold,
                    remaining_s=max(first, ready)+feedback+common_before+sum(parts.values())+hold+common_after)
    joined=line(direct, 0., direct_ready, direct_feedback)
    returned=line(back, empty, back_ready, back_feedback)
    saving=returned['remaining_s']-joined['remaining_s']
    return dict(direct=joined, via_return=returned, saving_s=saving,
                route='DIRECT' if saving>1e-9 else 'RETURN', extra_wait_s=0.,
                reason='POSITIVE_NET_GAIN' if saving>1e-9 else 'NO_NET_GAIN')


def choose_ready(ready, comparison=None):
    # No useful completion-time upper bound is supplied by this asynchronous solver.
    # In particular the task deadline is NOT an ETA. A's return stays executable.
    if not ready or not comparison:
        return dict(route='RETURN', reason='NO_BOUNDED_READY_COST', extra_wait_s=0.)
    return comparison


class RollingLink(LayerLink):
    """The dry selection has no execution rights, board traffic or WAIT_NEXT ticks."""
    def launch(self):
        self.evidence.update(source_digest=self.identity, generation=self.generation,
                             preplan_started=None, previous_taken=sorted(self.session.taken))
        try:
            if self.evidence['start_at']=='withdraw' and self.drop:
                # The withdrawal itself keeps the conservative release envelope.
                # The subsequent approach must retain its actual landing obstacle.
                release=self.a['segments'][-1]['package']['evidence']['released_carton']
                landed=release.get('landed',{}).get('released_carton')
                if landed is not None:
                    if landed['id']!=self.drop['source_object_id'] or landed['size']!=self.drop['object']['size']:
                        raise ValueError('LANDING_ENVELOPE_CHANGED')
                    self.drop['object']['pose']=landed['pose']
            self.predict()  # synchronous eligibility only; plan_next launches the sole task
        except ValueError as exc:
            if self.prediction_cancelled():
                raise
            self.evidence['discard']=str(exc)
        self.evidence['eligibility_s']=time.monotonic()-self.began if not self.thread else self.selection_s

    def plan_next(self, *inputs):
        self.inputs=inputs
        self.share=self.session.claim_target(self.planner,self.observation.frame.observation_id,
                                             self.box['id'],self.row['budget'],self.row['queue'])
        self.evidence.update(share=self.share, predicted_digest=self.expected_scene,
            predicted_taken=sorted(self.session.taken | {self.a['target']['id']}),
            previous_landing_id=self.drop['object']['id'], preplan_started=time.monotonic())
        self.selection_s=self.evidence['preplan_started']-self.began
        super().launch()

    def _predict(self):
        try:
            self.solve_next(*self.inputs)
        except Exception as exc:
            self.evidence['discard']=f'{type(exc).__name__}: {exc}'[:700]
        finally:
            self.finished=time.monotonic()
            self.charge(self.finished-getattr(self,'plan_start',self.finished))
            self.evidence.update(preplan_finished=self.finished, preplan_wall_s=self.finished-self.began)
            self.ready.set()

    def charge(self, elapsed):
        self.share['used_s']+=elapsed
        self.share['remaining_s']=max(0.,self.share['limit_s']-self.share['used_s'])

    def compare(self, b):
        start=time.monotonic()
        direct=durations(b)
        goal=b['segments'][0]['package']['prepared']['points'][-1]['q']
        bound=travel_bound(self.a['q_return'],goal,self.planner.limits,self.planner.site['time_scale'])
        # The alternative is a newly audited approach to precisely the same first
        # endpoint. It cannot change the already chosen contact/attachment/release.
        # Give the return path free planning (a lower bound, not a predicted solve).
        # Both alternatives need a fresh handover. Charge A's return submission
        # only to the return path. One confirm = three FakeBoard settling samples.
        settle=3*.55*self.height.sensor['stationary_window_s']
        clear=max(0.,self.release+self.job['receiver_clearing']['clearing_time_s']-self.board.now)
        comparison=cadence(direct,dict(direct,approach=bound),
            empty=durations(self.a)['return_empty']+settle, clear=clear,
            common_before=3*settle, direct_feedback=settle,back_feedback=settle)
        comparison.update(approach_source='SAME_ENDPOINT_STOP_TO_STOP_JOINT_LOWER_BOUND',
            comparison_basis='REMAINING_AFTER_RELEASE_AND_REQUIRED_WITHDRAWAL',
            goal=goal, return_anchor=self.a['q_return'], common_feedback_before_grip_s=3*settle,
            common_cancelled=['same B packages after approach','pressure dwell','post-grip board checks',
                              'B state transitions','no lift or reobservation in same-layer handover'],
            return_lower_bound=True, excluded_from_bound=['return approach replanning and collision detours'],
            unknown=['physical sensors and perception','independent reselection of B in control'],
            estimate_wall_s=time.monotonic()-start)
        return comparison

    def decide(self,cycle,q):
        self.check_live()
        if not confirmed(cycle):
            raise ValueError('RELEASE_OR_PRESSURE_UNCONFIRMED')
        self.release=cycle.release_s
        action=start_action(self.q,q,self.a.get('start_joint_check'))
        ready=self.ready.is_set() and self.pre is not None and not self.evidence.get('discard')
        if ready:
            self.validate()
        decision=choose_ready(ready,self.compare(self.pre.plan) if ready else None)
        self.evidence.update(comparison=decision,decision_s=time.monotonic(),start_action=action)
        if decision['route']=='RETURN':
            if action!='NONE':
                raise ValueError('RETURN_START_CHANGED')
            return dict(action='RETURN',reason=self.evidence.get('discard',decision['reason']))
        self.evidence['route']='DIRECT'
        return dict(action='DIRECT',start_action=action,successor=self.key)

    def take(self, q):
        """A is committed. Either use the staged plan, or spend only its remaining share."""
        returned=self.evidence['route']=='RETURN'
        self.check_live()
        if returned:
            start_action(self.a['q_return'],q,self.a.get('start_joint_check'))
            if not self.ready.is_set():
                t=time.monotonic()
                while not self.ready.is_set() and time.monotonic()<getattr(self,'deadline',t):
                    self.check_live()
                    self.ready.wait(min(.05,max(0.,self.deadline-time.monotonic())))
                self.evidence['post_return_wait_s']=time.monotonic()-t
                self.board.now+=self.evidence['post_return_wait_s']
        if not self.ready.is_set() or not self.pre or self.evidence.get('discard'):
            self.session.stop_reason='FRESH_OBSERVATION_REQUIRED:'+self.evidence.get('discard','PREPLAN_TIMEOUT')
            return None
        if not self.pre.wait_cleanup(120.):
            raise TimeoutError('PREPLAN_POOL_NOT_RETURNED')
        self.check_live()
        self.validate()
        feedback=self.board.feedback_wait_s
        self.confirm()
        self.evidence['handover_feedback_s']=self.board.feedback_wait_s-feedback
        self.check_live()
        self.validate()
        # A delayed feedback change can invalidate a previously selected direct
        # handover. Reject it while the successor is still non-executable.
        staged=self.pre.plan
        correct=returned or start_action(staged['q_start'],q,staged.get('start_joint_check'))!='NONE'
        if correct and (self.share['remaining_s']<=0 or time.monotonic()>=self.deadline):
            raise TimeoutError('NO_APPROACH_REPLAN_BUDGET')
        b=self.pre.promote()
        if correct:
            t=time.monotonic()
            until=min(self.deadline,t+self.share['remaining_s'])
            if t>=until:
                raise TimeoutError('NO_APPROACH_REPLAN_BUDGET')
            try:
                b=self.planner.plan_approach_from(q,b,self.folder,self.log,
                    lambda:self.prediction_cancelled() or time.monotonic()>=until)
                if time.monotonic()>=until:
                    raise TimeoutError('APPROACH_REPLAN_TIMEOUT')
            finally:
                elapsed=time.monotonic()-t
                self.charge(elapsed)
                self.evidence['approach_replan_s']=elapsed
                self.board.now+=elapsed
            if not returned:
                revised=self.evidence['revised']=self.compare(b)
                if revised['route']!='DIRECT':
                    # A's original return is outside its allowed start tolerance.
                    raise ValueError('CORRECTED_ROUTE_NOT_FASTER_NO_VALID_RETURN_START')
            else:
                self.evidence['fallback']='REAUDITED_APPROACH_FROM_ACTUAL_RETURN'
            # A promoted plan's old approach is no longer authorized. The
            # non-executable record must describe what the simulator will use.
            from .. import plan_record
            plan_record.write(self.folder/'complete-plan.json',b)
        self.check_live()
        if time.monotonic()-self.plan_start>min(plan_validity(self.planner.site)['seconds'],self.job['plan_validity_s']):
            raise ValueError('FRAME_OR_PLAN_EXPIRED')
        if (not b['full_path_validated'] or any(s['package']['evidence']['sent_path_collision']!='PASS'
                for s in b['segments']) or not np.allclose(b['q_return'],self.a['q_return'],rtol=0,atol=1e-7)):
            raise ValueError('INVALID_HANDOVER')
        self.row.update(q_start=list(q),feedback={'reading_m':self.mm/1000},
                        chain_start_source='ACTUAL_RETURN' if returned else self.row['chain_start_source'])
        self.evidence.update(promoted_s=time.monotonic(),executed=True,actual_b_motion=durations(b))
        return b


def commit(session, row, box, plan):
    sim=row['simulation']
    if (sim['state']!='COMPLETE' or not sim['release_confirmed'] or sim['may_hold'] or
            not sim['pressure']['held'] or not sim['pressure']['released'] or not sim['release_sent']):
        raise ValueError('RELEASE_OR_PRESSURE_UNCONFIRMED')
    if box['id'] in session.taken:
        raise ValueError('TARGET_ALREADY_COMMITTED')
    session.q=list(sim['q_end'])
    session.taken.add(box['id'])
    session.removed.append(box)
    motion=durations(plan)
    if sim.get('ended_at'):
        del motion['return_empty']
    row.update(status='PLAN_READY',candidate=plan['candidate_index'],seals=len(plan['candidate']['active_ids']),
               stages=[(s['stage'],s['package']['evidence']['sent_path_collision']) for s in plan['segments']],
               release=plan['release'],grip=plan['target']['grip_face'],q_release=plan['q_release'],
               executed_motion=motion, taken_after=sorted(session.taken), anchor=plan['q_return'])


def advance(session, planner, plan, board, confirm, row, observation, boxes, scene, head, obs,
            height, log, cancelled, folder, virtual_start, wait_start, motion_start):
    """The session owns exactly one current plan and at most one unpromoted successor."""
    rolling=planner.site['layered_pick']['rolling_layer']
    policy=settings(planner.site)
    gate=None
    session.rows=[]
    session.stop_reason=None
    while True:
        box=next(b for b in boxes if b['id']==plan['target']['id'])
        link=RollingLink(folder.parent.parent,row['key']+'-next',None)
        row.update(taken_before=sorted(session.taken),scene_digest=digest(scene),actual_start_s=board.now)
        row['link']=link.evidence
        try:
            if rolling:
                link.arm(planner,plan,board,confirm,row,session,observation,boxes,scene,head,obs,height,log,cancelled)
            else:
                link.evidence['discard']='FORCED_RETURN'
            active=link if link.thread is not None else None
            job.run_cycle(planner,plan,board,confirm,row,link=active,gate=gate,actual_start=row['q_start'])
            commit(session,row,box,plan)
            gate=ReceiverGate(board,row['simulation']['release_s'],policy['receiver_clearing']['clearing_time_s'],
                              link.feedback_valid,cancelled,policy['plan_validity_s'])
            link.evidence['gate']=gate.evidence
            link.evidence['committed_s']=time.monotonic()
            next_plan=link.take(session.q) if active else None
            if next_plan is None:
                gate.before_grip()
                if row['simulation'].get('ended_at'):
                    raise ValueError('NO_RETURN_AFTER_HANDOVER_FAILURE')
        except BaseException as error:
            session.execution_fault=f'{type(error).__name__}: {error}'[:512]
            row['execution_fault']=session.execution_fault
            row.setdefault('status','EXECUTION_STOPPED')
            planner.authority.invalidate()
            raise
        finally:
            link.close()
            row.update(total_virtual_s=board.now-virtual_start,feedback_virtual_s=board.feedback_wait_s-wait_start,
                       lift_virtual_s=board.motion_s-motion_start,actual_end_s=board.now)
            link.evidence.update(total_virtual_s=row['total_virtual_s'],feedback_virtual_s=row['feedback_virtual_s'],
                                 lift_virtual_s=row['lift_virtual_s'])
        if next_plan is None:
            return
        for skip in link.evidence.get('pending',[]):
            session.require_observation(boxes,skip['target'])
        virtual_start,wait_start,motion_start=board.now,board.feedback_wait_s,board.motion_s
        scene,boxes=link.next_inputs
        plan,row=next_plan,link.row
        session.rows.append(row)
