"""Offline only. Independent preparation followed by the existing planner and Cycle with in-memory I/O."""
from types import SimpleNamespace
import time
import numpy as np

from . import layered, layered_lift as ll, layered_release as lr, lift, top_grip
from .cycle import Cycle
from .site_scene import _valid_world_points
from .site_layout import merge_registered_layout
from .runtime import actual_contact_decision
from ..controlled.planner import ROOT
from ..controlled.trajectory import digest


def original_binding(box):
    if (box.get('quality',{}).get('grip_face_policy') or {}).get('result','').startswith('REBOUND_TO_'):
        if top_grip.ALTERNATE_KEY not in box:
            raise ValueError('PRE_REBIND_GEOMETRY_UNAVAILABLE')
        box = box[top_grip.ALTERNATE_KEY]
    return {k:v for k,v in box.items() if k not in (top_grip.ALTERNATE_KEY,'grip_face','grip_face_order')}


def validate_prepared(observation,scene,targets):
    ticket = (scene or {}).get('layered_preparation')
    if (not ticket or len(targets)!=1 or not getattr(observation,'simulated_preparation',False)
            or ticket['state']!=observation.lift_state or ticket['target']!=targets[0]['id']
            or ticket['observation']!=observation.frame.observation_id
            or ticket['start']!=list(observation.q_start) or ticket['geometry']!=digest(targets[0])):
        raise ValueError('FRESH_OFFLINE_PREPARATION_REQUIRED')
    validate_bindings(targets[0], ticket.get("compact"))


def validate_bindings(first, compact):
    alternate=first.get(top_grip.ALTERNATE_KEY)
    faces=[first['grip_face']]+([alternate['grip_face']] if alternate else [])
    upper=first['layer_measurement']['layer']=='UPPER'
    points=first['layered_points']
    if (faces not in ([['front']] if upper else [['top'],['front'],['top','front']])
            or not 1<=len(points)<=(2 if compact else 3) or any(bool(p['receiver'])!=lr.transverse(first['layer_measurement']) for p in points)
            or len({((p['receiver'] or {}).get('id'),tuple(p['xy'])) for p in points})!=len(points)
            or any(p['receiver'] and p['receiver']['id'] not in ('layout_part_356','layout_part_387') for p in points)
            or (alternate and (alternate['id']!=first['id'] or alternate['layered_points']!=points
                               or alternate['layer_measurement']!=first['layer_measurement']))):
        raise ValueError('INVALID_LAYERED_BUDGET_OR_BINDING')


def frozen_faces(head,obs,box,setting):
    original=original_binding(box)
    with np.load(head/'observation.npz',allow_pickle=False) as a, np.load(head/'segmentation.npz',allow_pickle=False) as masks:
        frame=SimpleNamespace(rgb=a['rgb'],observation_id=obs['observation_id'],depth=a['depth'],intrinsics=obs['intrinsics'],depth_scale_m=obs['depth_scale_m'])
        _,_,valid,points=_valid_world_points(frame,np.asarray(obs['T_world_camera']))
        mask=masks['mask_'+str(box['detection_index'])].astype(bool)
        return layered.bind(original,setting,points,valid,mask)



def front_top_edge(box):
    """Comparable even when only the front was visible before a removal."""
    m = box['measured_box']
    points = np.asarray(m['corners_m'], float)
    return np.array([points[:, 0].max(), m['pose'][1][3], points[:, 2].max()])


def match_exposed_top(old, fresh, tolerance=.015):
    """Associate a recorded reobservation for diagnostics, never transfer an old permit."""
    edge = front_top_edge(old)
    nearby = [b for b in fresh if np.linalg.norm(front_top_edge(b)-edge) <= tolerance]
    if len(nearby)!=1 or top_grip.measured_top_z(nearby[0]) is None:
        return None
    return nearby[0]['detection_index']


def release_margin(face, uncertainty_m, clearance_m):
    """Upright release: compare the measured bottom with the full collision envelope."""
    from .geometry import corners
    m = face['measured_box']
    T = np.asarray(m['pose'])
    j = int(np.argmax(abs(T[2,:3])))
    vertices = corners(np.linalg.inv(T) @ face['pose'], face['size_m'])
    lowest = (vertices[:, j] * np.sign(T[2, j])).min()
    extra = float(-m['size_m'][j]/2 - lowest)
    q = face.get('quality') or {}; lone = q.get('lone_top_type_height') or {}
    if q.get('depth_measured') is False and j == 2 and lone.get('status') == 'HEIGHT_FROM_CARTON_TYPE':
        extra -= float(lone['height_m'] - m['size_m'][2])   # lone_top_type_height_policy: the bottom layered.measure releases at
    return dict(face=face['grip_face'], bottom_extension_m=extra, uncertainty_m=uncertainty_m,
                clearance_m=clearance_m, remaining_m=lr.GAP-extra-uncertainty_m-clearance_m)


def landed_top_margin(box, margin):
    """Upright top grip. The lip plane follows the observed face, not the envelope top.

    Predict only the available gap at time zero. Always check the actual
    attached object, padded support, release and empty start in the planner.
    """
    T=np.asarray(box['pose'])
    face=next((f for f in box['faces'] if f['observed'] and
               np.allclose(f['normal'],T[:3,2],atol=1e-7)),None)
    if box['grip_face']!='top' or face is None:
        return None
    offset=float(box['size_m'][2]/2-(np.asarray(face['center_m'])-T[:3,3])@T[:3,2])
    return dict(envelope_above_lip_m=offset, predicted_lip_gap_m=margin['remaining_m']+margin['clearance_m']-offset,
                remaining_m=margin['remaining_m']-offset)


class LayerSession:
    """Persistent offline layer state. Scene is revalidated independently for every carton."""
    def __init__(self):
        self.board=None
        self.layer=None
        self.bottom=None
        self.reading=None
        self.sequence=0
        self.q=None
        self.taken=set()
        self.removed=[]
        self.events=[]
        self.failed=set()
        self.frame_started=time.monotonic()
        self.rows=[]
        self.shares={}
        self.stop_reason=None
        self.execution_fault=None
        self.pose_ledgers={}
        self.batch_top=None
        self.pending=[]

    def new_frame(self):
        # Only after a new observation has been supplied and matched. A fault
        # is sticky even across observations. The physical board stays put.
        self.taken.clear()
        self.removed.clear()
        self.failed.clear()
        self.pending.clear()
        self.stop_reason=None
        self.batch_top=None
        self.frame_started=time.monotonic()

    def frame_requests(self,config,left,rejected,camera):
        from ..continuous.job import target_order, settings
        if self.execution_fault or self.stop_reason:
            raise ValueError('SESSION_MUST_STOP')
        policy=settings(config)
        order=target_order(left,rejected,policy['target_order'],np.asarray(camera)[:3,3])
        if not order['layers']:
            return order,[]
        layer=order['layers'][0]
        ids=[i for i in layer['order'] if i not in self.failed]
        first=self.batch_top is None or abs(layer['top_m']-self.batch_top)>.05
        self.batch_top=layer['top_m']
        budget=90. if first else min(20.,policy['batch'].get('preplan_budget',{}).get('max_s',20.))
        return order,[dict(target=i,queue=ids,budget=budget/len(ids),preplan=not first) for i in ids]

    def require_observation(self,boxes,target):
        if target not in self.failed:
            self.pending.append(next(b for b in boxes if b['detection_index']==target))
            self.failed.add(target)

    def reject_request(self,boxes,request,reason):
        if reason:
            self.require_observation(boxes,request['target'])
            if reason=='HIDDEN_TOP':
                self.failed.update(request['queue'])
        else:
            self.failed.add(request['target'])

    def claim_target(self,planner,frame,target,budget,queue):
        if self.execution_fault:
            raise ValueError('SESSION_STOPPED_AFTER_EXECUTION_FAULT')
        key=frame,target
        if key in self.shares:
            raise ValueError('FROZEN_TARGET_ALREADY_BUDGETED')
        planner.direct_pose_ledgers=self.pose_ledgers
        share=dict(limit_s=budget,denominator=len(queue),used_s=0.,remaining_s=budget)
        self.shares[key]=share
        return share

    def advance(self,*args,**kwargs):
        from .layered_roll import advance
        return advance(self,*args,**kwargs)

    def select(self, faces, boxes, boundary, tolerance=.05):
        m=faces[0]['layer_measurement']
        if not lr.transverse(m):
            self.layer=None;self.bottom=None;self.reading=None
            return
        if m['bottom_rest_m'] is None:
            raise ValueError('LAYER_BOTTOM_UNMEASURED_SINGLE_TOP_FACE')
        same=self.layer is not None and abs(m['top_m']-self.layer)<=tolerance
        if same:return
        group=[]
        for b in boxes:
            try:other=layered.measure(original_binding(b),boundary)
            except ValueError:continue
            if abs(other['top_m']-m['top_m'])<=tolerance and other['layer']==m['layer']:
                if other['bottom_rest_m'] is None:
                    raise ValueError('LAYER_BOTTOM_UNMEASURED_SINGLE_TOP_FACE')
                group.append(other['bottom_rest_m'])
        self.layer=m['top_m']
        self.bottom=min(group+[m['bottom_rest_m']])
        self.reading=None
        self.sequence+=1
        self.events.append(dict(kind='NEW_LAYER',sequence=self.sequence,top_m=self.layer,bottom_m=self.bottom))

def prepare(planner,observation,boxes,scene,box,faces,height,board,case,cancelled,session=None,*,predict=False):
    """The frozen returns are assumed static only in this simulation. Keep every RGB-D obstacle."""
    if not predict:
        planner.authority.invalidate()
        board.locks.prepare()
    if cancelled():
        raise ValueError('CANCELLED')
    config=planner.site
    compact=config["layered_pick"].get("compact_candidates",False)
    limits=ll.travel(height)
    policy=planner.release_policy
    low,high=limits['h_m']
    measurement=faces[0]['layer_measurement']
    initial=board.mm
    desired=initial
    case.update(limits=limits,board_events=board.events,simulated_clearance='EMPTY_RECEIVERS_ASSUMED',
                scene_reconfirmation='SAME_FROZEN_OBSERVATION_AND_OBSTACLES_SIMULATED_LIFT_ONLY')
    world=[o for o in scene['world'] if o['category']!='site_layout_cad']
    identity=digest([scene['observation_id'],world,boxes,observation.q_start])
    if lr.transverse(measurement):
        a,b=(lr.surfaces(height,h,policy) for h in (low,high))
        bottom=measurement['bottom_rest_m'] if session is None else session.bottom
        if bottom is None:raise ValueError('LAYER_BOTTOM_UNMEASURED_SINGLE_TOP_FACE')
        requests={u['id']:ll.target(bottom,u['top_z_m'],v['top_z_m']) for u,v in zip(a,b)}
        case['receivers']=requests
        usable=[x for x in a if requests[x['id']]['target_m'] is not None]
        if not usable:
            raise ValueError('BELOW_MINIMUM_PENDING')
        proposed=lr.points(faces,policy,usable,compact=compact)
        if not proposed:
            raise ValueError('NO_TRANSVERSE_FOOTPRINT_FITS')
        first=proposed[0]['receiver']
        wanted=requests[first['id']]['target_m']
        desired=ll.board_target(height,limits,low+(wanted-first['top_z_m'])/height.T_base_cad[2,1])
        if session is not None and session.reading is not None:
            if board.mm!=session.reading:
                raise ValueError('HEIGHT_CHANGED_REOBSERVE_REPLAN')
            desired=session.reading
        if session is not None:
            case['layer_preparation']=dict(sequence=session.sequence,top_m=session.layer,bottom_m=session.bottom,
                                          reuse=session.reading is not None)
    case.update(request_mm=desired,initial_mm=initial)
    def check(lo,hi):
        return ll.sweep(planner,height,observation.q_start,lo,hi,boxes+faces,scene,cancelled)
    if lr.transverse(measurement):
        case['proposed_points']=proposed
    if predict:
        if desired!=initial:
            raise ValueError('HEIGHT_CHANGE_REQUIRES_EMPTY_RETURN')
        state,feedback=height.canonical(initial),None
        case.update(simulated_clearance='PREVIOUS_LANDING_OCCUPIED',board_events=[])
    else:
        state,feedback=board.prepare(desired,height,check,cancelled)
    if session is not None and lr.transverse(measurement):
        session.reading=board.mm
    if cancelled():
        raise ValueError('CANCELLED')
    if (identity!=digest([scene['observation_id'],world,boxes,observation.q_start]) or
            box['id'] not in {b['id'] for b in boxes} or observation.frame.observation_id!=scene['observation_id']):
        raise ValueError('OBSERVATION_OR_TARGET_CHANGED')
    belts=lr.surfaces(height,state['h_m'],policy)
    if lr.transverse(measurement):
        for b in belts:
            request=requests[b['id']]
            request['feedback_m']=b['top_z_m']
        belts=[b for b in belts if requests[b['id']]['target_m'] is not None and
               abs(b['top_z_m']-requests[b['id']]['target_m'])<=board.control['arrival_tolerance_mm']/1000+1e-8]
    points=lr.points(faces,policy,belts,compact=compact)
    if not points:
        raise ValueError('NO_TRANSVERSE_POINT_AT_CONFIRMED_HEIGHT')
    case.update(points=points,feedback=feedback,simulated_state=state)
    chosen=[dict(b,layered_points=points) for b in faces]
    if len(chosen)>1:
        chosen[0][top_grip.ALTERNATE_KEY]=chosen[1]
    rebound=[chosen[0] if b['id']==box['id'] else b for b in boxes]
    ticket=dict(target=box['id'],observation=scene['observation_id'],start=list(observation.q_start),state=state,
                geometry=digest(chosen[0]),generation=board.generation)
    if compact:ticket['compact']=True
    frozen=SimpleNamespace(**vars(observation))
    frozen.lift_state=state
    frozen.simulated_preparation=True
    frozen.metadata=lambda:dict(observation.metadata(),lift_state=state,simulated_preparation=ticket)
    rebuilt=merge_registered_layout(dict(scene,world=world,layered_preparation=ticket),frozen,None,
                                    config,planner,None,lambda *args:None,ROOT)
    return frozen,rebound,rebuilt,ticket


class SimulatedIO:
    """Consume only the local planner's audited packages. Follow their samples exactly in virtual time."""
    def __init__(self,planner,plan,board,confirm):
        self.planner,self.plan,self.board,self.confirm=planner,plan,board,confirm
        self.q=plan['q_start']
        self.valves=[]
        self.task=None
        self.holding=False
        self.monitor_holding=False
        self.enabled=True

    def snapshot(self):
        return dict(source='LIVE',q=self.q,velocity=[0.]*6,received_s=self.board.now,alarm=False,enabled=True)

    def feedback(self):
        return dict(task_id=self.task,state='SUCCEEDED',arrival_confirmed=True,stop_confirmed=not self.enabled)

    def submission_ticket(self):
        return self.board.generation

    def submit(self,package,cancel_ticket):
        self.confirm()
        if not self.enabled or cancel_ticket!=self.board.generation:
            raise ValueError('STALE_SIMULATION_TICKET')
        self.planner.authority.claim(package,self.plan['binding'])
        self.task=package['plan_id']
        self.board.locks.stationary=False
        for row in package['prepared']['points']:
            self.q=row['q']
        if hasattr(self,'on_motion'):
            self.on_motion(package['prepared']['send_duration_s'])
        self.board.now+=package['prepared']['send_duration_s']
        self.board.locks.stationary=True
        return self.task

    def request_stop(self):
        self.enabled=False
        self.board.locks.stopped=True

    def inhibit(self):
        self.enabled=False

    def claim(self,*args):
        self.confirm()

    def establish(self,task):
        self.confirm()
        if hasattr(self,'before_grip'):self.before_grip()
        self.valves.append('SIMULATED_GRIP')
        self.holding=self.board.locks.holding=True

    def release(self,task):
        self.confirm()
        if not self.enabled or not self.holding:
            raise ValueError('SIMULATED_RELEASE_NOT_ARMED')
        self.valves.append('SIMULATED_RELEASE')

    def unclaim(self,released=False):
        if released:
            self.holding=self.board.locks.holding=False

    def pressure(self):
        return dict(source='LIVE',integrity='CHECKED_BINARY',channel='gripper',received_s=self.board.now,
                    kpa=-65. if self.valves[-1:]==['SIMULATED_GRIP'] else 0.)


def run_cycle(planner,plan,board,confirm,case,*,link=None,gate=None,actual_start=None):
    from . import release_pose as rp
    drop=plan.get('receiver_drop_assumption') or {}
    if (drop.get('previous_drop') or {}).get('offline_layer_pair') and gate is None:
        raise ValueError('MISSING_PREVIOUS_RECEIVER_GATE')
    io=SimulatedIO(planner,plan,board,confirm)
    if actual_start is not None:
        io.q=list(actual_start)
    if link is not None:
        io.on_motion=link.motion
    chosen=plan['release_pose']['evidence']['release_region']['chosen']
    case['chosen']=chosen
    record=case['simulation']=dict(valves=io.valves,states=[],physical='NOT_RUN',pressure_source='SIMULATED')
    def contact(q,plan):
        if not actual_contact_decision(planner.coordinate_model.tcp(q),plan['candidate'],planner.site)['valid']:
            raise ValueError('ACTUAL_CONTACT_POSE_NOT_SEALED')
    def release(q,plan):
        confirm()
        if (not plan['full_path_validated'] or any(s['package']['evidence']['sent_path_collision']!='PASS'
                                                   for s in plan['segments'])):
            raise ValueError('MISSING_FULL_AUDIT')
        physical=plan['binding']['physical_cycle']
        planner.release_check(q,np.asarray(physical['attachment']),plan['target'],physical['release_world'])
        T=planner.coordinate_model.tcp(q)
        goal=np.asarray(chosen['goal_tcp'])
        angle=np.degrees(np.arccos(np.clip((np.trace(goal[:3,:3].T@T[:3,:3])-1)/2,-1,1)))
        if (np.linalg.norm(T[:3,3]-goal[:3,3])>rp.FK_POSITION_TOLERANCE_M or angle>rp.FK_AXIS_TOLERANCE_DEG):
            raise ValueError('RELEASE_FK_CHANGED')
        box=plan['target']
        if lr.transverse(box['layer_measurement']):
            belt=next(p['receiver'] for p in box['layered_points'] if p['receiver']['id']==chosen.get('receiver')
                      and np.allclose(p['xy'],chosen['point']))
            m=box['measured_box']
            rel=np.linalg.inv(planner.coordinate_model.tool.matrix)@physical['attachment']@np.linalg.inv(box['pose'])@m['pose']
            if chosen.get('landing',{}).get('support_id')!='site_layout_'+belt['id']:
                raise ValueError('TRANSVERSE_LANDING_UNCONFIRMED')
            fit=rp.footprint_on_belt(T,rel,m['size_m'],belt)
            record['gap_m']=fit['drop_to_belt_m']
            if not fit['inside'] or abs(fit['drop_to_belt_m']-lr.GAP)>rp.FK_POSITION_TOLERANCE_M:
                raise ValueError('RELEASE_GAP_OR_FOOTPRINT_CHANGED')
        record['authorized']=True
    cycle=Cycle(io,io,planner.site['vacuum'],lambda **e:None,contact,release,clock=lambda:board.now)
    if link is not None:
        cycle.guarded_layer_link=True
        if plan['segments'][-2]['stage']=='withdraw':
            cycle.after_withdraw=link.decide
        else:
            cycle.after_release=link.decide
    if gate is not None:
        cycle.transfer_gate=dict(remaining_s=gate.remaining,evidence=gate.evidence)
        # Bound the wait before suction. The Cycle checks the gate again
        # immediately before submitting the merged segment.
        io.before_grip=gate.before_grip
    cycle.ready(case['key'],plan)
    cycle.start()
    for _ in range(200):
        record['states'].append(cycle.state)
        if not cycle.active:
            break
        board.now+=.1
        cycle.tick()
    record.update(release_s=cycle.release_s,release_confirmed=cycle.release_confirmed,
                  ended_at=cycle.ended_at,decision=cycle.next_decision,
                  state=cycle.state,reason=cycle.reason,pressure=cycle.pressure_evidence(),may_hold=io.holding,
                  release_attempted=cycle.release_attempted,release_sent=cycle.release_sent,
                  q_end=list(io.q),tracking='SIMULATED_EXACT_PREPARED_SAMPLES')
    if cycle.state!='COMPLETE' or not record.get('authorized'):
        raise ValueError('SIMULATED_CYCLE_STOPPED:'+cycle.reason)


def replay_carton(planner,observation,boxes,scene,box,head,obs,folder,log,case,deadline,cancelled=lambda:False,session=None):
    started=time.monotonic()
    planner.authority.invalidate()
    setting=layered.settings(planner.site)
    if not setting:
        raise ValueError('LAYERED_PICK_DISABLED')
    faces,details=frozen_faces(head,obs,box,setting)
    if (setting.get('upper_followup_transverse') and details['height']['layer']=='UPPER'
            and case['preplan']):
        details['height']['upper_followup_transverse']=True
    case.update(details)
    if not faces:
        raise ValueError('REQUIRED_MEASURED_FACE_UNAVAILABLE')
    height=ll.LiftHeight(planner.site,ROOT)
    if details.get('height', {}).get('layer')=='LOWER':
        if (setting.get('refresh_hidden_top') and session is not None
                and not any(f['grip_face']=='top' for f in faces)
                and any(abs(front_top_edge(b)[1]-front_top_edge(box)[1]) < .05
                        and front_top_edge(b)[2]>details['height']['top_m']+.05 for b in session.removed)):
            case.update(refresh_required='HIDDEN_TOP', initial_mm=session.board.mm if session.board else None)
            raise ValueError('REOBSERVE_EXPOSED_TOP_BEFORE_FRONT_FALLBACK')
        if setting.get('low_belt_transfer') and details['height']['bottom_rest_m'] is not None:
            margins = [release_margin(f, height.sensor['uncertainty_m'], planner.site['pair_clearance']['clearance_m'])
                       for f in faces]
            case['release_margins'] = margins
            if all(m['remaining_m'] <= 0 for m in margins):
                case.update(refresh_required='BOTTOM_ENVELOPE', initial_mm=round(observation.lift_state['reading_m']*1000))
                raise ValueError('REOBSERVE_BOTTOM_ENVELOPE_CONSUMES_RELEASE_GAP')
    continuous=(session is not None and 'rolling_layer' in setting and
                (setting['rolling_layer'] or getattr(session,'link',None) is None))
    if continuous and session.execution_fault:
        raise ValueError('SESSION_STOPPED_AFTER_EXECUTION_FAULT')
    layer_mode=setting.get('prepare_per_layer',False)
    if layer_mode:
        session = session or LayerSession()
        if session.q is not None and not np.allclose(observation.q_start,session.q,atol=1e-10,rtol=0):
            raise ValueError('STALE_CONTINUOUS_START_NOT_PREVIOUS_PLAN_END')
        session.select(faces,boxes,setting['upper_from_m'])
    locks=ll.Interlocks(stationary=True,clear=True)
    board=ll.FakeBoard(round(observation.lift_state['reading_m']*1000),lift.settings(planner.site),locks)
    if layer_mode and session.board is not None:
        board=session.board
        locks=board.locks
        observation.lift_state=height.canonical(board.mm)
    if layer_mode:session.board=board
    old_events=len(board.events)
    virtual_start=board.now
    motion_start,wait_start=board.motion_s,board.feedback_wait_s
    budget=max(0.,deadline-started)
    prep_deadline=started+lift.settings(planner.site)['motion_timeout_s']
    def prep_cancelled():
        if time.monotonic()>prep_deadline:raise TimeoutError('LAYER_PREPARATION_TIMEOUT')
        return cancelled()
    if height.canonical(board.mm)!=observation.lift_state:
        raise ValueError('INCONSISTENT_SIMULATED_START_HEIGHT')
    try:
        frozen,rebound,rebuilt,ticket=prepare(planner,observation,boxes,scene,box,faces,height,board,case,prep_cancelled,session if layer_mode else None)
    finally:
        case['preparation_s']=time.monotonic()-started
        case['preparation_virtual_s']=board.now-virtual_start
        case['lift_motion_virtual_s']=board.motion_s-motion_start
        case['settle_wait_virtual_s']=board.feedback_wait_s-wait_start
        case['board_events']=list(board.events[old_events:])
        case['total_wall_s']=time.monotonic()-started
    plan_started=time.monotonic()
    if setting.get('separate_preparation_budget',False):
        deadline=plan_started+budget
    case['motion_budget_s']=budget
    case['motion_budget_start_s']=plan_started
    case['motion_deadline_s']=deadline
    def confirm():
        if cancelled():
            raise ValueError('CANCELLED')
        board.confirm(height,ticket['state'],ticket['generation'])
    original_policy = getattr(planner, 'cycle_policy', None)
    if details.get('height', {}).get('upper_followup_transverse'):
        # A vertical drop does not clear a side-facing lip. Use the existing
        # audited linear withdrawal for this carton only, before empty return.
        from . import cycle_structure
        cycle = dict(planner.site['cycle_structure'], withdraw='LIN_OFF_RELEASED_CARTON',
                     withdraw_basis='OFFLINE_YZ_CLEAR_THE_RELEASED_FRONT_BEFORE_EMPTY_RETURN')
        planner.cycle_policy = cycle_structure.settings(dict(cycle_structure=cycle))
    locks.active=True
    try:
        confirm()
        call=planner.plan_cycle_isolated if case['preplan'] else planner.plan_cycle
        if continuous:
            case['share']=session.claim_target(planner,observation.frame.observation_id,box['id'],
                                               budget,case['queue'])
        try:
            result=call(frozen,rebound,folder,log,[box['detection_index']],cancelled,scene=rebuilt,deadline=deadline)
        finally:
            if continuous:
                used=time.monotonic()-plan_started
                case['share'].update(used_s=used,remaining_s=max(0.,budget-used))
        if case['preplan']:
            try:
                confirm()
                plan=result.promote()
            finally:
                result.wait_cleanup(120.)
                result.discard()
        else:
            plan=result
        case['planning_s']=time.monotonic()-started
        case['motion_planning_s']=time.monotonic()-plan_started
        confirm()
        if continuous:
            session.advance(planner,plan,board,confirm,case,observation,boxes,scene,head,obs,height,log,
                            cancelled,folder,virtual_start,wait_start,motion_start)
            case['serial_cycle_estimate_s']=case['planning_s']+case['total_virtual_s']
            return plan
        link=getattr(session,'link',None) if setting.get('direct_layer_pair') else None
        if link is not None:
            link.arm(planner,plan,board,confirm,case,session,observation,boxes,scene,head,obs,height,log,cancelled)
        try:
            if link is None:
                run_cycle(planner,plan,board,confirm,case)
            else:
                run_cycle(planner,plan,board,confirm,case,link=link)
        except BaseException:
            if link is not None:link.close()
            raise
        if layer_mode:
            session.q=list(case['simulation']['q_end'])
            session.taken.add(box['id'])
            if setting.get('refresh_hidden_top'):
                session.removed.append(box)
        case['total_virtual_s']=board.now-virtual_start
        if link is not None:
            try:
                link.finish()
                case['link'].update(total_virtual_s=board.now-virtual_start,
                    feedback_virtual_s=board.feedback_wait_s-wait_start,
                    lift_virtual_s=board.motion_s-motion_start)
            finally:
                link.close()
        case['serial_cycle_estimate_s']=case['planning_s']+case['total_virtual_s']
        return plan
    finally:
        case.setdefault('motion_planning_s',time.monotonic()-plan_started)
        case['total_wall_s']=time.monotonic()-started
        planner.authority.invalidate()
        locks.active=False
        planner.cycle_policy=original_policy
