"""Bounded pick policy for the offline ECO65 job. Distances are in base_link metres."""
from dataclasses import dataclass, field
import numpy as np

from . import geometry as geo
from . import top_grip as tg

MODE = 'OFFLINE_LAYERED_PICK'
FIELD = 'FIELD_LAYERED_PICK'
KEY = 'layered_pick'


def settings(config):
    value = config.get(KEY)
    if value is None or value == {'mode': 'OFF'}:
        return None
    if not isinstance(value, dict) or value.get('mode') not in (MODE,FIELD):
        raise ValueError('LAYERED_PICK_MODE_INVALID')
    for flag in ('lift_187_record_only','lift_transverse_record_only','prepare_per_layer','separate_preparation_budget','second_top_reachable_max_seals','direct_lazy_poses',
                 'lift_stack_record_only','upper_followup_transverse','refine_top_reach','low_belt_transfer','refresh_hidden_top',
                 'defer_first_top','compact_candidates','batch_lift_envelope','omit_lift_diagnostics',
                 'reuse_identical_audits','direct_layer_pair','rolling_layer','streamline_planning','strict_pose_budget','wrist_across_poses',
                 'screen_landed_top','top_transfer_lead','reachable_top_first','landing_escape_first','parallel_landing_via',
                 'nearest_receiver_first','full_successor_budget','clearing_retry_first','parallel_approach_vias','empty_return_via','wait_for_late_plan'):
        if flag in value and type(value[flag]) is not bool:
            raise ValueError('LAYERED_OPTION_MUST_BE_BOOLEAN:'+flag)
    if (value.get('compact_candidates') or value.get('defer_first_top')) and not value.get('direct_lazy_poses'):
        raise ValueError('LAZY_POSES_REQUIRED')
    if value.get('direct_layer_pair') and (not value.get('prepare_per_layer') or
            config.get('cycle_structure',{}).get('loaded_motion')!='DETACH_TRANSFER_ONE_SEGMENT'):
        raise ValueError('DIRECT_PAIR_REQUIRES_PREPARED_LAYER_AND_MERGED_TRANSFER')
    if value.get('rolling_layer') and not value.get('direct_layer_pair'):
        raise ValueError('ROLLING_REQUIRES_DIRECT_PAIR')
    if value.get('strict_pose_budget') and not (value.get('compact_candidates') and value.get('refine_top_reach')):
        raise ValueError('STRICT_REQUIRES_COMPACT_ELBOW_REGIONS')
    if any(value.get(k) for k in ('screen_landed_top','top_transfer_lead','reachable_top_first','landing_escape_first')) and not value.get('strict_pose_budget'):
        raise ValueError('TOP_POLICY_REQUIRES_STRICT_POSE_BUDGET')
    if value.get('parallel_landing_via') and not value.get('landing_escape_first'):
        raise ValueError('PARALLEL_LANDING_REQUIRES_ESCAPE_VIA')
    if value.get('full_successor_budget') and not value.get('rolling_layer'):
        raise ValueError('FULL_SUCCESSOR_BUDGET_REQUIRES_ROLLING_LAYER')
    if value.get('clearing_retry_first') and not value.get('direct_layer_pair'):
        raise ValueError('CLEARING_RETRY_REQUIRES_DIRECT_PAIR')
    if 'landing_cleared_by_operator' in value:
        cleared = value['landing_cleared_by_operator']
        if not isinstance(cleared, dict) or set(cleared) != {'basis'} or not cleared['basis']:
            raise ValueError('LANDING_CLEARED_BY_OPERATOR_BASIS_REQUIRED')
        # One policy: no landed carton in the scene and no timed wait for it either.
        receiver = (config.get('continuous_job') or {}).get('receiver_clearing') or {}
        if receiver.get('clearing_time_s') != 0:
            raise ValueError('LANDING_CLEARED_BY_OPERATOR_REQUIRES_ZERO_CLEARING_TIME')
    if 'top_reach_backup' in value:
        backup = value['top_reach_backup']
        if (not isinstance(backup, dict) or set(backup) != {'reserve_m','basis'} or not backup['basis'] or
                type(backup['reserve_m']) not in (int, float) or not 0 < backup['reserve_m'] <= .05):
            raise ValueError('TOP_REACH_BACKUP_INVALID')
        if not value.get('strict_pose_budget'):
            raise ValueError('TOP_REACH_BACKUP_REQUIRES_STRICT_POSE_BUDGET')
    z = value.get('upper_from_m')
    if type(z) not in (int, float) or not np.isfinite(z) or not 0 <= z <= 1:
        raise ValueError('LAYER_BOUNDARY_INVALID')
    if value.get('mode') == FIELD:
        from .field_layered import check_settings
        check_settings(config, value)
    elif not value.get('basis') or (value.get('lift') or {}).get('mode') != 'SIMULATED_BOARD':
        raise ValueError('OFFLINE_SIMULATED_BOARD_REQUIRED')
    if (config.get('planning_module') != 'PYTHON' or
            config.get('cycle_structure', {}).get('mode') != 'OBSERVATION_RELEASE_SEPARATE' or
            config.get('posture_preference', {}).get('upper_arm_max_from_vertical_deg') != 80 or
            config.get('top_grip_upper_arm_gate', {}).get('mode') not in ('NOT_APPLIED_TO_TOP_GRIP_CANDIDATES', 'APPLIED_TO_TOP_GRIP_CANDIDATES') or
            config.get('grip_face_policy') or config.get('deterministic_search') or config.get('release_pose', {}).get('transverse_belts', {}).get('tool_orientation') or
            any((config.get(k) or {}).get('mode','OFF') != 'OFF' for k in
                ('multi_target_planning','fast_planning','cross_cycle_inheritance','release_side_cache'))):
        raise ValueError('LAYERED_PICK_INCOMPATIBLE_CONFIG')
    contact = config.get('contact_search') or {}
    top = contact.get('top_contact') or {}
    if (not contact.get('single_contact') or not top.get('placement') or
            set(top.get('long_side_toward',()))!={'+X','-X','+Y','-Y'} or
            not config.get('release_pose',{}).get('transverse_belts') or
            not config.get('release_pose',{}).get('position_region') or not config.get('release_pose',{}).get('edge_alignment')):
        raise ValueError('LAYERED_GEOMETRY_CONFIG_REQUIRED')
    if 'low_carton_detach' in value:
        low_detach_settings(value['low_carton_detach'])
        if (config.get('cycle_structure') or {}).get('loaded_motion')!='DETACH_TRANSFER_ONE_SEGMENT':
            raise ValueError('LOW_CARTON_DETACH_REQUIRES_MERGED_TRANSFER')
    if 'measured_detach_priority' in value:
        from .detach_priority import validate
        validate(value)
    from . import wrist_priority
    if wrist_priority.KEY in value:
        wrist_priority.validate(value)
    if (wrist_priority.KEY in value or value.get('wrist_across_poses')) and not value.get('strict_pose_budget'):
        raise ValueError('WRIST_REQUIRES_STRICT_POSE_BUDGET')
    tg.envelope_settings(value['rebound_face_envelope'])
    return value


LOW_DETACH = 'BASE_Z_THEN_BASE_X'


def low_detach_settings(spec):
    if (not isinstance(spec,dict) or set(spec)!={'mode','max_top_m','raised_top_m','clearance_m','basis'}
            or spec.get('mode')!=LOW_DETACH or not isinstance(spec['basis'],str) or not spec['basis'].strip()
            or any(type(spec[k]) not in (int,float) or not np.isfinite(spec[k])
                   for k in ('max_top_m','raised_top_m','clearance_m'))
            or not -.10<=spec['max_top_m']<=0. or not .025<=spec['raised_top_m']<=.15
            or not .03<=spec['clearance_m']<=.12):
        raise ValueError('LOW_CARTON_DETACH_INVALID')
    return spec


def low_detach(setting,box):
    # A stack can start partly unloaded. Do not identify a layer by job round,
    # detection ID or time. Use the shared pre-rebinding base-frame measurement.
    if 'low_carton_detach' not in setting:
        return None
    spec=low_detach_settings(setting['low_carton_detach'])
    m=box['layer_measurement']
    if (m['layer']!='LOWER' or m.get('frame')!='base_link' or m.get('bottom_rest_m') is None
            or not np.isfinite(m['top_m']) or m['top_m']>spec['max_top_m']):
        return None
    # Project all three envelope axes onto base X, including pitch and yaw.
    extent=float(np.abs(np.asarray(box['pose'],float)[0,:3]) @ np.asarray(box['size_m'],float))
    if not np.isfinite(extent) or extent<=0:
        raise ValueError('LOW_CARTON_X_EXTENT_INVALID')
    return dict(mode=LOW_DETACH,frame='base_link',top_m=m['top_m'],
                rise_m=spec['raised_top_m']-m['top_m'],extent_x_m=extent,
                outward_m=extent+spec['clearance_m'],basis=spec['basis'])


def measure(box, boundary):
    m = box.get('measured_box') or {}
    vertices = np.asarray(m.get('corners_m', []), float)
    if not vertices.size and 'pose' in m and 'size_m' in m:
        vertices = geo.corners(geo.rigid(m['pose']), m['size_m'])
    if (vertices.shape != (8,3) or not np.isfinite(vertices).all() or
            np.ptp(vertices[:,2]) <= 0 or len(np.unique(vertices, axis=0)) != 8):
        raise ValueError('LAYER_HEIGHT_UNAVAILABLE_MEASURED_CORNERS')
    highest = float(vertices[:,2].max())
    try:
        z = tg.measured_top_z(box) if 'pose' in m and 'size_m' in m else None
    except (KeyError,TypeError,IndexError,ValueError) as exc:
        raise ValueError('LAYER_HEIGHT_UNRELIABLE') from exc
    source = 'MEASURED_TOP_CENTRE'
    if z is None:
        z, source = highest, 'MEASURED_BOX_HIGHEST_CORNER'
    if not np.isfinite(z) or z <= vertices[:,2].min():
        raise ValueError('LAYER_HEIGHT_UNRELIABLE')
    bottom = float(vertices[:,2].min())
    if tg.bound_face_kind(box)=='top' and (box.get('quality') or {}).get('depth_measured') is False:
        bottom = None
    bottom_source = 'MEASURED_CORNERS' if bottom is not None else 'UNKNOWN_SINGLE_TOP_FACE'
    lone = (box.get('quality') or {}).get('lone_top_type_height') or {}
    if bottom is None and lone.get('status') == 'HEIGHT_FROM_CARTON_TYPE':
        bottom, bottom_source = float(z-lone['height_m']), 'TOP_LESS_THE_CARTON_TYPE_HEIGHT'   # lone_top_type_height_policy
    return dict(top_m=z, bottom_rest_m=bottom, bottom_source=bottom_source,
                highest_corner_m=highest,
                corner_minus_centre_m=highest-z, source=source, upper_from_m=boundary,
                layer='UPPER' if z >= boundary else 'LOWER', frame='base_link')


def bind(original, setting, points, valid, mask):
    """Measure once, before either rebound. A missing front never authorizes an upper top grip."""
    height = measure(original, setting['upper_from_m'])
    faces = ['front'] if height['layer']=='UPPER' else ['top', 'front']
    bindings, evidence = [], {}
    for name in faces:
        if tg.bound_face_kind(original) == name:
            b, detail = original, dict(rule='ORIGINAL_BINDING')
        else:
            b, detail = tg._rebind(original, points, valid, mask, name, setting['rebound_face_envelope'])
        evidence[name] = detail
        if b is not None:
            clean = {k:v for k,v in b.items() if k != tg.ALTERNATE_KEY}
            bindings.append(dict(clean, grip_face=name, grip_face_order=faces.index(name)+1, layer_measurement=height))
    return bindings, dict(height=height, bindings=evidence)


@dataclass
class Placement:
    pose: np.ndarray
    toward: str
    axis: np.ndarray
    offset: tuple
    seals: list
    wrist: tuple
    reach: dict = field(default_factory=dict)

    @property
    def radius(self):
        return round(float(np.linalg.norm(self.pose[:2,3])), 9)

    @property
    def identity(self):
        return tuple(np.round(self.pose[:3,:].ravel(), 8))


def wrist_estimate(pose, start, q6, bounds):
    """Estimate roll from the start frame after aligning tool normals. No IK during placement selection."""
    from .release_pose import _rotation, wrap
    R = _rotation(start[:3,2],pose[:3,2]) @ start[:3,:3]
    x = R.T @ pose[:3,0]
    move = float(np.arctan2(x[1],x[0]))
    end = wrap(q6+move)
    return (-round(min(end-bounds[0],bounds[1]-end),7),round(abs(end-q6),7))


def shortlist(rows, top, limit, estimate=None):
    """Collapse equivalent half turns geometrically. No endpoint or branch probe here."""
    unique = {}
    for r in rows:
        key = (r.toward[-1], tuple(np.round(r.pose[:3,3],7)), len(r.seals))
        if key not in unique or (r.wrist,r.toward) < (unique[key].wrist,unique[key].toward):
            unique[key] = r
    rows = list(unique.values())
    if not rows:
        return []
    def primary(r):
        return (-len(r.seals), not top and r.toward[-1]!='Y', r.radius if top else np.hypot(*r.offset),
                r.wrist,r.toward,r.offset)
    first = min(rows,key=primary)
    rest = [r for r in rows if r.identity != first.identity]
    if top:
        if not rest:
            return [first]
        if estimate is not None:
            for r in sorted(rest,key=primary):
                r.reach = estimate(r.pose)
                if r.reach['status']=='EXPECTED_REACHABLE':
                    return [first,r][:limit]
            # No numerical witness is not a proof of infeasibility.
        nearest = min(r.radius for r in rest)
        # Within one centimetre of the nearest point prefer additional sealing cups.
        second = min((r for r in rest if r.radius <= nearest+.010000001),
                     key=lambda r:(-len(r.seals),r.radius,r.wrist,r.toward,r.offset))
        return [first,second][:limit]
    result = [first]
    while len(result)<limit and rest:
        def score(r):
            diversity = min(np.linalg.norm(r.pose[:3,3]-s.pose[:3,3]) for s in result)
            return (-len(r.seals),r.toward[-1] in {s.toward[-1] for s in result},
                    -round(float(diversity),6),r.radius,r.wrist,r.toward,r.offset)
        item = min(rest,key=score)
        result.append(item)
        rest = [r for r in rest if r.identity != item.identity]
    return result


def candidates(box, search, args, start, q6, bounds, estimator=None):
    ids,rings,ring_lists,lip_points,center,normal,physical,projections,passive,margin,pre,face_tree = args
    top = box['grip_face']=='top'
    if top:
        face = geo.bound_top_face(box,search)
        if face is None:
            raise ValueError('TOP_CONTACT_NO_MEASURED_TOP')
    else:
        limit = np.cos(np.deg2rad(search['single_contact'].get('max_normal_from_x_deg',45.)))
        face = next((f for f in box['faces'] if f['observed'] and abs(f['normal'][0])>=limit and
                     np.allclose(f['normal'],np.asarray(box['pose'])[:3,2],atol=1e-7)),None)
        if face is None:
            raise ValueError('SINGLE_CONTACT_NO_FACE_SPANNING_BASE_Y_Z')
    opening = geo.seal_contour_policy(search)
    if opening:
        rings = {k:geo.opening_ring(p,opening['opening_radius_m']) for k,p in rings.items()}
    seal_lists = {k:p.tolist() for k,p in rings.items()}
    n = np.asarray(face['normal'],float)
    n /= np.linalg.norm(n)
    u,v = (np.asarray(face[k],float) for k in ('u','v'))
    policy = search['top_contact']
    place = policy['placement']
    step = place['grid_step_m']
    minimum = place['min_sealing_cups'] if top else 1
    if top:
        pre = policy.get('precontact_m',pre)
    tree = face_tree(face)
    long = int(np.argmax(np.ptp(projections[:,:2],axis=0)))
    batch = geo.ring_batch(rings)
    rows = []
    geometry_samples = sealing_positions = 0
    for toward in (policy['long_side_toward'] if top else ['+Y','-Y','+Z','-Z']):
        axis = np.eye(3)['XYZ'.index(toward[1])]*(1 if toward[0]=='+' else -1)
        axis -= n*(axis@n)
        axis /= np.linalg.norm(axis)
        ux = axis if long==0 else np.cross(axis,-n)
        R = np.column_stack((ux,np.cross(-n,ux),-n))@physical.T
        T = np.eye(4)
        T[:3,:3] = R
        T[:3,3] = np.asarray(face['center_m'])-R@center
        wrist = wrist_estimate(T,start,q6,bounds)
        half = np.asarray(face['size_m'])/2
        reach = np.max(abs((np.concatenate(list(rings.values()))-center)@R.T@np.column_stack((u,v))),axis=0)
        span = [np.arange(-k,k+1)*step for k in np.floor((half+reach)/step)]
        offsets = [(float(a),float(b)) for a in span[0] for b in span[1]]
        poses = np.tile(T,(len(offsets),1,1))
        poses[:,:3,3] += np.asarray(offsets)@np.stack((u,v))
        geometry_samples += len(poses)
        checks = geo.valid_cups_many(poses,face,rings,normal,margin,support_tree=tree,batch=batch,
                                     workers=(geo.CANDIDATE_GENERATION.get() or {}).get('kd_workers',1))
        best = {}
        for xy,pose,ok in zip(offsets,poses,checks):
            count = sum(ok.values())
            if count < minimum or (not passive and count<len(ids)):
                continue
            sealing_positions += 1
            r = Placement(pose,toward,axis,xy,[k for k,v_ in ok.items() if v_],wrist)
            if top:
                rank = (r.radius,round(float(np.hypot(*xy)),9),xy)
                if count not in best or rank<best[count][0]:
                    best[count]=(rank,r)
            else:
                rows.append(r)
        rows.extend(r for _,r in best.values())
    limit = 2 if top else (3 if box['layer_measurement']['layer']=='UPPER' else 1)
    result = []
    for r in shortlist(rows,top,limit, (lambda pose: estimator(pose,pre)) if top and estimator else None):
        placement = dict(in_face_offset_m=list(r.offset),moved_from_face_centre_m=float(np.hypot(*r.offset)),
                         tcp_from_j1_axis_m=r.radius,sealing_cups=len(r.seals),grid_step_m=step,
                         estimated_wrist_margin_rad=-r.wrist[0],estimated_wrist_travel_rad=r.wrist[1],
                         reach_estimate=r.reach, geometry_compared=geometry_samples,
                         sealing_positions=sealing_positions,placement_representatives=len(rows))
        # Only selected geometries become full contact candidates. Reuse the exact lip and seal validation.
        candidate = geo.top_face_candidate(r.pose,r.pose[:3,:3],face,n,physical,long,r.axis,r.toward,
            {k:rings[k] for k in r.seals},passive,rings,ids,ring_lists,seal_lists,normal,margin,pre,
            {k:v for k,v in search.items() if k not in ('single_contact','top_contact')},policy,placement,tree,lip_points,[])
        if candidate is None:
            continue
        if not top:
            contact = candidate['contact_search']
            contact.pop('top_contact')
            contact['single_contact'] = dict(mode='FACE_CENTER_LONG_SIDE_ALONG_BASE_'+r.toward[-1],
                long_side_toward=r.toward,long_side_world=r.axis.tolist(),placement=placement,face_normal=n.tolist())
        result.append(candidate)
    if not result:
        raise ValueError('LAYERED_NO_VALID_SEALING_PLACEMENT')
    return result


def rank_key(row,q):
    index,candidate,_,result = row
    screen = result['screen']
    travel = np.inf
    if screen.get('approach_q') is not None:
        travel = float(np.abs(np.asarray(screen['approach_q'])-q).sum())
    return (-len(candidate['active_ids']),screen.get('approach_path_screen')!='PASS',travel,index)


def search(planner,q,world,box,candidates,folder,progress,cancelled,failures):
    """Sequential top ranks. Only upper front grips share a priority and can be screened together."""
    from .planner import TargetBlocked, PlanningBudgetExhausted
    from .holding_capacity import enforced, evaluate
    from .passive_cups import policy, facing
    from .pipeline import pipelined_candidates
    import time
    top = box['grip_face']=='top'
    upper = box['layer_measurement']['layer']=='UPPER'
    if len(candidates) > (3 if upper else 2 if top else 1) or (upper and top):
        raise ValueError('LAYERED_GRIP_BUDGET_INVALID')
    start = 0 if upper or top else 2
    indices = list(range(start,start+len(candidates)))
    counts = planner.search_counts[box['id']]
    prior = counts.get('considered') or []
    if set(prior).intersection(indices) or len(prior)+len(indices)>3:
        raise ValueError('LAYERED_DUPLICATE_DISPATCH')
    counts.update(considered=prior+indices,candidates=len(prior)+len(indices),phase='SCREENING')
    # No configured release IK. The initial seed is used only before region_transfer binds the real goal.
    planner.q_release = list(q)
    planner.release_evidence = dict(mode=MODE,lowered_by_m=0.,configured_point_screen='NOT_RUN')
    planner.wait_check_pool()
    rows = {}
    tried = []
    passive = policy(planner.site)
    for i,c in zip(indices,candidates):
        info = c['contact_search']
        rows[i] = dict(index=i,face=box['grip_face'],tcp=c['tcp_pose'],seals=len(c['active_ids']),
                       anticipated_ids=c['active_ids'],vacuum='NOT_MEASURED',
                       placement=info.get('top_contact') or info['single_contact'],screen='NOT_STARTED')
    def guard():
        if cancelled():
            raise ValueError('CANCELLED')
        if planner.deadline is not None and time.monotonic()>=planner.deadline:
            raise PlanningBudgetExhausted('LAYERED_SEARCH')
        planner.preplan_stop_new_work('LAYERED_CANDIDATE',box['id'])
    def record():
        planner.write_evidence(folder/(box['id']+'-layered-search.json'),
            dict(candidates=list(rows.values()),planning_order=tried,failures=[f for f in failures if f.get('target')==box['id']],
                 points=box['layered_points'],height=box['layer_measurement'],
                 counts=dict(formal_candidates=len(candidates),full_planning_dispatches=len(tried),
                             screens=sum(r['screen']!='NOT_STARTED' for r in rows.values()))),'layered-search.json',ensure_ascii=False)
    try:
        for group in ([[i] for i in indices] if top else [indices]):
            screened = []
            for i in group:
                guard()
                sub = folder/(box['id']+'-'+str(i))
                sub.mkdir()
                candidate = candidates[i-start]
                try:
                    capacity = evaluate(box,candidate,planner.source['tool'],planner.site)
                except ValueError as exc:
                    capacity = dict(valid=False,status='HOLDING_CAPACITY_INSUFFICIENT',invalid_evidence=str(exc))
                candidate['holding_capacity'] = capacity
                if passive is not None:
                    candidate['passive_cup_neighbour'] = facing(candidate,world,box,passive)
                if not capacity['valid'] and enforced(planner.site):
                    rows[i]['screen']='HOLDING_CAPACITY_INSUFFICIENT'
                    failures.append(dict(target=box['id'],candidate=i,reason=rows[i]['screen']))
                    continue
                rows[i]['screen']='STARTED'
                counts['screened']+=1
                try:
                    result = planner.screen_candidate(q,world,box,candidate,sub,cancelled,[],planner.checkers()[0])
                except TargetBlocked:
                    raise
                except ValueError as exc:
                    if cancelled() or 'CANCELLED' in str(exc):
                        raise
                    rows[i].update(screen='REJECTED',reason=str(exc))
                    failures.append(dict(target=box['id'],candidate=i,reason=str(exc)))
                    continue
                row = (i,candidate,sub,result)
                rank = rank_key(row,q)
                rows[i].update(screen=result['screen']['conclusion'],screen_reason=result['screen'].get('reason'),direct=not rank[1],
                               travel_rad=rank[2] if np.isfinite(rank[2]) else None)
                screened.append(row)
            for row in sorted(screened,key=lambda r:rank_key(r,q)):
                guard()
                i = row[0]
                tried.append(i)
                counts['phase']='PLANNING'
                record()
                found = pipelined_candidates(planner,q,world,box,[row],progress,cancelled,failures)
                if cancelled():
                    raise ValueError('CANCELLED')
                if found:
                    rows[i]['result']='FULL_PLAN_PASSED'
                    return found
                rows[i]['result']='FULL_PLAN_FAILED'
    except TargetBlocked as error:
        failures.append(dict(target=box['id'],reason=str(error),whole_carton=True))
        planner.layered_blocked.add(box['id'])
    finally:
        record()
    return None
