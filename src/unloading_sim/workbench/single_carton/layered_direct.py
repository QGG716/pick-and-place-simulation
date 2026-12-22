"""Offline layered planning with one registered pose at a time.

Placement uses projected opening contours and analytical bounds. Only the
selected transform reaches point support, sealing and native IK.
"""
import threading
import time
import numpy as np
from . import geometry as geo, layered as lp, wrist_priority as wrist


_ledger_lock = threading.RLock()


def context(planner, box, cancelled):
    # Shared by shallow task contexts; survives repeated planning of a frozen target.
    setting = getattr(planner, 'site', {}).get('layered_pick') or {}
    observation = planner.direct_observation_id
    key = observation, box['id']
    with _ledger_lock:
        store = vars(planner).setdefault('direct_pose_ledgers', {})
        data = store.setdefault(key, dict(candidates=[], slots=[], seal_batches=[], events=[],
            times=dict(direct=0., seal=0., precheck=0., full=0.), planning_order=[], points=box['layered_points']))
    def valid():
        from .planner import PlanningBudgetExhausted
        if cancelled is not None and cancelled():
            raise ValueError('CANCELLED')
        if planner.direct_observation_id != observation:
            raise RuntimeError('STALE_DIRECT_OBSERVATION')
        if planner.deadline is not None and time.monotonic() >= planner.deadline:
            raise PlanningBudgetExhausted('DIRECT_POSE_DEADLINE')
    def guard():
        valid()
        planner.preplan_stop_new_work('LAYERED_DIRECT_POSE',box['id'])
    return dict(data=data, guard=guard, valid=valid, model=planner.coordinate_model,
                reference=wrist.match(setting.get(wrist.KEY),box,getattr(planner,'wrist_reference',None)),
                lead=setting.get('top_transfer_lead',False),
                reach_first=setting.get('reachable_top_first',False),
                across=setting.get('wrist_across_poses',False) and box.get('grip_face')=='front'
                       and box.get('layer_measurement',{}).get('layer')=='UPPER',
                refine=setting.get('refine_top_reach', False), compact=setting.get('compact_candidates',False),
                reach_backup=setting.get('top_reach_backup') if box.get('grip_face')=='top' or box.get('layer_measurement',{}).get('layer')=='LOWER' else None,
                defer=setting.get('defer_first_top',False), strict=setting.get('strict_pose_budget',False), observation=observation)


def reserve_release(ctx, box, nominal, point, belt):
    data = ctx['data']
    with _ledger_lock:
        ctx['valid']()
        receiver = belt['id'] if belt else None
        xy = list(map(float, np.round(point,6)))
        key = [receiver, xy]
        points = data.setdefault('used_points', [])
        combinations = data.setdefault('release_combinations', [])
        pair = dict(tcp=np.round(nominal,7).tolist(), point=xy, belt=receiver, face=box['grip_face'])
        limit = 2 if ctx['compact'] else 3
        if ctx['compact']:
            if not any(r['face']==box['grip_face'] and np.allclose(r['tcp'],nominal,rtol=0,atol=1e-7)
                       for r in data['candidates']):
                raise ValueError('UNREGISTERED_GRIP_POSE')
            if not any([(p['receiver'] or {}).get('id'),list(np.round(p['xy'],6))]==key for p in data['points']):
                raise ValueError('UNREGISTERED_RELEASE_POINT')
        if ((key not in points and len(points)>=limit) or
                (pair not in combinations and len(combinations)>=limit*(3 if ctx.get('reach_backup') else limit))):
            raise ValueError('DIRECT_RELEASE_COMBINATION_LIMIT')
        if key not in points:
            points.append(key)
        if pair not in combinations:
            combinations.append(pair)
        data['events'].append(dict(event='RELEASE_CHECK', pose=pair['tcp'], receiver=receiver, point=xy))


# top_reach_backup (user 2026-12-22): a third top pose, away from the edge of the nominal reach.
TOP_BACKUP_SLOT = 2


def intervals(rings, R, center, uv, half, margin, stats=None):
    """Cup row/column subsets and the exact interval containing every opening contour.

    Translation t satisfies -half+margin-min(contours) <= t <= half-margin-max(contours).
    Compare only array dimensions here, never support points or poses.
    """
    keys=list(rings)
    projections=[(r-center)@R.T@uv for r in rings.values()]
    centers=np.array([r.mean(0) for r in projections])
    # Cup rows on tilted planes can have tiny numerical slopes: group by 0.5 mm.
    axes=[np.unique(np.round(centers[:,i]/.0005)*.0005) for i in range(2)]
    out=[];seen=set()
    for a in range(len(axes[0])):
      for b in range(a,len(axes[0])):
       for c in range(len(axes[1])):
        for d in range(c,len(axes[1])):
         if stats is not None:stats["interval_loops"]+=1
         ids=np.flatnonzero((centers[:,0]>=axes[0][a]-.0005)&(centers[:,0]<=axes[0][b]+.0005)&
                           (centers[:,1]>=axes[1][c]-.0005)&(centers[:,1]<=axes[1][d]+.0005))
         identity=tuple(ids)
         if not len(ids) or identity in seen:continue
         seen.add(identity)
         pts=np.concatenate([projections[i] for i in ids]);lo=-half+margin-pts.min(0);hi=half-margin-pts.max(0)
         if np.all(lo<=hi+1e-10):out.append((len(ids),lo,hi,centers[ids].mean(0),[keys[i] for i in ids]))
    if stats is not None:stats["unique_intervals"]+=len(out)
    return out


def intersection_groups(rings, R, center, uv, half, margin, stats):
    """Intersect the per-opening translation rectangles without enumerating poses.

    The masks preserve the original 0.5 mm grouping on *projected* centres.
    Intersecting them (not row/column indices on the plate) retains irregular
    subsets on oblique faces. Stable ordering resolves equal scores as in R4.
    """
    keys = list(rings)
    projected = [(r-center) @ R.T @ uv for r in rings.values()]
    centres = np.array([p.mean(0) for p in projected])
    lower = -half+margin-np.array([p.min(0) for p in projected])
    upper = half-margin-np.array([p.max(0) for p in projected])
    bits = 1 << np.arange(len(keys), dtype=np.int64)

    def unique_in_order(values):
        return values[np.sort(np.unique(values, return_index=True)[1])]

    def windows(c):
        cuts = np.unique(np.round(c/.0005)*.0005)
        i, j = np.triu_indices(len(cuts))
        inside = (c >= cuts[i,None]-.0005) & (c <= cuts[j,None]+.0005)
        stats['interval_loops'] += len(i)
        return unique_in_order(inside @ bits)

    u, v = map(windows, centres.T)
    masks = unique_in_order((u[:,None] & v).ravel())
    masks = masks[masks!=0]
    stats['mask_intersections'] = stats.get('mask_intersections',0) + len(u)*len(v)
    members = (masks[:,None] & bits)!=0
    lo = np.where(members[:,:,None], lower, -np.inf).max(1)
    hi = np.where(members[:,:,None], upper, np.inf).min(1)
    possible = np.flatnonzero(np.all(lo<=hi+1e-10,axis=1))
    stats['unique_intervals'] += len(possible)
    counts = members.sum(1)
    for k in possible[np.argsort(-counts[possible],kind='stable')]:
        indices = np.flatnonzero(members[k])
        yield len(indices),lo[k],hi[k],centres[indices].mean(0),[keys[i] for i in indices]


def reach_disk(model,R,center,face_center,uv,pre,n):
    """Conservative nominal planar reach heuristic for this URDF, not IK.

    J2 offset + two arm links + J4/J5 wrist offset bound, J6 and real tool removed.
    Intersect approach/contact cross-sections. Singularities and joint limits unknown.
    """
    joints=model.robot.joints
    if len(joints)!=6:return None
    O=[j.origin for j in joints]
    shoulder=(model.world_from_base@model.robot.base_transform@O[0])[:3,3]
    # Nominal shoulder azimuth towards the face; this is not a joint-limit proof.
    radial=face_center[:2]-shoulder[:2]
    if np.linalg.norm(radial)>1e-9:
        shoulder[:2]+=radial/np.linalg.norm(radial)*np.linalg.norm(O[1][:3,3])
    arm=sum(np.linalg.norm(O[i][:2,3]) for i in (2,3,4))-pre # nominal extension reserve, not a changed safety threshold
    flange_R=R@model.tool.matrix[:3,:3].T
    wrist_offset=flange_R@((-model.tool.matrix[:3,3]) + O[5][:3,:3].T@(-O[5][:3,3]))
    tcp0=face_center-R@center
    disks=[]
    for lift in (0.,pre):
        w=tcp0+wrist_offset+n*lift-shoulder
        normal_dist=float(w@n)
        radius2=arm*arm-normal_dist*normal_dist
        if radius2<=0:return None
        disks.append((-uv.T@w,np.sqrt(radius2)))
    return disks


def elbow_disks(model, R, center, fc, uv, pre, n, reserve=0.):
    """Nominal ECO65 elbow plane at the face centre, including the lateral J4 offset.

    J4 to J5 is perpendicular to the J4 axis and the flange axis. Use its
    outward branch. Only J2-J3 and J3-J4 can be counted as free arm length.
    ``reserve`` shortens both disks: a pose on the nominal edge is often not solvable by IK.
    """
    joints = model.robot.joints
    if len(joints) != 6:
        return None
    offsets = [j.origin[:3, 3] for j in joints]
    shoulder = (model.world_from_base @ model.robot.base_transform @ joints[0].origin)[:3, 3]
    flange = R @ model.tool.matrix[:3, :3].T
    wrist = fc - R @ center - flange @ model.tool.matrix[:3, 3] - flange[:, 2] * offsets[5][1]
    length = sum(np.linalg.norm(offsets[i][:2]) for i in (2, 3))
    disks = []
    for lift in (0., pre):
        w = wrist + n * lift - shoulder
        rho = np.linalg.norm(w[:2])
        if rho <= abs(offsets[3][2]):
            return None
        phi = np.arctan2(w[1], w[0]) + np.arcsin(offsets[3][2] / rho)
        radial = np.array([np.cos(phi), np.sin(phi), 0.])
        tangent = np.array([radial[1], -radial[0], 0.])
        extension = np.cross(tangent, flange[:, 2])
        if np.linalg.norm(extension) < 1e-8:
            return None
        extension /= np.linalg.norm(extension)
        w -= radial * abs(offsets[1][0]) + tangent * offsets[3][2] + extension * abs(offsets[4][1])
        r2 = length**2 - float(w @ n)**2
        if r2 <= 0:
            return None
        radius = np.sqrt(r2) - reserve
        if radius <= 0:
            return None
        disks.append((-uv.T @ w, radius))
    return disks


def row_interval(lo, hi, across, disks):
    """Intersect a centred strip of a cup region with BOTH elbow disks.

    The lateral coordinate is a row policy, independent of reach. Along the
    row we intersect chords, never test a specific wrist point for each group.
    """
    along=1-across
    lateral=max(lo[across],min(0.,hi[across]))
    lower,upper=lo[along],hi[along]
    for c,r in disks:
        square=r*r-(lateral-c[across])**2
        if square<0:return None
        delta=np.sqrt(square)
        lower=max(lower,c[along]-delta)
        upper=min(upper,c[along]+delta)
        if lower>upper:return None
    a,b=lo.copy(),hi.copy()
    a[across]=b[across]=lateral
    a[along],b[along]=lower,upper
    return a,b


def region_score(lo,hi,preference):
    """Squared distance to a rectangle, in face coordinates."""
    return sum(max(0.,lo[i]-preference[i],preference[i]-hi[i])**2 for i in (0,1))


def registered_reach(row,xy,disks):
    """The only concrete elbow test. A rejected registered transform stays charged."""
    row['elbow_checked']=True
    return all(np.linalg.norm(xy-c)<=r+1e-12 for c,r in disks)


def choose(box,search,args,start,q6,bounds,slot,model,refine=False,stats=None,compact=False,previous=None,strict=False,reference=None,reach_first=False,reserve=0.):
    ids,rings,ring_lists,lip_points,center,normal,physical,projections,passive,margin,pre,face_tree=args
    top=box['grip_face']=='top'
    face=geo.bound_top_face(box,search) if top else next((f for f in box['faces'] if f['observed'] and
        abs(f['normal'][0])>=np.cos(np.deg2rad(search['single_contact'].get('max_normal_from_x_deg',45))) and
        np.allclose(f['normal'],np.asarray(box['pose'])[:3,2],atol=1e-7)),None)
    if face is None:return None
    policy=search['top_contact'];pre=policy.get('precontact_m',pre) if top else pre
    opening=geo.seal_contour_policy(search)
    if opening:rings={k:geo.opening_ring(p,opening['opening_radius_m']) for k,p in rings.items()}
    n=np.array(face['normal'],float);n/=np.linalg.norm(n)
    uv=np.stack([face['u'],face['v']],axis=1);fc=np.array(face['center_m']);half=np.array(face['size_m'])/2
    long=int(np.argmax(np.ptp(projections[:,:2],axis=0)))
    choices=[]
    # Compare regions only. Do not make an unregistered representative in
    # either orientation. Keep the established first choice when its full
    # cup count still fits the approach and contact elbow cross sections.
    compare = top and strict and reach_first and slot==0
    reachable=[]
    for axis_name in ('X','Y') if top else ('Y','Z'):
        if compact and not top and slot==1 and axis_name==previous:
            continue
        axis=np.eye(3)['XYZ'.index(axis_name)];axis=axis-n*(axis@n);axis/=np.linalg.norm(axis)
        rotations=[]
        for sign in (-1,1):
            v=axis*sign;x=v if long==0 else np.cross(v,-n)
            R=np.column_stack([x,np.cross(-n,x),-n])@physical.T
            # Rotation only; no contact location checked for this equivalent flip.
            P=np.eye(4);P[:3,:3]=R
            rotations.append((lp.wrist_estimate(P,start,q6,bounds),'-' if sign<0 else '+',R,v))
        wanted = reference['axis'] if reference and not top else None
        wrist,sign,R,axis=min(rotations,key=lambda x:(x[1]+axis_name!=wanted,x[0],x[1]))
        groups=(intersection_groups if compact else intervals)(rings,R,center,uv,half,margin+.002,stats)
        disks=(elbow_disks(model,R,center,fc,uv,pre,n,reserve) if refine else reach_disk(model,R,center,fc,uv,pre,n)) if top and (
            slot in (1,TOP_BACKUP_SLOT) or compare) else None
        if strict:
            across=int(np.argmax(abs(uv[1])))
            preferred=uv.T@(-fc+R@center)
            plane_distance=float((fc-R@center)@n)**2
        for count,lo,hi,gc,keys in groups:
            if compact and choices and not compare and count < max(item[5] for item in choices):
                break  # Descending geometric upper bound, including across orientations.
            if not passive and count<len(ids):continue
            if top and count<policy['placement']['min_sealing_cups']:continue
            if stats is not None:stats["scored"]+=1
            if strict:
                if compare:
                    gap=region_score(lo,hi,preferred)
                    choices.append(((-count,gap+plane_distance,wrist,axis_name),R,axis,sign+axis_name,
                                   (preferred,lo,hi),count,keys,face,rings,pre,n,long,'CUP_GROUP_INTERVAL'))
                    if not disks:continue
                if disks:
                    if stats is not None:stats['region_clips']=stats.get('region_clips',0)+1
                    clipped=row_interval(lo,hi,across,disks)
                    if clipped is None:continue
                    lo,hi=clipped
                if not top and slot==2:
                    lo,hi=lo.copy(),hi.copy()
                    lo[across]=hi[across]=lo[across] if fc[1]>0 else hi[across]
                    if box.get('centerline_front_backup') or box.get('high_front_backup'):
                        # Maximise tool height at belt withdrawal within the same
                        # admissible sealing interval, independent of face UV signs.
                        vertical=1-across
                        lo[vertical]=hi[vertical]=hi[vertical] if uv[2,vertical]>0 else lo[vertical]
                pref=preferred if top else -gc
                gap=region_score(lo,hi,pref)
                rank=((-count,gap+plane_distance,wrist,axis_name) if top else
                      (-count,not (sign+axis_name==wanted and count==reference['seals']),axis_name!='Y',gap,wrist))
                (reachable if compare else choices).append((rank,R,axis,sign+axis_name,(pref,lo,hi),count,keys,face,rings,pre,n,long,
                                'ELBOW_CHORD_REGION' if disks else 'CUP_GROUP_INTERVAL'))
                continue
            if top:
                preferred=uv.T@(-fc+R@center)
                xy=np.clip(preferred,lo,hi)
                if slot==1 and disks:
                    # Nearest point to the more restrictive wrist disk; one closed-form clamp.
                    dc,rad=min(disks,key=lambda d:d[1])
                    xy=np.clip(dc,lo,hi)
                    if refine:
                        # Pull towards the robot, but keep the cup plate centred
                        # across the row so it doesn't overhang the next carton.
                        across = int(np.argmax(abs(uv[1])))
                        xy[across] = np.clip(0.,lo[across],hi[across])
                    if stats is not None:stats["reach_checks"]+=1
                    if any(np.linalg.norm(xy-c)>r for c,r in disks):continue
                score=(-count,float(np.linalg.norm(fc+uv@xy-R@center)),wrist,axis_name)
            else:
                xy=np.clip(-gc,lo,hi)
                if slot==1 and not compact and axis_name!='Z':continue
                if slot==2:
                    # Single endpoint of the horizontal admissible interval, away from nearest side wall.
                    k=int(np.argmax(abs(uv[1])));xy[k]=lo[k] if fc[1]>0 else hi[k]
                score=(-count,axis_name!='Y',float(np.linalg.norm(xy+gc)),wrist)
            choices.append((score,R,axis,sign+axis_name,xy,count,keys,face,rings,pre,n,long,
                            ('ELBOW_PLANE_INCONCLUSIVE' if refine else 'ANALYTIC_WRIST_BOUND_INCONCLUSIVE') if slot==1 and top else 'CUP_GROUP_INTERVAL'))
    if not choices:return None
    best=min(choices,key=lambda x:x[0])
    if reference and not top and best[5]!=reference['seals']:
        # A different seal count invalidates the sign preference too. Repeat
        # the region comparison without a reference, before placing any TCP.
        return choose(box,search,args,start,q6,bounds,slot,model,refine,stats,compact,previous,strict)
    if compare and reachable:
        clipped=min(reachable,key=lambda x:x[0])
        if stats is not None:
            stats['top_regions']=dict(precontact_m=pre,nominal_seals=best[5],
                reachable_by_axis={a:max((x[5] for x in reachable if x[3][-1]==a),default=0) for a in ('X','Y')},
                estimate='ROW_CHORD_NOT_IK')
        if clipped[5]<best[5]:
            best=clipped
    if not strict:return best
    # Materialize a representative only once, after selection over regions.
    return (*best[:4],np.clip(*best[4]),*best[5:])


_active_ledgers = set()


def candidates(box,search,args,start,q6,bounds,*,context):
    data = context['data']
    if not context['compact']:
        yield from _generate(box,search,args,start,q6,bounds,context=context)
        return
    # A second caller cannot open a backup while the first search is
    # suspended at yield, including during its asynchronous path checks.
    with _ledger_lock:
        context['guard']()
        if id(data) in _active_ledgers or any(r.get('result')=='FULL_PLAN_PASSED' for r in data['candidates']):
            return
        _active_ledgers.add(id(data))
    try:
        yield from _generate(box,search,args,start,q6,bounds,context=context)
    finally:
        with _ledger_lock:
            _active_ledgers.discard(id(data))


def _generate(box,search,args,start,q6,bounds,*,context):
    data=context['data'];guard=context['guard'];top=box['grip_face']=='top';upper=box['layer_measurement']['layer']=='UPPER'
    backup=context.get('reach_backup') if top else None
    # The reserved pose is tried before the pose on the nominal reach edge: fewer cups, but solvable.
    slots=(0,TOP_BACKUP_SLOT,1) if backup else range(2) if top else range(3) if upper else [2]
    for slot in slots:
        guard()
        slotkey=[box['grip_face'],slot]
        # Allocate slot and pose under the same lock, before support or exact sealing.
        # Never hold the lock across a yield or any planning / IPC operation.
        with _ledger_lock:
            guard()
            if slotkey in data['slots'] or len(data['candidates']) >= (3 if context.get('reach_backup') or not context['compact'] else 2):continue
            if (top and slot==1 and context.get('reach_first') and box.get('centerline_front_backup')
                    and data['candidates'] and data['candidates'][0].get('basis')=='ELBOW_CHORD_REGION'):
                data['events'].append(dict(event='RESERVE_FRONT',reason='REACHABLE_TOP_ALREADY_TRIED'))
                return
            if (top and slot==1 and context.get('strict') and box.get('centerline_front_backup')
                    and not context.get('lead')
                    and len(data['candidates'])==1 and data['candidates'][0].get('result')=='DEFERRED'
                    and data['candidates'][0].get('screen_reason')=='approach_IK_NOT_FOUND'):
                # Try the deferred top normally, then leave the last pose for the
                # measured front if that top's full path also fails.
                data['events'].append(dict(event='RESERVE_FRONT',reason='CENTERLINE_TOP_APPROACH_IK'))
                return
            data['slots'].append(slotkey)
            t=time.monotonic();picked=choose(box,search,args,start,q6,bounds,slot,context['model'],context.get('refine',False),
                data.setdefault('geometry_work',dict(interval_loops=0,unique_intervals=0,scored=0,reach_checks=0)),context['compact'],
                next((r.get('axis') for r in data['candidates'] if r['face']=='front'),None),strict=context.get('strict',False),reference=context.get('reference'),
                reach_first=context.get('reach_first',False) and box.get('centerline_front_backup',False),
                **(dict(reserve=backup['reserve_m']) if slot==TOP_BACKUP_SLOT and backup else {}))
            data['times']['direct']+=time.monotonic()-t
            if picked is None:continue
            _,R,axis,toward,xy,anticipated,keys,face,rings,pre,n,long,basis=picked
            ids,_,ring_lists,lip_points,center,normal,physical,projections,passive,margin,_,face_tree=args
            T=np.eye(4);T[:3,:3]=R;T[:3,3]=np.array(face['center_m'])+np.stack([face['u'],face['v']],axis=1)@xy-R@center
            if any(r['face']==box['grip_face'] and np.allclose(T,r['tcp'],atol=1e-7,rtol=0) for r in data['candidates']):continue
            guard()
            row=dict(axis=toward[-1],index=len(data['candidates']),slot=slot,face=box['grip_face'],tcp=T.tolist(),
                     anticipated_seals=anticipated,seals=None,vacuum='NOT_MEASURED',screen='NOT_STARTED',basis=basis,
                     placement=dict(placement=dict(in_face_offset_m=xy.tolist(),tcp_from_j1_axis_m=float(np.linalg.norm(T[:2,3])),reach_estimate={'status':'INCONCLUSIVE'})))
            row['toward']=toward
            if context.get('reference'):
                row['geometry_reference']=context['reference']['source']
            data['candidates'].append(row) # Registration precedes EVERY concrete pose check, including rejection.
            data['events'].append(dict(event='REGISTER',index=row['index'],face=row['face'],slot=slot))
            if basis=='ELBOW_CHORD_REGION':
                uv=np.stack([face['u'],face['v']],axis=1)
                disks=elbow_disks(context['model'],R,center,np.asarray(face['center_m']),uv,pre,n)
                data['geometry_work']['reach_checks']+=1
                if not registered_reach(row,xy,disks):
                    row['result']='REGISTERED_ELBOW_REJECTED'
                    continue
            data['seal_batches'].append(1)
        guard()
        t=time.monotonic();tree=face_tree(face)
        ok=geo.valid_cups(T,face,rings,normal,margin,support_tree=tree)
        sealing={k:rings[k] for k,v in ok.items() if v};row['seals']=len(sealing)
        minimum=search['top_contact']['placement']['min_sealing_cups'] if top else 1
        placement=dict(in_face_offset_m=xy.tolist(),moved_from_face_centre_m=float(np.linalg.norm(xy)),
                       tcp_from_j1_axis_m=float(np.linalg.norm(T[:2,3])),sealing_cups=len(sealing),direct_basis=basis)
        skipped=[]
        candidate=None
        if len(sealing)>=minimum:
            candidate=geo.top_face_candidate(T,R,face,n,physical,long,axis,toward,sealing,passive,rings,ids,
                ring_lists,{k:p.tolist() for k,p in rings.items()},normal,margin,pre,
                {k:v for k,v in search.items() if k not in ('single_contact','top_contact')},search['top_contact'],placement,tree,lip_points,skipped)
        data['times']['seal']+=time.monotonic()-t
        if candidate is None:
            row.update(result='SEAL_REJECTED',details=skipped);yield row,None;continue
        if not top:
            contact=candidate['contact_search'];contact.pop('top_contact')
            contact['single_contact']=dict(mode='FACE_CENTER_LONG_SIDE_ALONG_BASE_'+toward[-1],long_side_toward=toward,
                long_side_world=axis.tolist(),placement=placement,face_normal=n.tolist())
        yield row,candidate


def search(planner,q,world,box,candidates,folder,progress,cancelled,failures):
    from .planner import TargetBlocked
    from .holding_capacity import evaluate,enforced
    from .passive_cups import policy,facing
    from .pipeline import pipelined_candidates
    ctx=context(planner,box,cancelled);data=ctx['data'];guard=ctx['guard']
    planner.direct_dispatch_ledger=data
    counts=planner.search_counts[box['id']]
    planner.q_release=list(q);planner.release_evidence=dict(mode=lp.MODE,lowered_by_m=0.,configured_point_screen='NOT_RUN')
    def record():
        data['counts']=dict(concrete_poses=len(data['candidates']),formal_candidates=len(data['candidates']),
            full_planning_dispatches=len(data['planning_order']),screens=sum(r['screen']!='NOT_STARTED' for r in data['candidates']),
            seal_batch_poses=sum(data['seal_batches']))
        counts.update(candidates=len(data['candidates']),considered=[r['index'] for r in data['candidates']])
        planner.write_evidence(folder/(box['id']+'-layered-search.json'),data,'layered-search.json',ensure_ascii=False)
    def dispatch(item, resume=False, branch_retry=False):
        row, c, sub, result = item
        guard()
        i = row['index']
        with _ledger_lock:
            guard()
            if i in data['planning_order'] and not branch_retry:
                raise RuntimeError('DUPLICATE_DIRECT_DISPATCH')
            if not branch_retry:
                data['planning_order'].append(i)
            else:
                data['branch_resumes']=data.get('branch_resumes',0)+1
            data['events'].append(dict(event='RESUME_BRANCH' if branch_retry else 'RESUME' if resume else 'DISPATCH', index=i))
        record()
        t=time.monotonic()
        try:
            found=pipelined_candidates(planner,q,world,box,[(i,c,sub,result)],progress,cancelled,failures)
        finally:
            data['times']['full']+=time.monotonic()-t
        ctx['valid']()
        if found and ctx['across'] and 'segments' in found:
            row['sent_motion']=wrist.score(found['segments'],planner.posture_policy)
            ctx['valid']()
        row['result']='FULL_PLAN_PASSED' if found else 'FULL_PLAN_FAILED'
        return found

    deferred = None
    parked = []

    def restore():
        while parked:
            item,branches=parked.pop(0)
            row=item[0]
            guard()
            resolved=wrist.resolve(planner,q,world,box,item,branches,guard,cancelled)
            if resolved:
                found=dispatch(resolved,resume=True,branch_retry=row['index'] in data['planning_order'])
                if found:
                    return found
        return None

    try:
        for row,c in candidates:
            record();guard()
            if c is None:continue
            i=row['index'];sub=folder/(box['id']+'-'+str(i));sub.mkdir(exist_ok=True)
            try:capacity=evaluate(box,c,planner.source['tool'],planner.site)
            except ValueError as exc:capacity=dict(valid=False,status='HOLDING_CAPACITY_INSUFFICIENT',invalid_evidence=str(exc))
            c['holding_capacity']=capacity
            passive=policy(planner.site)
            if passive is not None:c['passive_cup_neighbour']=facing(c,world,box,passive)
            if not capacity['valid'] and enforced(planner.site):row['result']='HOLDING_CAPACITY_INSUFFICIENT';continue
            guard();data["events"].append(dict(event="PRECHECK",index=i));row['screen']='STARTED';counts['screened']+=1;t=time.monotonic()
            try:result=planner.screen_candidate(q,world,box,c,sub,cancelled,[],planner.checkers()[0])
            except TargetBlocked:raise
            except ValueError as exc:
                ctx['valid']()
                if str(exc)=='CANCELLED':raise
                row.update(screen='REJECTED',reason=str(exc));failures.append(dict(target=box['id'],candidate=i,reason=str(exc)));continue
            finally:data['times']['precheck']+=time.monotonic()-t
            row.update(screen=result['screen']['conclusion'],screen_reason=result['screen'].get('reason'))
            ctx['valid']()
            if (ctx['defer'] and row.get('face')=='top' and row.get('slot')==0 and
                    row['screen']=='NOT_CONCLUSIVE' and row['screen_reason']=='approach_IK_NOT_FOUND'):
                deferred=(row,c,sub,result)
                row.update(result='DEFERRED', deferred_observation=ctx['observation'])
                data['events'].append(dict(event='DEFER',index=i,reason=row['screen_reason'],
                                           observation=ctx['observation']))
                continue
            item=(row,c,sub,result)
            if ctx['across']:
                if parked and len(c['active_ids']) < len(parked[0][0][1]['active_ids']):
                    found=restore()
                    if found:return found
                now,later=wrist.partition(q,result)
                row['branch_checks']=[]
                if later:
                    parked.append((item,later))
                    data['events'].append(dict(event='DEFER_WRIST',index=i,risks=[x[2] for x in later]))
                    row['result']='WRIST_DEFERRED'
                if now is not None:
                    item=wrist.resolve(planner,q,world,box,item,now,guard,cancelled)
                    if item is None:continue
            found=dispatch(item)
            if found:
                for other,_ in parked:
                    other[0]['wrist_backup']='NOT_NEEDED'
                if deferred:deferred[0]['result']='DEFERRED_NOT_NEEDED'
                return found
        if parked:return restore()
        if deferred:
            return dispatch(deferred,resume=True)
    except TargetBlocked as exc:
        planner.layered_blocked.add(box['id']);failures.append(dict(target=box['id'],reason=str(exc),whole_carton=True))
    finally:record()
    return None
