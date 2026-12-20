"""Offline R3: analytical cup-group intervals, one registered pose at a time.

No support queries, numerical IK or TCP position enumeration in placement selection.
Rectangular cup subsets are dimension calculations, not sampled contact poses.
"""
import time
import numpy as np
from . import geometry as geo, layered as lp


def context(planner, box, cancelled):
    # Shared by shallow task contexts; survives repeated planning of a frozen target.
    store=getattr(planner,'direct_pose_ledgers',None)
    if store is None:store=planner.direct_pose_ledgers={}
    key=(planner.direct_observation_id,box['id'])
    data=store.setdefault(key,dict(candidates=[],slots=[],geometry_compared=0,grid_scans=0,
        numerical_reach_estimates=0,seal_batches=[],rechecks=0,times=dict(direct=0.,seal=0.,precheck=0.,full=0.),
        planning_order=[],points=box['layered_points']))
    def guard():
        from .planner import PlanningBudgetExhausted
        if cancelled is not None and cancelled():raise ValueError('CANCELLED')
        if planner.deadline is not None and time.monotonic()>=planner.deadline:
            raise PlanningBudgetExhausted('DIRECT_POSE_DEADLINE')
        planner.preplan_stop_new_work('LAYERED_DIRECT_POSE',box['id'])
    return dict(data=data,guard=guard,model=planner.coordinate_model,
                refine=(getattr(planner,'site',{}).get('layered_pick') or {}).get('refine_top_reach', False))


def intervals(rings, R, center, uv, half, margin):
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
         ids=np.flatnonzero((centers[:,0]>=axes[0][a]-.0005)&(centers[:,0]<=axes[0][b]+.0005)&
                           (centers[:,1]>=axes[1][c]-.0005)&(centers[:,1]<=axes[1][d]+.0005))
         identity=tuple(ids)
         if not len(ids) or identity in seen:continue
         seen.add(identity)
         pts=np.concatenate([projections[i] for i in ids]);lo=-half+margin-pts.min(0);hi=half-margin-pts.max(0)
         if np.all(lo<=hi+1e-10):out.append((len(ids),lo,hi,centers[ids].mean(0),[keys[i] for i in ids]))
    return out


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


def elbow_disks(model, R, center, fc, uv, pre, n):
    """Nominal ECO65 elbow plane at the face centre, including the lateral J4 offset.

    J4 to J5 is perpendicular to the J4 axis and the flange axis. Use its
    outward branch. Only J2-J3 and J3-J4 can be counted as free arm length.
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
        disks.append((-uv.T @ w, np.sqrt(r2)))
    return disks


def choose(box,search,args,start,q6,bounds,slot,model,refine=False):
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
    for axis_name in ('X','Y') if top else ('Y','Z'):
        axis=np.eye(3)['XYZ'.index(axis_name)];axis=axis-n*(axis@n);axis/=np.linalg.norm(axis)
        rotations=[]
        for sign in (-1,1):
            v=axis*sign;x=v if long==0 else np.cross(v,-n)
            R=np.column_stack([x,np.cross(-n,x),-n])@physical.T
            # Rotation only; no contact location checked for this equivalent flip.
            P=np.eye(4);P[:3,:3]=R
            rotations.append((lp.wrist_estimate(P,start,q6,bounds),'-' if sign<0 else '+',R,v))
        wrist,sign,R,axis=min(rotations,key=lambda x:(x[0],x[1]))
        groups=intervals(rings,R,center,uv,half,margin+.002)
        disks=(elbow_disks if refine else reach_disk)(model,R,center,fc,uv,pre,n) if top and slot==1 else None
        for count,lo,hi,gc,keys in groups:
            if not passive and count<len(ids):continue
            if top and count<policy['placement']['min_sealing_cups']:continue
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
                    if any(np.linalg.norm(xy-c)>r for c,r in disks):continue
                score=(-count,float(np.linalg.norm(fc+uv@xy-R@center)),wrist,axis_name)
            else:
                xy=np.clip(-gc,lo,hi)
                if slot==1 and axis_name!='Z':continue
                if slot==2:
                    # Single endpoint of the horizontal admissible interval, away from nearest side wall.
                    k=int(np.argmax(abs(uv[1])));xy[k]=lo[k] if fc[1]>0 else hi[k]
                score=(-count,axis_name!='Y',float(np.linalg.norm(xy+gc)),wrist)
            choices.append((score,R,axis,sign+axis_name,xy,count,keys,face,rings,pre,n,long,
                            ('ELBOW_PLANE_INCONCLUSIVE' if refine else 'ANALYTIC_WRIST_BOUND_INCONCLUSIVE') if slot==1 and top else 'CUP_GROUP_INTERVAL'))
    if not choices:return None
    return min(choices,key=lambda x:x[0])


def candidates(box,search,args,start,q6,bounds,*,context):
    data=context['data'];guard=context['guard'];top=box['grip_face']=='top';upper=box['layer_measurement']['layer']=='UPPER'
    slots=range(2) if top else range(3) if upper else [2]
    for slot in slots:
        guard()
        slotkey=[box['grip_face'],slot]
        if slotkey in data['slots'] or len(data['candidates'])>=3:continue
        data['slots'].append(slotkey)
        t=time.monotonic();picked=choose(box,search,args,start,q6,bounds,slot,context['model'],context.get('refine',False))
        data['times']['direct']+=time.monotonic()-t
        if picked is None:continue
        _,R,axis,toward,xy,anticipated,keys,face,rings,pre,n,long,basis=picked
        ids,_,ring_lists,lip_points,center,normal,physical,projections,passive,margin,_,face_tree=args
        T=np.eye(4);T[:3,:3]=R;T[:3,3]=np.array(face['center_m'])+np.stack([face['u'],face['v']],axis=1)@xy-R@center
        if any(r['face']==box['grip_face'] and np.allclose(T,r['tcp'],atol=1e-7,rtol=0) for r in data['candidates']):continue
        guard()
        row=dict(index=len(data['candidates']),slot=slot,face=box['grip_face'],tcp=T.tolist(),
                 anticipated_seals=anticipated,seals=None,vacuum='NOT_MEASURED',screen='NOT_STARTED',basis=basis,
                 placement=dict(placement=dict(in_face_offset_m=xy.tolist(),tcp_from_j1_axis_m=float(np.linalg.norm(T[:2,3])),reach_estimate={'status':'INCONCLUSIVE'})))
        data['candidates'].append(row) # Registration precedes EVERY concrete pose check, including rejection.
        data['seal_batches'].append(1)
        t=time.monotonic();tree=face_tree(face)
        ok=geo.valid_cups(T,face,rings,normal,margin,support_tree=tree)
        sealing={k:rings[k] for k,v in ok.items() if v};row['seals']=len(sealing)
        minimum=search['top_contact']['placement']['min_sealing_cups'] if top else 1
        placement=dict(in_face_offset_m=xy.tolist(),moved_from_face_centre_m=float(np.linalg.norm(xy)),
                       tcp_from_j1_axis_m=float(np.linalg.norm(T[:2,3])),sealing_cups=len(sealing),direct_basis=basis)
        skipped=[]
        candidate=None
        if len(sealing)>=minimum:
            data['rechecks']+=2 # seal_check + contact check inside top_face_candidate, same registered pose.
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
            seal_batch_poses=sum(data['seal_batches']),grid_scans=0,numerical_reach_estimates=0)
        counts.update(candidates=len(data['candidates']),considered=[r['index'] for r in data['candidates']])
        planner.write_evidence(folder/(box['id']+'-layered-search.json'),data,'layered-search.json',ensure_ascii=False)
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
            guard();row['screen']='STARTED';counts['screened']+=1;t=time.monotonic()
            try:result=planner.screen_candidate(q,world,box,c,sub,cancelled,[],planner.checkers()[0])
            except TargetBlocked:raise
            except ValueError as exc:
                if cancelled():raise
                row.update(screen='REJECTED',reason=str(exc));failures.append(dict(target=box['id'],candidate=i,reason=str(exc)));continue
            finally:data['times']['precheck']+=time.monotonic()-t
            row.update(screen=result['screen']['conclusion'],screen_reason=result['screen'].get('reason'))
            guard();data['planning_order'].append(i);record();t=time.monotonic()
            try:found=pipelined_candidates(planner,q,world,box,[(i,c,sub,result)],progress,cancelled,failures)
            finally:data['times']['full']+=time.monotonic()-t
            if cancelled():raise ValueError('CANCELLED')
            row['result']='FULL_PLAN_PASSED' if found else 'FULL_PLAN_FAILED'
            if found:return found
    except TargetBlocked as exc:
        planner.layered_blocked.add(box['id']);failures.append(dict(target=box['id'],reason=str(exc),whole_carton=True))
    finally:record()
    return None
