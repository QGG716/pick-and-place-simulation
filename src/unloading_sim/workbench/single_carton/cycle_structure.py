"""Start/release separated single-carton cycle (user decision 2026-11-22).

``cycle_structure`` absent keeps the original cycle: release at the frozen
q_start, segments approach / contact / detach / return (loaded).

``cycle_structure.mode = START_RELEASE_SEPARATE``: the frozen q_start S is the
start of every round; the release pose R is S with J1 offset by
``release_j1_offset_deg`` (user decision 2026-11-21: J1 rotated 180 deg
clockwise, i.e. -180). One round is

    approach (S -> precontact, joint space)
    contact  (LIN)            -> vacuum established
    detach   (LIN)
    transfer (loaded, detach end -> R; raw J1 non-increasing = CLOCKWISE)
    release at R              -> pressure-confirmed release
    withdraw (empty LIN, back off the released carton along the gripped face
              normal by contact_search.precontact_m, the approach standoff)
    return_empty (empty, withdraw end -> S; raw J1 non-decreasing =
              COUNTERCLOCKWISE)

The next round starts from S again. The direction rule is a raw-joint sign
check of every state of the exact sent path (cumulative reverse motion at most
``J1_REVERSE_BUDGET_RAD``), plus a goal sign check before planning; it is not
a MoveIt path constraint and never relaxes a collision rule. The released
carton is kept, conservatively, as a collision object at its release pose for
withdraw and return_empty (see ``released_task``): the withdraw LIN keeps the
native contact-stage rules on it, return_empty has no contact permission. Where it goes after release
is not modelled (receiver qualification stays deferred by the user).

``cycle_structure.mode = OBSERVATION_RELEASE_SEPARATE`` (user decision
2026-12-02: "观测位和释放位分开 ... 释放后让J1绕逆时针再转一点，也就是现在的'回观测位'",
"释放点沿皮带前移", "释放位置可以不固定，在当前区域内就行"): the same six
segments, but R is not S with a J1 offset: it is the tool-down release pose of
``release_pose`` (TOOL_DOWN_SAME_POSITION with ``position_region``), chosen per
candidate inside the configured region after the detach end is known (the
first point whose loaded endpoint, direct transfer line and empty return line
pass; release_pose.region_points). S is the operator's observation start (the
link_1 camera faces the stack there). ``transfer_j1`` / ``return_j1`` are
optional for this mode: absent means no J1 direction check (none was asked
for; a direct PTP is monotone in J1 anyway). Offline 2026-12-02
(docs/evidence/20261202_direct_segments_root_cause): with S = R the direct
approach and loaded return both swept side panel layout_part_072; separated,
every one of four field records planned both as single direct PTPs.

``withdraw`` (OBSERVATION_RELEASE_SEPARATE only): LIN_OFF_RELEASED_CARTON
(default, the six segments above) or NONE with ``withdraw_basis`` (user
decision 2026-12-02 "去掉退离6cm"): five segments, the empty return starts at
q_release itself. The release rule needs two fresh pressure heartbeats
spanning at least 1 s above the release threshold, so the released carton has
left the cups and dropped onto the receiver before the arm moves: for the
empty return the released carton (full envelope, rigidly moved) stands at its
landing pose, straight below the release pose on the highest scene surface
under its footprint (``landing_pose``; RELEASED_CARTON_DROPPED_STRAIGHT_DOWN, a
field premise of the user's decision, not sensor evidence). Every other
object and rule stays.

``return_to`` (OBSERVATION_RELEASE_SEPARATE only; user decision 2026-12-02
"启动时的姿态以及J1的角度，都是我手动的，无法做到那么精准，算法要有适应性才行"):
Q_START (default: the empty return ends at this round's frozen q_start) or
OBSERVATION_START_KEEP_J1 with ``return_to_basis``: it ends at the configured
``observation_start`` arm (J2-J6) with this round's own J1 - the camera keeps
the view the operator chose, the arm is the verified observation arm. A
roughly placed manual start therefore matters for the first approach only;
every later round starts from the observation arm. When the direct approach
from a start that is not that pose is blocked, the approach may pass through
it (planner.endpoint_precheck, OBSERVATION_START_VIA).
"""
import math
import numpy as np

MODE='START_RELEASE_SEPARATE'
OBSERVATION_MODE='OBSERVATION_RELEASE_SEPARATE'
MODES=(MODE,OBSERVATION_MODE)
WITHDRAW_MODES=('LIN_OFF_RELEASED_CARTON','NONE')
RETURN_TARGETS=('Q_START','OBSERVATION_START_KEEP_J1')
NO_WITHDRAW_STAGES=('approach','contact','detach','transfer','return_empty')
STAGE_MOVEMENTS=dict(approach='APPROACH',contact='CONTACT',detach='DETACH',transfer='TRANSFER_LOADED',
                     withdraw='WITHDRAW_EMPTY',return_empty='RETURN_EMPTY')
# Where R comes from in OBSERVATION_RELEASE_SEPARATE (recorded in the policy).
RELEASE_FROM_RELEASE_POSE='RELEASE_POSE_POLICY_REGION_PER_CANDIDATE'
LEGACY_STAGES=('approach','contact','detach','return')
SEPARATE_STAGES=('approach','contact','detach','transfer','withdraw','return_empty')
LEGACY_MOVEMENTS=('APPROACH','CONTACT','DETACH','RETURN_LOADED')
SEPARATE_MOVEMENTS=('APPROACH','CONTACT','DETACH','TRANSFER_LOADED','WITHDRAW_EMPTY','RETURN_EMPTY')
# Raw J1 sign of the user's words, seen from base +Z (2026-11-21: "J1 rotated
# 180 deg clockwise" is J1 - 180 deg).
DIRECTIONS={'CLOCKWISE':-1,'COUNTERCLOCKWISE':1}
# Same cumulative reverse budget as the reference branch's directed-J1 cycle
# (ECO65 cycle policy V2, 2026-10-20); a numerical tolerance, not a motion limit.
J1_REVERSE_BUDGET_RAD=1e-6


def settings(c):
    """Validated ``cycle_structure`` or None (original cycle)."""
    value=c.get('cycle_structure') if isinstance(c,dict) else None
    if value is None:return None
    if not isinstance(value,dict):raise ValueError('CYCLE_STRUCTURE_OBJECT_REQUIRED')
    if value.get('mode')==OBSERVATION_MODE:return _observation_settings(value)
    allowed={'mode','release_j1_offset_deg','transfer_j1','return_j1','basis'}
    extra=sorted(set(value)-allowed)
    if extra:raise ValueError('CYCLE_STRUCTURE_UNKNOWN_FIELDS:'+','.join(extra))
    if value.get('mode')!=MODE:raise ValueError('CYCLE_STRUCTURE_MODE: '+'|'.join(MODES))
    offset=value.get('release_j1_offset_deg')
    if (isinstance(offset,bool) or not isinstance(offset,(int,float)) or not math.isfinite(offset)
            or not 0<abs(offset)<=360):
        raise ValueError('CYCLE_STRUCTURE_RELEASE_J1_OFFSET: 0 < |deg| <= 360')
    for key in ('transfer_j1','return_j1'):
        if value.get(key) not in DIRECTIONS:raise ValueError(f'CYCLE_STRUCTURE_{key.upper()}: CLOCKWISE or COUNTERCLOCKWISE')
    if value['transfer_j1']==value['return_j1']:raise ValueError('CYCLE_STRUCTURE_RETURN_MUST_REVERSE_TRANSFER')
    if not isinstance(value.get('basis'),str) or not value['basis'].strip():raise ValueError('CYCLE_STRUCTURE_BASIS_REQUIRED')
    return dict(mode=MODE,release_j1_offset_deg=float(offset),transfer_j1=value['transfer_j1'],
                return_j1=value['return_j1'],basis=value['basis'],j1_reverse_budget_rad=J1_REVERSE_BUDGET_RAD,
                stages=list(SEPARATE_STAGES))


def _observation_settings(value):
    allowed={'mode','transfer_j1','return_j1','basis','withdraw','withdraw_basis','return_to','return_to_basis'}
    extra=sorted(set(value)-allowed)
    if extra:raise ValueError('CYCLE_STRUCTURE_UNKNOWN_FIELDS:'+','.join(extra))
    for key in ('transfer_j1','return_j1'):
        if value.get(key) is not None and value[key] not in DIRECTIONS:
            raise ValueError(f'CYCLE_STRUCTURE_{key.upper()}: CLOCKWISE, COUNTERCLOCKWISE or absent (no check)')
    if not isinstance(value.get('basis'),str) or not value['basis'].strip():raise ValueError('CYCLE_STRUCTURE_BASIS_REQUIRED')
    withdraw=value.get('withdraw','LIN_OFF_RELEASED_CARTON')
    if withdraw not in WITHDRAW_MODES:raise ValueError('CYCLE_STRUCTURE_WITHDRAW: '+'|'.join(WITHDRAW_MODES))
    if withdraw=='NONE' and not str(value.get('withdraw_basis','')).strip():raise ValueError('CYCLE_STRUCTURE_WITHDRAW_BASIS_REQUIRED')
    out=dict(mode=OBSERVATION_MODE,transfer_j1=value.get('transfer_j1'),return_j1=value.get('return_j1'),basis=value['basis'],
             release_from=RELEASE_FROM_RELEASE_POSE,j1_reverse_budget_rad=J1_REVERSE_BUDGET_RAD,
             stages=list(SEPARATE_STAGES if withdraw!='NONE' else NO_WITHDRAW_STAGES))
    if 'withdraw' in value:out.update(withdraw=withdraw,withdraw_basis=value.get('withdraw_basis'))
    target=value.get('return_to','Q_START')
    if target not in RETURN_TARGETS:raise ValueError('CYCLE_STRUCTURE_RETURN_TO: '+'|'.join(RETURN_TARGETS))
    if target!='Q_START' and not str(value.get('return_to_basis','')).strip():raise ValueError('CYCLE_STRUCTURE_RETURN_TO_BASIS_REQUIRED')
    if 'return_to' in value:out.update(return_to=target,return_to_basis=value.get('return_to_basis'))
    return out


def returns_to_observation(policy):
    """True when the empty return ends at the observation arm with q_start's J1."""
    return bool(policy) and policy.get('return_to','Q_START')=='OBSERVATION_START_KEEP_J1'


def observation_return(q_start,observation_q_deg,lower=None,upper=None):
    """The return goal of OBSERVATION_START_KEEP_J1: J1 of q_start, J2-J6 of the observation start."""
    q=np.array(q_start,float).copy()
    if q.shape!=(6,) or not np.isfinite(q).all():raise ValueError('INVALID_Q_START')
    q[1:]=np.deg2rad(np.asarray(observation_q_deg,float)[1:])
    if lower is not None and upper is not None and (np.any(q<np.asarray(lower)-1e-12) or np.any(q>np.asarray(upper)+1e-12)):
        raise ValueError('OBSERVATION_RETURN_OUTSIDE_JOINT_LIMITS: q(deg)='+str(np.rad2deg(q).round(3).tolist()))
    return q


def withdraws(policy):
    """True when the separated cycle has the withdraw LIN after the release."""
    return bool(policy) and policy.get('withdraw','LIN_OFF_RELEASED_CARTON')!='NONE'


def release_from_pose(policy):
    """True when R is the release_pose policy's pose (OBSERVATION_RELEASE_SEPARATE)."""
    return bool(policy) and policy.get('mode')==OBSERVATION_MODE


def from_plan(value):
    """Re-validate the policy bound into a plan (its configured fields), or None."""
    if not value:return None
    keys=(('mode','transfer_j1','return_j1','basis','withdraw','withdraw_basis','return_to','return_to_basis') if value.get('mode')==OBSERVATION_MODE else
          ('mode','release_j1_offset_deg','transfer_j1','return_j1','basis'))
    configured={k:value.get(k) for k in keys}
    if value.get('mode')==OBSERVATION_MODE:configured={k:v for k,v in configured.items() if v is not None}
    policy=settings(dict(cycle_structure=configured))
    if any(value.get(k)!=policy[k] for k in ('j1_reverse_budget_rad','stages')):raise ValueError('CYCLE_STRUCTURE_PLAN_POLICY_CHANGED')
    return policy


def stages(policy):
    return tuple(policy['stages']) if policy else LEGACY_STAGES


def movements(policy):
    return tuple(STAGE_MOVEMENTS[s] for s in policy['stages']) if policy else LEGACY_MOVEMENTS


def release_q(policy,q_start,lower=None,upper=None):
    """R = S with the configured J1 offset, inside the official joint bounds."""
    if release_from_pose(policy):raise ValueError('RELEASE_Q_COMES_FROM_THE_RELEASE_POSE_POLICY')
    q=np.array(q_start,float).copy()
    if q.shape!=(6,) or not np.isfinite(q).all():raise ValueError('INVALID_Q_START')
    q[0]+=np.deg2rad(policy['release_j1_offset_deg'])
    if lower is not None and upper is not None and (np.any(q<np.asarray(lower)-1e-12) or np.any(q>np.asarray(upper)+1e-12)):
        raise ValueError('RELEASE_POSE_OUTSIDE_JOINT_LIMITS: q_release(deg)='+str(np.rad2deg(q).round(3).tolist()))
    return q


def goal_violation(policy,key,q_from,q_goal):
    """None, or why a joint goal already moves J1 against the configured direction."""
    if policy.get(key) is None:return None
    sign=DIRECTIONS[policy[key]];reverse=max(0.,-sign*(float(q_goal[0])-float(q_from[0])))
    if reverse<=policy['j1_reverse_budget_rad']:return None
    return dict(reason='J1_GOAL_AGAINST_DIRECTION',direction=policy[key],from_j1_deg=float(np.rad2deg(q_from[0])),
                goal_j1_deg=float(np.rad2deg(q_goal[0])),reverse_rad=reverse)


def path_violation(policy,key,states):
    """None, or the first sent state where cumulative reverse J1 motion exceeds the budget."""
    if policy.get(key) is None:return None
    sign=DIRECTIONS[policy[key]];q=np.asarray(states,float).reshape(-1,6)
    reverse=np.cumsum(np.maximum(0.,-sign*np.diff(q[:,0])))
    over=np.flatnonzero(reverse>policy['j1_reverse_budget_rad'])
    if not len(over):return None
    k=int(over[0])
    return dict(reason='J1_PATH_AGAINST_DIRECTION',direction=policy[key],state=k+1,
                reverse_rad=float(reverse[k]),total_reverse_rad=float(reverse[-1]),
                j1_deg=float(np.rad2deg(q[k+1,0])))


def j1_summary(states):
    q=np.asarray(states,float).reshape(-1,6)
    return dict(start_j1_deg=float(np.rad2deg(q[0,0])),end_j1_deg=float(np.rad2deg(q[-1,0])),
                increase_rad=float(np.maximum(0.,np.diff(q[:,0])).sum()),decrease_rad=float(np.maximum(0.,-np.diff(q[:,0])).sum()))


def released_task(box,candidate,world,release_pose):
    """Target, gripped face and world after the release, for withdraw and return_empty.

    The released carton keeps the target id and its full collision envelope,
    rigidly moved to its release pose (the attached pose at q_release), so the
    unchanged native single-carton contact rules apply to it: the withdraw LIN
    is the contact stage reversed (lip penetration and normal guards, rigid
    inserts and every other pair at their clearances), return_empty has no
    contact permission. Its original stack volume is vacated by the transfer:
    the carried envelope was checked at every loaded state, and by the scene's
    own claim rules every return inside that envelope was the target's, so the
    volume is no longer a collision object (recorded as VACATED_BY_TRANSFER;
    the remaining stack, supports, shadows and unknown-space policy are
    unchanged). Every world-frame field the native policy
    binds to the target pose (target pose, face centre/normal/u/v, measured box
    pose, corners) moves with the same rigid transform.
    """
    T=np.asarray(box['pose'],float);R=np.asarray(release_pose,float);G=R@np.linalg.inv(T)
    point=lambda x:(G[:3,:3]@np.asarray(x,float)+G[:3,3]).tolist()
    vector=lambda x:(G[:3,:3]@np.asarray(x,float)).tolist()
    released=dict(box,pose=R.tolist(),corners_m=[point(c) for c in box['corners_m']])
    if box.get('measured_box'):released['measured_box']=dict(box['measured_box'],pose=(G@np.asarray(box['measured_box']['pose'],float)).tolist())
    face=dict(candidate['face'],center_m=point(candidate['face']['center_m']),
              normal=vector(candidate['face']['normal']),u=vector(candidate['face']['u']),v=vector(candidate['face']['v']))
    moved=dict(candidate,face=face,tcp_pose=(G@np.asarray(candidate['tcp_pose'],float)).tolist(),
               precontact_pose=(G@np.asarray(candidate['precontact_pose'],float)).tolist())
    vacated=dict(id=box['id'],size=list(box['size_m']),pose=T.tolist(),status='VACATED_BY_TRANSFER',
                 basis='TARGET_ENVELOPE_CARRIED_AND_CHECKED_AT_EVERY_LOADED_STATE_RETURNS_INSIDE_IT_WERE_CLAIMED_BY_THE_TARGET')
    carton=dict(id=box['id'],size=list(box['size_m']),pose=R.tolist(),category='released_carton',
                basis='CONSERVATIVE_RELEASED_CARTON_STAYS_AT_RELEASE_POSE_RECEIVER_NOT_MODELLED')
    if sum(o['id']==box['id'] for o in world)!=1:raise ValueError('RELEASED_TASK_TARGET_NOT_UNIQUE_IN_WORLD')
    out=[o for o in world if o['id']!=box['id']]
    return released,moved,out+[carton],dict(released_carton=carton,vacated_volume=vacated,rigid_motion=G.tolist())


def _vertical_line_top(obj,x,y):
    """Upper z where the vertical line through (x, y) leaves the oriented box ``obj``, or None."""
    if 'size' not in obj or 'pose' not in obj:return None
    T=np.asarray(obj['pose'],float);h=np.asarray(obj['size'],float)/2;R=T[:3,:3]
    a=R.T@(np.array([x,y,0.])-T[:3,3]);d=R.T@np.array([0.,0.,1.]);lo,hi=-np.inf,np.inf
    for i in range(3):
        if abs(d[i])<1e-12:
            if abs(a[i])>h[i]:return None
            continue
        t0,t1=sorted(((-h[i]-a[i])/d[i],(h[i]-a[i])/d[i]));lo,hi=max(lo,t0),min(hi,t1)
    return None if lo>hi else float(hi)


LANDING_GRID_M=.02   # task P2-10: bottom-face sample spacing (at most 2 cm)


def _vertical_line_tops(obj,xy):
    """_vertical_line_top for many (x, y) at once: array of tops, NaN where the line misses."""
    xy=np.asarray(xy,float);out=np.full(len(xy),np.nan)
    if 'size' not in obj or 'pose' not in obj or not len(xy):return out
    T=np.asarray(obj['pose'],float);h=np.asarray(obj['size'],float)/2;R=T[:3,:3]
    a=(np.c_[xy,np.zeros(len(xy))]-T[:3,3])@R;d=R.T@np.array([0.,0.,1.])
    lo=np.full(len(xy),-np.inf);hi=np.full(len(xy),np.inf);ok=np.ones(len(xy),bool)
    for i in range(3):
        if abs(d[i])<1e-12:
            ok&=abs(a[:,i])<=h[i];continue
        t0=(-h[i]-a[:,i])/d[i];t1=(h[i]-a[:,i])/d[i]
        lo=np.maximum(lo,np.minimum(t0,t1));hi=np.minimum(hi,np.maximum(t0,t1))
    ok&=lo<=hi
    out[ok]=hi[ok]
    return out


def _box_corners(obj):
    T=np.asarray(obj['pose'],float);h=np.asarray(obj['size'],float)/2
    signs=np.array([[i,j,k] for i in (-1,1) for j in (-1,1) for k in (-1,1)],float)
    return (T[:3,:3]@(signs*h).T).T+T[:3,3],signs


def _bottom_face(P,half):
    """Ordered (x, y) polygon of the carton's bottom face and its sample grid (<= LANDING_GRID_M)."""
    R=P[:3,:3];axis=int(np.argmax(abs(R[2])));down=-np.sign(R[2,axis]) or -1.
    u,v=[i for i in range(3) if i!=axis]
    def world(a,b):
        local=np.zeros(3);local[axis]=down*half[axis];local[u]=a;local[v]=b
        return (R@local+P[:3,3])[:2]
    polygon=[world(a*half[u],b*half[v]) for a,b in ((-1,-1),(1,-1),(1,1),(-1,1))]
    nu=int(np.ceil(2*half[u]/LANDING_GRID_M))+1;nv=int(np.ceil(2*half[v]/LANDING_GRID_M))+1
    grid=[world(a,b) for a in np.linspace(-half[u],half[u],nu) for b in np.linspace(-half[v],half[v],nv)]
    return np.asarray(polygon),grid


def _inside(polygon,point,eps=1e-9):
    signs=[]
    for k in range(len(polygon)):
        a,b=polygon[k],polygon[(k+1)%len(polygon)]
        signs.append((b[0]-a[0])*(point[1]-a[1])-(b[1]-a[1])*(point[0]-a[0]))
    return all(x>=-eps for x in signs) or all(x<=eps for x in signs)


def _crossing(p,q,a,b):
    """Parameter t on 3D edge a-b where its xy projection crosses segment p-q, or None."""
    d=q-p;e=b[:2]-a[:2];den=d[0]*e[1]-d[1]*e[0]
    if abs(den)<1e-14:return None
    w=a[:2]-p;s=(w[0]*e[1]-w[1]*e[0])/den;t=(w[0]*d[1]-w[1]*d[0])/den
    return t if -1e-9<=s<=1+1e-9 and -1e-9<=t<=1+1e-9 else None


def landing_pose(release_pose,size,world,exclude=()):
    """(pose, evidence): the released carton moved straight down until its
    lowest corner rests on the highest scene surface below its bottom
    footprint (every oriented box of ``world`` except ``exclude``, the
    workspace floor included). Orientation unchanged.

    Task P2-10 (2026-12-02): the footprint is the whole bottom face, not its
    four corners and centre: vertical lines on a grid of at most 2 cm over
    the face (the old five lines included), plus, for every box overlapping
    it, the box vertices projecting inside the face and the points where its
    projected edges cross the face outline (the highest point of a convex box
    over a convex region lies on one of them), so a support narrower than the
    grid is found too. The result is never lower than the five-line one."""
    P=np.asarray(release_pose,float);half=np.asarray(size,float)/2
    corners,_=_box_corners(dict(pose=P,size=size));bottom=float(corners[:,2].min())
    feet=corners[np.argsort(corners[:,2])[:4]][:,:2].tolist()+[P[:2,3].tolist()]
    polygon,grid=_bottom_face(P,half)
    feet=feet+[list(map(float,g)) for g in grid]
    lo_xy,hi_xy=polygon.min(0),polygon.max(0)
    best=None;support=None;checked=0
    def consider(top,ident):
        nonlocal best,support
        if top is not None and top<=bottom+1e-6 and (best is None or top>best):best,support=top,ident
    for o in world:
        if o.get('id') in exclude:continue
        if 'size' in o and 'pose' in o:
            V,signs=_box_corners(o)
            if np.any(V[:,:2].max(0)<lo_xy-1e-9) or np.any(V[:,:2].min(0)>hi_xy+1e-9):continue   # no xy overlap
        else:V=None
        checked+=1
        if V is None:
            for x,y in feet:consider(_vertical_line_top(o,x,y),o.get('id'))
            continue
        tops=_vertical_line_tops(o,feet);tops=tops[np.isfinite(tops)&(tops<=bottom+1e-6)]
        if len(tops):consider(float(tops.max()),o.get('id'))
        for v in V:
            if _inside(polygon,v[:2]):
                top=_vertical_line_top(o,*v[:2]);consider(v[2] if top is None else max(top,v[2]),o.get('id'))
        for i in range(8):
            for j in range(i+1,8):
                if np.sum(signs[i]!=signs[j])!=1:continue          # the 12 box edges
                for k in range(4):
                    t=_crossing(polygon[k],polygon[(k+1)%4],V[i],V[j])
                    if t is None:continue
                    point=V[i]+t*(V[j]-V[i]);top=_vertical_line_top(o,*point[:2])
                    consider(point[2] if top is None else max(top,point[2]),o.get('id'))
    if best is None:raise ValueError('RELEASED_CARTON_HAS_NO_SURFACE_BELOW')
    Q=P.copy();Q[2,3]+=best-bottom
    return Q,dict(rule='RELEASED_CARTON_DROPPED_STRAIGHT_DOWN',drop_m=bottom-best,support_id=support,landing_top_z_m=best,
                  release_bottom_z_m=bottom,footprint='BOTTOM_FACE_GRID_2CM_PLUS_BOX_VERTICES_AND_EDGE_CROSSINGS',
                  vertical_lines=len(feet),objects_checked=checked)


def withdraw_goal(tcp_release,tcp_contact,face_normal_world,distance_m):
    """TCP goal backing off the released carton along the gripped face normal.

    The face normal is fixed in the TCP frame by the actual contact pose, so the
    withdraw is the approach->contact LIN reversed in the carton's frame.
    """
    A=np.asarray(tcp_release,float);C=np.asarray(tcp_contact,float);n=np.asarray(face_normal_world,float)
    n_tcp=C[:3,:3].T@(n/np.linalg.norm(n))
    goal=A.copy();goal[:3,3]+=A[:3,:3]@n_tcp*float(distance_m)
    return goal
