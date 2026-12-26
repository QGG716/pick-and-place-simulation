"""Full physical single-carton native MTC/Pilz/OMPL plan before any actuation."""
from concurrent.futures import ThreadPoolExecutor,TimeoutError as FutureTimeout
from contextlib import nullcontext
from copy import deepcopy
from collections import Counter
from pathlib import Path
import hashlib
import json
import queue
import threading
import time
import numpy as np
import os
from ..controlled.planner import EmptyPlanner,ROOT,file_hash
from ..controlled.trajectory import digest,prepare
from ..coordinates import rigid
from .geometry import corners,contact_candidates,candidate_contact_check,transform,obb_overlap_depth,possible_overlaps,seal_contour_policy,opening_ring
from .config import release_policy_evidence,start_joint_check,execution_lock,tool_robot_clearance,pair_clearance,absent_tool_parts,wrist_branch_limits,wrist_branch_violation,observation_start
from .. import timing
from . import planning_early_stop
from . import posture
from . import cycle_structure
from . import side_detach
from . import near_pairs
from . import compact_context
from .native_kernels import implementation as kernel_impl
from .passive_cups import cup_bodies,policy as passive_cup_policy,facing as passive_cups_facing

# Successively slower Pilz LIN profiles after a full-scale failure.
LIN_RETRY_SCALES=(.5,.25,.1,.05)
# Minimal send slowdowns when interpolation would exceed a joint limit.
SEND_SLOWDOWN_STEPS=(1.,1.1,1.25,1.5,2.)
# Detach profiles after straight outward separation: (name, outward m, lift m).
DETACH_ALTERNATIVES=(('DIAGONAL_45',.04,.04),('LIFT_FIRST',.01,.05))
# Deterministic extra IK seeds sampled inside the joint limits, and how many
# distinct IK branches (closest to q_start first) get a native endpoint check.
IK_RANDOM_SEEDS=64
# User decision 2026-11-21: up to four distinct approach IK branches (was
# three); endpoint-clear branches beyond the first are kept as alternatives
# and tried in the same order when the approach path of an earlier one fails
# (field 7fc259a5: the only J5-same-sign branch was the fourth).
IK_BRANCHES_CHECKED=4
from .candidate_strategy import (family_policy,screen_policy,inheritance_policy,family_key,family_label,interleave_families,
                                 family_first,load as inherit_load,record as inherit_record,
                                 by_grip_pose,match_grip_pose,inherited_release_points)
# ik_winding_twins (user decision 2026-11-25): two IK solutions whose joints
# all agree modulo 2*pi within this tolerance are the same arm configuration
# (field 4ab96638: J6 90 / -270 deg twins took two of the four branch slots).
WINDING_TWIN_TOLERANCE_RAD=1e-3


def ik_winding_nearest(site):
    """ik_winding (2026-11-28): NEAREST_TO_REFERENCE turns every joint whose
    official range exceeds 2*pi (ECO65: J6, +-6.28 rad) of each IK solution by
    whole turns to the value nearest the reference configuration inside the
    limits, before ranking. Same pose and arm configuration; the native IK
    sometimes returned J6 +270 deg for a -90 deg start, which ranked that
    branch behind a wrist flip (L11_C2) or spun the carried carton a full turn
    on the loaded return (L11_C3)."""
    value=(site or {}).get('ik_winding')
    return isinstance(value,dict) and value.get('mode')=='NEAREST_TO_REFERENCE'


def nearest_windings(solutions,reference,lower,upper,tolerance=WINDING_TWIN_TOLERANCE_RAD):
    """(solutions with each multi-turn joint at the winding nearest reference,
    duplicates merged in order; [(index, before, after)] of the changed ones)."""
    out=[];changed=[];ref=np.asarray(reference,float);lower=np.asarray(lower,float);upper=np.asarray(upper,float)
    for i,q in enumerate(solutions):
        a=np.asarray(q,float).copy()
        for j in range(len(a)):
            if upper[j]-lower[j]<=2*np.pi+1e-9:continue
            k=np.round((ref[j]-a[j])/(2*np.pi))
            options=[a[j]+2*np.pi*m for m in (k-1,k,k+1) if lower[j]-1e-9<=a[j]+2*np.pi*m<=upper[j]+1e-9]
            if options:a[j]=min(options,key=lambda v:abs(v-ref[j]))
        if np.max(np.abs(a-np.asarray(q,float)))>1e-12:changed.append(dict(index=i,before=list(map(float,q)),after=a.tolist()))
        if not any(np.max(np.abs(a-np.asarray(x)))<tolerance for x in out):out.append(a.tolist())
    return out,changed


def winding_twins_after_distinct(solutions,tolerance=WINDING_TWIN_TOLERANCE_RAD):
    """Stable reorder: the first solution of each modulo-2*pi class keeps its
    place; later windings of an already listed configuration follow all
    distinct configurations, in their original order. Nothing is removed.
    Returns (ordered, deferred)."""
    first,deferred=[],[]
    for q in solutions:
        a=np.asarray(q,float)
        if any(np.max(np.abs((a-np.asarray(p,float)+np.pi)%(2*np.pi)-np.pi))<tolerance for p in first):deferred.append(q)
        else:first.append(q)
    return first+deferred,deferred
# Pilz LIN ends with a duplicate sample: the same joint position 0.01-0.1 ms
# before the final point but with a nonzero velocity (field cda4e336). A
# quintic through both reads as tens of rad/s^2 that no uniform slowdown can
# remove. Position-identical knots closer than this are merged (the later,
# final state is kept); the path geometry is unchanged and the prepared sent
# path is still densely checked.
COINCIDENT_KNOT_DT_S=1e-3
COINCIDENT_KNOT_DQ_RAD=1e-9


def merge_coincident_knots(points):
    """Drop a knot whose position equals the next one within COINCIDENT_KNOT_DT_S."""
    out=[];merged=[]
    for k,point in enumerate(points):
        if k+1<len(points):
            nxt=points[k+1]
            if (float(nxt['t'])-float(point['t'])<COINCIDENT_KNOT_DT_S and
                    max(abs(a-b) for a,b in zip(point['q'],nxt['q']))<=COINCIDENT_KNOT_DQ_RAD):
                merged.append(dict(index=k,t=float(point['t']),next_t=float(nxt['t'])));continue
        out.append(point)
    return out,merged
# A payload/world pair is target-level (candidate independent) only when it
# fails by more than the IK pose tolerance can move the attached box.
TARGET_BLOCK_MARGIN_M=1e-4
# Definite payload/world intersection depth for the pre-native geometric test.
PAYLOAD_REST_DEPTH_M=.001
# Smallest probe-path chunk handed to one native checker process.
CHECK_CHUNK_MIN_STATES=500
# Face fields the native single-carton policy reads (eco65_single_carton.h).
FACE_REQUEST_FIELDS=('center_m','normal','u','v','size_m')
# concurrent_audits scheduling estimate (seconds per probe state on one
# worker, and per request), measured on the 2026-11-22 field replays.
AUDIT_UNIT_S=dict(SAMPLED=4.5e-3,ADAPTIVE=2.5e-4,ADAPTIVE_CONTACT=6e-4)
AUDIT_REQUEST_S=.3
# audit_chunking WORK_QUEUE: chunks per worker in total (scheduling only).
AUDIT_QUEUE_CHUNKS_PER_WORKER=2
# Worker status for a plan whose own waypoint check the caller deferred to
# its exact sent-path check (physical single-carton scope only).
DEFERRED_OUTPUT='DEFERRED_TO_CALLER_SENT_PATH_CHECK'
# defer_pilz_solution_check: the worker mode for a Pilz request whose returned
# waypoints are checked by the caller's sent-path audit instead (decision B).
SOLUTION_CHECK_DEFERRED='DEFERRED_TO_SENT_PATH_AUDIT'
# deadline_ompl_fallback NOT_STARTED_WHEN_SHORT: failure reason of a segment
# whose OMPL fallback was not started because the unified deadline left less
# than its budget (decision E). The candidate counts as unsearched.
FALLBACK_NOT_STARTED='OMPL_FALLBACK_NOT_STARTED_DEADLINE'
# Optional unified planning deadline (config planning_deadline_s). Native work
# ends this long before the absolute deadline so its reply and the Python-side
# classification are complete when the deadline arrives.
DEADLINE_REPLY_RESERVE_S=.1
# A reply no longer awaited after the deadline is still collected for this
# long in the background, so the worker can be closed cleanly.
DEADLINE_IPC_GRACE_S=10.
DEADLINE_EXPIRED='NATIVE_ABSOLUTE_DEADLINE_EXPIRED'
# prepare_processes: creation of the shared child pool.
PREPARE_POOL_LOCK=threading.Lock()
# binding_hash_cache: a file changed this recently is never served from cache.
BINDING_RACY_WINDOW_NS=100_000_000


def failure_category(reason):
    """Summary key that keeps the stage and distinguishes how it failed.

    'approach:NATIVE_REJECTED:NATIVE_SOLVER_BUDGET_EXHAUSTED' and
    'approach:SENT_PATH_REJECTED:{...}' must not be counted as one cause:
    the first is a bounded search running out of time, the second a planned
    path whose exact sent samples failed the collision check.
    """
    parts=str(reason).split(':')
    if len(parts)>=3 and parts[1]=='NATIVE_REJECTED':
        status=parts[2].strip()
        return f'{parts[0]}:{status if status.isupper() and " " not in status else "NATIVE_REJECTED"}'
    if len(parts)>=2 and parts[1] in ('SENT_PATH_REJECTED','ALL_PROFILES_REJECTED'):return f'{parts[0]}:{parts[1]}'
    return parts[0]


from ..controlled.trajectory import LOADED_RETURN_RECORD_ONLY_RULE,sent_path_accepted


def observation_cycle(planner):
    """cycle_structure OBSERVATION_RELEASE_SEPARATE (user decision 2026-12-02);
    planner stand-ins without a cycle policy are the original cycle."""
    return cycle_structure.release_from_pose(getattr(planner,'cycle_policy',None))


def loaded_return_policy(c):
    """``loaded_return_collision={mode: RECORD_ONLY, basis}`` (user decision
    2026-11-26 "带载返回段的碰撞只记录，不否决", scope "返回段所有碰撞"), or None.

    Every collision found in the loaded return - its exact sent path and its
    loaded end state - is recorded and does not reject the plan. Planning,
    the audits themselves and every other segment are unchanged. Absent or
    DISABLED keeps the rejection. This is a field premise: a real collision on
    that segment would happen."""
    value=(c or {}).get('loaded_return_collision')
    if value is None or (isinstance(value,dict) and value.get('mode')=='DISABLED'):return None
    if (not isinstance(value,dict) or value.get('mode')!='RECORD_ONLY' or set(value)-{'mode','basis'}
            or not isinstance(value.get('basis'),str) or not value['basis'].strip()):
        raise ValueError('LOADED_RETURN_COLLISION_POLICY_INVALID')
    return dict(value)

# Straight outward detach: the payload is pulled out by its largest extent plus
# this clearance (configurable, detach_outward_clearance_m). Field 2026-11-26:
# with 10 mm the loaded return hit the neighbour at 1 % of the path (user:
# "脱垛后太着急翻腕将吸具朝下"); 0.10 m was tried and the longer straight pull
# then penetrated the measured (4-6 deg tilted) support. User decision
# 2026-12-02 "同意脱垛直线多拉出 6–10 cm" (offline 2026-12-02: with 1 cm the
# carried carton's tail still hung over the lower carton's front edge and the
# first wrist turn of the loaded return dropped it onto that support; 6 cm
# solved 3 of 4 field records, 10 cm 4 of 4): the code default (optimization_
# defaults, PYTHON flow) is [0.06, 0.10] - 6 cm first, then 10 cm as a second
# straight profile when the 6 cm chain fails. A configured number keeps one
# profile; a list gives the order. Without code defaults (and in the NATIVE
# flow) the previous 10 mm stays.
DETACH_OUTWARD_CLEARANCE_M=.01


def detach_outward_clearances(c):
    """The ordered straight-detach clearances (m), each 0.005 .. 0.30."""
    value=(c or {}).get('detach_outward_clearance_m',DETACH_OUTWARD_CLEARANCE_M)
    values=list(value) if isinstance(value,(list,tuple)) else [value]
    if (not values or len(values)>4 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not .005<=float(v)<=.30 for v in values)
            or len(set(float(v) for v in values))!=len(values)):
        raise ValueError('DETACH_OUTWARD_CLEARANCE_OUT_OF_RANGE: 0.005 .. 0.30 m, one value or a list of up to 4 distinct values')
    return [float(v) for v in values]


def detach_outward_clearance(c):
    """The first straight-detach clearance (m)."""
    return detach_outward_clearances(c)[0]


# detach_pull_extent (user decisions 2026-12-07 "外拉 = 厚度 + 6 cm，对高箱是ok的", "矮箱的余量定 6 cm"; task
# file claude_code_task_20261207_support_front_pull.md section 2): the straight outward pull is the
# envelope's extent along the pull direction (the candidate face normal n: sum_i |n . R[:,i]| size_i,
# the thickness when the face is square to it) plus the clearance, instead of the envelope's largest
# extent; the merged detach_transfer segment's straight minimum follows it. Absent or LARGEST_EXTENT:
# unchanged. A carton whose thickness check found no matching carton type (CARTON_SIZE_MISMATCH) keeps
# the largest extent. PYTHON flow only.
DETACH_PULL_MODES=('LARGEST_EXTENT','ALONG_PULL_DIRECTION')


def detach_pull_extent(site):
    value=(site or {}).get('detach_pull_extent')
    if value is None:return 'LARGEST_EXTENT'
    if not isinstance(value,dict) or value.get('mode') not in DETACH_PULL_MODES or set(value)-{'mode','basis'}:
        raise ValueError('DETACH_PULL_EXTENT_INVALID: {mode: '+'|'.join(DETACH_PULL_MODES)+', basis}')
    if value['mode']!='LARGEST_EXTENT' and not str(value.get('basis','')).strip():raise ValueError('DETACH_PULL_EXTENT_BASIS_REQUIRED')
    return value['mode']


def carton_size_mismatch(box):
    """The thickness check of missing_boundary_policy found no carton type for this box."""
    return ((box.get('uncertainty') or {}).get('thickness_check') or {}).get('result')=='CARTON_SIZE_MISMATCH'


def pull_extent(box,candidate,mode='LARGEST_EXTENT'):
    """(extent m, rule) of the straight pull: the envelope's largest extent, or its extent along the pull direction."""
    if mode!='ALONG_PULL_DIRECTION':return float(max(box['size_m'])),'LARGEST_EXTENT'
    if carton_size_mismatch(box):return float(max(box['size_m'])),'LARGEST_EXTENT_CARTON_SIZE_MISMATCH'
    n=np.asarray(candidate['face']['normal'],float);n=n/np.linalg.norm(n)
    R=rigid(box['pose'])[:3,:3]
    return float(np.sum(np.abs(n@R)*np.asarray(box['size_m'],float))),'ENVELOPE_EXTENT_ALONG_THE_FACE_NORMAL'


def pull_extent_record(site,box,candidate):
    mode=detach_pull_extent(site);extent,rule=pull_extent(box,candidate,mode)
    out=dict(mode=mode,extent_m=extent,rule=rule,largest_extent_m=float(max(box['size_m'])))
    if mode!='LARGEST_EXTENT':out['basis']=str(site['detach_pull_extent']['basis'])
    return out

# detach_transfer_early_turn (user request 2026-12-13 "尝试缩短外拉、提前转身这两个办法", offline what-if; absent = off):
# one more straight profile OUTWARD_EARLY_TURN after the OUTWARD ones (before the side step): its LIN pulls the carton
# out by its extent along the pull only (the rise unchanged), and in the merged detach_transfer segment the turn starts
# at the LIN end, rounding a corner extrapolated in joint space by loaded_merge.EARLY_TURN_TAILS_M of TCP travel
# (loaded_merge.early_turn_path); the turn samples stay inside the joint limits; no tail passing: joined at rest at the
# LIN end as for the other profiles. Every check unchanged. PYTHON flow, OBSERVATION_RELEASE_SEPARATE with
# DETACH_TRANSFER_ONE_SEGMENT and detach_pull_extent ALONG_PULL_DIRECTION only (config.issues).
EARLY_TURN_MODE='TURN_AT_THE_PULL_EXTENT'
EARLY_TURN_PROFILE='OUTWARD_EARLY_TURN'


def detach_transfer_early_turn(site):
    value=(site or {}).get('detach_transfer_early_turn')
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode')!=EARLY_TURN_MODE or set(value)!={'mode','basis'}
            or not str(value.get('basis','')).strip()):
        raise ValueError('DETACH_TRANSFER_EARLY_TURN_INVALID: {mode: '+EARLY_TURN_MODE+', basis}')
    return dict(value)

RELEASE_BRANCH_MODES=('POSTURE_ORDER','NEAREST_GRASP_BRANCH')


def release_branch_nearest(site):
    """release_branch (2026-11-28): NEAREST_GRASP_BRANCH picks, among the IK
    solutions of the tool-down release pose, the one with the least raw joint
    travel from the target's grasp branch (its contact pose solved from the
    same seeds and passed through the approach-branch gates), so the loaded
    return does not flip the wrist (standing array, C3: the posture-first
    branch had J5 -90 / J6 +91 against the grasp's J5 +79 / J6 -90 and the
    return folded the tool into link_3). Absent or POSTURE_ORDER keeps the
    first solution in posture order."""
    value=(site or {}).get('release_branch')
    return isinstance(value,dict) and value.get('mode')=='NEAREST_GRASP_BRANCH'


def loaded_return_retry(site):
    """loaded_return_retry (2026-11-28, extends the user decisions "加 OMPL 回退"
    (2026-11-25, approach) and approach_via_point "加入流程" (2026-11-26) to the
    loaded return): the direct Pilz loaded return is always planned first
    (user decision 2026-11-28, "回程一律先试直连，过不了才用中间点": an approach
    planned through a via no longer forces the mirrored return); when its
    planning or its sent-path audit fails it is planned once more for the same
    detach profile, first through the mirrored via points of
    approach_via_point (arm back toward the J1 axis, any tilt, J4 compensated
    so the carried carton keeps its attitude, with J1 and the wrist kept, then
    J1, then the wrist), then lifted / retreated vias, else by OMPL with the
    same goal and budget; every check and the full audit are unchanged. With
    straight front detach only ("正吸的脱离方案只能是走直线") there is no other
    profile to fall back to (layer 12: the direct return swept the carried
    carton along the stack face into the layer below)."""
    value=(site or {}).get('loaded_return_retry')
    return isinstance(value,dict) and value.get('mode') in LOADED_RETURN_ORDERS


# loaded_return_retry modes and the loaded-return steps of one detach profile.
# VIA_THEN_DIRECT_THEN_OMPL (user decision 2026-12-01 "按建议改", field records
# 11-30/12-01: the direct return failed 25 of 25 times, 1.49-1.50 mm against the
# carton below for a 1.5 mm requirement; the mirrored vias solved all 13 of 12-01;
# above-release, lane-centre and lift options never solved a field return):
# the mirrored vias are screened first (then, with loaded_return_above_release,
# the point above the release), the direct Pilz return only when none passes or
# its plan/audit fails, then OMPL with the same goal; no lane-centre or lift
# options (lane centre only with its own switch).
LOADED_RETURN_ORDERS={'VIA_THEN_OMPL_AFTER_PILZ_SENT_PATH_REJECTED':('DIRECT','RETRY'),
                      'VIA_THEN_DIRECT_THEN_OMPL':('VIA','DIRECT','OMPL')}
LOADED_RETURN_STEP_PLANNER={'VIA':'MIRRORED_VIA_POINTS','DIRECT':'DIRECT_PILZ','OMPL':'OMPL_SAME_GOAL'}


def loaded_return_order(site):
    """The loaded-return steps of loaded_return_retry; None when it is off."""
    value=(site or {}).get('loaded_return_retry')
    return LOADED_RETURN_ORDERS.get(value.get('mode')) if isinstance(value,dict) else None


def return_lift_enabled(site):
    """The lift / retreat options of return_retry_via: only the 2026-11-28
    mode VIA_THEN_OMPL_AFTER_PILZ_SENT_PATH_REJECTED keeps them (2026-12-01
    "按建议改": field d4e03cad screened 132 of them in 41 s, none passed)."""
    return loaded_return_order(site)==('DIRECT','RETRY')


def return_step(r,name,order):
    """(index, kind) of the loaded-return step of detach profile ``name``."""
    state=r.get('return_step') or {}
    k=state.get('k',0) if state.get('profile')==name else 0
    return k,order[k]


def advance_return_step(r,name,order,after):
    """Move profile ``name`` to its next loaded-return step; False when none is left."""
    k,_=return_step(r,name,order)
    if k+1>=len(order):return False
    state=r.get('return_step') or {}
    failures=list(state.get('failures') or []) if state.get('profile')==name else []
    r['return_step']=dict(profile=name,k=k+1,failures=failures+[dict(step=order[k],after=str(after)[:400])])
    return True


DETACH_PROFILE_MODES=('ALL_PROFILES','FRONT_FACE_STRAIGHT_OUTWARD_ONLY')


def detach_profile_policy(site):
    """detach_profile_policy (user decision 2026-11-28, "正吸的脱离方案只能是走直线"):
    FRONT_FACE_STRAIGHT_OUTWARD_ONLY keeps only the OUTWARD profile (one straight
    LIN along the gripped face normal) when that normal lies within
    max_normal_from_horizontal_deg of horizontal; top-face grips keep every
    profile. Absent or ALL_PROFILES keeps every profile."""
    value=(site or {}).get('detach_profile_policy')
    if value is None or value.get('mode')=='ALL_PROFILES':return None
    return value


DETACH_RISE_MODES=('WORLD_Z','ALONG_NEAR_VERTICAL_EDGE')
DETACH_RISE_DECISION='User decision D5 2026-12-05 "5.5–5.9 按你的意见来" (5.7: the outward detach rise along the near-vertical carton edge)'
NEAR_VERTICAL_EDGE_DEG=10.


def detach_outward_rise(site):
    """detach_outward_rise (round 2, task 2026-12-05 section 2.7, user decision D5 5.7; absent =
    WORLD_Z, unchanged): the at-least-10 mm rise added to the OUTWARD detach profiles goes along
    world Z (WORLD_Z) or, like the vertical exit profiles, along the carton's near-vertical edge
    when one lies within 10 deg of vertical (ALONG_NEAR_VERTICAL_EDGE; same amount)."""
    value=(site or {}).get('detach_outward_rise')
    if value is None:return 'WORLD_Z'
    if not isinstance(value,dict) or value.get('mode') not in DETACH_RISE_MODES:raise ValueError('DETACH_OUTWARD_RISE_INVALID: '+'|'.join(DETACH_RISE_MODES))
    if value['mode']!='WORLD_Z' and not str(value.get('basis','')).strip():raise ValueError('DETACH_OUTWARD_RISE_BASIS_REQUIRED')
    detach_outward_rise_amount(site)
    return value['mode']


DETACH_RISE_AMOUNT_M=.01


def detach_outward_rise_amount(site):
    """detach_outward_rise.amount_m (2026-12-13, user "隔远了底层顶吸够不着"和"隔近了上层箱子无法脱垛" ... "目前所有的条件、门控和
    layout都允许你修改"; absent = 0.01 m, unchanged): the OUTWARD detach profiles rise at least amount_m (0.01-0.10 m, basis
    required) along the rise mode's direction instead of 10 mm, so that a carton pulled out by little more than its own extent
    clears the top of a lower neighbour standing a few mm higher than its own bottom before the transfer turns."""
    value=(site or {}).get('detach_outward_rise')
    if not isinstance(value,dict) or 'amount_m' not in value:return DETACH_RISE_AMOUNT_M
    amount=value['amount_m']
    if type(amount) not in (float,int) or not np.isfinite(amount) or not .01<=amount<=.10:raise ValueError('DETACH_OUTWARD_RISE_AMOUNT_INVALID')
    if not str(value.get('basis','')).strip() or not str(value.get('amount_basis','')).strip():
        raise ValueError('DETACH_OUTWARD_RISE_AMOUNT_BASIS_REQUIRED')
    return float(amount)


def near_vertical_lift_axis(box):
    """The carton's edge within 10 deg of world +Z (pointing up), else world +Z (the vertical exit profiles' rule)."""
    up=np.array([0.,0.,1.])
    R=rigid(box['pose'])[:3,:3];axis=int(np.argmax(abs(R[2])))
    edge=R[:,axis]*np.sign(R[2,axis])
    return edge if edge[2]>=np.cos(np.deg2rad(NEAR_VERTICAL_EDGE_DEG)) else up


def add_outward_rise(goal,actual,box,rise,rise_amount=DETACH_RISE_AMOUNT_M):
    """In place: the OUTWARD goal's rise up to rise_amount (10 mm unless detach_outward_rise.amount_m) world Z, along
    world Z or the near-vertical edge (same amount). An exactly vertical edge or the world-Z fallback keeps the original
    arithmetic."""
    amount=max(0.,rise_amount-(goal[2,3]-actual[2,3]))
    if rise=='ALONG_NEAR_VERTICAL_EDGE':
        axis=near_vertical_lift_axis(box)
        if not np.array_equal(axis,np.array([0.,0.,1.])):
            goal[:3,3]+=axis*amount
            return dict(direction_world=axis.tolist(),amount_m=amount)
    goal[2,3]+=amount
    return dict(direction_world=[0.,0.,1.],amount_m=amount)


def detach_rise_record(site,box):
    """The rise rule of a plan's OUTWARD detach profiles, for its evidence."""
    rise=detach_outward_rise(site);amount=detach_outward_rise_amount(site)
    out=dict(mode=rise,amount_rule='UP_TO_10_MM_WORLD_Z_RISE_UNCHANGED_AMOUNT',direction_world=[0.,0.,1.])
    if amount!=DETACH_RISE_AMOUNT_M:
        out.update(amount_rule='AT_LEAST_AMOUNT_M_WORLD_Z_RISE',amount_m=amount,
                   amount_basis=str((site.get('detach_outward_rise') or {}).get('amount_basis')))
    if rise=='ALONG_NEAR_VERTICAL_EDGE':
        out.update(direction_world=near_vertical_lift_axis(box).tolist(),user_decision=DETACH_RISE_DECISION,user_decision_date='2026-12-05',
                   basis=str((site.get('detach_outward_rise') or {}).get('basis')))
    return out


FAST_TIER_NO_OMPL='FAST_TIER_OMPL_NOT_STARTED'
FAST_TIER_TIME_BOX='FAST_TIER_TIME_BOX_EXHAUSTED_NOT_SEARCHED_TO_COMPLETION'


def fast_planning(site):
    """fast_planning (user decision N 2026-12-03; absent = off, unchanged): FAST_THEN_FULL with
    per_target_budget_s (0.5-10 s, the user's 2.0 s) and a basis."""
    value=(site or {}).get('fast_planning')
    if value is None:return None
    if not isinstance(value,dict) or value.get('mode') not in ('OFF','FAST_THEN_FULL'):raise ValueError('FAST_PLANNING_INVALID: OFF|FAST_THEN_FULL')
    if value['mode']=='OFF':return None
    budget=value.get('per_target_budget_s',2.)
    if type(budget) not in (int,float) or not .5<=budget<=10:raise ValueError('FAST_PLANNING_BUDGET_INVALID: 0.5-10 s')
    if not str(value.get('basis','')).strip():raise ValueError('FAST_PLANNING_BASIS_REQUIRED')
    return dict(mode=value['mode'],per_target_budget_s=float(budget),basis=str(value['basis']))


DETERMINISTIC_MODE='TEST_ONLY_ATTEMPT_COUNTS'


def deterministic_search(site):
    """deterministic_search (round 2, task 2026-12-05 section 3.4; absent = off; for tests and
    equivalence runs only, never in a field variant): every search budget is a count, none is a
    wall clock. The native IK is already count-bound (MoveIt 2.5.10 KDL getPositionIK = one
    searchPositionIK attempt with timeout 0, max_solver_iterations 500); here the unified planning
    deadline is not applied, the pipelined audits' early rejection of a detach profile waits for that
    audit (a fixed point in the order instead of whenever it happens to finish), and every OMPL
    request (time-bounded solve and path simplification) is marked in its record."""
    value=(site or {}).get('deterministic_search')
    if value is None:return False
    if not isinstance(value,dict) or value.get('mode') not in ('OFF',DETERMINISTIC_MODE):raise ValueError('DETERMINISTIC_SEARCH_INVALID: OFF|'+DETERMINISTIC_MODE)
    if value['mode']=='OFF':return False
    if not str(value.get('basis','')).strip():raise ValueError('DETERMINISTIC_SEARCH_BASIS_REQUIRED')
    return True


def release_region_warm_start(site):
    """release_region_warm_start (round 2 3.5; absent = off; a measurement only, it may change the chosen
    plan and goes into no field variant): PREVIOUS_POINT_FIRST screens the point the previous carton of the
    batch used first (planner.region_warm_start_point, set by the caller)."""
    value=(site or {}).get('release_region_warm_start')
    if value is None:return False
    if not isinstance(value,dict) or value.get('mode') not in ('OFF','PREVIOUS_POINT_FIRST'):raise ValueError('RELEASE_REGION_WARM_START_INVALID: OFF|PREVIOUS_POINT_FIRST')
    return value['mode']=='PREVIOUS_POINT_FIRST'


OWN_SUPPORT_SWITCH_MODE='AFTER_K_OWN_SUPPORT_TRANSFER_LINE_REJECTS'


def detach_profile_switch(site):
    """detach_profile_switch (round 3 task 6.1, a report only, never in a field variant; absent = off):
    a detach profile's release region screen ends once its first k points (in region order) were all
    rejected on the transfer line by the carried carton against its own resting support body
    (pair carton / rgbd_resting_support_*_for_<carton>); the next profile follows. Returns k or None.
    It acts on every profile, the last one included: ending the last profile fails the candidate.
    A configuration with one straight clearance (detach_outward_clearance_m
    [0.06], the 20261208 variant) has no next profile and is refused by config.issues."""
    value=(site or {}).get('detach_profile_switch')
    if value is None:return None
    if not isinstance(value,dict) or value.get('mode') not in ('OFF',OWN_SUPPORT_SWITCH_MODE):
        raise ValueError('DETACH_PROFILE_SWITCH_INVALID: OFF|'+OWN_SUPPORT_SWITCH_MODE)
    if value['mode']=='OFF':return None
    k=value.get('k')
    if type(k) is not int or not 1<=k<=20:raise ValueError('DETACH_PROFILE_SWITCH_K_INVALID: 1-20')
    if not str(value.get('basis','')).strip():raise ValueError('DETACH_PROFILE_SWITCH_BASIS_REQUIRED')
    return k


def own_support_transfer_reject(row,box_id):
    """A region row rejected on the transfer line by the carried carton against its own resting support."""
    reason=str(row.get('reason') or '')
    if row.get('result')!='REJECTED' or not reason.startswith('TRANSFER_LINE:'):return False
    try:pair=json.loads(reason.split(':',1)[1]).get('pair') or []
    except ValueError:return False
    return len(pair)==2 and ((pair[0]==box_id and own_resting_support_id(pair[1],box_id)) or
                             (pair[1]==box_id and own_resting_support_id(pair[0],box_id)))


def own_resting_support_id(x,box_id):
    """``x`` names the carried carton's own resting support body: rgbd_resting_support_*_for_<box>, or
    one of its two parts under support_front_policy (2026-12-07, suffix _top / _body)."""
    if not isinstance(x,str) or not x.startswith('rgbd_resting_support_'):return False
    from .stack_support import SUPPORT_FRONT_PART_SUFFIXES
    end='_for_'+str(box_id)
    return x.endswith(end) or any(x.endswith(end+s) for s in SUPPORT_FRONT_PART_SUFFIXES)


def release_region_screen_order(site):
    """release_region_screen_order (round 2, task 2026-12-05 section 3.3; absent = ENDPOINT_FIRST, unchanged):
    LINE_FIRST screens a release region point's loaded endpoint state after its transfer line (and the
    line's J1, arm-facing and layout checks) instead of before: the same checks and the same accepted
    point; a rejected point no longer pays for the endpoint request (all 130 rejections of the 0a
    kernels3 set were at the transfer line)."""
    value=(site or {}).get('release_region_screen_order')
    if value is None:return 'ENDPOINT_FIRST'
    if not isinstance(value,dict) or value.get('mode') not in ('ENDPOINT_FIRST','LINE_FIRST'):raise ValueError('RELEASE_REGION_SCREEN_ORDER_INVALID: ENDPOINT_FIRST|LINE_FIRST')
    if value['mode']!='ENDPOINT_FIRST' and not str(value.get('basis','')).strip():raise ValueError('RELEASE_REGION_SCREEN_ORDER_BASIS_REQUIRED')
    return value['mode']


REGION_POINT_DISPATCH_MODE='IN_ORDER_WINDOW'
REGION_POINT_BATCHES_FIRST=4
_SCREEN_VIEW=threading.local()   # release_side_cache view of a release point screened ahead of its turn


def release_region_point_dispatch(site):
    """release_region_point_dispatch (scheduled 2026-12-18 on the user's 2026-12-17 "开始改…2、3、5", item 5
    "释放点逐点筛选慢"; absent = batches, unchanged).

    {mode: IN_ORDER_WINDOW, basis}: the release region points after the first are screened on the same workers as soon as
    one is free (each worker one point at a time, up to 4 x workers ahead of the first unused result) instead of in
    batches of one point per worker that wait for their slowest point; results are used strictly in point order, exactly
    as before. A point screened ahead keeps its release_side_cache stores until it is taken in order (none when never
    taken), sees the return-line reuse flag as its batch would have, and no screen runs while a passing point is planned
    (screens beyond its batch are stopped and screened again if needed). ``batches_first`` (default 4, implementer's
    value): the first that many batches after the first point are screened as before, one batch at a time; offline
    replays of short screens (2-13 points) were 0.3-0.8 s slower when screened ahead (the chosen point's screen shares
    the CPU with the points screened ahead, and a stopped native request takes ~0.3 s to return).
    Every check, the chosen point, the plan and every failure reason are unchanged; points screened past the chosen one
    leave their native records only (listed in the region record). Plain screens only (not concurrent_native_checks,
    the native chain, detach_profile_switch or the job cache: they keep the batches)."""
    value=(site or {}).get('release_region_point_dispatch')
    if value is None:return None
    first=value.get('batches_first',REGION_POINT_BATCHES_FIRST) if isinstance(value,dict) else None
    if (not isinstance(value,dict) or value.get('mode')!=REGION_POINT_DISPATCH_MODE or set(value)-{'mode','basis','batches_first'}
            or not str(value.get('basis','')).strip() or isinstance(first,bool) or not isinstance(first,int) or first<0):
        raise ValueError(f'RELEASE_REGION_POINT_DISPATCH_INVALID: {{mode: {REGION_POINT_DISPATCH_MODE}, basis, batches_first (int >= 0)}}')
    return value


def transfer_line_coarse_check(site):
    """transfer_line_coarse_check (2026-12-16, user "先只修第三层"; absent = off, unchanged): {mode:
    DENSE_SAMPLES_SUBSET_FIRST, states 8-64, basis}. From the second release point of a detach profile on, ``states``
    evenly spaced samples of the transfer joint line are checked in one request before the full line check. They are
    samples the full check itself walks (coarse_line_states), judged by the same clearance predicate, so a failing one
    rejects the line with the verdict the full check would reach; a line whose coarse samples all pass still gets the full
    check. Field job 587bd756 round 4: lines failing late on the path cost 3.5-9.8 s each before their rejection and used
    up the 90 s."""
    value=(site or {}).get('transfer_line_coarse_check')
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode') not in ('OFF','DENSE_SAMPLES_SUBSET_FIRST') or set(value)-{'mode','states','basis'}):
        raise ValueError('TRANSFER_LINE_COARSE_CHECK_INVALID: {mode: OFF|DENSE_SAMPLES_SUBSET_FIRST, states, basis}')
    if value['mode']=='OFF':return None
    if type(value.get('states')) is not int or not 8<=value['states']<=64:raise ValueError('TRANSFER_LINE_COARSE_CHECK_STATES_INVALID: 8-64')
    if not str(value.get('basis','')).strip():raise ValueError('TRANSFER_LINE_COARSE_CHECK_BASIS_REQUIRED')
    return dict(value)


def coarse_line_states(a,b,resolution,count):
    """[(fraction, q)] of ``count`` evenly spaced samples of the joint line a -> b, all among the samples the worker's
    checkPath walks on that edge (samples = 2 max(1, ceil(max|dq| / resolution), ceil(4 sum|dq| / 2.5 mm)), q = a + k/samples
    (b - a)), the start left out (the detach end, judged by the detach) and the end kept."""
    a=[float(x) for x in a];b=[float(x) for x in b];d=[abs(y-x) for x,y in zip(a,b)]
    samples=2*max(1,int(np.ceil(max(d)/float(resolution))),int(np.ceil(4.*sum(d)/.0025)))
    ks=sorted({int(round(samples*i/count)) for i in range(1,count+1)}-{0})
    return [(k/samples,[x+(k/samples)*(y-x) for x,y in zip(a,b)]) for k in ks]


TARGET_TIME_SHARE='TARGET_TIME_SHARE_EXHAUSTED_NOT_SEARCHED_TO_COMPLETION'


def target_time_share(site):
    """target_time_share (2026-12-16, user "先只修第三层"; absent = off, unchanged): {mode: EQUAL_SHARE_PER_CARTON,
    basis}. Under the unified planning deadline each carton of the search order but the last gets at most the remaining time
    divided by the cartons left (its other grip face included); a carton whose share runs out is "not searched to
    completion" (never infeasible) and the next one follows, the last one keeps all that is left. Field job 587bd756 round 4:
    the first carton used the whole 90 s and the second was never started."""
    value=(site or {}).get('target_time_share')
    if value is None:return None
    if not isinstance(value,dict) or value.get('mode') not in ('OFF','EQUAL_SHARE_PER_CARTON') or set(value)-{'mode','basis'}:
        raise ValueError('TARGET_TIME_SHARE_INVALID: {mode: OFF|EQUAL_SHARE_PER_CARTON, basis}')
    if value['mode']=='OFF':return None
    if not str(value.get('basis','')).strip():raise ValueError('TARGET_TIME_SHARE_BASIS_REQUIRED')
    return dict(value)


CANDIDATE_LOOP_PARTS=('SEGMENT','DETACH_TRANSFER','REGION_POINT')
def batched_tcp(planner):
    """coordinate_model.tcp of many states in one C++ call (tcp_fk_implementation NATIVE_LIBRARY, self-tested at start);
    None: evaluate them one by one."""
    from .native_kernels import implementation,tcp_poses
    if implementation(getattr(planner,'site',None),'tcp_fk_implementation')!='NATIVE_LIBRARY':return None
    return lambda Q:tcp_poses(planner.coordinate_model,Q)


def binding_track_reuse(site):
    """binding_track_reuse (round 4 task 3.3; absent = off): {mode: REUSE_WHILE_DEV_INO_SIZE_MTIME_NS_CTIME_NS_UNCHANGED, basis}."""
    value=(site or {}).get('binding_track_reuse')
    if value is None:return False
    if (not isinstance(value,dict) or value.get('mode') not in ('OFF','REUSE_WHILE_DEV_INO_SIZE_MTIME_NS_CTIME_NS_UNCHANGED')
            or set(value)-{'mode','basis'}):
        raise ValueError('BINDING_TRACK_REUSE_INVALID: {mode: OFF|REUSE_WHILE_DEV_INO_SIZE_MTIME_NS_CTIME_NS_UNCHANGED, basis}')
    if value['mode']=='OFF':return False
    if not str(value.get('basis','')).strip():raise ValueError('BINDING_TRACK_REUSE_BASIS_REQUIRED')
    if (site or {}).get('binding_hash_cache') is not True:raise ValueError('BINDING_TRACK_REUSE_REQUIRES_BINDING_HASH_CACHE')
    return True


def candidate_loop_parts(site):
    """candidate_loop_implementation (round 2 task section 4.1, decision D7; slices of step 1 user decision
    2026-12-06 "直接做整条车道"): absent / 'PYTHON' -> no part; {mode: NATIVE_IN_PROCESS, parts: [...],
    basis} -> the parts planned in the worker (SEGMENT so far). ECO65 verification runs the Python
    reference beside it (ECO65_VERIFY_CANDIDATE_LOOP=1)."""
    value=(site or {}).get('candidate_loop_implementation')
    if value is None or value=='PYTHON':return frozenset()
    if not isinstance(value,dict):raise ValueError('CANDIDATE_LOOP_IMPLEMENTATION_INVALID: PYTHON | {mode, parts, basis}')
    mode=value.get('mode','PYTHON')
    if mode not in ('PYTHON','NATIVE_IN_PROCESS'):raise ValueError('CANDIDATE_LOOP_MODE_INVALID: PYTHON|NATIVE_IN_PROCESS')
    if mode=='PYTHON':return frozenset()
    if not str(value.get('basis') or '').strip():raise ValueError('CANDIDATE_LOOP_BASIS_REQUIRED')
    parts=value.get('parts')
    if parts is None:parts=list(CANDIDATE_LOOP_PARTS)
    if not isinstance(parts,list) or not parts or any(x not in CANDIDATE_LOOP_PARTS for x in parts):
        raise ValueError('CANDIDATE_LOOP_PARTS_INVALID: '+'|'.join(CANDIDATE_LOOP_PARTS))
    if 'REGION_POINT' in parts and concurrent_native_checks(site)!='OFF':
        raise ValueError('CANDIDATE_LOOP_REGION_POINT_EXCLUDES_CONCURRENT_NATIVE_CHECKS')
    return frozenset(parts)
def loop_verify_compare(planner,folder,record,native,python):
    """ECO65_VERIFY_CANDIDATE_LOOP (D9, round 3): native vs Python reference to rounding. A difference
    beyond the tolerance (or of a label/decision) writes '<record>-loop-verify-mismatch.json' and raises
    CANDIDATE_LOOP_MISMATCH; a last-bit difference writes '<record>-loop-verify-rounding.json' only."""
    from .tolerance import compare
    result=compare(native,python)
    if result.bitwise:return result
    name='mismatch' if not result.within else 'rounding'
    planner.write_evidence(folder/f'{record}-loop-verify-{name}.json',dict(comparison=result.as_dict(),native=native,python=python),
                           f'candidate-loop-{name}.json')
    if not result.within:raise RuntimeError(f'CANDIDATE_LOOP_MISMATCH:{record}')
    return result
# ECO65_VERIFY_CANDIDATE_LOOP: the Python reference run of one segment on this thread (planner id),
# so that neither the native path nor the audit hook applies to it; other lanes are unaffected.
_LOOP_REFERENCE=threading.local()
def concurrent_native_checks(site):
    """concurrent_native_checks (round 2 section 4 step 1, user decision D8 2026-12-05 "一是三处直接做C++";
    absent = OFF, unchanged): REGION_POINT_AND_DETACH_END sends a release region point's independent native
    checks - the transfer line, the loaded endpoint state and the empty return line (and, with the first
    point, the 5f detach end precheck) - as one sc_validate_group request whose checks the worker runs at
    once in C++ threads, each exactly as its single validate request. The decisions are taken in the
    unchanged sequential order on those replies, so the accepted point, every rejection reason and every
    recorded check that the sequential screen reaches are identical; checks it would not have reached ran
    speculatively and are recorded as such. Requires the worker capability sc_validate_group_v1."""
    value=(site or {}).get('concurrent_native_checks')
    if value is None:return 'OFF'
    if not isinstance(value,dict) or value.get('mode') not in ('OFF','REGION_POINT_AND_DETACH_END'):
        raise ValueError('CONCURRENT_NATIVE_CHECKS_INVALID: OFF|REGION_POINT_AND_DETACH_END')
    if value['mode']!='OFF' and not str(value.get('basis','')).strip():raise ValueError('CONCURRENT_NATIVE_CHECKS_BASIS_REQUIRED')
    return value['mode']


def detach_end_precheck(site):
    """detach_end_precheck (task 2026-12-03 step 5f; absent = off, unchanged): BEFORE_RELEASE_REGION with a basis.

    Before the release region points of a detach profile are screened, the
    last edge of that detach segment's exact sent probe path (its end state
    included) is checked alone, as one more chunk of the same sent-path audit:
    same scene, context, policy and audit method. A rejection there is a
    rejection of the full audit (which covers that edge with the same rules),
    so the profile is rejected as before, only earlier; a pass changes nothing.
    PYTHON planning flow, OBSERVATION_RELEASE_SEPARATE only."""
    value=(site or {}).get('detach_end_precheck')
    if value is None:return None
    if not isinstance(value,dict) or set(value)-{'mode','basis'} or value.get('mode') not in ('OFF','BEFORE_RELEASE_REGION'):
        raise ValueError('DETACH_END_PRECHECK_INVALID: OFF|BEFORE_RELEASE_REGION')
    if value['mode']=='OFF':return None
    if not str(value.get('basis','')).strip():raise ValueError('DETACH_END_PRECHECK_BASIS_REQUIRED')
    return dict(value)


def record_audits_after_plan_ready(site):
    """record_only_audits (user decision M 2026-12-03; absent = INLINE, unchanged)."""
    value=(site or {}).get('record_only_audits')
    if value is None:return False
    if not isinstance(value,dict) or value.get('mode') not in ('INLINE','AFTER_PLAN_READY_ASYNC'):
        raise ValueError('RECORD_ONLY_AUDITS_INVALID: INLINE|AFTER_PLAN_READY_ASYNC')
    if value['mode']=='INLINE':return False
    if not str(value.get('basis','')).strip():raise ValueError('RECORD_ONLY_AUDITS_BASIS_REQUIRED')
    record_audit_worker(site)
    record_audit_runner(site)
    return True


RECORD_WORKER_MODES=('PLANNING_POOL','DEDICATED_PROCESS')
RECORD_WORKER_NICE=10


def record_audit_worker(site):
    """record_only_audits.worker (round 2, task 2026-12-05 section 2.4, option b; absent =
    PLANNING_POOL, unchanged): DEDICATED_PROCESS runs the deferred record-only audits on one
    resident checker process of their own (lower CPU priority, nice +10) instead of the
    planning pool, so they never hold the pool a later plan needs. Same requests, same
    chunks (one process serves them in turn), same records; never a decision."""
    value=((site or {}).get('record_only_audits') or {}).get('worker')
    if value is None:return 'PLANNING_POOL'
    if not isinstance(value,dict) or value.get('mode') not in RECORD_WORKER_MODES:
        raise ValueError('RECORD_ONLY_AUDITS_WORKER_INVALID: '+'|'.join(RECORD_WORKER_MODES))
    if value['mode']!='PLANNING_POOL' and not str(value.get('basis','')).strip():raise ValueError('RECORD_ONLY_AUDITS_WORKER_BASIS_REQUIRED')
    return value['mode']


RECORD_RUNNERS=('UI_PROCESS','PLAN_PROCESS')


def record_audit_runner(site):
    """record_only_audits.runner (round 3 task 3.2; absent = UI_PROCESS, unchanged). PLAN_PROCESS:
    the deferred record-only audits of a plan made in the UI process (the batch head, a plan made
    again there) are handed to the resident planning process (batch_preplan_process
    SEPARATE_PROCESS, same configuration and planner), which runs the same requests in the same
    chunks on its own dedicated record worker and writes the same records; the UI process
    pickles the jobs once at PLAN_READY (arm at rest) and only waits on a socket afterwards.
    Plans made in the planning process already run theirs there. Never a decision."""
    value=((site or {}).get('record_only_audits') or {}).get('runner')
    if value is None:return 'UI_PROCESS'
    if not isinstance(value,dict) or value.get('mode') not in RECORD_RUNNERS:
        raise ValueError('RECORD_ONLY_AUDITS_RUNNER_INVALID: '+'|'.join(RECORD_RUNNERS))
    if value['mode']=='PLAN_PROCESS':
        if not str(value.get('basis','')).strip():raise ValueError('RECORD_ONLY_AUDITS_RUNNER_BASIS_REQUIRED')
        if record_audit_worker(site)!='DEDICATED_PROCESS':raise ValueError('RECORD_ONLY_AUDITS_RUNNER_PLAN_PROCESS_NEEDS_WORKER_DEDICATED_PROCESS')
        if (site or {}).get('batch_preplan_process') is None:raise ValueError('RECORD_ONLY_AUDITS_RUNNER_PLAN_PROCESS_NEEDS_BATCH_PREPLAN_PROCESS')
    return value['mode']


# Stages that may run before the receiver gate opens (user decision L
# 2026-12-03): planned and audited with the previous carton's drop envelope.
# The detach is included in both cycle structures (with one loaded segment its
# straight part is audited under the detach context; the gate is before it).
PRE_GATE_STAGES=('approach','contact','detach')

class DetachAuditRejected(ValueError):
    """OBSERVATION_RELEASE_SEPARATE: the detach segment's queued sent-path
    audit already failed while its release point was being chosen."""
    def __init__(self,error):
        super().__init__(str(error));self.error=error


class TargetBlocked(ValueError):
    """Every candidate of this target fails identically; stop its search."""


def contact_next_branch(site):
    """contact_failure_next_branch (user decision 2026-11-25, "加上换分支"): when
    the contact LIN of the chosen IK branch fails (planning or sent-path audit),
    the next endpoint-clear branch is checked and planned, as after an approach
    failure (user decision 2026-11-21). Every check is unchanged."""
    value=(site or {}).get('contact_failure_next_branch')
    return isinstance(value,dict) and value.get('mode')=='NEXT_IK_BRANCH'


def detach_next_branch(site):
    """detach_failure_next_branch (2026-11-28, with posture wrist_flip
    NO_FLIP_FIRST, user decision "按A、B、C三条建议执行": "只要有不翻腕又通过门限的解
    就先用它"): when every detach profile of the chosen IK branch fails - the
    straight detach LIN or its loaded return, in planning or in the sent-path
    audit - the next endpoint-clear branch is checked and planned, as after
    an approach (2026-11-21) or contact (2026-11-25, "加上换分支") failure.
    Field L10_C4: the no-flip branch (J3 -134 deg) has no straight detach LIN.
    Every check is unchanged; only the next branch is tried."""
    value=(site or {}).get('detach_failure_next_branch')
    return isinstance(value,dict) and value.get('mode')=='NEXT_IK_BRANCH'


def front_branch_first(site,posture_policy):
    """front_branch_first (user decision 2026-11-26, "先规划朝前分支"): with the
    approach joint-line screen and arm_facing=FRONT_FIRST, an endpoint-clear
    front-facing IK branch whose joint line is blocked is planned (Pilz, then
    the OMPL fallback) before a reach-over branch whose line is clear; the
    reach-over branch stays pending and is planned only when every earlier
    branch's path fails. Candidates are ranked front-facing before line-clear.
    Every check is unchanged; only the order of planning changes."""
    value=(site or {}).get('front_branch_first')
    return (isinstance(value,dict) and value.get('mode')=='PLAN_BLOCKED_FRONT_BRANCH_FIRST'
            and screen_policy(site) is not None and posture.facing(posture_policy))


# Upper-arm back tilt of the via points (user decision 2026-11-28, "取消大臂向后倒的
# 档位，改为大臂向后倒不受限制", superseding the 0 / 15 / 30 deg steps of
# 2026-11-26): every APPROACH_VIA_STEP_DEG (implementer's search step, not a
# limit) from 0 up to the official J2 upper bound.
APPROACH_VIA_STEP_DEG=5.


def approach_via_enabled(site):
    """approach_via_point (user decision 2026-11-26, "加入流程"): an approach
    whose start -> endpoint joint line is blocked is tried as two joint lines
    start -> via -> endpoint, the via being the start with J1 and the wrist
    (J4-J6) already at the endpoint values, then the same with the upper arm
    tilted back (J2 +, J3 - the same angle: forearm direction kept). The
    first via whose two lines pass the unchanged screen is planned as two
    Pilz PTPs joined at rest into one approach segment, which gets the full
    sent-path audit; nothing else changes. The tilt is searched in
    APPROACH_VIA_STEP_DEG steps up to the official J2 bound (2026-11-28, "大臂
    向后倒不受限制"); once J3 reaches its own bound the forearm tilts back with
    the upper arm.

    Sign (source URDF FK): J2 > 0 leans the upper arm toward link_1 +X, away
    from the joint_2 shoulder offset (the arm front, link_1 -X), so tilting
    back moves the elbow and the wrist toward the J1 axis. Until the
    2026-11-26 fix the code used J2 -, J3 +, which leaned the arm toward the
    front and pushed the wrist outward instead (38ab81b1: flange +6.7 /
    +13.2 cm beyond the 0 deg via; docs/evidence/20261126_j2_sign_via_fix)."""
    value=(site or {}).get('approach_via_point')
    return isinstance(value,dict) and value.get('mode')=='J1_AND_WRIST_FIRST' and screen_policy(site) is not None


# A via held at an official joint bound sits this far inside it (1e-6 rad =
# 0.00006 deg; the bound itself is unchanged): rounding in the send grid must
# not carry a state past the bound.
VIA_BOUND_INSET_RAD=1e-6


# Tool attitude at the via points (user decision 2026-12-01 "两项都改"):
# approach_via_attitude KEEP_TARGET_ATTITUDE (code default): J4 compensated so
# that the tool already has the approach endpoint's attitude at the via (field
# 3709759c: from the tool-down release the via combined the release arm with
# the grasp wrist and tilted the tool 26 deg up, "接近前，先仰头"); START_ARM keeps
# the previous via. loaded_return_via_attitude RELEASE_ATTITUDE (code
# default): the loaded-return vias take the release wrist with J4 compensated,
# i.e. the tool faces down and the carton hangs under it while J1 turns, so
# the arm need not fold back to carry a horizontally protruding carton past
# side panel 072 (field c2d4e64c / 3709759c: J2 86.6 / 92 deg, "大臂向后倒得太多");
# KEEP_DETACH_ATTITUDE keeps the 2026-11-28 "中间点同步补偿 J4" behaviour.
APPROACH_VIA_ATTITUDES=('KEEP_TARGET_ATTITUDE','START_ARM')
# approach_via_point.via_wrist (user 2026-12-17 "用a", job ec31040a): AT_TARGET (absent, unchanged) | AT_START_FIRST:
# the vias with only J1 turned (upper arm, forearm and wrist as at the start, then tilted back) are tried before the
# AT_TARGET ones; turning the wrist 70 deg and J6 160-180 deg at the start posture brought the tool within 5 mm of link_2.
APPROACH_VIA_WRISTS=('AT_TARGET','AT_START_FIRST')


def approach_via_wrist(site):
    return ((site or {}).get('approach_via_point') or {}).get('via_wrist','AT_TARGET')
RETURN_VIA_ATTITUDES=('RELEASE_ATTITUDE','KEEP_DETACH_ATTITUDE')


def approach_via_attitude(site):
    value=(site or {}).get('approach_via_attitude') or {}
    return value.get('mode','KEEP_TARGET_ATTITUDE')


def return_via_attitude(site):
    value=(site or {}).get('loaded_return_via_attitude') or {}
    return value.get('mode','RELEASE_ATTITUDE')


def return_via_wrist(site,carried,release):
    """(keep_attitude_of, wrist_from) of the loaded-return vias: the release
    attitude (tool down, carton hanging) by default, else the carried
    configuration's attitude (2026-11-28 "中间点同步补偿 J4")."""
    if return_via_attitude(site)=='RELEASE_ATTITUDE':return release,release
    return carried,None


def landing_escape_needed(site,box,status):
    """Rank one extra approach via only on a witnessed previous-landing conflict."""
    return bool((site.get('layered_pick') or {}).get('landing_escape_first')
                and box.get('centerline_front_backup') and box.get('grip_face')=='top'
                and any(str(obj).startswith('previous-release-')
                        for obj in (status.get('failure') or {}).get('pair',())))


EMPTY_RETURN_SAME_RELEASE_RAD=1e-3   # one release configuration, found again for another pull (they differ by the IK residual)


def empty_return_vias(start,goal):
    """(name, via) of the empty return ``start`` -> ``goal``; every joint of a via is one of the two ends', so inside the bounds."""
    start=np.asarray(start,float);goal=np.asarray(goal,float);out=[]
    for name,joints in (('arm-up-first',(0,3,4,5)),('wrist-last',(5,)),('wrist-first',(0,1,2,3,4))):
        via=goal.copy();via[list(joints)]=start[list(joints)]
        if np.max(np.abs(via-start))>1e-6 and np.max(np.abs(via-goal))>1e-6:out.append((name,via.tolist()))
    return out


def approach_vias(q,qa,lower,upper,keep_attitude_of=None,wrist_from=None):
    """(tilt_deg, via) in increasing back tilt: ``q``'s upper arm and forearm
    with ``qa``'s J1 and wrist, the upper arm tilted back by 0, 5, 10 ... deg
    up to the official J2 upper bound (J3 decreases by the same angle until
    its lower bound, then stays there). ``keep_attitude_of`` (the loaded
    return, user decision 2026-11-28 "中间点同步补偿 J4"): J4 is set so that
    J2 + J3 + J4 equals that configuration's, i.e. the tool, and the carried
    carton, keep its attitude (J2, J3, J4 axes are parallel; source URDF FK).
    Vias outside the official bounds are left out. A J3 held at its bound is
    held VIA_BOUND_INSET_RAD inside it (2026-11-30: a via exactly at -160 deg
    came out of the send grid at -2.7920000000000003 rad, one rounding step
    past the bound, and the sent-path audit rejected it as JOINT_BOUNDS in
    8 of 9 replays of field a0339bbf); a via must lie inside the bounds."""
    q=np.asarray(q,float);qa=np.asarray(qa,float);lower=np.asarray(lower,float);upper=np.asarray(upper,float)
    # wrist_from (2026-12-01): the wrist (J4-J6) of another configuration, e.g.
    # the release for a loaded return whose vias carry the carton tool-down.
    base=q.copy();base[0]=qa[0];base[3:]=(qa if wrist_from is None else np.asarray(wrist_from,float))[3:];out=[]
    room=float(np.rad2deg(upper[1]-base[1]))
    for k in range(int(np.floor(room/APPROACH_VIA_STEP_DEG+1e-9))+1 if room>=0 else 0):
        back=k*APPROACH_VIA_STEP_DEG;b=np.deg2rad(back)
        # Tilt back = J2 +, J3 - (see approach_via_enabled for the sign).
        v=base.copy();v[1]+=b;v[2]=max(base[2]-b,lower[2]+VIA_BOUND_INSET_RAD)
        if keep_attitude_of is not None:
            ref=np.asarray(keep_attitude_of,float);v[3]=ref[3]+(ref[1]+ref[2])-(v[1]+v[2])
        if np.any(v<lower) or np.any(v>upper):continue
        out.append((back,v.tolist()))
    return out


# loaded_return_centre_via (implementer's values 2026-11-29 pending user review):
# straight retreat of the carried carton along the gripped face normal before
# the lateral move, and the largest TCP step between two IK knots of one
# straight Cartesian move (each knot is a stop of a Pilz PTP chain).
CENTRE_VIA_RETREATS_M=(.06,.12)
CENTRE_VIA_STEP_M=.08
CENTRE_VIA_MIN_SHIFT_M=.02


def return_centre_via_enabled(site):
    """loaded_return_centre_via (implementer's mechanism 2026-11-29, user
    request "试通道中线中间点", pending user review): inside loaded_return_retry,
    after the mirrored via points, the carried carton is first pulled straight
    out along the gripped face normal, then moved sideways, attitude kept, to
    the middle of the free lane between the nearest scene objects on either
    side (2026-11-29 face sim: side panels part_072 / part_341 run the whole
    707 mm lane, base 210 mm from the right one; L10_C4 and L10_C1 loaded
    returns penetrated them), and only then turned toward the release; every
    leg gets the unchanged loaded-return joint-line screen and the planned
    segment the full sent-path audit."""
    value=(site or {}).get('loaded_return_centre_via')
    return isinstance(value,dict) and value.get('mode')=='FREE_LANE_CENTRE_THEN_TURN'


# loaded_return_above_release (user decision 2026-11-30 "加上方落箱并重放"):
# heights of the point straight above the release pose (implementer's values,
# the 2026-11-30 L10_C1 offline probe passed at 2, 5 and 10 cm), and the
# largest joint change from the release configuration to its raised IK
# solution that still counts as the same branch.
ABOVE_RELEASE_HEIGHTS_M=(.02,.05,.10)
ABOVE_RELEASE_MAX_BRANCH_STEP_DEG=30.


def return_above_release_enabled(site):
    """loaded_return_above_release (user decision 2026-11-30, "加上方落箱并
    重放"): inside loaded_return_retry, after the mirrored vias (user decision
    2026-11-30 "把中间点放回最前") and before the other via options, the
    carried carton goes to a point straight above the release (same tool
    orientation, ABOVE_RELEASE_HEIGHTS_M higher, the IK solution nearest the
    release configuration) and then straight down onto the release pose
    (field d4e03cad: the direct return to the chosen release swept the carton
    through the stack, a side panel and a neighbour; 2026-11-30 offline
    probe: the PTP into the release grazed the belt, PTP above + down passed).
    Every leg gets the unchanged loaded-return joint-line screen and the
    planned segment the full sent-path audit; nothing is exempted."""
    value=(site or {}).get('loaded_return_above_release')
    return isinstance(value,dict) and value.get('mode')=='ABOVE_RELEASE_THEN_DOWN'


def object_aabb(obj):
    """Base-frame AABB (lo, hi) of a scene box {pose, size}; None otherwise."""
    if 'pose' not in obj or 'size' not in obj:return None
    T=np.asarray(obj['pose'],float);half=np.abs(T[:3,:3])@(np.asarray(obj['size'],float)/2)
    return T[:3,3]-half,T[:3,3]+half


def free_lane(world,lo,hi,exclude=(),axis=1):
    """The free interval along base ``axis`` (default Y) around the box
    [lo, hi]: the nearest scene box face on either side among the boxes that
    overlap [lo, hi] in both other axes. None when a box overlaps it, or one
    side has no bound (no lane to centre in)."""
    lo=np.asarray(lo,float);hi=np.asarray(hi,float);others=[k for k in range(3) if k!=axis]
    left,right=-np.inf,np.inf
    for obj in world:
        if obj.get('id') in exclude:continue
        box=object_aabb(obj)
        if box is None:continue
        a,b=box
        if any(a[k]>=hi[k] or b[k]<=lo[k] for k in others):continue
        if b[axis]<=lo[axis]:left=max(left,float(b[axis]))
        elif a[axis]>=hi[axis]:right=min(right,float(a[axis]))
        else:return None
    if not (np.isfinite(left) and np.isfinite(right)):return None
    return left,right


def centre_via_points(tcp,outward,shift,retreat_m,step_m=CENTRE_VIA_STEP_M):
    """TCP positions of the straight retreat (``outward`` * retreat_m) and then
    the straight sideways move (``shift``), at most ``step_m`` apart; the
    start (the detach end) is not included."""
    p=np.asarray(tcp,float);out=[]
    for move in (np.asarray(outward,float)*retreat_m,np.asarray(shift,float)):
        length=float(np.linalg.norm(move))
        if length<1e-9:continue
        n=int(np.ceil(length/step_m-1e-9))
        out+=[p+move*(k/n) for k in range(1,n+1)];p=p+move
    return out


def faces_front(posture_policy,q,reference):
    return bool(posture.metrics(posture_policy,q,np.asarray(reference,float)).get('arm_faces_front',True))


CONFIGURED_RELEASE_SCREEN_MODE='NOT_RUN_RELEASE_POINT_SEARCHED_PER_CANDIDATE'


def configured_release_screen(site):
    """configured_release_point_screen (user 2026-12-17 "开始改", on the field planning-latency review: top grip spent 44 % of
    its planning in the endpoint screen; absent = unchanged). {mode: NOT_RUN_RELEASE_POINT_SEARCHED_PER_CANDIDATE, basis}:
    under cycle_structure OBSERVATION_RELEASE_SEPARATE the screen's native loaded check at the configured release point
    is not sent. There it never decided anything (a failure was only recorded: the release point is chosen per
    candidate in the region later, each point with its own loaded endpoint check). config.issues refuses it under any
    other cycle structure, where that check rejects the candidate."""
    value=(site or {}).get('configured_release_point_screen')
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode')!=CONFIGURED_RELEASE_SCREEN_MODE or set(value)-{'mode','basis'}
            or not str(value.get('basis','')).strip()):
        raise ValueError('CONFIGURED_RELEASE_POINT_SCREEN_INVALID: {mode: NOT_RUN_RELEASE_POINT_SEARCHED_PER_CANDIDATE, basis}')
    return value


TOP_GRIP_SCREENING_MODE='PLACEMENT_BY_PLACEMENT_UNTIL_THE_CAP_IS_DECIDED'


def top_grip_screening(site):
    """top_grip_screening (user 2026-12-17 "开始改" on "候选按需生成、便宜的先做": the placement cap
    contact_search.top_contact.placement.max_placements kept 2 of 28-36 screened top-grip candidates; absent = unchanged).
    {mode: PLACEMENT_BY_PLACEMENT_UNTIL_THE_CAP_IS_DECIDED, basis}: SinglePlanner.lazy_parallel_screen. Top-grip
    candidates are screened in generation order (each still with its own IK seeds only, as parallel_screen) and the
    screen ends as soon as the first max_placements TCP positions with a CLEAR candidate are known, every candidate
    before them and every candidate at them screened; the rest are not searched (screens already running are
    cancelled). Holding capacity and the passive-cup count are not touched (computed as without this switch, before the
    screen or wherever their own switch puts them). top_placement_cap then keeps the same rows as after a full screen.
    Needs max_placements,
    parallel_screening and planning_module PYTHON (config.issues)."""
    value=(site or {}).get('top_grip_screening')
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode')!=TOP_GRIP_SCREENING_MODE or set(value)-{'mode','basis'}
            or not str(value.get('basis','')).strip()):
        raise ValueError('TOP_GRIP_SCREENING_INVALID: {mode: PLACEMENT_BY_PLACEMENT_UNTIL_THE_CAP_IS_DECIDED, basis}')
    return value


def top_spot(candidate):
    """The TCP position that top_placement_cap counts as one placement (rounded to 1e-6 m)."""
    return tuple(np.round(np.asarray(candidate['tcp_pose'],float)[:3,3],6))


def is_top_grip(candidate):
    return ((candidate.get('contact_search') or {}).get('top_contact') or {}).get('grip')=='TOP_FACE'


TOP_GRIP_UPPER_ARM_GATE_MODE='NOT_APPLIED_TO_TOP_GRIP_CANDIDATES'
# User 2026-12-23 (middle and lower layers keep the upper-arm gate): the explicit opposite, same behaviour as no entry. The
# layered flow accepts either one.
TOP_GRIP_UPPER_ARM_GATE_APPLIED='APPLIED_TO_TOP_GRIP_CANDIDATES'


def top_grip_upper_arm_gate(site):
    """top_grip_upper_arm_gate (user 2026-12-17 "顶吸时，关闭大臂门"; absent = unchanged).

    {mode: NOT_APPLIED_TO_TOP_GRIP_CANDIDATES, basis}: for a top-grip candidate (contact_search.top_contact grip
    TOP_FACE) posture_preference.upper_arm_max_from_vertical_deg removes no approach IK branch in the endpoint screen
    and does not reject a pose-goal approach's own branch; the branches it would have removed are recorded. The posture
    order (upper-arm weight included), the arm-facing and wrist-cluster gates, every collision and joint-limit check
    and every front-grip candidate are unchanged. PYTHON flow only (config.issues). release_branch
    NEAREST_GRASP_BRANCH's reference choice (not a rejection, absent in the field variants) still uses the gate."""
    value=(site or {}).get('top_grip_upper_arm_gate')
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode') not in (TOP_GRIP_UPPER_ARM_GATE_MODE,TOP_GRIP_UPPER_ARM_GATE_APPLIED)
            or set(value)-{'mode','basis'} or not str(value.get('basis','')).strip()):
        raise ValueError('TOP_GRIP_UPPER_ARM_GATE_INVALID: {mode: NOT_APPLIED_TO_TOP_GRIP_CANDIDATES | '
                         'APPLIED_TO_TOP_GRIP_CANDIDATES, basis}')
    return None if value['mode']==TOP_GRIP_UPPER_ARM_GATE_APPLIED else value


def upper_arm_gate_off(site,candidate):
    """top_grip_upper_arm_gate is on and ``candidate`` is a top grip."""
    return top_grip_upper_arm_gate(site) is not None and is_top_grip(candidate)


def approach_upper_arm_gate(site,policy,candidate,branches,q):
    """(branches kept, record entry or None) of the endpoint screen's approach upper-arm gate.

    Without upper_arm_max_from_vertical_deg: unchanged, no entry. With it: the gate's kept branches and the 2026-11-25
    entry (GATE_APPLIED), or, for a top grip under top_grip_upper_arm_gate, every branch kept and an entry naming the
    branches the gate would have removed (NOT_APPLIED_TOP_GRIP_CANDIDATE)."""
    if not policy or 'upper_arm_max_from_vertical_deg' not in policy:return branches,None
    kept,removed=posture.upper_arm_gate(policy,branches,np.asarray(q,float))
    if upper_arm_gate_off(site,candidate):
        return branches,dict(stage='approach_upper_arm_gate',max_from_vertical_deg=policy['upper_arm_max_from_vertical_deg'],
                             would_have_removed=removed,kept=len(branches),conclusion='NOT_APPLIED_TOP_GRIP_CANDIDATE',
                             rule=TOP_GRIP_UPPER_ARM_GATE_MODE)
    return kept,dict(stage='approach_upper_arm_gate',max_from_vertical_deg=policy['upper_arm_max_from_vertical_deg'],
                     removed=removed,kept=len(kept),conclusion='GATE_APPLIED')


def gate_policy(site,policy,candidate):
    """The posture policy as the approach-branch gates see it for ``candidate``: without the upper-arm limit when
    upper_arm_gate_off(site, candidate), else ``policy`` itself."""
    if policy is None or 'upper_arm_max_from_vertical_deg' not in policy or not upper_arm_gate_off(site,candidate):return policy
    return {k:v for k,v in policy.items() if k!='upper_arm_max_from_vertical_deg'}


def placement_cap_spots(top_rows,status,spot,most):
    """The cap's choice once it is decided, else None.

    ``top_rows``: top-grip candidate indices in generation order; ``status(i)``: None while i is not finished, True when
    its screen is CLEAR, False otherwise. top_placement_cap keeps the first ``most`` distinct TCP positions among the
    CLEAR rows in index order; they are decided once every row before the ``most``-th new CLEAR position is finished.
    With fewer CLEAR positions in all rows nothing is decided before every row is finished (the cap then takes what
    there is, or the first positions of all screened), so every row is screened as before."""
    spots=[]
    for i in top_rows:
        state=status(i)
        if state is None:return None
        if state and spot(i) not in spots:
            spots.append(spot(i))
            if len(spots)==most:return spots
    return None


PREPLAN_EARLY_END_MODE='NO_NEW_WORK_ONCE_THE_OMPL_FALLBACK_CANNOT_START'
PREPLAN_NOT_STARTED='PREPLAN_NOT_STARTED_OMPL_FALLBACK_CANNOT_START'


def preplan_early_end(site):
    """continuous_job.batch.preplan_early_end (scheduled 2026-12-18 on the user's 2026-12-17 "开始改…2、3、5", item 3
    "批内预规划预算不够时没有提前放弃，机械臂空等"; absent = unchanged).

    {mode: NO_NEW_WORK_ONCE_THE_OMPL_FALLBACK_CANNOT_START, basis}: in an in-batch preplan (plan_cycle_isolated), once
    the native time left before the unified deadline is below the OMPL fallback budget (the deadline_ompl_fallback
    NOT_STARTED_WHEN_SHORT rule then refuses every fallback), no new work starts: no further target or other grip face,
    no screening of a target, no candidate chain not yet started (recorded unsearched, never infeasible, as a fallback
    not started). Chains already started finish; every check is unchanged. The plan then ends as budget exhaustion
    sooner, so the arm waiting at the release pose returns sooner. Needs deadline_ompl_fallback NOT_STARTED_WHEN_SHORT."""
    value=(((site or {}).get('continuous_job') or {}).get('batch') or {}).get('preplan_early_end')
    if value is None:return None
    if (not isinstance(value,dict) or value.get('mode')!=PREPLAN_EARLY_END_MODE or set(value)-{'mode','basis'}
            or not str(value.get('basis','')).strip()):
        raise ValueError(f'CONTINUOUS_BATCH_PREPLAN_EARLY_END_INVALID: {{mode: {PREPLAN_EARLY_END_MODE}, basis}}')
    return value


class SegmentRejected(ValueError):
    def __init__(self,stage,message,result=None):
        super().__init__(message);self.stage=stage;self.native_result=result


class PlanningBudgetExhausted(Exception):
    """The unified planning deadline passed before the search concluded.

    Deliberately not a ValueError: no candidate or target handler may record
    it as an infeasibility. ``evidence`` carries the per-target searched and
    unsearched candidate counts once ``plan_cycle`` has classified it.
    """
    def __init__(self,where,detail=''):
        super().__init__(f'PLANNING_BUDGET_EXHAUSTED:{where}'+(f':{detail}' if detail else ''))
        self.where=where;self.detail=detail;self.evidence=None


SKIPPED_FAILURES_FILE='skipped-target-failures.json'


class SinglePlanner(EmptyPlanner):
    def __init__(self,config,mapping,authority,coordinate_model):
        self.task_lock=threading.RLock();self.task_generation=0;self.last_task=None
        self.record_commit_lock=threading.Lock()
        self.closed=False;self.prewarm_errors=[]
        self.site=config;self.coordinate_model=coordinate_model;self.cycle_binding=None
        self.pool=[];self.pool_status=[];self.pool_threads=[];self.pool_lock=threading.Lock();self.pool_closed=False
        self.defer_output_check=False
        # Unified planning deadline (absolute time.monotonic seconds) of the
        # current plan_cycle; None keeps every request and timeout unchanged.
        self.deadline=None;self.deadline_reference=None
        # Keyed by id(client): fakes and real clients alike, no hashing needed.
        self.ipc_executors={};self.abandoned=set();self.search_counts={};self.search_thread=None
        # deadline_ompl_fallback: candidate folder -> OMPL fallbacks not started (decision E).
        self.fallback_not_started={}
        # Step 4 mechanisms, each off unless enabled in the config (契约 A).
        self.resident=None;self.task_start=None;self.evidence=None;self.build_lock=threading.RLock()
        self.hash_cache={};self.binding_evidence=None
        self.inherited=[];self.inheritance_evidence=None;self.inheritance_pool=[]
        self.release_side_caches={};self.release_side_folder=None    # shared by every task copy of this planner
        self.debug_obstacles=None;self.task_world=None;self.scene_world=None;self.scene_fingerprint=None;self.scene_handles={};self.scene_lock=threading.Lock()
        # Receiver gate (user decision L 2026-12-03): the previous carton's drop
        # envelope stays an obstacle of the segments that may run before the
        # transfer gate opens. next_drop_obstacle is set by the task manager for
        # one task; None keeps every context unchanged.
        self.next_drop_obstacle=None;self.drop_obstacle=None
        # multi_target_planning (5c): speculative pools shared by this planner's task copies.
        from .multi_target import Holder;self.multi_target_holder=Holder();self.multi_target_record=None
        self.wrist_limits=None;self.wrist_reference=None;self.posture_policy=None
        # cycle_structure START_RELEASE_SEPARATE (user decision 2026-11-22):
        # the loaded segment ends at q_release, then withdraw + empty return.
        self.cycle_policy=cycle_structure.settings(config);self.q_release=None
        # release_pose TOOL_DOWN_SAME_POSITION (user decision 2026-11-26): the
        # four-segment loaded return ends at q_release (tool facing -Z, TCP at
        # the q_start TCP position); see release_pose.py.
        from . import release_pose as release_pose_module
        self.release_policy=release_pose_module.policy(config);self.release_evidence=None;self.release_for=None
        # prepare_processes: the child-process pool, shared by reference with task copies.
        self.prepare_holder={}
        # record_only_audits.worker DEDICATED_PROCESS (round 2, 2.4): one resident checker shared by task copies.
        self.record_worker_holder=dict(lock=threading.Lock(),pool=None,pools_started=0)
        # Round 2 (2.6): a switched-on C++ library is loaded and its interface version checked now,
        # at entry start; a missing or mismatched one refuses the start (prefix and path named).
        from . import native_kernels as _kernels
        self.native_library_identities=_kernels.startup_check(config) if _kernels.needed_libraries(config) else []
        # tcp_fk_implementation NATIVE_LIBRARY (round 2 section 4 step 1, decision D8): the bitwise
        # self-test of the C++ TCP kinematics runs here, at start, never in the first plan.
        if _kernels.implementation(config,'tcp_fk_implementation')=='NATIVE_LIBRARY' and getattr(getattr(coordinate_model,'robot',None),'joints',None) is not None:
            _kernels.tcp_self_test(coordinate_model)
            for x in self.native_library_identities:
                if x.get('name')=='m710_kernels':x['tcp_fk_self_test']=f'{_kernels.self_test_summary("tcp_fk:")}_{_kernels.SELF_TEST_STATES}_STATES'
        # candidate_loop_implementation (round 2 section 4 step 1): the lane's numeric C++ is checked against the
        # Python reference on fixed synthetic paths here, at start; D9 (round 3): to rounding, a last-bit
        # difference is recorded, a difference beyond the tolerance refuses the start.
        parts=candidate_loop_parts(config)
        if parts and getattr(getattr(coordinate_model,'robot',None),'joints',None) is not None:
            checked=_kernels.lane_self_test(coordinate_model,config,parts)
            self.native_library_identities=list(self.native_library_identities)+[dict(name='candidate_loop_self_test',parts=sorted(parts),
                checked=checked,comparison=_kernels.self_test_summary('lane:'),library=_kernels.load()[1])]
        super().__init__(config['execution'],mapping,authority)
        # planning_module NATIVE: packages are digested over the canonical binary form (AGENTS 3g).
        if self.native_planning() and hasattr(authority,'use_canonical_binary_digest'):authority.use_canonical_binary_digest()
        # structured_plan_digest (2026-11-22, PYTHON flow): packages and the plan
        # are digested over the canonical tree form at issue and at check.
        elif self.site.get('structured_plan_digest') and hasattr(authority,'use_tree_digest'):authority.use_tree_digest()
        # plan_digest_implementation (round 2 3.1; absent = REFERENCE): the same digest, optimized steps.
        if self.site.get('plan_digest_implementation') is not None:
            from .. import plan_digest as _plan_digest
            _plan_digest.select(self.site['plan_digest_implementation'])
        # digest_memo (2026-11-23): issue-side subtree memo (Authority.use_signing_memo).
        if self.site.get('digest_memo') and hasattr(authority,'use_signing_memo'):authority.use_signing_memo()
    def digest_memo(self):
        """The authority's issue-side memo for Cycle.ready, or None."""
        return getattr(self.authority,'signing_memo',None) if self.site.get('digest_memo') else None
    def release_pose(self,q):
        """Where the carton is released: q_start, or q_release in START_RELEASE_SEPARATE."""
        if self.cycle_policy is None and self.release_policy is None:return np.asarray(q,float)
        if self.q_release is None:raise ValueError('RELEASE_POSE_NOT_DERIVED_FOR_TASK')
        return np.asarray(self.q_release,float)
    def derive_tool_down_release(self,q,folder,cancelled=None,T_contact=None):
        """q_release of release_pose TOOL_DOWN_SAME_POSITION.

        Release point: the configured fixed point (position_xy_m at
        start_height_m), or the q_start TCP position when none is configured.
        Orientation: tool -Z by the smallest rotation of the target's contact
        orientation ``R_contact`` (the wrist turns down; no J6 half turn from a
        rotated start, field 16425baa), or of the q_start orientation when no
        contact is given. Height: the highest with a native IK solution whose FK
        matches, coarse 2 cm then 1 cm steps, not below the workspace floor; the
        height found is cached per (point, orientation) so a later task needs one
        IK call. A q_start already at the release point with the tool down (the
        next round of a job) releases at q_start, except with release_branch
        NEAREST_GRASP_BRANCH (user decision 2026-11-28, "取消落箱姿态固定是腕上构型"):
        the release is then always solved and the solution nearest the
        target's grasp branch is used, so a wrist-down grasp releases wrist
        down; every valid solution of that height is kept for
        release_for_grasp (the actual grasp configuration decides)."""
        from . import release_pose as rp
        policy=self.release_policy;q=np.asarray(q,float)
        T=self.coordinate_model.tcp(q)
        if 'position_xy_m' in policy:
            position=np.array([*policy['position_xy_m'],policy['start_height_m']],float);source='CONFIGURED_FIXED_POINT'
        else:position=np.asarray(T[:3,3],float).copy();source='Q_START_TCP_POSITION'
        R_contact=None
        if T_contact is not None:
            # The carried carton turns with J1: the contact orientation rotated
            # about base Z by the azimuth from the contact point to the release
            # point (the attitude relative to the arm is kept while carrying).
            C=np.asarray(T_contact,float);turn=float(np.arctan2(position[1],position[0])-np.arctan2(C[1,3],C[0,3]))
            Rz=np.array([[np.cos(turn),-np.sin(turn),0.],[np.sin(turn),np.cos(turn),0.],[0.,0.,1.]])
            R_contact=Rz@C[:3,:3]
        R_from=np.asarray(T[:3,:3] if R_contact is None else R_contact,float)
        key=(tuple(np.round(q,9)),tuple(np.round(R_from.ravel(),3)))
        if self.release_for==key and self.q_release is not None:return self.q_release
        evidence=dict(policy=policy,start_tcp=np.asarray(T).tolist(),position_source=source,release_point_m=position.tolist(),
                      orientation_source=('TARGET_CONTACT_ORIENTATION_TURNED_WITH_J1_TO_THE_RELEASE_POINT' if R_contact is not None
                                          else 'Q_START_ORIENTATION'),
                      start_tool_axis_from_down_deg=float(np.degrees(np.arccos(np.clip(T[:3,2]@[0,0,-1.],-1,1)))))
        down=evidence['start_tool_axis_from_down_deg']<=rp.ALREADY_DOWN_DEG
        reference=None;nearest=T_contact is not None and release_branch_nearest(self.site)
        if nearest:
            solved,_=self.endpoint_ik(np.asarray(T_contact,float),self.ik_seeds(q,[])+self.spread_seeds(),folder,
                                      'release-grasp-reference-ik',cancelled,list(q))
            removed={};grasp=list(solved)
            for name,gate in (('upper_arm',posture.upper_arm_gate),('arm_facing',posture.front_gate),('wrist_cluster',posture.wrist_gate)):
                if self.posture_policy is not None:grasp,out=gate(self.posture_policy,grasp,q);removed[name]=len(out)
            # The gates are approach-branch gates; the contact pose itself may
            # lean further (L10_C1: every contact branch > 45 deg while its
            # approach branch passed), so an ungated contact solution is the
            # reference then. release_for_grasp decides on the actual grasp.
            result='REFERENCE' if grasp else 'REFERENCE_UNGATED_CONTACT_SOLUTION' if solved else 'NO_GRASP_SOLUTION_POSTURE_ORDER'
            if grasp or solved:reference=np.asarray((grasp or solved)[0],float)
            evidence['release_branch']=dict(mode='NEAREST_GRASP_BRANCH',basis=self.site['release_branch'].get('basis'),
                                            grasp_reference_q=None if reference is None else reference.tolist(),
                                            gated_out=removed,result=result)
        options={}
        if not nearest and down and (source=='Q_START_TCP_POSITION' or np.linalg.norm(T[:2,3]-position[:2])<=.005):
            q_release=list(map(float,q));evidence.update(result='ALREADY_TOOL_DOWN_AT_RELEASE_POINT_RELEASE_AT_Q_START',
                                                          check=rp.check(T,T))
        else:
            T0=rp.oriented_goal(position,R_from)
            floor=float(np.asarray((self.site.get('site') or {}).get('workspace_bounds_m',[[0,0,-np.inf],[0,0,0]]),float)[0][2])
            attempts=[]
            def attempt(drop):
                if cancelled is not None and cancelled():raise ValueError('CANCELLED')
                goal=rp.oriented_goal(position,R_from,drop)
                solutions,_=self.endpoint_ik(goal,self.ik_seeds(q,[])+self.spread_seeds()+([] if reference is None else [reference.tolist()]),folder,
                                             f'release-endpoint-ik-down{int(round(drop*1000)):03d}mm',cancelled,
                                             list(q) if reference is None else reference.tolist())
                valid=[]
                for sol in solutions:
                    c=rp.check(T0,self.coordinate_model.tcp(np.asarray(sol,float)),drop)
                    if c['valid']:
                        valid.append((sol,c))
                        if not nearest:break
                if valid:
                    # Posture order (first valid), or the least raw joint travel from the grasp branch.
                    k=0 if reference is None else int(np.argmin([float(np.abs(np.asarray(v[0],float)-reference).sum()) for v in valid]))
                    sol,c=valid[k];options[round(drop,6)]=valid
                    attempts.append(dict(lowered_by_m=drop,solutions=len(solutions),result='IK_SOLUTION',
                                         **({} if reference is None else dict(valid_solutions=len(valid),chosen=k,
                                            travel_from_grasp_rad=[float(np.abs(np.asarray(v[0],float)-reference).sum()) for v in valid]))))
                    return list(map(float,sol)),c,goal
                attempts.append(dict(lowered_by_m=drop,solutions=len(solutions),result='NO_IK_SOLUTION'))
                return None,None,goal
            q_release=check=goal=None
            cache=rp.cache_key(position,R_from,position[2]);cached=rp.HEIGHT_CACHE.get(cache)
            if cached is not None:
                q_release,check,goal=attempt(cached)
                evidence['height_cache']=dict(lowered_by_m=cached,hit=q_release is not None)
            if q_release is None:
                previous=None
                for drop in rp.lowering_schedule(float(position[2]),floor):
                    q_release,check,goal=attempt(drop)
                    if q_release is not None:
                        # Refine: 1 cm higher than the first coarse success.
                        if previous is not None and drop-previous>rp.FINE_STEP_M+1e-9:
                            q_fine,c_fine,g_fine=attempt(round(drop-rp.FINE_STEP_M,6))
                            if q_fine is not None:q_release,check,goal=q_fine,c_fine,g_fine
                        break
                    previous=drop
            evidence.update(attempts=attempts,workspace_floor_m=floor,
                            result='IK_SOLUTION' if q_release is not None else 'NO_IK_SOLUTION_DOWN_TO_WORKSPACE_FLOOR')
            if q_release is None:
                self.write_evidence(folder/'release-pose.json',evidence,'release-pose.json')
                raise ValueError('RELEASE_POSE_IK_NOT_FOUND: 释放点吸具朝下（-Z）降到工作空间下边界仍无逆解；见 release-pose.json')
            rp.HEIGHT_CACHE[cache]=check['lowered_by_m']
            evidence.update(goal_tcp=goal.tolist(),check=check,lowered_by_m=check['lowered_by_m'])
            if nearest:
                chosen=options.get(round(check['lowered_by_m'],6)) or []
                evidence['branch_options']=[dict(q=list(map(float,v[0])),check=v[1]) for v in chosen]
        if policy.get('j1')==rp.J1_SAME_AS_START:q_release=self.release_at_start_j1(q,q_release,evidence,R_from,position)
        evidence['q_release']=q_release
        self.write_evidence(folder/'release-pose.json',evidence,'release-pose.json')
        self.q_release,self.release_evidence,self.release_for=q_release,evidence,key
        return q_release
    def release_at_start_j1(self,q,q_release,evidence,R_from,position):
        """release_pose.j1 SAME_AS_START (user decision 2026-12-01 "释放时 J1 与起点相同"):
        the release pose turned about the base Z axis by the J1 difference;
        every solution (and branch option) gets J1 + delta, J2-J6 unchanged,
        then the turned pose is checked by FK like the configured one."""
        from . import release_pose as rp
        q=np.asarray(q,float);old=np.asarray(q_release,float);delta=rp.wrap(q[0]-old[0])
        W=np.asarray(getattr(self.coordinate_model,'world_from_base',np.eye(4)),float);turn=rp.turn_about_base_z(W,delta)
        shift=lambda v:[float(v[0])+delta,*map(float,v[1:])]
        new=shift(old);drop=float(evidence.get('lowered_by_m',0.) or 0.)
        target=turn@rp.oriented_goal(position,R_from)
        check=rp.check(target,self.coordinate_model.tcp(np.asarray(new,float)),drop)
        options=[]
        for o in evidence.get('branch_options') or []:
            qo=shift(o['q']);co=rp.check(target,self.coordinate_model.tcp(np.asarray(qo,float)),drop)
            if co['valid']:options.append(dict(q=qo,check=co))
        evidence['j1_same_as_start']=dict(rule='RELEASE_POSE_TURNED_ABOUT_BASE_Z_TO_START_J1',basis=self.release_policy.get('j1_basis'),
            delta_deg=float(np.degrees(delta)),start_j1_deg=float(np.degrees(q[0])),configured_point_j1_deg=float(np.degrees(old[0])),
            configured_q_release=old.tolist(),configured_release_point_m=np.asarray(position,float).tolist(),
            turned_release_point_m=(turn@np.r_[np.asarray(position,float)-[0,0,drop],1.])[:3].tolist(),check=check,
            branch_options_kept=len(options),branch_options_before=len(evidence.get('branch_options') or []))
        if not check['valid']:raise ValueError('RELEASE_POSE_START_J1_FK_MISMATCH: 释放位姿绕基座 Z 转到起点 J1 后 FK 不符；见 release-pose.json')
        if 'branch_options' in evidence:evidence['branch_options']=options
        evidence.update(check=check,goal_tcp=(turn@rp.oriented_goal(position,R_from,drop)).tolist())
        return new
    def release_queue(self,qc):
        """release_branch NEAREST_GRASP_BRANCH: the valid IK solutions of the
        target's release pose (same TCP pose, hence the same released carton)
        in increasing raw joint travel from the actual grasp ``qc``."""
        options=(self.release_evidence or {}).get('branch_options') or []
        qc=np.asarray(qc,float)
        return sorted([dict(o,travel_from_grasp_rad=float(np.abs(np.asarray(o['q'],float)-qc).sum())) for o in options],
                      key=lambda o:o['travel_from_grasp_rad'])
    def validate_release(self,option,qc,world,box,candidate,attachment,release_supports,folder,cancelled=None,client=None,tag=''):
        """The full loaded endpoint of one release option, checked exactly like
        screen_candidate's release endpoint; (accepted, evidence)."""
        current=np.asarray(self.q_release,float)
        context=self.context(list(option['q']),world,box,candidate,'return',attachment,release_supports)
        result=self.native_call(dict(context,op='validate'),folder,'loaded-start-grasp-branch'+tag,120,cancelled,client)
        valid=bool(result.get('native_valid') and result.get('legacy_intersection_valid'))
        record_only=self.loaded_return_record_only('return')
        evidence=dict(rule='RELEASE_IK_SOLUTION_NEAREST_ACTUAL_GRASP',grasp_q=np.asarray(qc,float).tolist(),target_level_q_release=current.tolist(),
                      candidate_q_release=list(option['q']),travel_from_grasp_rad=dict(target_level=float(np.abs(current-np.asarray(qc,float)).sum()),
                                                                                         candidate=option['travel_from_grasp_rad']),
                      check=option['check'],loaded_endpoint_valid=valid,failure=None if valid else result.get('failure'))
        if not valid and record_only:evidence['loaded_return_collision']='RECORD_ONLY'
        evidence['result']='GRASP_BRANCH_RELEASE' if valid or record_only else 'GRASP_BRANCH_RELEASE_ENDPOINT_REJECTED'
        return valid or record_only,evidence
    def release_for_grasp(self,qc,world,box,candidate,attachment,release_supports,folder,cancelled=None,client=None):
        """release_branch NEAREST_GRASP_BRANCH, per candidate (user decision
        2026-11-28, "取消落箱姿态固定是腕上构型"; "腕下抓的箱子，落箱时改用同侧腕部的
        落箱姿态"): the release option nearest the actual grasp configuration
        ``qc`` whose full loaded endpoint passes; when it is not the
        target-level choice its endpoint is validated like screen_candidate's.
        Returns (q_release, evidence or None, remaining options in travel
        order) - the remaining ones are tried when the loaded return to the
        chosen one fails (next_release)."""
        current=np.asarray(self.q_release,float)
        if self.cycle_policy is not None or self.release_policy is None or not release_branch_nearest(self.site):return current,None,[]
        queue=self.release_queue(qc)
        if len(queue)<2:return current,None,[]
        rows=[]
        while queue:
            option=queue.pop(0)
            if np.max(abs(np.asarray(option['q'],float)-current))<1e-9:
                evidence=dict(rule='RELEASE_IK_SOLUTION_NEAREST_ACTUAL_GRASP',result='TARGET_LEVEL_RELEASE_IS_NEAREST',
                              candidate_q_release=list(option['q']),check=option['check'],rejected_before=rows)
                if rows:self.write_evidence(folder/'release-grasp-branch.json',evidence,'release-grasp-branch.json')
                return current,(evidence if rows else None),queue
            accepted,evidence=self.validate_release(option,qc,world,box,candidate,attachment,release_supports,folder,cancelled,client,
                                                    f'-{len(rows)}' if rows else '')
            evidence['rejected_before']=list(rows)
            if accepted:
                self.write_evidence(folder/'release-grasp-branch.json',evidence,'release-grasp-branch.json')
                return np.asarray(option['q'],float),evidence,queue
            rows.append(evidence)
        self.write_evidence(folder/'release-grasp-branch.json',dict(result='NO_RELEASE_OPTION_ENDPOINT_PASSED_TARGET_LEVEL_KEPT',rejected=rows),
                            'release-grasp-branch.json')
        return current,None,[]
    def next_release(self,r,world,box,candidate,release_supports,folder,cancelled=None,client=None,after=''):
        """The next release option of this candidate (travel order) whose loaded
        endpoint passes, after the loaded return to the current one failed
        (user decision 2026-11-28: the same-side release first, "不行再翻腕");
        False when none is left."""
        while r.get('release_queue'):
            option=r['release_queue'].pop(0)
            accepted,evidence=self.validate_release(option,r['qc'],world,box,candidate,r['attachment'],release_supports,folder,cancelled,client,
                                                    f'-next{len(r.get("release_fallbacks") or [])}')
            r.setdefault('release_fallbacks',[]).append(dict(after=after[:400],q_release=list(option['q']),accepted=accepted,
                                                             failure=evidence.get('failure')))
            if accepted:
                evidence['fallback_after']=after[:400];evidence['earlier_release_q']=list(r['q_release'])
                r['q_release']=list(map(float,option['q']));r['release_grasp_branch']=evidence
                r['release']=self.release_check(np.asarray(option['q'],float),r['attachment'],box,world)
                self.write_evidence(folder/f'release-grasp-branch-fallback-{len(r["release_fallbacks"])}.json',evidence,'release-grasp-branch.json')
                return True
        return False
    def finish_candidate_release(self,planned):
        """After the final audits of the accepted candidate (verify_candidate and
        the pipelined verify): its own release becomes the task's."""
        if self.release_policy is not None and (self.cycle_policy is None or observation_cycle(self)):self.apply_candidate_release(planned)
    def apply_candidate_release(self,planned):
        """The accepted candidate's own release (release_for_grasp, or the
        region point of OBSERVATION_RELEASE_SEPARATE) becomes the task's
        q_release and release-pose evidence."""
        region=planned.get('release_region')
        if region is not None and region.get('chosen'):
            chosen=region['chosen']
            evidence=dict(self.release_evidence or {},q_release=list(map(float,chosen['q_release'])),
                          configured_point_q_release=None if self.q_release is None else list(map(float,self.q_release)),
                          release_point_m=chosen['release_point_m'],goal_tcp=chosen['goal_tcp'],check=chosen['check'],
                          lowered_by_m=chosen['check']['lowered_by_m'],release_region=region)
            self.q_release,self.release_evidence=list(map(float,chosen['q_release'])),evidence
            return
        own=planned.get('q_release')
        if own is None or np.max(abs(np.asarray(own,float)-np.asarray(self.q_release,float)))<1e-12:return
        evidence=dict(self.release_evidence or {},q_release=list(map(float,own)),target_level_q_release=list(map(float,self.q_release)),
                      grasp_branch=planned.get('release_grasp_branch'))
        evidence['check']=(planned.get('release_grasp_branch') or {}).get('check',evidence.get('check'))
        self.q_release,self.release_evidence=list(map(float,own)),evidence
    def binary_transport(self):
        """Protocol-2 binary frames: planning_module NATIVE, or binary_transport in the PYTHON flow (2026-11-22)."""
        return self.native_planning() or bool(self.site.get('binary_transport'))
    def native_planning(self):
        """planning_module NATIVE (realtime step 7): composite native requests replayed by the unchanged Python flow."""
        return self.site.get('planning_module','PYTHON')=='NATIVE'
    def enabled(self,name):
        """A step-4 mechanism switch of the single-carton config (default off)."""
        return self.site.get(name) is True
    # -- step 4: binding hash cache (AGENTS 2026-11-16 3f) ----------------------------
    @staticmethod
    def file_identity(path):
        try:s=os.stat(path)
        except OSError:return None
        return (s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns)
    @staticmethod
    def cacheable(before,after):
        """Reusable only when unchanged during hashing and last changed well before it.

        File timestamps have coarse granularity: a second change within the
        same tick as a change just before hashing could keep size, mtime and
        ctime. Such recent ("racy") files are rehashed every time instead.
        """
        return (before is not None and before==after and
                time.time_ns()-max(after[3],after[4])>BINDING_RACY_WINDOW_NS)
    def track(self,path,expected=None):
        if not self.enabled('binding_hash_cache'):return super().track(path,expected)
        reuse=binding_track_reuse(self.site)
        if reuse and expected is None:
            # The names in hash_cache are resolved ones: the same name still leading to the same unchanged inode needs no
            # second resolve (1500 layout inputs per plan).
            name=str(path);cached=self.hash_cache.get(name)
            if cached is not None and cached[0]==self.file_identity(name):
                self.files[name]=cached[1];self.track_reused=getattr(self,'track_reused',0)+1
                return Path(name)
        path=Path(path).resolve()
        if reuse:
            # binding_track_reuse (round 4 task 3.3; absent = off): the AGENTS 3f rule of current_file_hashes applied
            # here too - a stored hash is reused while dev, ino, size, mtime_ns and ctime_ns are all unchanged (racy
            # files never get an entry); any difference hashes the file again. 1515 layout inputs per plan otherwise.
            key=self.file_identity(path);cached=self.hash_cache.get(str(path))
            if key is not None and cached is not None and cached[0]==key:
                value=cached[1]
                if expected is not None and value!=expected:raise ValueError('ASSET_HASH_MISMATCH:'+str(path))
                self.files[str(path)]=value;self.track_reused=getattr(self,'track_reused',0)+1
                return path
        before=self.file_identity(path);value=file_hash(path);after=self.file_identity(path)
        if expected is not None and value!=expected:raise ValueError('ASSET_HASH_MISMATCH:'+str(path))
        self.files[str(path)]=value
        # Only a file unchanged during its own hashing gets a reusable entry.
        if self.cacheable(before,after):self.hash_cache[str(path)]=(after,value)
        else:self.hash_cache.pop(str(path),None)
        return path
    def prehash(self,paths):
        """Fill hash_cache for files a later task will track (resident_upkeep); no file is added to a binding here."""
        if not (self.enabled('binding_hash_cache') and binding_track_reuse(self.site)):return 0
        hashed=0
        for path in paths:
            path=Path(path).resolve();before=self.file_identity(path);cached=self.hash_cache.get(str(path))
            if before is None or cached is not None and cached[0]==before:continue
            value=file_hash(path);after=self.file_identity(path);hashed+=1
            if self.cacheable(before,after):self.hash_cache[str(path)]=(after,value)
        return hashed
    def current_file_hashes(self):
        if not self.enabled('binding_hash_cache'):return super().current_file_hashes()
        current={};rows=[];started=time.monotonic()
        for p in self.files:
            key=self.file_identity(p);cached=self.hash_cache.get(p)
            if key is not None and cached is not None and cached[0]==key:
                current[p]=cached[1];status='REUSED'
            else:
                # Any difference of device, inode, size, mtime_ns or ctime_ns: full rehash.
                current[p]=file_hash(p);after=self.file_identity(p);status='REHASHED'
                if self.cacheable(key,after):self.hash_cache[p]=(after,current[p])
                else:self.hash_cache.pop(p,None)
            rows.append(dict(file=p,status=status,bytes=None if key is None else key[2]))
        self.binding_evidence=dict(policy='REUSE_WHILE_DEV_INO_SIZE_MTIME_NS_CTIME_NS_UNCHANGED',
            reused=sum(r['status']=='REUSED' for r in rows),rehashed=sum(r['status']=='REHASHED' for r in rows),
            seconds=time.monotonic()-started,files=rows)
        return current
    # -- unified planning deadline -------------------------------------------------
    def native_left(self):
        """Seconds of native work left before the reply reserve; None without a deadline."""
        return None if self.deadline is None else self.deadline-DEADLINE_REPLY_RESERVE_S-time.monotonic()
    def preplan_work_closed(self):
        """preplan_early_end: None while new work may start, else dict(left_s, ompl_budget_s) (an in-batch preplan whose
        native time left is below the OMPL fallback budget)."""
        if not getattr(self,'in_batch_preplan',False) or preplan_early_end(self.site) is None:return None
        left=self.native_left()
        budget=float(self.site.get('native_ompl_budget_s',self.site.get('native_solver_budget_s',0.)))
        if left is None or left>=budget:return None
        return dict(left_s=round(left,3),ompl_budget_s=budget)
    def preplan_not_started(self,what,detail,folder=None):
        """Record one piece of work preplan_early_end did not start (preplan-early-end.json of the task folder)."""
        closed=self.preplan_work_closed()
        if closed is None:return None
        entry=dict(what=what,detail=detail,**closed,monotonic_s=time.monotonic(),rule=PREPLAN_EARLY_END_MODE,
                   status='NOT_STARTED_UNSEARCHED_NOT_INFEASIBLE')
        with self.pool_lock:
            record=getattr(self,'preplan_early_end_record',None)
            if record is None:record=self.preplan_early_end_record=[]
            record.append(entry);snapshot=list(record)
        target=getattr(self,'preplan_folder',None) or folder
        if target is not None:
            self.write_evidence(Path(target)/'preplan-early-end.json',dict(entries=snapshot,basis=preplan_early_end(self.site)['basis']),
                                'preplan-early-end.json')
        return entry
    def preplan_stop_new_work(self,what,detail):
        """preplan_early_end: raise budget exhaustion instead of starting this target / screening."""
        entry=self.preplan_not_started(what,detail)
        if entry is not None:raise PlanningBudgetExhausted(PREPLAN_NOT_STARTED,f"{what} {detail} (left {entry['left_s']:.2f} s < "
                                                                             f"OMPL fallback {entry['ompl_budget_s']:g} s)")
    def preplan_candidate_not_started(self,box,i,sub):
        """preplan_early_end: the failure to report instead of starting candidate ``i``'s chain, else None. The candidate
        counts as a fallback not started (unsearched, budget.snapshot)."""
        entry=self.preplan_not_started('CANDIDATE_CHAIN',f"{box['id']} candidate {i}",sub.parent)
        if entry is None:return None
        with self.pool_lock:self.fallback_not_started.setdefault(sub.name,[]).append(dict(stage='chain',record=PREPLAN_NOT_STARTED,
                                                                                        remaining_native_s=entry['left_s']))
        return ValueError(f'chain:NATIVE_REJECTED:{FALLBACK_NOT_STARTED}:{PREPLAN_NOT_STARTED}')
    def deadline_fields(self,request,budget):
        """The worker's request budget and absolute deadline, both derived from the unified deadline."""
        left=self.native_left()
        if left<=0:raise PlanningBudgetExhausted('BEFORE_DISPATCH',str(request.get('op')))
        return dict(request,request_budget_s=min(budget,left),
                    absolute_deadline_monotonic_s=self.deadline-DEADLINE_REPLY_RESERVE_S,
                    deadline_clock_reference_monotonic_s=self.deadline_reference)
    def bounded_request(self,client,payload,timeout,cancelled,name):
        """``client.request`` that returns or is classified by the unified deadline.

        The request runs on a per-client IPC thread. At the deadline the caller
        gets PlanningBudgetExhausted at once; the client is never used again
        and its late reply is collected in the background.
        """
        deadline=self.deadline;left=deadline-time.monotonic()
        if left<=0:raise PlanningBudgetExhausted('BEFORE_DISPATCH',name)
        with self.pool_lock:
            entry=self.ipc_executors.get(id(client))
            if entry is None:
                entry=self.ipc_executors[id(client)]=(client,ThreadPoolExecutor(max_workers=1,thread_name_prefix='native-ipc'))
        stop=cancelled
        if hasattr(client,'retire'):
            # Resident worker: cancel this request by id at the deadline; the
            # worker replies and stays usable for later tasks.
            stop=lambda:(cancelled is not None and cancelled()) or time.monotonic()>=deadline
        direct=getattr(self,'direct_dispatch_ledger',None)
        if direct is not None:
            direct.setdefault('native_dispatches',[]).append(dict(name=name,operation=payload.get('op',payload.get('operation')),
                seed_count=len(payload.get('ik_seeds',payload.get('seeds',[])))))
        future=entry[1].submit(timing.native_request,client,payload,timeout=min(timeout,left+DEADLINE_IPC_GRACE_S),
                               cancelled=stop,record=name)
        try:return future.result(timeout=max(0.,deadline-time.monotonic()))
        except FutureTimeout:
            with self.pool_lock:self.abandoned.add(id(client))
            if cancelled is not None and cancelled():raise RuntimeError('CANCELLED')
            raise PlanningBudgetExhausted('NO_REPLY_BY_DEADLINE',name) from None
    def share_search(self,q,world,box,folder,progress,cancelled,failures,cartons_left):
        """target_time_share: this target within its carton's share of the remaining time (``cartons_left`` cartons
        not yet searched, this one included). As the fast tier's time box: an expired share leaves the target "not
        searched to completion" and the next carton follows; the task's own deadline still ends the whole task."""
        started=time.monotonic();saved=self.deadline;record=self.time_share_record
        end=record['share_ends'].setdefault(box['id'],min(saved,started+max(0.,saved-started)/cartons_left))
        row=dict(target=box['id'],cartons_left=cartons_left,share_s=max(0.,end-started));record['targets'].append(row)
        def expired(where):
            row.update(result=TARGET_TIME_SHARE,elapsed_s=time.monotonic()-started,where=str(where)[:200])
            failures.append(dict(target=box['id'],reason=TARGET_TIME_SHARE,unsearched=True))
            progress(f"{box['id']}：这个箱子分到的规划时间用完，未搜索完（不算不可行），换下一个箱子")
        if started>=end:expired('NO_TIME_LEFT_FOR_THE_OTHER_FACE');return None
        self.deadline=end
        try:
            found=self.bounded_search(q,world,box,folder,progress,cancelled,failures)
            row.update(result='FOUND' if found is not None else 'NO_PLAN',elapsed_s=time.monotonic()-started)
            return found
        except PlanningBudgetExhausted as error:
            if time.monotonic()>=saved:raise
            expired(error)
            # The released search ends at its expired share; it frees the workers before the next target.
            thread=self.search_thread
            if thread is not None:thread.join(60)
            row['workers_after_time_box']=self.readmit_after_time_box()
            return None
        finally:self.deadline=saved
    def fast_search(self,q,world,box,folder,progress,cancelled,failures,fast):
        """fast_planning (decision N): this target in the fast tier (no OMPL) within its own
        time box. A time box that runs out leaves the target "not searched to
        completion" (never infeasible); the next target follows. The task's own
        deadline, when set and earlier, still ends the whole task."""
        started=time.monotonic();saved=self.deadline;box_deadline=started+fast['per_target_budget_s']
        self.deadline=box_deadline if saved is None else min(saved,box_deadline)
        row=dict(target=box['id'],budget_s=fast['per_target_budget_s'])
        try:
            found=self.bounded_search(q,world,box,folder,progress,cancelled,failures)
            row.update(result='FOUND' if found is not None else 'NO_FAST_PLAN',elapsed_s=time.monotonic()-started)
            return found
        except PlanningBudgetExhausted as error:
            if saved is not None and time.monotonic()>=saved:raise
            row.update(result=FAST_TIER_TIME_BOX,elapsed_s=time.monotonic()-started,where=str(error)[:200])
            failures.append(dict(target=box['id'],reason=FAST_TIER_TIME_BOX,unsearched=True))
            progress(f"{box['id']}：快速档 {fast['per_target_budget_s']:g} s 内未搜索完（不算不可行），换下一个目标")
            # The released search ends at its expired deadline; it frees the workers before the next target.
            thread=self.search_thread
            if thread is not None:thread.join(60)
            row['workers_after_time_box']=self.readmit_after_time_box()
            return None
        finally:
            self.deadline=saved
            if self.fast_record is not None:self.fast_record['targets'].append(row)
    def readmit_after_time_box(self,timeout=10.):
        """After a fast-tier time box (not the task deadline): a worker whose request was
        abandoned at that time box is handed requests again only once its late reply has been
        collected (its IPC thread is idle), its process is alive and it is not retired; any
        other stays excluded for the rest of the task. Without this every expired time box
        removed its busy workers until the next target could not start
        (PIPELINED_AUDIT_WORKERS_EXCEED_POOL, 0a-after 2026-12-03)."""
        alive=lambda c:getattr(getattr(c,'process',None),'poll',lambda:None)() is None
        with self.pool_lock:pending=[(i,self.ipc_executors.get(i)) for i in self.abandoned]
        end=time.monotonic()+timeout;readmitted=excluded=0
        for i,entry in pending:
            ok=False
            if entry is not None:
                client,executor=entry
                try:executor.submit(lambda:None).result(timeout=max(0.,end-time.monotonic()));ok=alive(client) and getattr(client,'retired',None) is None
                except Exception:ok=False
            with self.pool_lock:
                if ok:self.abandoned.discard(i);readmitted+=1
                else:excluded+=1
        return dict(readmitted=readmitted,still_excluded=excluded)
    def bounded_search(self,q,world,box,folder,progress,cancelled,failures,candidate_filter=None):
        """``search_box`` on a helper thread; the caller is released at the deadline.

        Pure-Python steps between native calls (candidate generation, send-grid
        preparation, record writes) cannot be preempted. At the deadline the
        caller classifies the expiry while the helper finishes its current
        step; its next native call is refused before dispatch, it never
        registers a permit, and the next plan_cycle waits for it to end.
        """
        outcome={}
        def run():
            try:outcome['found']=self.search_box(q,world,box,folder,progress,cancelled,failures,candidate_filter)
            except BaseException as error:outcome['error']=error
        thread=self.search_thread=threading.Thread(target=run,daemon=True,name='target-search')
        thread.start();thread.join(max(0.,self.deadline-time.monotonic()))
        if thread.is_alive():raise PlanningBudgetExhausted('SEARCH_STEP_RUNNING_AT_DEADLINE',box['id'])
        if 'error' in outcome:raise outcome['error']
        return outcome['found']
    def deadline_outcome(self,result,solver_capped):
        """Whether a native reply ended because the unified deadline expired."""
        if not isinstance(result,dict):return False
        text=json.dumps({k:result.get(k) for k in ('status','failure','path_failure','detail')},default=str)
        if DEADLINE_EXPIRED in text:return True
        # A solver budget is global only when the deadline, not the per-call
        # configured per-call cap, set it; per-call exhaustion stays distinct.
        return result.get('status')=='NATIVE_SOLVER_BUDGET_EXHAUSTED' and (
            solver_capped or time.monotonic()>=self.deadline-DEADLINE_REPLY_RESERVE_S-1e-3)
    def build_world(self,s):
        # Source snapshot supplies robot/tool/camera solids only. Its trailer,
        # base placement, conveyors, floor, lift and cartons never enter real IO.
        return []
    def build(self):
        # A background prewarm (resident_workers) and observe may both build.
        with self.build_lock:return self._build()
    def _build(self):
        if self.ready:return
        for path,expected in self.site.get('loaded_file_sha256',{}).items():self.track(path,expected)
        super().build()
        self.ready=False
        # motion_limits (user decision 2026-12-11 "把机械臂运行速度提到正常速度的0.5"): the planning and send joint
        # limits become a fraction of the controller's rated values; absent = the 0.10 rad/s, 0.20 rad/s^2 envelope.
        from .motion_limits import settings as motion_limits_settings, apply as apply_motion_limits
        ml=motion_limits_settings(self.site.get('motion_limits'))
        if ml is not None:self.limits=apply_motion_limits(self.limits,self.init['parameters'],self.init['joint_names'],ml,
                                                          official=self.source['native_model']['official_limits'])
        self.track(self.site['config_path']);self.track(self.site['camera_extrinsics'])
        if self.site.get('site_scene'):self.track(self.site['site_scene'])
        if self.site.get('device_config') and Path(self.site['device_config']).is_file():self.track(self.site['device_config'])
        for directory in ('dino_directory','sam_directory'):
            for path in Path(self.site['detector'][directory]).iterdir():
                if path.is_file():self.track(path)
        for path in Path(__file__).parent.glob('*.py'):self.track(path)
        g=self.source['native_model']['init']['process_geometry'];top=self.site['topology']
        self.contact_geometry={k:deepcopy(g[k]) for k in ('contours','flange_from_contact_frame','terminal_band_by_contour')}
        # seal_contour CENTRE_OPENING (user decision 2026-12-01): the native seal
        # rules (edge band, gap, loaded seal) judge the same central opening as
        # the Python candidate and the measured contact check; lips keep their
        # own collision objects (terminal_band_by_contour) and penetration rules.
        opening=seal_contour_policy(self.site.get('contact_search'))
        if opening:
            for c in self.contact_geometry['contours']:
                c['points_m']=opening_ring(c['points_m'],opening['opening_radius_m']).tolist()
                c['source']='CENTRE_OPENING_OF_'+str(c.get('source'))
        self.contact_geometry.update(normal_cad=self.source['tool']['seals'][0]['normal_cad'],geometry_type='physical_common_valve_cad_seals_v1',connected_cup_ids=top['connected_cup_ids'],topology=top)
        # neighbor_lip_contact.cup_body_basis (user decision 2026-11-25): the
        # cup body behind each connected lip, bound to the same CAD cup part.
        if (self.site.get('neighbor_lip_contact') or {}).get('cup_body_basis'):
            self.contact_geometry['cup_body_by_contour']=cup_bodies(self.source['tool'],top['connected_cup_ids'],
                g['terminal_band_by_contour'],self.source['native_model']['init']['tool_links'])
        self.init['process_geometry']=self.contact_geometry
        # process_geometry_ref (2026-11-22): requests name this bound geometry
        # by its digest; the worker stores the digest sent with it at init.
        self.contact_geometry_digest=digest(self.contact_geometry)
        if self.site.get('process_geometry_ref'):self.init['process_geometry_digest']=self.contact_geometry_digest
        else:self.init.pop('process_geometry_digest',None)
        self.model_hash=digest(dict(parameters=self.init['parameters'],policy=self.init['collision_policy'],
                                    tool_mass=self.mass,physical_contact_geometry=self.contact_geometry))
        self.init['identity'].update(schema='eco65_physical_single_carton_model_v1',policy_scope='PHYSICAL_SINGLE_CARTON')
        self.init['identity']['model_tool_fingerprint']=self.model_hash
        self.init['compliant_tool_links']=[] # dedicated, source-bound contact gate below
        self.clearance['schema']='eco65_native_single_carton_clearance_v1'
        trc=tool_robot_clearance(self.site,self.clearance.get('tool_links',[]))
        if trc:self.clearance['tool_robot_clearance']=trc
        else:self.clearance.pop('tool_robot_clearance',None)
        pc=pair_clearance(self.site)
        if pc:self.clearance['pair_clearance']=pc
        else:self.clearance.pop('pair_clearance',None)
        atp=absent_tool_parts(self.site,self.clearance.get('tool_links',[]))
        if atp:self.clearance['absent_tool_parts']=atp
        else:self.clearance.pop('absent_tool_parts',None)
        # Site STEP layer: the robot base on its mounting plate (native layout_fixed_mounts_v1).
        self.clearance.pop('layout_fixed_mounts',None)
        if self.site.get('site_layout') is not None:
            from .lift_height import reference_layout
            layout=reference_layout(self.site,ROOT)   # the mounts do not depend on the lift height
            if layout['fixed_mount_pairs']:
                self.clearance['layout_fixed_mounts']=dict(pairs=layout['fixed_mount_pairs'],basis=layout['fixed_mount_basis'])
        self.wrist_limits=wrist_branch_limits(self.site)
        self.posture_policy=posture.bind(self.site,self.coordinate_model)
        self.ready=True
    def binding(self):
        b=super().binding();b.update(physical_cycle=self.cycle_binding,camera_extrinsics=self.files.get(self.site['camera_extrinsics']),
            optical_extrinsics_use='WORLD_BASE_BASE_LINK1_Q_CAPTURE_LINK1_CAMERA',carton_mass_kg=self.site['carton_mass_kg'])
        return b
    def receiver(self):
        if self.site.get('site'):
            s=self.site['site'].get('receiver')
            if not s:raise ValueError('SITE_RECEIVER_NOT_CONFIGURED: 请填写 q_start 承接面实测范围及支撑物 ID')
            return dict(ids=s['support_ids'],lower=s['bounds_m'][0],upper=s['bounds_m'][1],
                        margin=s.get('margin_m',.003),source=s['measurement_basis'])
        from unloading_sim.geometry import rotation_matrix_from_rpy
        scene=self.source['scene'];s=scene['native_task']['receiving']
        B=np.eye(4);B[:3,:3]=rotation_matrix_from_rpy(*scene['base_rpy_rad']);B[:3,3]=scene['base_position_m']
        lo,hi=np.asarray(s['bounds_D_m']);vertices=np.array([[x,y,z] for x in (lo[0],hi[0]) for y in (lo[1],hi[1]) for z in (lo[2],hi[2])])
        vertices=transform(np.linalg.inv(B),vertices)
        return dict(ids=s['support_ids'],lower=vertices.min(0).tolist(),upper=vertices.max(0).tolist(),margin=s['margin_m'],source='BOUND_CURRENT_SCENE_RECEIVING_REGION')
    def release_check(self,q_start,flange_box,box,world):
        qualification=release_policy_evidence(self.site)
        flange=self.coordinate_model.frames(q_start)['link_6']
        pose=self.coordinate_model.world_from_base@flange@flange_box
        vertices=corners(pose,box['size_m'])
        if qualification['qualification_deferred']:
            # This defers support qualification only. Empty support IDs grant
            # no receiver contact exemption; native loaded endpoint and all
            # four sent-path checks still use the complete unchanged world.
            return dict(status='RECEIVER_QUALIFICATION_DEFERRED_BY_USER',pose=pose.tolist(),corners_m=vertices.tolist(),
                        region=dict(ids=[]),q_return=list(q_start),support_confirmed=False,
                        qualification=qualification,
                        basis='SAME_LOCKED_Q_START_RECEIVING_NOT_QUALIFIED_COLLISION_CHECKS_REQUIRED')
        region=self.receiver();lo=np.asarray(region['lower']);hi=np.asarray(region['upper']);margin=region['margin']
        support_contains_region=False
        for ident in region['ids']:
            support=next((o for o in world if o['id']==ident),None)
            if support is None:raise ValueError('SITE_RECEIVER_SUPPORT_NOT_IN_COLLISION_SCENE')
            if abs(self.object_top(support)-hi[2])>.0004:raise ValueError('SITE_RECEIVER_HEIGHT_DISAGREES_WITH_SUPPORT')
            if 'size' in support:
                T=rigid(support['pose'])
                if abs(T[2,2]-1)>1e-6:raise ValueError('SITE_RECEIVER_REQUIRES_HORIZONTAL_TOP')
                points=[[x,y,hi[2]] for x in (lo[0],hi[0]) for y in (lo[1],hi[1])]
                local=transform(np.linalg.inv(T),points)
                support_contains_region |= bool(np.all(abs(local[:,:2])<=np.asarray(support['size'])[:2]/2+1e-9))
        if self.site.get('site') and not support_contains_region:raise ValueError('SITE_RECEIVER_REGION_NOT_COVERED_BY_MEASURED_SUPPORT')
        if np.any(vertices[:,:2].min(0)<lo[:2]+margin) or np.any(vertices[:,:2].max(0)>hi[:2]-margin):
            raise ValueError('Q_START_LOADED_BOX_OUTSIDE_CONFIRMED_RECEIVING_REGION')
        drop=float(vertices[:,2].min()-hi[2])
        if not -.0004<=drop<=.005:raise ValueError('Q_START_RELEASE_NOT_SUPPORTED_MAX_5_MM_GAP')
        if box.get('uncertainty'):
            from .partial_geometry import possible_bottom_interval
            lower_bottom,upper_bottom=possible_bottom_interval(box,pose)
            if lower_bottom<hi[2]-.0004 or upper_bottom>hi[2]+.005:
                raise ValueError('GEOMETRY_UNCERTAINTY_AFFECTS_RECEIVER: 部分箱体假设的释放高度不能全部落入承接面 5 mm 范围')
        return dict(status='PASS',pose=pose.tolist(),corners_m=vertices.tolist(),region=region,drop_m=drop,
                    q_return=list(q_start),support_confirmed=False,basis='MEASURED_SITE_GEOMETRY_SAME_LOCKED_Q_START_NOT_CONTACT_SENSOR_CERTIFICATION')
    @staticmethod
    def object_top(obj):
        T=np.asarray(obj['pose'])
        if 'convex_mesh' in obj:return float(transform(T,obj['convex_mesh']['vertices'])[:,2].max())
        return float(T[2,3]+abs(T[2,:3])@(np.asarray(obj['size'])/2))
    @staticmethod
    def loaded_start_failure(result,world):
        failure=result.get('failure');pair=failure.get('pair',[]) if isinstance(failure,dict) else []
        unknown=next((o for o in world if o.get('category')=='unknown' and o['id'] in pair),None)
        if unknown is not None:
            vertices=corners(unknown['pose'],unknown['size'])
            bounds=np.array([vertices.min(0),vertices.max(0)]).round(4).tolist()
            return ('LOADED_Q_START_UNKNOWN_SPACE: 带载起点与未观测区域间隙不足，尚不能确认通道空旷；'+
                    ' ↔ '.join(pair)+f'；该区域 base_link 范围（m）{bounds}；'+
                    '请补充对应盲区的实际观测或现场测量，不能直接清空未知障碍；原生诊断：'+str(failure))
        return 'LOADED_Q_START_COLLISION:'+str(failure)
    def detach_supports(self,world,box):
        if box.get('uncertainty',{}).get('bound_method')=='RGBD_VISIBILITY_INTERVALS':return []
        # Adjacent contact planes (user decision 2026-11-24): a touching
        # neighbour bound to this target's trimmed side, kind ADJACENT_CONTACT.
        adjacent=[]
        for o in world:
            if o.get('category')=='adjacent_contact' and o.get('supports_target_id')==box['id']:
                plane=o['support_plane'];n=np.asarray(plane['normal_world'],float);d=plane['offset_m']
                if abs(float(np.min(np.asarray(box['corners_m'])@n))-d)>.0004:
                    raise ValueError('ADJACENT_CONTACT_NOT_BOUND_TO_TARGET_SIDE')
                adjacent.append(dict(id=o['id'],plane=plane,kind='ADJACENT_CONTACT'))
        # Unresolved volume under the target bound to its envelope bottom
        # (rest_overlap, user decision 2026-11-26 "重叠部分都忽略").
        from .rest_overlap import RULE as REST_OVERLAP_RULE
        rest=[]
        for o in world:
            if (o.get('rule')==REST_OVERLAP_RULE and o.get('category')=='confirmed_stack_support'
                    and o.get('supports_target_id')==box['id']):
                plane=o['support_plane'];n=np.asarray(plane['normal_world']);d=plane['offset_m']
                if abs(float(np.min(np.asarray(box['corners_m'])@n))-d)>.0004:
                    raise ValueError('REST_OVERLAP_SUPPORT_NOT_BOUND_TO_TARGET_BOTTOM')
                rest.append(dict(id=o['id'],plane=plane))
        if (box.get('uncertainty',{}).get('kind')=='MEASURED_BOUNDARY_INTERVALS'
                and not box.get('quality',{}).get('observed_support_plane')
                and not box.get('quality',{}).get('confirmed_stack_support_clip')):return adjacent+rest
        bottom=min(np.asarray(box['corners_m'])[:,2]);supports=list(adjacent)+rest
        bound_only=SinglePlanner.own_support_binding(self) is not None
        for o in world:
            if o['id']==box['id'] or o.get('category')=='adjacent_contact':continue
            if o.get('category')=='confirmed_stack_support':
                if o.get('rule')==REST_OVERLAP_RULE:continue
                if o.get('supports_target_id')==box['id']:
                    plane=o['support_plane'];n=np.asarray(plane['normal_world']);d=plane['offset_m']
                    if abs(float(np.min(np.asarray(box['corners_m'])@n))-d)>.0004:
                        raise ValueError('STACK_SUPPORT_NOT_BOUND_TO_TARGET_BOTTOM')
                    supports.append(dict(id=o['id'],plane=plane))
                continue
            if o.get('category') in ('unresolved_carton_volume','neighbor_shadow'):continue
            if bound_only and not SinglePlanner.bound_observed_support(o,box):continue
            top=self.object_top(o)
            if abs(top-bottom)<=.0004:supports.append(dict(id=o['id'],top_world_m=top))
        return supports
    # own_support_binding (user decision 2026-12-08: "'任何物体只要顶面贴着箱底（0.4 mm 以内）就算支撑'，
    # 这个条件是不合理的"; field jobs 78431916 / 7fddb62b: observed returns 14-21 cm beside the target,
    # capped to a neighbour's stack plane, were taken as its supports). BOUND_SUPPORTS_ONLY: besides the
    # bound supports (stack support body, rest-overlap pieces, adjacent contacts) only a measured support
    # surface (category observed_support) is an own support: the target's own (rgbd_support_<id>) or one
    # whose footprint lies within OWN_SUPPORT_NEAR_M of the target's footprint, its top at the bottom
    # (0.4 mm, unchanged). Other objects never become supports by their height. Absent = unchanged.
    OWN_SUPPORT_BINDING_MODE='BOUND_SUPPORTS_ONLY'
    OWN_SUPPORT_NEAR_M=.06            # NEAR_TARGET_M, the neighbourhood the own observed support is built from
    def own_support_binding(self):
        setting=(getattr(self,'site',{}) or {}).get('own_support_binding')
        return setting if isinstance(setting,dict) and setting.get('mode')==SinglePlanner.OWN_SUPPORT_BINDING_MODE else None
    @staticmethod
    def bound_observed_support(o,box):
        if o.get('category')!='observed_support':return False
        if o['id']=='rgbd_support_'+box['id']:return True
        c=np.asarray(box['corners_m'],float)[:,:2];T=np.asarray(o['pose'],float);h=np.asarray(o['size'],float)/2
        s=np.array([[i,j,k] for i in (-1,1) for j in (-1,1) for k in (-1,1)],float)
        oc=((s*h)@T[:3,:3].T+T[:3,3])[:,:2]
        gap=np.maximum(np.maximum(c.min(0)-oc.max(0),oc.min(0)-c.max(0)),0.)
        return float(np.linalg.norm(gap))<=SinglePlanner.OWN_SUPPORT_NEAR_M
    def ik_seeds(self,q,solutions):
        """Deterministic native IK seeds: q_start, then this task's own solutions.

        Candidates on one face differ by small offsets and quarter turns about
        the suction normal, so recent solutions and their J6 quarter-turn
        variants converge where the distant capture pose often does not. Every
        seed is a current-run native result; nothing historical is reused.
        """
        lower,upper,_,_=self.limits.arrays();seeds=[list(q)]
        # cross_cycle_inheritance (user decision 2026-11-25): approach
        # configurations of earlier PLAN_READY plans with the same frozen
        # q_start seed the IK (only seeds: every solution is checked anew).
        for entry in self.inherited:
            seed=np.asarray(entry['approach_q'],float)
            if np.all(seed>=lower) and np.all(seed<=upper) and not any(np.allclose(seed,x) for x in seeds):
                seeds.append(seed.tolist())
        for s in solutions[-2:][::-1]:
            for turn in (0.,np.pi/2,-np.pi/2,np.pi):
                seed=np.asarray(s,float).copy();seed[5]+=turn
                if np.all(seed>=lower) and np.all(seed<=upper) and not any(np.allclose(seed,x) for x in seeds):
                    seeds.append(seed.tolist())
        return seeds
    def spread_seeds(self):
        """Fixed pseudo-random seeds inside the joint limits (same every run).

        A single seed-directed KDL solve only converges near its seed; these
        cover the other IK branches. Each costs about one millisecond.
        """
        lower,upper,_,_=self.limits.arrays()
        return (lower+np.random.default_rng(6518).random((IK_RANDOM_SEEDS,6))*(upper-lower)).tolist()
    def endpoint_ik(self,pose,seeds,folder,name,cancelled=None,q_reference=None,client=None):
        """Distinct native IK solutions; optional soft posture, then continuity.

        One record per pose: the request and all seeds are persisted before
        dispatch, every reply after. IK never checks collision; callers do.
        """
        template=dict(op='ik',identity=self.init['identity'],goal_pose=np.asarray(pose).tolist(),seed=6518,planning_only=False,
                      position_tolerance_m=2e-5,orientation_tolerance_rad=2e-4,request_budget_s=110.)
        if self.deadline is not None:template=self.deadline_fields(template,110.)
        path=folder/(name+'-native.json');started=time.monotonic()
        record=dict(request=template,seeds=[list(map(float,s)) for s in seeds],status='PENDING',ipc_timeout_s=120)
        timing.write_json(path,record,'ik-record:pending');replies=[];solutions=[]
        try:
            if self.site.get('native_ik_batch'):
                # One sc_ik_batch request: the worker runs the identical "ik"
                # request for every seed and returns each reply in seed order.
                if cancelled is not None and cancelled():raise ValueError('CANCELLED')
                batch=dict(template,op='sc_ik_batch',ik_seeds=[list(map(float,s)) for s in seeds])
                if self.deadline is None:
                    reply=timing.native_request(client or self.client,batch,timeout=120,cancelled=cancelled,record=name)
                else:reply=self.bounded_request(client or self.client,batch,120,cancelled,name)
                if reply.get('status')=='NATIVE_ABSOLUTE_DEADLINE_EXPIRED':raise PlanningBudgetExhausted('NATIVE_DEADLINE',name)
                if reply.get('status')!='SUCCESS' or len(reply.get('results') or [])!=len(seeds):raise RuntimeError('SC_IK_BATCH_FAILED:'+str(reply)[:200])
                answers=reply['results']
            else:answers=None
            for k,seed in enumerate(seeds):
                if answers is not None:reply=answers[k]
                else:
                    if cancelled is not None and cancelled():raise ValueError('CANCELLED')
                    request=dict(template,q_start=list(map(float,seed)))
                    if self.deadline is None:
                        reply=timing.native_request(client or self.client,request,timeout=120,cancelled=cancelled,record=name)
                    else:reply=self.bounded_request(client or self.client,request,120,cancelled,name)
                replies.append(dict(status=reply.get('status'),q=reply.get('q'),position_error_m=reply.get('position_error_m'),
                                    orientation_error_rad=reply.get('orientation_error_rad')))
                if reply.get('status')=='SUCCESS':
                    q=list(map(float,reply['q']))
                    if not any(np.max(abs(np.asarray(q)-x))<1e-3 for x in solutions):solutions.append(q)
            reference=np.asarray(seeds[0] if q_reference is None else q_reference,float)
            if ik_winding_nearest(self.site):
                lower,upper,_,_=self.limits.arrays()
                solutions[:],changed=nearest_windings(solutions,reference,lower,upper)
                record['ik_winding']=dict(mode='NEAREST_TO_REFERENCE',reference=reference.tolist(),rewound=changed)
            solutions[:]=posture.order(self.posture_policy,solutions,reference)
            if self.posture_policy:
                record['posture_ranking']=[dict(q=x,**posture.metrics(self.posture_policy,x,reference)) for x in solutions]
            # Apply the explicitly configured wrist policy relative to frozen
            # q_start. The user may disable J5 flip/band without removing travel limits.
            if self.wrist_limits and self.wrist_reference is not None:
                dropped=[x for x in solutions if wrist_branch_violation(self.wrist_limits,self.wrist_reference,[x])]
                solutions=[x for x in solutions if x not in dropped];record['wrist_branch_rejected']=dropped
            inheritance=inheritance_policy(self.site)
            if (inheritance and inheritance['mode']=='IK_SEEDS_AND_FAMILY_FIRST' and self.inherited
                    and name.startswith('approach-endpoint-ik')):
                solutions,first=family_first(solutions,self.inherited,inheritance['family_tolerance_rad'],
                                             **(dict(keep_wrist_side=True) if by_grip_pose(inheritance) else {}))
                record['inherited_family_first']=dict(moved_first=first,tolerance_rad=inheritance['family_tolerance_rad'],
                                                      tasks=[e.get('task_id') for e in self.inherited])
            twins=self.site.get('ik_winding_twins')
            if twins and twins.get('mode')=='AFTER_DISTINCT_CONFIGURATIONS':
                solutions,deferred=winding_twins_after_distinct(solutions)
                record['winding_twins_after_distinct']=dict(policy=dict(twins),deferred=deferred,tolerance_rad=WINDING_TWIN_TOLERANCE_RAD)
            record.update(status='REPLIED',replies=replies,distinct_solutions=solutions,elapsed_s=time.monotonic()-started)
            return solutions,[r['status'] for r in replies]
        except PlanningBudgetExhausted as error:
            record.update(status='PLANNING_BUDGET_EXHAUSTED',error=str(error),replies=replies,
                          unsent_seeds=len(seeds)-len(replies),elapsed_s=time.monotonic()-started);raise
        except Exception as error:
            record.update(status='REQUEST_FAILED',error=str(error),replies=replies,last_cancellation=getattr(client or self.client,'last_cancellation',None),elapsed_s=time.monotonic()-started);raise
        finally:self.write_evidence(path,record,'ik-record:final')
    def contact_candidates(self,box,cancelled=None):
        """geometry.contact_candidates with candidate_generation_implementation (round 4 task 3.3; absent = PYTHON)."""
        from .geometry import CANDIDATE_GENERATION,candidate_generation_setting
        token=CANDIDATE_GENERATION.set(candidate_generation_setting(getattr(self,'site',None)))
        try:
            opts={}
            if getattr(self,'layered_active',False):
                q=self.wrist_reference
                lo,hi,_,_=self.limits.arrays()
                opts['layered_start']=(self.coordinate_model.tcp(q),q[5],(lo[5],hi[5]))
                if self.site['layered_pick'].get('direct_lazy_poses'):
                    from .layered_direct import context
                    opts['layered_direct']=context(self,box,cancelled)
                elif self.site['layered_pick'].get('second_top_reachable_max_seals'):
                    from .layered_reach import Estimate
                    def stop_estimate():
                        if cancelled is not None and cancelled():return True
                        if self.deadline is not None and time.monotonic()>=self.deadline:
                            raise PlanningBudgetExhausted('LAYERED_REACH_ESTIMATE')
                        return False
                    estimate=Estimate(self.coordinate_model,q,(lo,hi),stop_estimate)
                    opts['layered_start']+= (estimate,)
            return contact_candidates(box,self.source['tool'],self.site['topology'],self.site.get('contact_search'),**opts)
        finally:CANDIDATE_GENERATION.reset(token)
    def payload_world_blocked(self,failure,box,world):
        """A payload/world failure bigger than the IK tolerance, at the box's rest pose."""
        pair=list((failure or {}).get('pair') or []);others={o['id'] for o in world}-{box['id']}
        if len(pair)!=2 or box['id'] not in pair or not set(pair)-{box['id']}<=others:return False
        distance=failure.get('surface_distance_m');required=failure.get('required_pair_clearance_m',0.)
        return isinstance(distance,(int,float)) and (distance<0 or required-distance>TARGET_BLOCK_MARGIN_M)
    def target_blocked_message(self,failure,box,source):
        pair=failure['pair'];other=pair[1] if pair[0]==box['id'] else pair[0];distance=failure.get('surface_distance_m')
        gap=f'间隙 {distance*1000:.2f} mm（要求 {failure.get("required_pair_clearance_m",0)*1000:.1f} mm）' if distance>=0 else '相交'
        if box.get('uncertainty') or other.startswith(('rgbd_carton_possible_','rgbd_neighbor_shadow_')):
            return (f'GEOMETRY_UNCERTAINTY_BLOCKED_AT_REST: 保守不确定性包络与 {other} {gap}；'
                    f'当前观测尚不能证明带载路径安全，不代表实物相交或全部箱体假设均无解（{source}）')
        return (f'TARGET_PAYLOAD_BLOCKED_AT_REST: 箱体在原位时碰撞包络与 {other} {gap}；带箱脱离的起点与吸取候选无关，'
                f'本目标所有候选都无法脱离，停止搜索（{source}）')
    def debug_world(self,world,targets,folder,progress=lambda _:None):
        """debug_near_target_obstacles (user decision 2026-11-24); unchanged when absent."""
        from .debug_obstacles import apply as debug_apply
        world,evidence=debug_apply(self.site,world,targets,self.detach_supports)
        self.debug_obstacles=evidence
        if evidence is not None:
            timing.write_json(folder/'debug-near-target-obstacles.json',evidence,'debug-near-target-obstacles.json')
            progress(f"调试模式：移除目标包络 {evidence['policy']['near_m']*1000:.0f} mm 内的点云障碍 {evidence['removed_count']} 个"
                     "（仅调试前提，不是传感器证明的空闲空间）")
        return world
    def plan_reset(self,q_now,plan,folder,progress=lambda _:None,cancelled=None):
        """Operator reset after a stop (user decision 2026-11-24 "增加一个复位按钮"):
        a new, fully audited empty path from the measured joints back to this
        task's frozen q_start, in this task's scene with the target at its
        planned rest pose. Direct joint-space return first; when its start is
        in collision or within clearance (tool on or near the carton), an
        empty LIN off the gripped face by the candidate's precontact standoff
        (contact-stage permissions, as the withdraw) and then the return.
        No load may be held (checked by the caller). Packages are registered
        under the current binding; nothing is sent here.
        """
        world=self.task_world
        if world is None or self.cycle_binding is None or self.cycle_binding.get('task_id')!=folder.name:
            raise ValueError('RESET_REQUIRES_THIS_TASK_PLAN_AND_SCENE')
        q_now=np.asarray(q_now,float);q_start=np.asarray(plan['q_start'],float)
        box,candidate=plan['target'],plan['candidate'];scale=self.site['time_scale']
        lock=execution_lock(self.site)
        if lock:raise ValueError('EXECUTION_LOCKED_BY_USER')
        self.deadline=None;self.deadline_reference=None;self.wrist_reference=list(q_start)
        started=time.monotonic();steps={}
        progress('复位：登记场景');self.start_task_services(world,folder);steps['scene_services_s']=time.monotonic()-started
        self.start_main_worker(folder)
        record=dict(q_now=q_now.tolist(),q_start=q_start.tolist(),target=box['id'],status='PLANNING',attempts=[],steps=steps)
        try:
            progress('复位：等待规划进程就绪');self.acquire_workers(folder,[box]);steps['workers_ready_s']=time.monotonic()-started
            progress('复位：规划进程就绪，开始规划')
            segments=[]
            try:
                segments.append(self.checked_segment(self.context(q_now,world,box,candidate,'return_empty'),q_start.tolist(),
                                                     'return_empty',scale,folder,progress,False,cancelled,'reset-return'))
                record['attempts'].append(dict(kind='DIRECT_RETURN',status='PASS'))
            except SegmentRejected as e:
                status=str((e.native_result or {}).get('status',''))
                record['attempts'].append(dict(kind='DIRECT_RETURN',status=status,reason=str(e)[:400]))
                if not status.startswith('INVALID_START'):raise
                standoff=float(np.linalg.norm(np.asarray(candidate['precontact_pose'])[:3,3]-np.asarray(candidate['tcp_pose'])[:3,3]))
                goal=cycle_structure.withdraw_goal(self.coordinate_model.tcp(q_now),rigid(candidate['tcp_pose']),candidate['face']['normal'],standoff)
                withdraw=self.checked_segment(self.context(q_now,world,box,candidate,'withdraw'),goal,'withdraw',scale,folder,progress,True,cancelled,'reset-withdraw')
                qw=withdraw['prepared']['points'][-1]['q']
                record['attempts'].append(dict(kind='WITHDRAW_LIN',status='PASS',distance_m=standoff))
                back=self.checked_segment(self.context(qw,world,box,candidate,'return_empty'),q_start.tolist(),
                                          'return_empty',scale,folder,progress,False,cancelled,'reset-return')
                record['attempts'].append(dict(kind='RETURN_AFTER_WITHDRAW',status='PASS'))
                segments=[withdraw,back]
            steps['planned_and_audited_s']=time.monotonic()-started
            if np.max(abs(np.asarray(segments[-1]['prepared']['points'][-1]['q'])-q_start))>1e-7:raise ValueError('RESET_NOT_AT_Q_START')
            if any(s['evidence'].get('sent_path_collision')!='PASS' for s in segments):raise ValueError('SENT_PATH_CHECK_MISSING')
            for segment in segments:
                violation=wrist_branch_violation(self.wrist_limits,q_start,segment['prepared']['collision_path'])
                if violation:raise ValueError('WRIST_BRANCH_REJECTED_AT_AUDIT:reset:'+json.dumps(violation))
            segments[0]['prepared']['start_joint_check']=start_joint_check(self.site)
            binding=self.binding()
            out=[dict(stage=s['stage'],package=self.authority.register(s['prepared'],binding,s['evidence'])) for s in segments]
            record.update(status='PLAN_READY',stages=[s['stage'] for s in out],
                          duration_s=sum(s['package']['prepared']['send_duration_s'] for s in out),
                          scene='THIS_TASK_FROZEN_SCENE_TARGET_AT_PLANNED_REST_POSE',hardware_execution='NOT_RUN')
            return dict(segments=out,binding=binding,q_now=q_now.tolist(),q_start=q_start.tolist(),duration_s=record['duration_s'],stages=record['stages'])
        except Exception as e:
            record.update(status='FAILED',error=f'{type(e).__name__}:{e}');raise
        finally:
            timing.write_json(folder/'reset-plan.json',record,'reset-plan.json',ensure_ascii=False)
            self.release_workers(folder)
    def plan_approach_from(self,q_now,plan,folder,progress=lambda _:None,cancelled=None):
        """Batch recheck (task 2026-12-03 step 6d item 6): the actual joints are off the planned
        start beyond the start tolerance but inside the hard cap. Only the approach is planned
        again from the actual joints: same goal, same planner (OMPL when the planned approach
        was OMPL), same scene (this task's predicted scene and drop obstacle), the full sent-path
        audit; the later segments are kept. Returns the updated plan; nothing is sent here."""
        world=self.task_world
        if world is None or self.cycle_binding is None or self.cycle_binding.get('task_id')!=folder.name:
            raise ValueError('APPROACH_REPLAN_REQUIRES_THIS_TASK_PLAN_AND_SCENE')
        old=plan['segments'][0]
        if old['stage']!='approach':raise ValueError('APPROACH_REPLAN_FIRST_SEGMENT_NOT_APPROACH')
        planner=(old['package'].get('evidence') or {}).get('planner') or {}
        if planner.get('approach_via'):raise ValueError('APPROACH_REPLAN_VIA_NOT_SUPPORTED')
        q_now=np.asarray(q_now,float);goal=list(old['package']['prepared']['points'][-1]['q'])
        box,candidate=plan['target'],plan['candidate'];scale=self.site['time_scale']
        self.deadline=None;self.deadline_reference=None;self.wrist_reference=list(q_now)
        started=time.monotonic();record=dict(q_now=q_now.tolist(),q_planned_start=list(plan['q_start']),goal=goal,status='PLANNING')
        self.start_task_services(world,folder);self.start_main_worker(folder)
        try:
            self.acquire_workers(folder,[box])
            segment=self.plan_segment(self.context(q_now,world,box,candidate,'approach'),goal,'approach',scale,folder,progress,False,cancelled,
                                      'approach-from-actual',ompl_only=planner.get('pipeline_id')=='ompl')
            self.sent_check(segment,folder,progress,cancelled)
            if segment['evidence'].get('sent_path_collision')!='PASS':raise ValueError('SENT_PATH_CHECK_MISSING')
            if np.max(abs(np.asarray(segment['prepared']['points'][-1]['q'])-np.asarray(goal)))>1e-7:raise ValueError('APPROACH_REPLAN_GOAL_CHANGED')
            violation=wrist_branch_violation(self.wrist_limits,q_now,segment['prepared']['collision_path'])
            if violation:raise ValueError('WRIST_BRANCH_REJECTED_AT_AUDIT:approach:'+json.dumps(violation))
            if posture.front_only(self.posture_policy):
                # Round 2 (task 2026-12-05 section 2.5): the arm-facing rule on every probe and sent
                # state of the new approach, as for an ordinary approach (plan_segment applies it too).
                violation=posture.reach_over_violation(self.posture_policy,implementation=kernel_impl(self.site,"reach_over_implementation"),
                    states=np.r_[np.asarray(segment['prepared']['collision_path'],float).reshape(-1,6),
                                 np.asarray([p['q'] for p in segment['prepared']['points']],float).reshape(-1,6)])
                if violation:raise ValueError('ARM_FACING_REACH_OVER_STATE_AT_AUDIT:approach:'+json.dumps(violation))
            segment['prepared']['start_joint_check']=start_joint_check(self.site)
            lock=execution_lock(self.site)
            if lock:segment['prepared']['execution_lock']=lock
            binding=self.binding()
            if binding!=plan['binding']:raise ValueError('APPROACH_REPLAN_BINDING_CHANGED')
            package=self.authority.register(segment['prepared'],binding,segment['evidence'])
            # Round 2 (2.5): the replaced approach's permit is revoked; only the new one may be claimed.
            self.authority.consume(old['package'])
            out=dict(plan,segments=[dict(old,package=package)]+list(plan['segments'][1:]),q_start=q_now.tolist(),
                     T_world_tcp_start=self.coordinate_model.tcp(q_now).tolist(),
                     approach_replanned=dict(rule='START_OFFSET_WITHIN_HARD_CAP_APPROACH_REPLANNED_FROM_ACTUAL_JOINTS',
                                             q_planned_start=list(plan['q_start']),planning_s=time.monotonic()-started))
            out['duration_s']=sum(s['package']['prepared']['send_duration_s'] for s in out['segments'])
            record.update(status='PLAN_READY',planning_s=time.monotonic()-started)
            return out
        except Exception as e:
            record.update(status='FAILED',error=f'{type(e).__name__}:{e}');raise
        finally:
            timing.write_json(folder/'approach-replan.json',record,'approach-replan.json',ensure_ascii=False)
            self.release_workers(folder)
    def wait_previous_audits(self,deadline):
        # record_only_audits AFTER_PLAN_READY_ASYNC (decision M): the previous task's record-only
        # audits still hold its workers; they finish before this task takes them. On their own
        # process (record_only_audits.worker DEDICATED_PROCESS, round 2) they hold none: no wait.
        pending=getattr(self,'record_thread',None)
        if pending is not None and record_audit_worker(self.site)=='DEDICATED_PROCESS':
            self.record_thread=pending=None
        if pending is not None:
            with timing.span('plan_cycle.wait_previous_record_audits'):pending.join(None if deadline is None else max(0.,deadline-time.monotonic()))
            if pending.is_alive():raise PlanningBudgetExhausted('PREVIOUS_RECORD_ONLY_AUDITS')
        self.record_thread=None
    def check_world_registration(self,observation,scene,world):
        if scene and scene['observation_id']!=observation.frame.observation_id:raise ValueError('REAL_SCENE_CAPTURE_MISMATCH')
        if self.site.get('site_layout') or any(o.get('category')=='site_layout_cad' for o in world):
            from .site_layout import load_layout
            # With a measured lift the layer of this observation's frozen height (None: the configured fixed one).
            layout=load_layout(self.site,ROOT,getattr(observation,'lift_state',None));registration=(scene or {}).get('layout_registration') or {}
            if (layout is None or not registration.get('valid') or registration.get('identity')!=layout['identity']
                    or [o for o in world if o.get('category')=='site_layout_cad']!=layout['world']):
                raise ValueError('LAYOUT_REGISTRATION_MISMATCH')
            for path in layout['inputs']:self.track(path)
    def register_empty_move(self,segment,q_now,goal,start_policy):
        if np.max(abs(np.asarray(segment['prepared']['points'][-1]['q'])-goal))>1e-7:raise ValueError('MOVE_NOT_AT_GOAL')
        if segment['evidence'].get('sent_path_collision')!='PASS':raise ValueError('SENT_PATH_CHECK_MISSING')
        violation=wrist_branch_violation(self.wrist_limits,q_now,segment['prepared']['collision_path'])
        if violation:raise ValueError('WRIST_BRANCH_REJECTED_AT_AUDIT:move:'+json.dumps(violation))
        segment['prepared']['start_joint_check']=start_policy
        binding=self.binding()
        out=[dict(stage=segment['stage'],package=self.authority.register(segment['prepared'],binding,segment['evidence']))]
        duration=out[0]['package']['prepared']['send_duration_s']
        return binding,out,duration
    def plan_move_to(self,q_now,goal,box,folder,progress=lambda _:None,cancelled=None):
        """Operator move to the configured observation start (user decision
        2026-11-25, "你来把机械臂挪到J1 68.7°、J2 8.6°、J3 −93.4°、J4 78.3°、
        J5 95.8°、J6 −8.9°"): a new, fully audited empty joint-space segment
        from the measured joints to observation_start, in the latest task's
        frozen scene (every observed object, including the target box, is an
        obstacle; the task's debug premise is unchanged). Same planning and
        sent-path audit as any empty segment; nothing is sent here."""
        # A failed planning task keeps its scene on the task copy (lifecycle);
        # a committed one is adopted by this planner.
        world=None
        for source in (self,getattr(self,'last_task_context',None)):
            if source is not None and getattr(source,'task_world_folder',None)==folder.name and getattr(source,'task_world',None) is not None:
                world=source.task_world;break
        if world is None:
            raise ValueError('MOVE_REQUIRES_THIS_TASK_SCENE: 请先“准备观测”并“规划所选箱”一次（失败也可），再移到观测起点')
        if execution_lock(self.site):raise ValueError('EXECUTION_LOCKED_BY_USER')
        q_now=np.asarray(q_now,float);goal=np.asarray(goal,float)
        candidates=self.contact_candidates(box)
        if not candidates:raise ValueError('MOVE_CONTEXT_CANDIDATE_UNAVAILABLE')
        candidate=candidates[0];scale=self.site['time_scale']
        self.deadline=None;self.deadline_reference=None;self.wrist_reference=list(q_now)
        started=time.monotonic();steps={}
        record=dict(kind='MOVE_TO_OBSERVATION_START',q_now=q_now.tolist(),goal=goal.tolist(),scene_box=box['id'],status='PLANNING',steps=steps)
        progress('移到观测起点：登记场景');self.start_task_services(world,folder);steps['scene_services_s']=time.monotonic()-started
        self.start_main_worker(folder)
        try:
            progress('移到观测起点：等待规划进程就绪');self.acquire_workers(folder,[box]);steps['workers_ready_s']=time.monotonic()-started
            segment=self.checked_segment(self.context(q_now,world,box,candidate,'return_empty'),goal.tolist(),
                                         'return_empty',scale,folder,progress,False,cancelled,'move-to-observation-start')
            steps['planned_and_audited_s']=time.monotonic()-started
            binding,out,duration=self.register_empty_move(segment,q_now,goal,start_joint_check(self.site))
            record.update(status='PLAN_READY',duration_s=duration,planner=segment['evidence'].get('planner'),
                          scene='LATEST_TASK_FROZEN_SCENE',hardware_execution='NOT_RUN')
            return dict(kind='MOVE_TO_OBSERVATION_START',segments=out,binding=binding,q_now=q_now.tolist(),q_start=goal.tolist(),
                        duration_s=duration,stages=[out[0]['stage']])
        except Exception as e:
            record.update(status='FAILED',error=f'{type(e).__name__}:{e}');raise
        finally:
            timing.write_json(folder/'move-to-observation-start-plan.json',record,'move-to-observation-start-plan.json',ensure_ascii=False)
            self.release_workers(folder)
    def payload_rest_check(self,world,box):
        """Candidate-independent payload geometry at the box's rest pose.

        At contact the attached collision object is this complete envelope,
        whatever the grasp. An intersection blocks planning with that envelope,
        but does not prove every underlying geometry hypothesis infeasible.
        Only model overlaps deeper than PAYLOAD_REST_DEPTH_M are reported here;
        anything closer is left to the native clearance checks.
        """
        supports={s['id'] for s in self.detach_supports(world,box)};hits=[]
        # payload_neighbour_contact (user decision 2026-12-10): an overlap with a neighbouring carton at rest is the
        # start of the detach, where the carried carton may touch it; recorded, not refused.
        neighbours={i for i,_,_ in self.payload_neighbour_objects(world,box)} if self.payload_neighbour_setting() else set()
        allowed=[]
        near=possible_overlaps(box['pose'],np.asarray(box['size_m'])/2,world,0.)
        for o in world:
            if o['id']==box['id'] or o['id'] in supports or 'size' not in o or id(o) not in near:continue
            depth=obb_overlap_depth(box['pose'],np.asarray(box['size_m'])/2,o['pose'],np.asarray(o['size'])/2)
            if depth>PAYLOAD_REST_DEPTH_M and o['id'] in neighbours:
                allowed.append(dict(id=o['id'],category=o.get('category'),overlap_depth_m=depth));continue
            if depth>PAYLOAD_REST_DEPTH_M:hits.append(dict(id=o['id'],category=o.get('category'),overlap_depth_m=depth,
                geometry_uncertain=bool(o.get('geometry_uncertain') or o.get('category') in {'unresolved_carton_volume','neighbor_shadow'})))
        bounds=(self.site.get('site') or {}).get('workspace_bounds_m')
        outside=False
        if bounds:
            lo,hi=np.asarray(bounds,float);c=np.asarray(box['corners_m'],float)
            outside=bool(np.any(c<lo) or np.any(c>hi))
        result=dict(intersections=sorted(hits,key=lambda h:-h['overlap_depth_m']),outside_workspace=outside,supports=sorted(supports))
        if allowed:result['payload_neighbour_contact']=dict(policy=dict(self.payload_neighbour_setting()),status='RECORD_ONLY_NOT_A_DECISION',
                                                         overlaps=sorted(allowed,key=lambda h:-h['overlap_depth_m']))
        if box.get('uncertainty') or any(h['geometry_uncertain'] for h in hits):
            result.update(geometry_basis='CONSERVATIVE_UNCERTAINTY_ENVELOPE',
                          measured_volume_overlap_proven=False,all_hypotheses_infeasible_proven=False)
        return result
    def approach_line_check(self,q,qa,world,box,candidate,folder,name,cancelled=None,client=None):
        """screen_approach_path: the approach joint line q_start -> qa, checked
        like the approach sent-path audit (approach-stage scene and policy, the
        native checker's edge resolution, the same audit method). Ranking
        evidence only; the final audit of the planned path stays mandatory."""
        return self.joint_line_check(self.context(q,world,box,candidate,'approach'),q,qa,folder,name,cancelled,client)
    def joint_line_check(self,context,q,qa,folder,name,cancelled=None,client=None):
        """The joint line q -> qa checked in ``context`` (its stage, attachment
        and policy) exactly as approach_line_check checks the approach line."""
        check,audit=self.joint_line_request(context,q,qa)
        started=time.monotonic()
        with timing.span('search.approach_line_check'):result=self.native_call(check,folder,name,120,cancelled,client)
        return self.joint_line_result(result,audit,started)
    def joint_line_request(self,context,q,qa):
        """The validate request of joint_line_check and its audit method."""
        context=dict(context,q_start=list(map(float,q)))
        check=dict(context,op='validate',probe_path=[list(map(float,q)),list(map(float,qa))])
        audit=self.audit_method(context)
        if audit in ('ADAPTIVE','ADAPTIVE_CONTACT'):
            check['sent_path_audit']=audit
            if self.site.get('adaptive_constraints','PER_GROUP')=='PER_BODY':check['adaptive_constraints']='PER_BODY'
            if self.site.get('adaptive_rule_transforms','FULL_UPDATE')=='LINK_TRANSFORMS_ONLY':check['adaptive_rule_transforms']='LINK_TRANSFORMS_ONLY'
            check.update(near_pairs.fields(self.site))
        return check,audit
    def coarse_line_failure(self,context,q,qa,count,folder,name,cancelled=None,client=None):
        """transfer_line_coarse_check: the first of ``count`` samples of the joint line q -> qa that fails the worker's
        clearance predicate (the fields joint_line_result keeps, plus coarse=True), None when all pass."""
        context=dict(context,q_start=list(map(float,q)))
        states=coarse_line_states(q,qa,context['clearance_policy']['edge_resolution_rad'],count)
        with timing.span('search.transfer_line_coarse_check'):
            result=self.native_call(dict(context,op='validate',probe_states=[x for _,x in states]),folder,name,120,cancelled,client)
        answers=result.get('states') or []
        if len(answers)!=len(states):raise RuntimeError(f'{name}:COARSE_LINE_REPLY_INVALID:{str(result)[:300]}')
        for (fraction,_),answer in zip(states,answers):
            if answer.get('valid'):continue
            failure=answer.get('failure') if isinstance(answer.get('failure'),dict) else dict(reason=str(answer.get('failure')))
            if DEADLINE_EXPIRED in json.dumps(failure,default=str):raise PlanningBudgetExhausted('NATIVE_DEADLINE',name)
            return dict({k:failure[k] for k in ('pair','surface_distance_m','reason') if k in failure},edge=0,fraction=fraction,coarse=True)
        return None
    @staticmethod
    def joint_line_result(result,audit,started):
        """joint_line_check's conclusion from the reply of its request."""
        clear=bool(result.get('native_valid') and result.get('legacy_intersection_valid') and result.get('path_failure') is None)
        failure=result.get('path_failure') or (None if clear else result.get('failure'))
        if isinstance(failure,dict):failure={k:failure[k] for k in ('pair','edge','fraction','surface_distance_m','reason') if k in failure}
        return dict(clear=clear,conclusion='PASS' if clear else 'APPROACH_JOINT_LINE_REJECTED',audit_method=audit,
                    failure=failure,wall_s=time.monotonic()-started)
    def landing_via_checks(self,q,via,qa,world,box,candidate,folder,tag,cancelled,workers):
        """Validate the two contiguous joint lines on the idle precheck pool.

        Only called before the first single-pose dispatch. Adjacent chunks share
        a checked endpoint. No sampling, policy or deadline overrides. Retain
        the first failure in path order, independent of worker completion.
        """
        knots=(q,via,qa)
        jobs=[]
        # The first leg sweeps past the occupied drop. Give it four workers
        # and the second leg two. Never grow the native pool.
        for leg,count in enumerate((4,2)):
            a,b=knots[leg:leg+2]
            context=self.context(a,world,box,candidate,'approach')
            cuts=np.linspace(a,b,count+1)
            for k in range(count):
                jobs.append((context,cuts[k],cuts[k+1],folder,f'{tag}-{leg+1}-part{k}',cancelled,workers[len(jobs)]))
        with ThreadPoolExecutor(max_workers=len(jobs),thread_name_prefix='landing-via') as pool:
            futures=[pool.submit(self.joint_line_check,*job) for job in jobs]
            rows=[f.result() for f in futures]
        def combine(parts):
            k=next((i for i,row in enumerate(parts) if not row['clear']),0)
            result=dict(parts[k],chunks=parts)
            failure=result.get('failure')
            if isinstance(failure,dict) and failure.get('fraction') is not None:
                result['failure']=dict(failure,fraction=(k+failure['fraction'])/len(parts))
            return result
        return combine(rows[:4]),combine(rows[4:])

    def approach_vias_checks(self,q,vias,qa,world,box,candidate,folder,tag,cancelled,workers):
        """The next vias of the ordered list, one per idle precheck worker: the same two line checks each.
        The caller still walks them in order, so the chosen via is the one the serial search would choose."""
        def check(row,client):
            _,mark,back,v=row
            first=self.approach_line_check(q,v,world,box,candidate,folder,f'{tag}{mark}-{back:g}-1',cancelled,client)
            return first,(self.approach_line_check(v,qa,world,box,candidate,folder,f'{tag}{mark}-{back:g}-2',cancelled,client)
                          if first['clear'] else None)
        chunk=vias[:max(1,min(8,len(workers)))]
        with ThreadPoolExecutor(max_workers=len(chunk),thread_name_prefix='approach-vias') as pool:
            return [f.result() for f in [pool.submit(check,row,client) for row,client in zip(chunk,workers)]]

    def endpoint_precheck(self,q,world,box,candidate,attachment,folder,cancelled=None,solutions=None,
                          branches_override=None,label='',client=None):
        """Classify a candidate's task endpoints before any path search.

        Tool solids are rigid on the flange and the attached box is rigid on the
        tool, so their world collisions at a task pose do not depend on the IK
        branch: a (tool or payload) vs world failure rejects the candidate, and
        a payload vs world failure at detach rejects the whole target. IK is
        searched from many deterministic seeds; up to IK_BRANCHES_CHECKED
        distinct approach branches (optional soft posture, then continuity)
        are checked.
        Contact and detach share one TCP pose, so detach reuses the contact
        configuration with the payload attached. Returns CLEAR with checked
        approach/contact configurations, or NOT_CONCLUSIVE with the reason.
        """
        tool=set(self.clearance.get('tool_links',[]));ids={o['id'] for o in world}
        solutions=[] if solutions is None else solutions;supports=self.detach_supports(world,box)
        record=[];notes=[]
        def check(stage,qe,attached,stage_supports):
            result=self.native_call(dict(self.context(qe,world,box,candidate,stage,attached,stage_supports),op='validate'),
                                    folder,stage+'-endpoint'+label+('' if not notes else f'-b{len(notes)}'),120,cancelled,client)
            failure=result.get('failure') if isinstance(result.get('failure'),dict) else {}
            pair=list(failure.get('pair') or [])
            movable=tool|({box['id']} if attached is not None else set())
            valid=bool(result.get('native_valid') and result.get('legacy_intersection_valid'))
            blocked=(not valid and len(pair)==2 and any(a in movable and b in ids-movable for a,b in (pair,pair[::-1])))
            record.append(dict(stage=stage,q=qe,native_valid=result.get('native_valid'),failure=failure or None,
                               conclusion='TOOL_OR_PAYLOAD_POSE_BLOCKED' if blocked else 'PASS' if valid else 'NOT_CONCLUSIVE'))
            if blocked and attached is not None and self.payload_world_blocked(failure,box,world):
                raise TargetBlocked(self.target_blocked_message(failure,box,'终态预检'))
            if blocked:
                distance=failure.get('surface_distance_m')
                raise ValueError(f'ENDPOINT_TOOL_OR_PAYLOAD_BLOCKED: {stage} 终态 {pair[0]} ↔ {pair[1]}'+
                    (f' 间隙 {distance*1000:.2f} mm' if isinstance(distance,(int,float)) and distance>=0 else ' 相交')+
                    '；与逆解分支无关，跳过本候选的路径搜索')
            return valid
        try:
            if branches_override is None:
                branches,attempts=self.endpoint_ik(candidate['precontact_pose'],self.ik_seeds(q,solutions)+self.spread_seeds(),
                                                   folder,'approach-endpoint-ik',cancelled,q,client)
            else:branches,attempts=[list(b) for b in branches_override],[]
            if branches_override is None:
                # Upper-arm gate (user decision 2026-11-25): branches whose upper
                # arm leans more than the limit from vertical are never tried;
                # not for a top grip under top_grip_upper_arm_gate (recorded only).
                branches,entry=approach_upper_arm_gate(getattr(self,'site',None),self.posture_policy,candidate,branches,q)
                if entry is not None:
                    record.append(entry)
                    if entry['conclusion']=='GATE_APPLIED' and not branches and entry['removed']:
                        return dict(conclusion='NOT_CONCLUSIVE',reason='approach_UPPER_ARM_GATE_REJECTED_ALL_BRANCHES',record=record)
            if branches_override is None and posture.front_only(self.posture_policy):
                # arm_facing=FRONT_ONLY (user decision 2026-11-26, "取消掉朝后分支").
                branches,removed=posture.front_gate(self.posture_policy,branches,np.asarray(q,float))
                record.append(dict(stage='approach_arm_facing_gate',removed=removed,kept=len(branches),conclusion='GATE_APPLIED'))
                if not branches and removed:
                    return dict(conclusion='NOT_CONCLUSIVE',reason='approach_ARM_FACING_GATE_REJECTED_ALL_BRANCHES',record=record)
            if branches_override is None and posture.wrist_cluster(self.posture_policy)!='ANY':
                # wrist_cluster (2026-11-28): only the configured wrist cluster is tried.
                branches,removed=posture.wrist_gate(self.posture_policy,branches,np.asarray(q,float))
                record.append(dict(stage='approach_wrist_cluster_gate',cluster=posture.wrist_cluster(self.posture_policy),
                                   removed=removed,kept=len(branches),conclusion='GATE_APPLIED'))
                if not branches and removed:
                    return dict(conclusion='NOT_CONCLUSIVE',reason='approach_WRIST_CLUSTER_GATE_REJECTED_ALL_BRANCHES',record=record)
            if not branches:
                record.append(dict(stage='approach',ik=dict(seeds=len(attempts),solutions=0),conclusion='IK_NOT_FOUND_NOT_CONCLUSIVE'))
                return dict(conclusion='NOT_CONCLUSIVE',reason='approach_IK_NOT_FOUND',record=record)
            checked=branches[:IK_BRANCHES_CHECKED]
            # screen_approach_path (user decision 2026-11-25): an endpoint-clear
            # branch is chosen only once its approach joint line is clear too;
            # when no branch has a clear line the first endpoint-clear branch
            # is returned exactly as before (marked FAIL, never rejected).
            line=screen_policy(self.site) is not None;fallback=None
            for rank,qa in enumerate(checked):
                if not check('approach',qa,None,()):notes.append('approach_ARM_CONFIGURATION_REJECTED');continue
                contacts,_=self.endpoint_ik(candidate['tcp_pose'],[qa],folder,'contact-endpoint-ik'+label+('' if not notes else f'-b{len(notes)}'),cancelled,qa,client)
                if not contacts:
                    record.append(dict(stage='contact',ik='NATIVE_IK_FAILED',conclusion='IK_NOT_FOUND_NOT_CONCLUSIVE'));notes.append('contact_IK_NOT_FOUND');continue
                qc=contacts[0]
                if not check('contact',qc,None,()):notes.append('contact_ARM_CONFIGURATION_REJECTED');continue
                if not check('detach',qc,attachment,supports):notes.append('detach_ARM_CONFIGURATION_REJECTED');continue
                if line:
                    status=self.approach_line_check(q,qa,world,box,candidate,folder,
                                                    'approach-line'+label+('' if not notes else f'-b{len(notes)}'),cancelled,client)
                    record.append(dict(stage='approach_line',q=qa,**status))
                    via=None
                    if not status['clear'] and approach_via_enabled(self.site):
                        tag='approach-via'+label+('' if not notes else f'-b{len(notes)}')
                        keep=qa if approach_via_attitude(self.site)=='KEEP_TARGET_ATTITUDE' else None
                        lower,upper=self.limits.arrays()[:2]
                        vias=[('AT_TARGET','',back,v) for back,v in approach_vias(q,qa,lower,upper,keep_attitude_of=keep)]
                        if approach_via_wrist(self.site)=='AT_START_FIRST':
                            vias=[('AT_START','s',back,v) for back,v in approach_vias(q,qa,lower,upper,wrist_from=q)]+vias
                        if (landing_escape_needed(self.site,box,status) and
                                cycle_structure.returns_to_observation(getattr(self,'cycle_policy',None))):
                            # A previous landing blocks the direct sweep. Recompute
                            # the retreat from this start and this observation goal.
                            escape=np.asarray(q)+.72*(np.asarray(self.return_goal(q))-q)
                            vias.insert(0,('TOWARD_HOME','-escape',0.,escape.tolist()))
                        spread={}
                        for n,(wrist,mark,back,v) in enumerate(vias):
                            workers=(self.checkers() if wrist=='TOWARD_HOME' and branches_override is None
                                     and client is self.client and (self.site.get('layered_pick') or {}).get('parallel_landing_via')
                                     else [])
                            if len(workers)>=6:
                                first,second=self.landing_via_checks(q,v,qa,world,box,candidate,folder,
                                    f'{tag}{mark}-{back:g}',cancelled,workers)
                            elif (wrist!='TOWARD_HOME' and branches_override is None and client is self.client
                                    and (self.site.get('layered_pick') or {}).get('parallel_approach_vias')):
                                if n not in spread:
                                    spread.update(enumerate(self.approach_vias_checks(q,vias[n:],qa,world,box,candidate,folder,
                                        tag,cancelled,self.checkers()),n))
                                first,second=spread[n]
                            else:
                                first=self.approach_line_check(q,v,world,box,candidate,folder,f'{tag}{mark}-{back:g}-1',cancelled,client)
                                second=self.approach_line_check(v,qa,world,box,candidate,folder,f'{tag}{mark}-{back:g}-2',cancelled,client) if first['clear'] else None
                            clear=bool(first['clear'] and second and second['clear'])
                            record.append(dict(stage='approach_via',q=qa,via=v,arm_back_deg=back,via_wrist=wrist,first=first,second=second,
                                               conclusion='PASS' if clear else 'APPROACH_VIA_REJECTED'))
                            if clear:via=v;break
                    if (via is None and not status['clear'] and cycle_structure.returns_to_observation(getattr(self,'cycle_policy',None))):
                        # OBSERVATION_START_VIA (user decision 2026-12-02, manual starts are
                        # rough): a start that is not the observation arm may reach the
                        # approach end through it (the pose every later round starts from).
                        home=self.return_goal(q)
                        if np.max(np.abs(home-np.asarray(q,float)))>1e-6:
                            tag='approach-observation-via'+label+('' if not notes else f'-b{len(notes)}')
                            first=self.approach_line_check(q,home,world,box,candidate,folder,tag+'-1',cancelled,client)
                            second=self.approach_line_check(home,qa,world,box,candidate,folder,tag+'-2',cancelled,client) if first['clear'] else None
                            clear=bool(first['clear'] and second and second['clear'])
                            record.append(dict(stage='approach_observation_start_via',q=qa,via=home.tolist(),first=first,second=second,
                                               conclusion='PASS' if clear else 'APPROACH_VIA_REJECTED'))
                            if clear:via=home.tolist()
                    if via is not None:
                        if branches_override is None:solutions.append(qa)
                        return dict(conclusion='CLEAR',approach_q=qa,contact_q=qc,ik_branches=len(branches),approach_via=via,
                                    pending_branches=[list(b) for b in checked[rank+1:]],record=record,approach_path_screen='VIA_PASS')
                    if not status['clear']:
                        notes.append('approach_JOINT_LINE_REJECTED')
                        if fallback is None:fallback=(rank,qa,qc)
                        continue
                if (fallback is not None and branches_override is None and front_branch_first(self.site,self.posture_policy)
                        and not faces_front(self.posture_policy,qa,q) and faces_front(self.posture_policy,fallback[1],q)):
                    # front_branch_first: plan the blocked front-facing branch
                    # first; this reach-over branch stays pending behind it.
                    first,qf,qcf=fallback
                    record.append(dict(stage='front_branch_first',front_q=list(qf),reach_over_q=list(qa),
                                       conclusion='FRONT_BRANCH_PLANNED_BEFORE_LINE_CLEAR_REACH_OVER'))
                    return dict(conclusion='CLEAR',approach_q=qf,contact_q=qcf,ik_branches=len(branches),
                                pending_branches=[list(b) for b in checked[first+1:]],record=record,
                                approach_path_screen='FAIL',front_branch_first=True)
                if branches_override is None:solutions.append(qa)
                # Unchecked later branches (same order) stay available for a
                # fallback when this branch's approach path fails (2026-11-21).
                out=dict(conclusion='CLEAR',approach_q=qa,contact_q=qc,ik_branches=len(branches),
                         pending_branches=[list(b) for b in checked[rank+1:]],record=record)
                if line:out['approach_path_screen']='PASS'
                return out
            if fallback is not None:
                rank,qa,qc=fallback
                return dict(conclusion='CLEAR',approach_q=qa,contact_q=qc,ik_branches=len(branches),
                            pending_branches=[list(b) for b in checked[rank+1:]],record=record,approach_path_screen='FAIL')
            return dict(conclusion='NOT_CONCLUSIVE',reason=notes[-1] if notes else 'NO_CHECKED_BRANCH',ik_branches=len(branches),record=record)
        finally:self.write_evidence(folder/f'endpoint-precheck{label}.json',record,'endpoint-precheck.json',ensure_ascii=False)
    NEIGHBOR_LIP_CATEGORIES=('carton','confirmed_stack_support','adjacent_contact','neighbor_shadow','unresolved_carton_volume')
    NEIGHBOR_LIP_OBSERVED_M=.10
    def neighbor_lip_objects(self,world,box):
        """neighbor_lip_contact (user decision 2026-11-24): ids of neighbouring-
        carton objects the cups' flexible lips may touch, or None when off.
        Other cartons, support bodies, adjacent-contact objects, unresolved
        carton volumes / shadows, and observed returns within 10 cm of the
        target envelope; never the target, fixed objects or boundaries.
        With observed_support_basis (user decision 2026-11-25, "允许唇边碰下方
        箱") also the measured support under the target (observed_support).
        With cup_body_basis (user decision 2026-11-25, the cup is flexible from
        the lip to its connector) the whole cup body joins the lips."""
        setting=self.site.get('neighbor_lip_contact')
        if not setting or setting.get('mode')!='CUP_LIPS_MAY_TOUCH_NEIGHBOUR_CARTONS':return None
        categories=self.NEIGHBOR_LIP_CATEGORIES+(('observed_support',) if setting.get('observed_support_basis') else ())
        cache=getattr(self,'_neighbor_lip_cache',None)
        key=(id(world),box['id'],tuple(np.asarray(box['pose'],float).ravel()),tuple(box['size_m']))
        if cache is not None and cache[0]==key:return cache[1]
        from .geometry import corners_many
        E=np.asarray(box['pose'],float);half=np.asarray(box['size_m'],float)/2;ids=[]
        # The corners of all measured boxes at once (same rigid-transform checks and products, not one call per object).
        sized=[k for k,o in enumerate(world) if o['id']!=box['id'] and o.get('category')=='observed' and 'observed' not in categories
               and 'convex_mesh' not in o and 'size' in o]
        boxes_v=dict(zip(sized,corners_many([world[k]['pose'] for k in sized],[world[k]['size'] for k in sized]))) if sized else {}
        for k,o in enumerate(world):
            if o['id']==box['id']:continue
            category=o.get('category')
            if category in categories:ids.append(o['id']);continue
            if category!='observed':continue
            if 'convex_mesh' in o:v=transform(np.asarray(o.get('pose',np.eye(4).tolist()),float),o['convex_mesh']['vertices'])
            elif k in boxes_v:v=boxes_v[k]
            else:continue
            local=(np.asarray(v)-E[:3,3])@E[:3,:3]
            gap=np.maximum(np.maximum(local.min(0)-half,-half-local.max(0)),0.)
            if np.linalg.norm(gap)<=self.NEIGHBOR_LIP_OBSERVED_M:ids.append(o['id'])
        self._neighbor_lip_cache=(key,ids)
        return ids
    MAST_CONTACT_MODE='ROBOT_MAST_CONTACT_RECORD_ONLY'
    def mast_contact_setting(self):
        """mast_contact (user decision 2026-11-25, "所有与视觉桅杆的碰撞都只记录，不否决"):
        the policy when on, else None. The worker permits every moving robot
        link, the tool and the carried carton to touch every vision-mast solid
        (native capability mast_contact_record_only_v1); record_mast_contacts
        re-checks each sent path without it. Never a decision."""
        setting=(getattr(self,'site',{}) or {}).get('mast_contact')
        return setting if isinstance(setting,dict) and setting.get('mode')==self.MAST_CONTACT_MODE else None
    def record_mast_contacts(self,segment,folder,cancelled=None):
        """A segment's sent path checked again WITHOUT the mast permission (same
        scene, pairs, policy and audit otherwise), in parallel chunks: each
        chunk reports its first state closer than the required clearance, or
        PASS. A record only: it never changes the plan or its decision."""
        context=segment.get('context') or segment['evidence']['context']
        if 'mast_contact_record_only' not in context['clearance_policy']:return None
        record=segment.get('record') or segment['stage']
        diag=dict(context,clearance_policy={k:v for k,v in context['clearance_policy'].items() if k!='mast_contact_record_only'})
        started=time.monotonic()
        try:
            strip=lambda c:dict(c,clearance_policy={k:v for k,v in c['clearance_policy'].items() if k!='mast_contact_record_only'})
            parts=segment.get('audit_parts')
            parts=None if not parts else [dict(x,context=strip(x['context'])) for x in parts]
            audit,chunks=self.sent_check_chunks(dict(segment,context=diag,record=record+'-mast-record',audit_parts=parts),folder,
                                                max(1,min(len(self.checkers()),(len(segment['prepared']['collision_path'])-1)//CHECK_CHUNK_MIN_STATES)))
            parts=self.run_chunks(chunks,folder,120,cancelled,self.checkers())
            rows=[]
            for a,b,r in parts:
                f=r.get('path_failure') or r.get('failure')
                rows.append(dict(states=[a,b],result='PASS' if f is None and r.get('native_valid') and r.get('legacy_intersection_valid') else 'CONTACT_OR_CLEARANCE_SHORTFALL',
                                 first=None if f is None else dict(pair=f.get('pair'),surface_distance_m=f.get('surface_distance_m'),
                                     reason=f.get('reason'),state=a+int(f.get('edge',0)),fraction=f.get('fraction'),q_rad=f.get('q_rad'))))
            out=dict(policy=dict(self.mast_contact_setting()),status='RECORD_ONLY_NOT_A_DECISION',audit=audit,
                     scope='FIRST_STATE_PER_CHUNK_CLOSER_THAN_REQUIRED_CLEARANCE',chunks=rows,
                     any_contact=any(r['first'] is not None for r in rows),wall_s=time.monotonic()-started)
        except Exception as e:
            out=dict(policy=dict(self.mast_contact_setting()),status='RECORD_FAILED_NOT_A_DECISION',error=str(e)[:500],wall_s=time.monotonic()-started)
        self.write_evidence(folder/(record+'-mast-contact.json'),out,'mast-contact.json')
        return out
    LAYOUT_LIP_MODE='CUP_LIPS_MAY_TOUCH_SITE_LAYOUT_RECORD_ONLY'
    def layout_lip_setting(self):
        """layout_lip_contact (user decision 2026-12-17, option a "吸盘唇边对固定 layout 零件的间隙要求放宽"):
        {mode, basis} when on, else None. Cup lips (flexible) may touch site STEP layout parts in every stage;
        cup bodies, the tool, the robot and the payload keep every rule. Record only."""
        setting=(getattr(self,'site',{}) or {}).get('layout_lip_contact')
        if setting is None:return None
        if (not isinstance(setting,dict) or set(setting)!={'mode','basis'} or setting['mode']!=self.LAYOUT_LIP_MODE
                or not isinstance(setting['basis'],str) or not setting['basis'].strip()):
            raise ValueError('LAYOUT_LIP_CONTACT_INVALID: {mode: '+self.LAYOUT_LIP_MODE+', basis}')
        return setting
    ALLOWED_PAIRS_NATIVE_MODE='NATIVE_FROM_SPEC'
    def allowed_pairs_native(self):
        """allowed_pairs_derivation (user decision 2026-12-17 "按此方案做", on "只推导一次"): with
        {mode: NATIVE_FROM_SPEC, basis} the requests carry no allowed_pairs (allowed_pairs_source
        NATIVE_FROM_SPEC); the native worker derives them once from single_carton_contact, world and
        attachment by its unchanged rules (native allowed_pairs_native_v1). Absent = unchanged."""
        setting=(getattr(self,'site',{}) or {}).get('allowed_pairs_derivation')
        if setting is None:return False
        if (not isinstance(setting,dict) or set(setting)!={'mode','basis'} or setting['mode']!=self.ALLOWED_PAIRS_NATIVE_MODE
                or not isinstance(setting['basis'],str) or not setting['basis'].strip()):
            raise ValueError('ALLOWED_PAIRS_DERIVATION_INVALID: {mode: '+self.ALLOWED_PAIRS_NATIVE_MODE+', basis}')
        return True
    SEARCH_LAYOUT_RESERVE_MODE='APPROACH_SEARCH_KEEPS_MORE_FROM_SITE_LAYOUT'
    def approach_search_reserve_setting(self):
        """approach_search_layout_reserve (user decision 2026-12-17 "选 a", job 9803857e: OMPL approaches 1.492-1.498 mm
        from left side panel layout_part_072 were refused by the 1.5 mm sent-path audit until the 90 s deadline):
        {mode: APPROACH_SEARCH_KEEPS_MORE_FROM_SITE_LAYOUT, reserve_m (0, 0.002], basis} or None. In the approach stage
        the native search (Pilz / OMPL states, phase "search") keeps the pair limit + reserve_m from every site STEP
        layout object; the sent-path audit (phase "output") keeps the limit unchanged. Native search_object_reserve_v1."""
        s=(getattr(self,'site',{}) or {}).get('approach_search_layout_reserve')
        if s is None:return None
        r=s.get('reserve_m') if isinstance(s,dict) else None
        if (not isinstance(s,dict) or set(s)!={'mode','reserve_m','basis'} or s['mode']!=self.SEARCH_LAYOUT_RESERVE_MODE
                or type(r) not in (int,float) or not np.isfinite(r) or not 0<r<=.002 or not isinstance(s['basis'],str) or not s['basis'].strip()):
            raise ValueError('APPROACH_SEARCH_LAYOUT_RESERVE_INVALID: {mode: '+self.SEARCH_LAYOUT_RESERVE_MODE+', reserve_m (0, 0.002], basis}')
        return dict(s,reserve_m=float(r))
    def record_layout_lip_contacts(self,segment,folder,cancelled=None):
        """A segment's sent path checked again WITHOUT the layout-lip permission (its pairs and spec key removed
        from the segment's and its audit parts' contexts), in parallel chunks. A record only."""
        def strip(c):
            spec=c['single_carton_contact']
            if 'layout_lip_contact' not in spec:return c
            ids=set(spec['layout_lip_contact']['object_ids'])
            out=dict(c,single_carton_contact={k:v for k,v in spec.items() if k!='layout_lip_contact'})
            if 'allowed_pairs' in c:out['allowed_pairs']=[p for p in c['allowed_pairs'] if p[0] not in ids]
            return out
        context=segment.get('context') or segment['evidence']['context']
        parts=segment.get('audit_parts')
        if 'layout_lip_contact' not in context['single_carton_contact'] and not any(
                'layout_lip_contact' in x['context']['single_carton_contact'] for x in parts or []):return None
        record=segment.get('record') or segment['stage']
        started=time.monotonic()
        try:
            parts=None if not parts else [dict(x,context=strip(x['context'])) for x in parts]
            audit,chunks=self.sent_check_chunks(dict(segment,context=strip(context),record=record+'-layout-lip-record',audit_parts=parts),folder,
                                                max(1,min(len(self.checkers()),(len(segment['prepared']['collision_path'])-1)//CHECK_CHUNK_MIN_STATES)))
            done=self.run_chunks(chunks,folder,120,cancelled,self.checkers())
            rows=[]
            for a,b,r in done:
                f=r.get('path_failure') or r.get('failure')
                rows.append(dict(states=[a,b],result='PASS' if f is None and r.get('native_valid') and r.get('legacy_intersection_valid') else 'CONTACT_OR_CLEARANCE_SHORTFALL',
                                 first=None if f is None else dict(pair=f.get('pair'),surface_distance_m=f.get('surface_distance_m'),
                                     reason=f.get('reason'),state=a+int(f.get('edge',0)),fraction=f.get('fraction'),q_rad=f.get('q_rad'))))
            out=dict(policy=dict(self.layout_lip_setting()),status='RECORD_ONLY_NOT_A_DECISION',audit=audit,
                     scope='FIRST_STATE_PER_CHUNK_CLOSER_THAN_REQUIRED_CLEARANCE',chunks=rows,
                     any_contact=any(r['first'] is not None for r in rows),wall_s=time.monotonic()-started)
        except Exception as e:
            out=dict(policy=dict(self.layout_lip_setting()),status='RECORD_FAILED_NOT_A_DECISION',error=str(e)[:500],wall_s=time.monotonic()-started)
        self.write_evidence(folder/(record+'-layout-lip-contact.json'),out,'layout-lip-contact.json')
        return out
    PAYLOAD_SUPPORT_MODE='PAYLOAD_SUPPORT_CONTACT_RECORD_ONLY'
    def payload_support_setting(self):
        """payload_support_contact (user decision 2026-12-07 "与支撑体的碰撞，只记录，不否决", scope
        "只限被抓的箱子"): the policy when on, else None. In every loaded stage the carried carton may
        touch or pass through the support bodies (payload_support_ids): those pairs are allowed and
        their support-plane rule is left out of the request; record_payload_support_contacts checks
        each loaded sent path again with the unchanged rules. Robot, tool and cups keep every rule."""
        setting=(getattr(self,'site',{}) or {}).get('payload_support_contact')
        return setting if isinstance(setting,dict) and setting.get('mode')==self.PAYLOAD_SUPPORT_MODE else None
    def payload_support_ids(self,world,box):
        """Support bodies under payload_support_contact: every confirmed stack support and observed
        support body, the unresolved rest-overlap pieces, and the target's own detach supports except
        a measured touching neighbour's adjacent-contact plane (a neighbour carton, not a support)."""
        key=(id(world),len(world),box['id'],tuple(np.asarray(box['pose'],float).ravel()),tuple(box['size_m']))
        cache=getattr(self,'_payload_support_cache',None)
        if cache is not None and cache[0]==key:return cache[1]
        from .rest_overlap import RULE as REST_OVERLAP_RULE
        ids=[o['id'] for o in world if o['id']!=box['id'] and
             (o.get('category') in ('confirmed_stack_support','observed_support') or o.get('rule')==REST_OVERLAP_RULE)]
        try:own=self.detach_supports(world,box)
        except ValueError:own=[]
        by_id={o['id']:o for o in world}
        for s in own:
            if s.get('kind')=='ADJACENT_CONTACT' and by_id.get(s['id'],{}).get('rule')!=REST_OVERLAP_RULE:continue
            # Only the support bodies the worker accepts (payload_support_record_only_v1: confirmed stack
            # support, observed support, rest-overlap piece). Another own support (an object whose top met
            # the bottom, own_support_binding off) keeps its support-plane rule in "supports" (field jobs
            # 78431916 / 7fddb62b 2026-12-08: an observed return refused the whole request
            # SINGLE_CARTON_PAYLOAD_SUPPORT_OBJECT_INVALID).
            o=by_id.get(s['id'],{})
            if not (o.get('category') in ('confirmed_stack_support','observed_support') or o.get('rule')==REST_OVERLAP_RULE):continue
            if s['id'] not in ids:ids.append(s['id'])
        self._payload_support_cache=(key,ids)
        return ids
    @staticmethod
    def without_payload_support_permission(context):
        """The same request with the unchanged support rules (record re-check)."""
        r=(context or {}).get('payload_support_record_only')
        if r is None:return context
        spec={k:v for k,v in context['single_carton_contact'].items() if k!='payload_support_record_only'}
        spec['supports']=[dict(s) for s in r['original_supports']]
        out=dict(context,single_carton_contact=spec)
        if 'allowed_pairs' in context:
            s0,n=r['pairs_start'],r['kept']+len(r['object_ids']);pairs=context['allowed_pairs']
            out['allowed_pairs']=pairs[:s0]+[[spec['target_id'],s['id']] for s in r['original_supports']]+pairs[s0+n:]
        out.pop('payload_support_record_only',None)
        return out
    @staticmethod
    def loaded_record_rows(parts):
        """Rows of a loaded segment's record re-check, one per chunk: the chunk's own first state the unchanged rules
        reject (``first``), or PASS. Every chunk request starts from the segment start and the worker checks that start
        state first (its ``failure`` when ``path_failure`` is None): a start in contact is the segment's state 0, kept
        once as ``start_state`` and never attributed to a later chunk's first state (record content only)."""
        rows=[]
        for a,b,r in parts:
            own=r.get('path_failure');start=r.get('failure') if own is None else None
            clean=own is None and (start is not None or (r.get('native_valid') and r.get('legacy_intersection_valid')))
            rows.append(dict(states=[a,b],result='PASS' if clean else 'CONTACT_OR_CLEARANCE_SHORTFALL',
                             first=None if own is None and start is None or own is None and a>0 else
                             (lambda f,state:dict(pair=f.get('pair'),support=f.get('support'),surface_distance_m=f.get('surface_distance_m'),
                                                  reason=f.get('reason'),state=state,fraction=f.get('fraction'),q_rad=f.get('q_rad')))(
                                 own if own is not None else start,a+int((own or {}).get('edge',0))),
                             **({} if start is None else dict(start_state=dict(pair=start.get('pair'),reason=start.get('reason'),
                                                                               surface_distance_m=start.get('surface_distance_m'))))))
        return rows
    def record_payload_support_contacts(self,segment,folder,cancelled=None):
        """A loaded segment's sent path checked again WITH the unchanged support rules (pair
        clearance and support plane), in parallel chunks: each chunk reports its first state that
        the unchanged rules reject, or PASS. A record only: it never changes the plan or its decision."""
        context=segment.get('context') or segment['evidence']['context']
        # A detach_transfer segment is re-checked part by part like its own audit (detach part
        # with the detach rules, the rest with the transfer rules): sent_check keeps the parts'
        # contexts for this record (record_audit_parts) when it drops audit_parts.
        parts=segment.get('audit_parts') or segment.get('record_audit_parts')
        if 'payload_support_record_only' not in context and not any('payload_support_record_only' in (x.get('context') or {}) for x in parts or []):
            return None
        record=segment.get('record') or segment['stage']
        strip=self.without_payload_support_permission
        started=time.monotonic()
        try:
            parts=None if not parts else [dict(x,context=strip(x['context'])) for x in parts]
            audit,chunks=self.sent_check_chunks(dict(segment,context=strip(context),record=record+'-payload-support-record',audit_parts=parts),folder,
                                                max(1,min(len(self.checkers()),(len(segment['prepared']['collision_path'])-1)//CHECK_CHUNK_MIN_STATES)))
            parts=self.run_chunks(chunks,folder,120,cancelled,self.checkers())
            rows=self.loaded_record_rows(parts)
            out=dict(policy=dict(self.payload_support_setting() or {}),status='RECORD_ONLY_NOT_A_DECISION',audit=audit,
                     scope='FIRST_STATE_PER_CHUNK_REJECTED_BY_THE_UNCHANGED_SUPPORT_RULES',chunks=rows,
                     any_contact=any(r['first'] is not None for r in rows),wall_s=time.monotonic()-started)
        except Exception as e:
            out=dict(policy=dict(self.payload_support_setting() or {}),status='RECORD_FAILED_NOT_A_DECISION',error=str(e)[:500],wall_s=time.monotonic()-started)
        self.write_evidence(folder/(record+'-payload-support-contact.json'),out,'payload-support-contact.json')
        return out
    def payload_neighbour_setting(self):
        """payload_neighbour_contact (user decision 2026-12-10 "脱垛段允许被抓箱与其临箱接触"): the policy when on,
        else None (payload_neighbour.py)."""
        from .payload_neighbour import policy
        return policy(getattr(self,'site',None))
    def payload_neighbour_objects(self,world,box):
        """[(id, category, gap_m)] of the target's neighbouring cartons under payload_neighbour_contact (objects of the
        neighbour categories within reach_m of its envelope at rest), without its own supports and support bodies."""
        from .payload_neighbour import neighbours
        key=(id(world),len(world),box['id'],tuple(np.asarray(box['pose'],float).ravel()),tuple(box['size_m']))
        cache=getattr(self,'_payload_neighbour_cache',None)
        if cache is not None and cache[0]==key:return cache[1]
        try:own={s['id'] for s in self.detach_supports(world,box)}
        except ValueError:own=set()
        if self.payload_support_setting() is not None:own|=set(self.payload_support_ids(world,box))
        out=neighbours(world,box,self.payload_neighbour_setting(),own)
        self._payload_neighbour_cache=(key,out)
        return out
    def record_payload_neighbour_contacts(self,segment,folder,cancelled=None):
        """A detach sent path (or the detach part of a detach_transfer segment) checked again WITHOUT the neighbour
        permission (unchanged rules), in parallel chunks: each chunk reports its first state that the unchanged rules
        reject, or PASS. A record only: it never changes the plan or its decision."""
        from .payload_neighbour import RECORD_KEY,without_permission
        context=segment.get('context') or segment['evidence']['context']
        parts=segment.get('audit_parts') or segment.get('record_audit_parts')
        if RECORD_KEY not in context and not any(RECORD_KEY in (x.get('context') or {}) for x in parts or []):return None
        record=segment.get('record') or segment['stage']
        started=time.monotonic()
        try:
            parts=None if not parts else [dict(x,context=without_permission(x['context'])) for x in parts]
            audit,chunks=self.sent_check_chunks(dict(segment,context=without_permission(context),record=record+'-payload-neighbour-record',audit_parts=parts),folder,
                                                max(1,min(len(self.checkers()),(len(segment['prepared']['collision_path'])-1)//CHECK_CHUNK_MIN_STATES)))
            parts=self.run_chunks(chunks,folder,120,cancelled,self.checkers())
            rows=self.loaded_record_rows(parts)
            named=sorted({i for c in [context]+[x['context'] for x in segment.get('audit_parts') or segment.get('record_audit_parts') or []]
                          for i in ((c or {}).get(RECORD_KEY) or {}).get('object_ids') or []})
            out=dict(policy=dict(self.payload_neighbour_setting() or {}),status='RECORD_ONLY_NOT_A_DECISION',audit=audit,neighbour_ids=named,
                     scope='FIRST_STATE_PER_CHUNK_REJECTED_WITHOUT_THE_NEIGHBOUR_PERMISSION',chunks=rows,
                     any_contact=any(r['first'] is not None for r in rows),wall_s=time.monotonic()-started)
        except Exception as e:
            out=dict(policy=dict(self.payload_neighbour_setting() or {}),status='RECORD_FAILED_NOT_A_DECISION',error=str(e)[:500],wall_s=time.monotonic()-started)
        self.write_evidence(folder/(record+'-payload-neighbour-contact.json'),out,'payload-neighbour-contact.json')
        return out
    def record_runner(self,kind):
        return {'target_cup_approach_contact':self.record_target_cup_contacts,'mast_contact':self.record_mast_contacts,
                'payload_support_contact':self.record_payload_support_contacts,
                'payload_neighbour_contact':self.record_payload_neighbour_contacts,
                'layout_lip_contact':self.record_layout_lip_contacts}[kind]
    TARGET_CUP_MODE='CUPS_MAY_TOUCH_TARGET_DURING_APPROACH_RECORD_ONLY'
    def target_cup_setting(self):
        setting=(getattr(self,'site',{}) or {}).get('target_cup_approach_contact')
        return setting if isinstance(setting,dict) and setting.get('mode')==self.TARGET_CUP_MODE else None
    def target_cup_links(self,stage):
        """target_cup_approach_contact (user decision 2026-11-25, "吸盘是柔性的，所以
        只记录，不拒绝"): in the approach stage every connected cup lip, and its
        cup body when the geometry names cup bodies, may touch the target
        envelope; the contacts are recorded (record_target_cup_contacts), never
        a rejection. Connectors, plates, tool and robot keep every rule."""
        if stage!='approach' or self.target_cup_setting() is None:return []
        connected=self.contact_geometry['connected_cup_ids']
        cups=[self.contact_geometry['terminal_band_by_contour'][i] for i in connected]
        if 'cup_body_by_contour' in self.contact_geometry:
            cups+=[self.contact_geometry['cup_body_by_contour'][i] for i in connected]
        return cups
    def record_target_cup_contacts(self,segment,folder,cancelled=None):
        """The approach sent path checked again WITHOUT the target-cup permission
        (same scene, policy and audit otherwise), in parallel chunks: each chunk
        reports its first state closer than the required clearance, or PASS.
        A record only: it never changes the plan or its decision."""
        context=segment.get('context') or segment['evidence']['context'];spec=context['single_carton_contact']
        if 'target_cup_approach_contact' not in spec:return None
        record=segment.get('record') or segment['stage']
        target=spec['target_id'];cups=set(self.target_cup_links('approach'))
        diag=dict(context,single_carton_contact={k:v for k,v in spec.items() if k!='target_cup_approach_contact'})
        if 'allowed_pairs' in context:diag['allowed_pairs']=[p for p in context['allowed_pairs'] if not (p[0]==target and p[1] in cups)]
        started=time.monotonic()
        try:
            audit,chunks=self.sent_check_chunks(dict(segment,context=diag,record=record+'-target-cup-record',audit_parts=None),folder,
                                                max(1,min(len(self.checkers()),(len(segment['prepared']['collision_path'])-1)//CHECK_CHUNK_MIN_STATES)))
            parts=self.run_chunks(chunks,folder,120,cancelled,self.checkers())
            rows=[]
            for a,b,r in parts:
                f=r.get('path_failure') or r.get('failure')
                rows.append(dict(states=[a,b],result='PASS' if f is None and r.get('native_valid') and r.get('legacy_intersection_valid') else 'CONTACT_OR_CLEARANCE_SHORTFALL',
                                 first=None if f is None else dict(pair=f.get('pair'),surface_distance_m=f.get('surface_distance_m'),
                                     reason=f.get('reason'),state=a+int(f.get('edge',0)),fraction=f.get('fraction'),q_rad=f.get('q_rad'))))
            out=dict(policy=dict(self.target_cup_setting()),status='RECORD_ONLY_NOT_A_DECISION',audit=audit,
                     scope='FIRST_STATE_PER_CHUNK_CLOSER_THAN_REQUIRED_CLEARANCE',chunks=rows,
                     any_contact=any(r['first'] is not None for r in rows),wall_s=time.monotonic()-started)
        except Exception as e:
            out=dict(policy=dict(self.target_cup_setting()),status='RECORD_FAILED_NOT_A_DECISION',error=str(e)[:500],wall_s=time.monotonic()-started)
        self.write_evidence(folder/(record+'-target-cup-contact.json'),out,'target-cup-contact.json')
        return out
    def landing_cleared_by_operator(self):
        return ((getattr(self,'site',None) or {}).get('layered_pick') or {}).get('landing_cleared_by_operator')
    def drop_stages(self):
        if self.landing_cleared_by_operator():
            return ()   # user 2026-12-22: a person empties the landing place; every other obstacle stays
        if getattr(self,'conditional_layer_detach',False):
            return ('approach','contact')
        return PRE_GATE_STAGES
    def context(self,q,world,box,candidate,stage,attachment=None,supports=()):
        drop=self.drop_obstacle
        if drop is not None and stage in self.drop_stages():world=list(world)+[drop['object']]
        # The withdraw LIN off a released carton (START_RELEASE_SEPARATE) is the
        # contact stage reversed and keeps exactly its permissions and guards.
        loaded=attachment is not None;contact=stage in ('contact','withdraw')
        contact_ids=candidate['target_lip_contact_ids']
        lips=[self.contact_geometry['terminal_band_by_contour'][i] for i in contact_ids]
        pairs=[['base_link','robot_mount_plate']]
        if contact or loaded:pairs += [[box['id'],lip] for lip in lips]
        support_record=None
        neighbour_setting=self.payload_neighbour_setting() if loaded and stage=='detach' else None
        adjacent_supports=[];pairs_start=len(pairs)
        if neighbour_setting is not None and neighbour_setting['reach_m'] is None:
            # NO_LIMIT (user decision 2026-12-23 "外拉时允许与邻箱接触，不再设置条件与阈值"): the planes toward the
            # neighbours are no detach rule; their pieces are allowed neighbours below (detach_supports lists them first).
            adjacent_supports=[s for s in supports if s.get('kind')=='ADJACENT_CONTACT']
            supports=[s for s in supports if s.get('kind')!='ADJACENT_CONTACT']
        if loaded and self.payload_support_setting() is not None:
            # payload_support_contact RECORD_ONLY (user decision 2026-12-07): the carried carton
            # vs every support body is allowed (the worker adds these pairs after the supports,
            # native capability payload_support_record_only_v1) and has no support-plane rule in
            # this request; the original supports and pair position are kept for the record re-check.
            ids=self.payload_support_ids(world,box);idset=set(ids)
            kept=[s for s in supports if s['id'] not in idset]
            first=[s['id'] for s in supports if s['id'] in idset]
            object_ids=first+[i for i in ids if i not in set(first)]
            support_record=dict(basis=self.payload_support_setting()['basis'],object_ids=object_ids,
                                original_supports=[dict(s) for s in supports],pairs_start=len(pairs),kept=len(kept))
            pairs += [[box['id'],s['id']] for s in kept]+[[box['id'],i] for i in object_ids]
            supports=kept
        else:pairs += [[box['id'],s['id']] for s in supports]
        neighbour_record=None
        if neighbour_setting is not None:
            # payload_neighbour_contact (user decision 2026-12-10 "脱垛段允许被抓箱与其临箱接触"): in the detach the
            # carried carton vs every neighbouring carton is allowed (the worker adds these pairs after the payload
            # support pairs, native capability payload_neighbour_record_only_v1); the record re-check drops them.
            named={s['id'] for s in supports}|set((support_record or {}).get('object_ids') or [])
            ids=[s['id'] for s in adjacent_supports if s['id'] not in named]
            ids+=[i for i,_,_ in self.payload_neighbour_objects(world,box) if i not in named and i not in set(ids)]
            if ids:
                setting=neighbour_setting
                neighbour_record=dict(basis=setting['basis'],object_ids=ids,reach_m=setting['reach_m'])
                if adjacent_supports:neighbour_record.update(adjacent_supports=[dict(s) for s in adjacent_supports],pairs_start=pairs_start)
                pairs += [[box['id'],i] for i in ids]
        native_pairs=self.allowed_pairs_native()
        neighbor_lips=self.neighbor_lip_objects(world,box)
        if neighbor_lips is not None and not native_pairs:
            connected=self.contact_geometry['connected_cup_ids']
            all_lips=[self.contact_geometry['terminal_band_by_contour'][i] for i in connected]
            # cup_body_basis: per object all lips, then every connected cup body.
            if 'cup_body_by_contour' in self.contact_geometry:
                all_lips+=[self.contact_geometry['cup_body_by_contour'][i] for i in connected]
            pairs += [[oid,lip] for oid in neighbor_lips for lip in all_lips]
        target_cups=self.target_cup_links(stage)
        pairs += [[box['id'],cup] for cup in target_cups]
        layout_lip=None
        if self.layout_lip_setting() is not None:
            # layout_lip_contact (user decision 2026-12-17 option a): every connected cup's terminal lip may touch
            # every site STEP layout object (native layout_lip_contact_record_only_v1, pairs after the target-cup
            # pairs); record_layout_lip_contacts re-checks the sent paths without it.
            ids=[o['id'] for o in world if o.get('category')=='site_layout_cad' and o['id']!=box['id']]
            if ids:
                all_lips=[self.contact_geometry['terminal_band_by_contour'][i] for i in self.contact_geometry['connected_cup_ids']]
                layout_lip=dict(basis=self.layout_lip_setting()['basis'],object_ids=ids)
                if not native_pairs:pairs += [[oid,lip] for oid in ids for lip in all_lips]
        attached=None if not loaded else dict(id=box['id'],size=box['size_m'],pose=attachment.tolist(),touch_links=lips)
        policy=dict(self.clearance,stage=stage,target_id=box['id'],payload_id=box['id'] if loaded else '')
        if self.mast_contact_setting():policy['mast_contact_record_only']=dict(basis=self.mast_contact_setting()['basis'])
        # compact_requests (2026-11-22): the native policy reads only these face
        # and measured-box fields; the observed support points and the rest
        # stay in the plan's target/candidate records, not in every request.
        compact=bool(self.site.get('compact_requests'))
        face=candidate['face'] if not compact else {k:candidate['face'][k] for k in FACE_REQUEST_FIELDS}
        geometry=dict(geometry_ref=self.contact_geometry_digest) if self.site.get('process_geometry_ref') else dict(geometry=self.contact_geometry)
        spec=dict(**geometry,target_id=box['id'],size_m=box['size_m'],target_pose=box['pose'],
                  face=face,active_ids=candidate['active_ids'],target_lip_contact_ids=contact_ids,
                  allow_contact=contact,supports=list(supports))
        if support_record is not None:
            spec['payload_support_record_only']=dict(basis=support_record['basis'],object_ids=list(support_record['object_ids']))
        if neighbour_record is not None:
            spec['payload_neighbour_record_only']=dict(basis=neighbour_record['basis'],object_ids=list(neighbour_record['object_ids']))
            if 'lift_layout_basis' in neighbour_setting:
                spec['payload_neighbour_record_only']['lift_layout_basis']=neighbour_setting['lift_layout_basis']
        if box.get('uncertainty'):spec['geometry_uncertainty']=box['uncertainty']
        if neighbor_lips is not None:
            spec['neighbor_lip_contact']=dict(object_ids=neighbor_lips,basis=self.site['neighbor_lip_contact']['basis'])
            if self.site['neighbor_lip_contact'].get('observed_support_basis'):
                spec['neighbor_lip_contact']['observed_support_basis']=self.site['neighbor_lip_contact']['observed_support_basis']
            if self.site['neighbor_lip_contact'].get('cup_body_basis'):
                spec['neighbor_lip_contact']['cup_body_basis']=self.site['neighbor_lip_contact']['cup_body_basis']
        if target_cups:spec['target_cup_approach_contact']=dict(basis=self.site['target_cup_approach_contact']['basis'])
        if layout_lip is not None:spec['layout_lip_contact']=layout_lip
        measured=box.get('quality') or {}
        if not box.get('observed_side_geometry') and measured.get('observed_side_envelope_source')=='ALL_ACCEPTED_SIDE_PLANE_SAMPLES_NO_SIZE_PRIOR':
            spec['observed_side_envelope']=dict(source=measured['observed_side_envelope_source'],
                front_dimensions_m=measured['front_face_and_depth_dimensions_m'],
                expansion_m=measured['observed_side_envelope_expansion_m'])
        if box.get('measured_box'):
            spec['measured_box']=box['measured_box'] if not compact else {k:box['measured_box'][k] for k in ('pose','size_m')}
        if self.enabled('scene_handles') and world is self.scene_world:
            # The task's world was hashed once when its scene was registered.
            fingerprint=self.scene_fingerprint
        else:
            with timing.span('context.digest_world',stage=stage,objects=len(world)):fingerprint=digest(world)
        context=dict(identity=self.init['identity'],q_start=list(q),start_velocity=[0.]*6,path_constraints=[],
            scene_fingerprint=fingerprint,world=world,allowed_pairs=pairs,attachment=attached,clearance_policy=policy,
            single_carton_contact=spec,stage=stage,planning_only=False,seed=6518)
        if native_pairs:
            # allowed_pairs_derivation NATIVE_FROM_SPEC: no list in the request; the worker derives it from spec.
            del context['allowed_pairs'];context['allowed_pairs_source']=self.ALLOWED_PAIRS_NATIVE_MODE
        if self.site.get('site'):context['site_workspace_bounds_m']=self.site['site']['workspace_bounds_m']
        if self.site.get('collision_check_mode')=='TWO_LEVEL':context['collision_check_mode']='TWO_LEVEL'
        # workspace_pair_cache (2026-11-23): the worker may reuse this task's filtered
        # pair list for an identical scene / allowed pairs / attachment / policy.
        if self.site.get('workspace_pair_cache'):context['workspace_pair_cache']=True
        reserve=self.approach_search_reserve_setting()
        if reserve is not None and stage=='approach':
            ids=[o['id'] for o in world if o.get('category')=='site_layout_cad' and o['id']!=box['id']]
            if ids:context['search_object_reserve']=dict(reserve_m=reserve['reserve_m'],object_ids=ids,basis=reserve['basis'])
        if support_record is not None:context['payload_support_record_only']=support_record
        if neighbour_record is not None:context['payload_neighbour_record_only']=neighbour_record
        return context
    # -- step 4: evidence writer and scene handles --------------------------------------
    def write_evidence(self,path,value,name,**options):
        """A finished record: through the async writer when enabled, else written now."""
        if self.evidence is None:return timing.write_json(path,value,name,**options)
        self.evidence.write_json(path,value,name,**options)
    def register_scene(self,world,folder,name='native-scene.json'):
        """Hash the task's world once and record it; workers get it uploaded on first use."""
        with timing.span('context.digest_world',stage='register_scene',objects=len(world)):fingerprint=digest(world)
        with self.scene_lock:self.scene_world,self.scene_fingerprint,self.scene_handles=world,fingerprint,{}
        timing.write_json(folder/name,dict(scene_fingerprint=fingerprint,world=world,
            scope='ONE_UPLOAD_PER_WORKER_PER_TASK_REQUESTS_CARRY_THE_HANDLE'),name)
        return fingerprint
    def target_world(self,shared,box,boxes,scene,folder):
        """The world searched for ``box``: ``shared`` unless a measured neighbour
        touches one of its adjacent-contact planes (adjacent_contact.
        measured_neighbour_world) or its lower also carries another measured
        upper (stack_support.shared_lower_world); user decisions 2026-11-26. A differing world is
        registered as this task's scene before the search (scene_handles), and
        the shared one again for the next target that needs no change."""
        adjacent=(scene or {}).get('adjacent_contact') or {}
        planes=adjacent.get('planes') if adjacent.get('policy') else None
        world=shared;neighbour=[];lower=[]
        # grip_face_policy other_face (bug fix 2026-12-17, job 0869155c): the other face's rebinding is a different
        # envelope of the same carton (front-bound 0.168 x 0.158 x 0.219 m vs top-bound 0.232 x 0.158 x 0.168 m); this
        # target's world carries that envelope in place of the preferred one (the native worker requires the target
        # object to equal the request's target; it refused SINGLE_CARTON_TARGET_WORLD_MISMATCH and the task ended).
        mine=[o for o in world if o.get('id')==box['id']]
        if mine and (mine[0].get('pose')!=box['pose'] or mine[0].get('size')!=box['size_m']):
            world=[dict(o,pose=box['pose'],size=box['size_m']) if o.get('id')==box['id'] else o for o in world]
        if planes:
            from .adjacent_contact import measured_neighbour_world
            world,neighbour=measured_neighbour_world(world,box,boxes,planes,adjacent['policy'])
        # A lower carrying several measured uppers (user decision 2026-11-26).
        from .stack_support import shared_lower_world
        # Batch predicted scene (user decision 2026-12-05 "可以，按共用下层箱裁"):
        # the cartons taken earlier in the batch stay other uppers of their
        # lower for this rule; a single-frame scene has no batch_taken_boxes.
        taken=list((scene or {}).get('batch_taken_boxes') or ())
        world,lower=shared_lower_world(world,box,list(boxes)+taken,planes,adjacent.get('policy'))
        if taken:
            from .batch import TAKEN_SHARED_LOWER_BASIS
            ids={b['id'] for b in taken}
            lower=[dict(r,bound_to_taken_carton=True,batch_basis=TAKEN_SHARED_LOWER_BASIS) if r['bound_to'] in ids else r
                   for r in lower]
        # Unresolved volumes at the target's rest pose (user decision
        # 2026-11-26 "重叠部分都忽略"): the overlap is ignored, the rest is
        # bound to the target's faces as payload-only detach contacts.
        from .rest_overlap import target_world as rest_overlap_world,policy as rest_overlap_policy
        setting=rest_overlap_policy((self.site or {}).get('geometry'));overlap=[]
        if setting is not None:
            keep={s['id'] for s in self.detach_supports(world,box)}
            from .stack_support import support_front_policy
            front=support_front_policy((self.site or {}).get('geometry'))
            # payload_neighbour_contact on: a piece over the target cut from another carton's adjacent-contact piece
            # stays that neighbour (rest_overlap.target_world neighbour_pieces; field job 3e664f7c, 2026-12-14).
            extra={} if self.payload_neighbour_setting() is None else dict(neighbour_pieces=True)
            world,overlap=(rest_overlap_world(world,box,setting,keep_ids=keep,**extra) if front is None else
                           rest_overlap_world(world,box,setting,keep_ids=keep,front_setting=front,**extra))
        if neighbour or lower or overlap:
            self.write_evidence(folder/(box['id']+'-target-world.json'),
                dict(target=box['id'],basis='User decisions 2026-11-26 "按此扩展，现在实现" (measured touching neighbour), '
                     '"按此实现" (shared lower carton) and "重叠部分都忽略" (unresolved rest overlap)',
                     measured_neighbour_adjacent=neighbour,shared_lower_support=lower,unresolved_rest_overlap=overlap,
                     world_digest=digest(world)),'target-world.json',ensure_ascii=False)
        if self.enabled('scene_handles') and self.scene_world is not world:
            self.register_scene(world,folder,'native-scene.json' if world is shared else 'native-scene-'+box['id']+'.json')
        return world
    def scene_handle(self,client,folder,cancelled=None):
        """This worker's handle for the task scene, uploading it once (thread safe per worker)."""
        client=getattr(client,'target',client)  # a replay client (planning_module NATIVE) uses its worker's handle
        key=id(client)
        with self.scene_lock:
            entry=self.scene_handles.get(key)
            if entry is None:entry=self.scene_handles[key]=dict(lock=threading.Lock(),handle=None)
        with entry['lock']:
            if entry['handle'] is None:
                upload=dict(op='sc_scene_upload',identity=self.init['identity'],world=self.scene_upload_world(),
                            scene_fingerprint=self.scene_fingerprint,**(compact_context.FIELDS if compact_context.enabled(getattr(self,'site',None)) else {}))
                started=time.monotonic()
                kwargs=dict(timeout=120,cancelled=cancelled)
                if self.deadline is not None:
                    left=self.native_left()
                    if left<=0:raise PlanningBudgetExhausted('BEFORE_DISPATCH','sc_scene_upload')
                    upload.update(request_budget_s=left);kwargs['timeout']=left+DEADLINE_IPC_GRACE_S
                reply=timing.native_request(client,upload,record='scene-upload',**kwargs)
                if reply.get('status')!='SCENE_READY' or reply.get('scene_fingerprint')!=self.scene_fingerprint:
                    raise RuntimeError('SCENE_UPLOAD_FAILED:'+str(reply)[:300])
                entry['handle']=reply['scene_handle']
                self.write_evidence(folder/f'scene-upload-{getattr(client,"name",key)}.json',dict(
                    scene_fingerprint=self.scene_fingerprint,scene_handle=reply['scene_handle'],objects=reply.get('objects'),
                    upload_s=time.monotonic()-started),'scene-upload.json')
            return entry['handle']
    def scene_upload_world(self):
        """The task scene as one upload value; with binary frames every worker's upload shares its encoding."""
        world=self.scene_world
        if not compact_context.enabled(getattr(self,'site',None)):return world
        kept=getattr(self,'_scene_shared',None)
        if kept is None or kept[0] is not world:
            from ..binary_frames import Shared
            kept=self._scene_shared=(world,Shared(world))
        return kept[1]
    def start_scene_uploads(self,folder,cancelled=None):
        """early_scene_upload: upload the task scene to every live worker now, in parallel.

        The same one-upload-per-worker handles that the first request of each
        worker would otherwise create lazily; requests wait for their worker's
        upload through the per-worker lock in scene_handle. Errors surface at
        that worker's first request (scene_handle uploads again or raises).
        """
        if self.scene_world is None:return
        def one(client):
            try:
                with timing.span('scene.early_upload',worker=getattr(client,'name',None)):self.scene_handle(client,folder,cancelled)
            except Exception:
                pass
        for client in self.checkers():
            threading.Thread(target=one,args=(client,),daemon=True,name='scene-upload').start()
    def with_scene_handle(self,request,client,folder,cancelled=None):
        """The request with this task's world replaced by the worker's scene handle."""
        if (self.scene_world is None or request.get('world') is not self.scene_world or
                request.get('scene_fingerprint')!=self.scene_fingerprint):return self.with_scene_delta(request,client,folder,cancelled)
        handle=self.scene_handle(client,folder,cancelled)
        return {**{k:v for k,v in request.items() if k!='world'},'scene_handle':handle,**compact_context.fields(getattr(self,'site',None),request)}
    def with_scene_delta(self,request,client,folder,cancelled=None):
        """compact_check_context: a world that is the uploaded scene but for a few objects goes as that change."""
        uploaded,world=self.scene_world,request.get('world')
        if uploaded is None or not isinstance(world,list) or request.get('scene_fingerprint')==self.scene_fingerprint:return request
        fields=compact_context.fields(getattr(self,'site',None),request)
        delta=compact_context.scene_delta(uploaded,world) if fields else None
        if delta is None:return request
        handle=self.scene_handle(client,folder,cancelled)
        return {**{k:v for k,v in request.items() if k!='world'},'scene_handle':handle,'scene_delta':delta,**fields}
    # -- 5d: job cache (user decision P) -------------------------------------------
    def config_digest(self):
        site=getattr(self,'site',None) or {}
        cached=getattr(self,'_config_digest',None)
        if cached is None or cached[0] is not site:
            from .job_cache import canonical
            cached=(site,hashlib.sha256(canonical(site).encode()).hexdigest());self._config_digest=cached
        return cached[1]
    def job_cache_begin(self,scope):
        """Start the job cache for one continuous job (None when job_cache is off)."""
        from . import job_cache
        setting=job_cache.policy(getattr(self,'site',None))
        if setting is None:return None
        if getattr(self,'job_cache',None) is None:self.job_cache=job_cache.JobCache()
        self.job_cache.begin(scope,self.config_digest())
        return dict(scope=str(scope),mode=setting['mode'],basis=setting['basis'],verify=job_cache.JobCache.verify(),
                    config_digest=self.config_digest())
    def job_cache_check(self):
        """A verification mismatch anywhere in this job refuses the plan (never a silent candidate failure)."""
        cache=getattr(self,'job_cache',None)
        if cache is not None and cache.failed:raise ValueError(cache.failed)
    def job_cache_end(self,reason='JOB_ENDED'):
        cache=getattr(self,'job_cache',None)
        return None if cache is None or cache.scope is None else cache.end(reason)
    def native_call(self,request,folder,name,timeout,cancelled=None,client=None,record_view=None,audit_interval=None):
        if audit_interval is not None:
            from .layered_audit import validate
            return validate(self,request,audit_interval,folder,name,timeout,cancelled,client,record_view)
        if self.enabled('scene_handles'):request=self.with_scene_handle(request,client or self.client,folder,cancelled)
        cache=getattr(self,'job_cache',None)
        if cache is not None:
            from . import job_cache
            if job_cache.cacheable(name) and cache.active(self.config_digest()):
                k=job_cache.key(request,self.config_digest());hit=cache.lookup(k)
                if hit is None:
                    reply=self.native_dispatch(request,folder,name,timeout,cancelled,client,record_view)
                    cache.store(k,reply,str(folder/(name+'-native.json')))
                    return reply
                reply,source=hit;verified=None
                if job_cache.JobCache.verify():
                    fresh=self.native_dispatch(request,folder,name+'-job-cache-verify',timeout,cancelled,client,record_view)
                    try:cache.check(reply,fresh,name)
                    except ValueError:
                        self.write_evidence(folder/(name+'-job-cache-mismatch.json'),dict(cache_key=k,source_record=source,
                            cached=job_cache.decision(reply),recomputed=job_cache.decision(fresh),result='JOB_CACHE_MISMATCH'),'job-cache-mismatch.json')
                        raise
                    verified='IDENTICAL_TO_RECOMPUTED'
                with timing.span('native.job_cache_hit',record=name):
                    self.write_evidence(folder/(name+'-native.json'),dict(request=request if record_view is None else record_view(request),
                        status='REUSED_FROM_JOB_CACHE',cache_key=k,source_record=source,verification=verified,result=reply,
                        rule='TASK_2026_12_03_5D_BYTE_IDENTICAL_REQUEST_IN_THE_SAME_JOB'),'native-record:final')
                return reply
        return self.native_dispatch(request,folder,name,timeout,cancelled,client,record_view)
    def native_dispatch(self,request,folder,name,timeout,cancelled=None,client=None,record_view=None):
        if self.deadline is not None:return self.deadline_native_call(request,folder,name,timeout,cancelled,client,record_view)
        # Persist before dispatch: a timed-out worker cannot return its request
        # or profiling data. Keep every Pilz/OMPL attempt instead of overwriting.
        request=dict(request,request_budget_s=timeout-10.)
        path=folder/(name+'-native.json');started=time.monotonic()
        record=dict(request=request if record_view is None else record_view(request),status='PENDING',ipc_timeout_s=timeout)
        timing.write_json(path,record,'native-record:pending')
        try:
            result=timing.native_request(client or self.client,request,timeout=timeout,cancelled=cancelled,record=name)
            record.update(status='REPLIED',result=result,elapsed_s=time.monotonic()-started)
            return result
        except Exception as error:
            record.update(status='REQUEST_FAILED',error=str(error),last_cancellation=getattr(client or self.client,'last_cancellation',None),elapsed_s=time.monotonic()-started)
            raise RuntimeError(f'{name}:{error}；详情：{path.name}') from error
        finally:self.write_evidence(path,record,'native-record:final')
    def deadline_native_call(self,request,folder,name,timeout,cancelled=None,client=None,record_view=None):
        """``native_call`` under the unified deadline.

        Request budget, solver time and IPC wait all derive from the one
        absolute deadline, which the worker receives as well. The request is
        persisted before dispatch as before. An expiry raises
        PlanningBudgetExhausted, never a rejection of this candidate.
        """
        client=client or self.client
        capped=False
        if 'allowed_planning_time_s' in request:
            left=self.native_left()
            capped=left<request['allowed_planning_time_s']
            if capped:request=dict(request,allowed_planning_time_s=max(left,1e-3))
        request=self.deadline_fields(request,timeout-10.)
        path=folder/(name+'-native.json');started=time.monotonic()
        record=dict(request=request if record_view is None else record_view(request),status='PENDING',ipc_timeout_s=min(timeout,self.deadline-started+DEADLINE_IPC_GRACE_S),
                    planning_deadline=dict(absolute_monotonic_s=self.deadline,reply_reserve_s=DEADLINE_REPLY_RESERVE_S,
                                           solver_budget_from_deadline=capped))
        timing.write_json(path,record,'native-record:pending')
        try:
            result=self.bounded_request(client,request,timeout,cancelled,name)
            record.update(status='REPLIED',result=result,elapsed_s=time.monotonic()-started)
            if self.deadline_outcome(result,capped):
                record['status']='PLANNING_BUDGET_EXHAUSTED'
                raise PlanningBudgetExhausted('NATIVE_DEADLINE',name)
            return result
        except PlanningBudgetExhausted as error:
            record.update(status='PLANNING_BUDGET_EXHAUSTED',error=str(error),last_cancellation=getattr(client,'last_cancellation',None),elapsed_s=time.monotonic()-started);raise
        except Exception as error:
            record.update(status='REQUEST_FAILED',error=str(error),last_cancellation=getattr(client or self.client,'last_cancellation',None),elapsed_s=time.monotonic()-started)
            if DEADLINE_EXPIRED in str(error):raise PlanningBudgetExhausted('NATIVE_DEADLINE',name) from error
            raise RuntimeError(f'{name}:{error}；详情：{path.name}') from error
        finally:self.write_evidence(path,record,'native-record:final')
    def native_group_call(self,items,folder,group_name,timeout,cancelled=None,client=None):
        """concurrent_native_checks (decision D8): the validate requests ``items`` = [(request, record
        name, record_view or None)] as one sc_validate_group request; the worker runs their checks at
        once (C++ threads), each exactly as its single validate request. Each request is persisted
        under its own record name before dispatch, as native_call does, and finalised with its own
        reply. Returns the replies in order; group_reply() turns one into the sequential outcome."""
        client=client or self.client
        subs=[];paths=[]
        for request,name,view in items:
            if self.enabled('scene_handles'):request=self.with_scene_handle(request,client,folder,cancelled)
            request=self.deadline_fields(request,timeout-10.) if self.deadline is not None else dict(request,request_budget_s=timeout-10.)
            subs.append((request,name,view))
        group=dict(op='sc_validate_group',identity=subs[0][0]['identity'],requests=[r for r,_,_ in subs])
        group=self.deadline_fields(group,timeout-10.) if self.deadline is not None else dict(group,request_budget_s=timeout-10.)
        records=[]
        for request,name,view in subs:
            path=folder/(name+'-native.json');paths.append(path)
            record=dict(request=request if view is None else view(request),status='PENDING_IN_GROUP',group=group_name,ipc_timeout_s=timeout)
            timing.write_json(path,record,'native-record:pending');records.append(record)
        started=time.monotonic()
        try:
            if self.deadline is not None:reply=self.bounded_request(client,group,timeout,cancelled,group_name)
            else:reply=timing.native_request(client,group,timeout=timeout,cancelled=cancelled,record=group_name)
        except Exception as error:
            for record,path in zip(records,paths):
                record.update(status='REQUEST_FAILED',error=str(error),elapsed_s=time.monotonic()-started)
                self.write_evidence(path,record,'native-record:final')
            if isinstance(error,PlanningBudgetExhausted):raise
            if DEADLINE_EXPIRED in str(error):raise PlanningBudgetExhausted('NATIVE_DEADLINE',group_name) from error
            raise RuntimeError(f'{group_name}:{error}') from error
        replies=list(reply.get('replies') or [])
        if reply.get('status')!='SUCCESS' or len(replies)!=len(subs):
            raise RuntimeError(f'{group_name}:NATIVE_GROUP_REPLY_INVALID:{str(reply)[:300]}')
        elapsed=time.monotonic()-started
        for record,path,result in zip(records,paths,replies):
            record.update(status='REPLIED_IN_GROUP',result=result,elapsed_s=elapsed,group_wall_s=reply.get('group_wall_s'))
            self.write_evidence(path,record,'native-record:final')
        if os.environ.get('ECO65_VERIFY_NATIVE_GROUP')=='1':
            # Verification only: every request again on its own; the decision fields must agree.
            keys=('status','native_valid','legacy_intersection_valid','failure','path_failure','process_valid','process_failure','process_path_failure')
            for (request,name,view),result in zip(items,replies):
                alone=self.native_call(request,folder,name+'-group-verify',timeout,cancelled,client,record_view=view)
                if json.dumps({k:result.get(k) for k in keys},sort_keys=True,default=str)!=json.dumps({k:alone.get(k) for k in keys},sort_keys=True,default=str):
                    raise RuntimeError(f'NATIVE_GROUP_MISMATCH:{name}')
        return replies
    def group_reply(self,result,name):
        """One group reply as its single native_call would have ended: a failed request raises as
        native_call raises, an expired unified deadline raises PlanningBudgetExhausted."""
        if result.get('status')=='GROUP_SUB_FAILED':
            error=str(result.get('error'))
            if DEADLINE_EXPIRED in error:raise PlanningBudgetExhausted('NATIVE_DEADLINE',name)
            raise RuntimeError(f'{name}:{error}')
        if self.deadline is not None and self.deadline_outcome(result,False):raise PlanningBudgetExhausted('NATIVE_DEADLINE',name)
        return result
    # -- resident checker pool (final sent-path checks and concurrent plans) ----
    def worker_ready(self,ready,boxes=()):
        """Required capabilities of the main native worker; binds output-check deferral."""
        capabilities=ready.get('capabilities',{})
        if not capabilities.get('bounded_single_carton_planning'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_BOUNDED_SINGLE_CARTON_PLANNING')
        if any(b.get('uncertainty') for b in boxes) and not capabilities.get('partial_observed_contact_envelope'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_PARTIAL_OBSERVED_CONTACT')
        if any(not b.get('observed_side_geometry') and (b.get('quality') or {}).get('observed_side_envelope_source') for b in boxes) and not capabilities.get('observed_side_envelope_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_OBSERVED_SIDE_ENVELOPE')
        from .stack_support import policy as stack_policy,resting_policy
        from .adjacent_contact import policy as adjacent_policy
        geometry=getattr(self,'site',{}).get('geometry')
        if (stack_policy(geometry) or resting_policy(geometry)) and not capabilities.get('inclined_carton_support_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_INCLINED_CARTON_SUPPORT')
        if adjacent_policy(geometry) and not capabilities.get('adjacent_contact_plane_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_ADJACENT_CONTACT_PLANE')
        if (getattr(self,'site',{}).get('neighbor_lip_contact') or {}).get('mode') and not capabilities.get('neighbor_lip_contact_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_NEIGHBOR_LIP_CONTACT')
        if (getattr(self,'site',{}).get('neighbor_lip_contact') or {}).get('observed_support_basis') and not capabilities.get('neighbor_lip_contact_v2'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_NEIGHBOR_LIP_SUPPORT')
        if (getattr(self,'site',{}).get('neighbor_lip_contact') or {}).get('cup_body_basis') and not capabilities.get('neighbor_lip_contact_v3'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_NEIGHBOR_CUP_BODY')
        if self.payload_support_setting() and not capabilities.get('payload_support_record_only_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_PAYLOAD_SUPPORT_RECORD_ONLY')
        if self.payload_neighbour_setting() and not capabilities.get('payload_neighbour_record_only_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_PAYLOAD_NEIGHBOUR_RECORD_ONLY')
        if 'lift_layout_basis' in (self.payload_neighbour_setting() or {}) and not capabilities.get('payload_neighbour_lift_layout_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_PAYLOAD_NEIGHBOUR_LIFT_LAYOUT')
        if self.target_cup_setting() and not capabilities.get('target_cup_approach_contact_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_TARGET_CUP_APPROACH_CONTACT')
        if self.approach_search_reserve_setting() and not capabilities.get('search_object_reserve_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_APPROACH_SEARCH_LAYOUT_RESERVE')
        if self.allowed_pairs_native() and not capabilities.get('allowed_pairs_native_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_ALLOWED_PAIRS_DERIVATION')
        if self.layout_lip_setting() and not capabilities.get('layout_lip_contact_record_only_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_LAYOUT_LIP_CONTACT')
        if self.mast_contact_setting() and not capabilities.get('mast_contact_record_only_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_MAST_CONTACT')
        if concurrent_native_checks(getattr(self,'site',None))!='OFF' and not capabilities.get('sc_validate_group_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_CONCURRENT_NATIVE_CHECKS')
        if 'SEGMENT' in candidate_loop_parts(getattr(self,'site',None)) and not capabilities.get('sc_plan_segment_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_CANDIDATE_LOOP_SEGMENT')
        if 'DETACH_TRANSFER' in candidate_loop_parts(getattr(self,'site',None)) and not capabilities.get('sc_detach_transfer_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_CANDIDATE_LOOP_DETACH_TRANSFER')
        if 'REGION_POINT' in candidate_loop_parts(getattr(self,'site',None)) and not capabilities.get('sc_validate_chain_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_CANDIDATE_LOOP_REGION_POINT')
        self.defer_output_check=bool(capabilities.get('single_carton_output_check_deferral'))
        if 'absent_tool_parts' in self.clearance and not capabilities.get('absent_tool_parts_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_ABSENT_TOOL_PARTS')
        if 'layout_fixed_mounts' in self.clearance and not capabilities.get('layout_fixed_mounts_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_LAYOUT_FIXED_MOUNTS')
        if 'pair_clearance' in self.clearance and not capabilities.get('pair_clearance_override_v1'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_PAIR_CLEARANCE')
        if 'tool_robot_clearance' in self.clearance and not capabilities.get('single_carton_tool_robot_clearance'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_TOOL_ROBOT_CLEARANCE')
        if getattr(self,'posture_policy',None) and self.native_planning() and not capabilities.get('single_carton_posture_preference'):
            raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_POSTURE_PREFERENCE')
        return ready
    def start_check_pool(self,folder):
        """Extra resident native workers, initialised in the background.

        Same worker binary, model, identity and policy as the main worker; they
        only split final sent-path validation (every state still checked) and
        run independent segment plans concurrently. Fewer ready workers only
        means less parallelism, never a weaker check.
        """
        from unloading_sim.moveit2_backend import ResidentMoveItClient
        self.pool=[];self.pool_status=[];self.pool_threads=[]
        count=int(self.site.get('native_check_workers',0))
        if self.deadline is not None and count:
            # A worker whose start would end after the deadline (estimated by
            # this plan's measured main-worker init) adds no parallelism, only
            # process starts competing with the deadline classification.
            estimate=getattr(self,'worker_init_s',None);left=self.deadline-time.monotonic()
            if estimate is not None and left<estimate:
                self.pool_status=[dict(index=k,state='NOT_STARTED',reason='DEADLINE_BEFORE_MEASURED_WORKER_INIT',
                                       remaining_s=left,measured_init_s=estimate) for k in range(count)]
                self.pool_closed=False;return
        def start(k):
            status=dict(index=k,state='STARTING');self.pool_status.append(status);client=None
            try:
                with timing.span('native.pool_worker_process_start',index=k):
                    client=ResidentMoveItClient(['env','ROS_LOG_DIR='+str(folder),str(ROOT/'ros2/m710_moveit_backend/worker.sh')],
                                                log_path=folder/f'moveit-check-{k}.log',binary=self.binary_transport())
                # Under a deadline the IPC wait also derives from it; this
                # background start never blocks the planning result.
                init_timeout=180 if deadline is None else max(1e-3,min(180.,deadline-time.monotonic()+DEADLINE_IPC_GRACE_S))
                ready=timing.native_request(client,self.init,timeout=init_timeout,record=f'pool-{k}-init')
                if not ready.get('capabilities',{}).get('bounded_single_carton_planning'):raise RuntimeError('NATIVE_WORKER_CAPABILITY_MISSING')
                if deadline is None:
                    with self.pool_lock:
                        if self.pool_closed:client.close();status['state']='CLOSED';return
                        self.pool.append(client)
                else:
                    # Under a deadline: a worker whose plan already ended (or a
                    # later plan began) never joins a pool, and is closed
                    # outside the lock so the 5 s close never blocks a plan.
                    with self.pool_lock:
                        stale=self.pool_closed or generation!=self.pool_generation
                        if not stale:self.pool.append(client)
                    if stale:status['state']='CLOSED';client.close();return
                status['state']='READY'
            except Exception as error:
                status.update(state='FAILED',error=str(error))
                if client is not None:client.close()
        self.pool_closed=False;deadline=self.deadline
        with self.pool_lock:self.pool_generation=getattr(self,'pool_generation',0)+1;generation=self.pool_generation
        for k in range(count):
            thread=threading.Thread(target=start,args=(k,),daemon=True,name=f'native-check-{k}');thread.start();self.pool_threads.append(thread)
    def wait_check_pool(self,timeout=240.):
        """Wait until every pool worker is READY or FAILED, so lane count is fixed."""
        deadline=time.monotonic()+timeout
        if self.deadline is not None:deadline=min(deadline,self.deadline)
        with timing.span('native.pool_wait_ready',workers=len(self.pool_threads)):
            for thread in self.pool_threads:thread.join(max(0.,deadline-time.monotonic()))
    def close_check_pool(self):
        with self.pool_lock:
            self.pool_closed=True;pool,self.pool=list(self.pool),[]
        for client in pool:
            try:client.close()
            except Exception:pass
    def checkers(self):
        """Live native workers: the main one first, then ready pool workers.

        A worker whose process ended (a cancelled or failed request closes
        it) is never handed another request.
        """
        alive=lambda c:getattr(getattr(c,'process',None),'poll',lambda:None)() is None
        # A worker whose reply was abandoned at the deadline is never reused.
        abandoned=getattr(self,'abandoned',())
        with self.pool_lock:return [c for c in [self.client]+list(self.pool)
                                    if alive(c) and id(c) not in abandoned and getattr(c,'retired',None) is None]
    # -- segments -----------------------------------------------------------------
    def plan_request(self,context,goal,linear):
        """The first native plan request of a segment (Pilz PTP or LIN)."""
        req=dict(context,op='plan',pipeline_id='pilz_industrial_motion_planner',planner_id='LIN' if linear else 'PTP',
                 velocity_scale=1.,acceleration_scale=1.,allowed_planning_time_s=self.site.get('native_solver_budget_s',25.))
        # The worker's own dense check of its linear-joint waypoint path is
        # deferred only when it supports that, because sent_check() runs the
        # identical output-phase check on the exact sent path (all waypoints
        # included) before any segment can be registered.
        if self.defer_output_check:req['defer_output_check_to_sent_path']=True
        # Optional (2026-11-22): the worker checks the planner's returned
        # waypoints with this request's clearance predicate only; MoveIt's mesh
        # intersection test there is implied by positive clearance (worker.cpp).
        if self.site.get('solution_path_check','PIPELINE')=='CLEARANCE_PREDICATE':req['solution_path_check']='CLEARANCE_PREDICATE'
        # defer_pilz_solution_check (user decision B, 2026-11-23): a Pilz
        # request returns its waypoints unchecked; every waypoint is a knot of
        # the sent quintic and therefore a probe state of the mandatory sent-
        # path audit, which applies the same Clearance and process predicate
        # (output phase; the single-carton policy has no search-only reserve)
        # before any segment can be registered. OMPL keeps solution_path_check.
        if self.site.get('defer_pilz_solution_check'):
            # Never a candidate verdict: the capability check at worker start already requires it.
            if not self.defer_output_check:raise RuntimeError('DEFER_PILZ_SOLUTION_CHECK_REQUIRES_OUTPUT_CHECK_DEFERRAL')
            req['solution_path_check']=SOLUTION_CHECK_DEFERRED
        if np.asarray(goal).shape==(4,4):req.update(goal_pose=np.asarray(goal).tolist(),flange_from_task_tcp=self.init['identity']['flange_from_task_tcp'])
        else:req['q_goal']=list(goal)
        return req
    def send_preparers(self,client=None):
        """(prepare_segment, search_segment): the send-grid preparation plan_segment uses for this client and site."""
        # planning_module NATIVE: the replay client serves the worker's own prepare results.
        prepare_segment=getattr(client,'prepare_segment',None) or prepare
        search_segment=None
        if prepare_segment is prepare:
            # Optional geometric probe grid (PYTHON flow): same 1 mm pair bound, per knot interval.
            grid=self.site.get('sent_path_probe','SENT_GRID')
            if self.site.get('prepare_implementation','PYTHON')=='NATIVE_LIBRARY':
                # Decision C (2026-11-23): the worker's C++ prepare (native_prepare.h) via ctypes.
                from . import native_prepare
                prepare_segment=lambda *a,grid=grid:native_prepare.prepare(*a,probe_grid=grid)
            elif self.site.get('prepare_processes'):
                # prepare_processes (2026-11-23): the identical function in a child process.
                pool=self.prepare_pool()
                prepare_segment=lambda *a,grid=grid:pool.prepare(*a,probe_grid=grid)
            elif grid=='GEOMETRIC':prepare_segment=lambda *a:prepare(*a,probe_grid='GEOMETRIC')
            if self.site.get('analytic_send_slowdown'):
                # analytic_send_slowdown (2026-11-23): the same factor search in
                # one call; factors that provably fail the extremum check are
                # not tried (controlled.trajectory.slowdown_search).
                from ..controlled.trajectory import slowdown_search
                if self.site.get('prepare_implementation','PYTHON')=='NATIVE_LIBRARY':
                    from . import native_prepare
                    search_segment=lambda *a,grid=grid:slowdown_search(*a,probe_grid=grid,prepare_function=native_prepare.prepare,peaks=False)
                elif self.site.get('prepare_processes'):
                    pool=self.prepare_pool();search_segment=lambda *a,grid=grid:pool.search(*a,probe_grid=grid)
                else:search_segment=lambda *a,grid=grid:slowdown_search(*a,probe_grid=grid)
        return prepare_segment,search_segment
    def prepare_send(self,points,stage,record,folder,progress,scale,reach,preparers):
        """prepare() of timed knots at ``scale``, slowed down by SEND_SLOWDOWN_STEPS only as needed."""
        prepare_segment,search_segment=preparers
        if search_segment is not None:
            with timing.span('plan.prepare_send_search',stage=stage,record=record,source_points=len(points),candidate=getattr(folder,'name',None)):
                prepared,factor,attempts=search_segment(points,self.limits,scale,SEND_SLOWDOWN_STEPS,self.config['period_s'],reach)
            if factor!=SEND_SLOWDOWN_STEPS[0]:
                progress(f'{record} 插值后超出关节限值（'+'；'.join(f"×{a['factor']:g} {a['result']}" for a in attempts)+f'），发送时间放大到 ×{scale*factor:g}')
            return prepared
        for factor in SEND_SLOWDOWN_STEPS:
            try:
                with timing.span('plan.prepare_send_grid',stage=stage,record=record,factor=factor,source_points=len(points),candidate=getattr(folder,'name',None)):
                    return prepare_segment(points,self.limits,scale*factor,self.config['period_s'],reach)
            except ValueError as error:
                if not str(error).startswith(('INTERPOLATION_LIMIT','DISCRETE_COMMAND_LIMIT')) or factor==SEND_SLOWDOWN_STEPS[-1]:raise
                progress(f'{record} 插值后超出关节限值（{error}），发送时间放大到 ×{scale*SEND_SLOWDOWN_STEPS[SEND_SLOWDOWN_STEPS.index(factor)+1]:g}')
    def plan_segment(self,context,goal,stage,scale,folder,progress,linear=False,cancelled=None,record=None,client=None,ompl_only=False,via=None,pose_search=True):
        """Native plan and send-grid preparation, without the final dense check.

        ``ompl_only`` (pilz_sent_path_ompl_fallback, 2026-11-25): the Pilz PTP
        of this joint goal was planned and its sent path rejected by the audit
        (decision B); the same goal goes straight to the unchanged OMPL fallback.
        ``pose_search`` False (planning_early_stop.approach_ompl): no OMPL search after a failed direct plan."""
        record=record or stage;progress('原生规划 '+record)
        req=self.plan_request(context,goal,linear)
        if ompl_only and linear:raise ValueError('OMPL_ONLY_REQUIRES_JOINT_SEGMENT')
        if 'goal_pose' in req:
            excess=planning_early_stop.goal_excess(self,req['goal_pose'])
            if excess is not None:
                # planning_early_stop.unreachable_goal: no joint solution exists on any branch, so nothing is dispatched.
                skipped=dict(status=planning_early_stop.GOAL_BEYOND_REACH,stage=stage,record=record,excess_m=round(excess,6),goal_pose=req['goal_pose'],
                             rule='ELBOW_INDEPENDENT_EXTENSION_BOUND; NOT_DISPATCHED')
                self.write_evidence(folder/(record+'-beyond-reach.json'),skipped,'beyond-reach.json')
                progress(f'{record} 终点超出手臂伸展范围 {excess*1000:.1f} mm，任何构型都到不了，未启动规划')
                raise SegmentRejected(stage,f'{stage}:NATIVE_REJECTED:{planning_early_stop.GOAL_BEYOND_REACH}',skipped)
        preparers=self.send_preparers(client)
        if pose_search and self.native_segment_scope(context,stage,linear,via,ompl_only,client) is None:
            # candidate_loop_implementation NATIVE_IN_PROCESS, slice SEGMENT (round 2 section 4 step 1):
            # the native part of this function in one worker request (sc_plan_segment).
            return self.native_plan_segment(context,goal,stage,scale,folder,progress,linear,cancelled,record,client,req)
        if linear and self.site.get('native_lin_ladder'):
            # native_lin_ladder (2026-11-22): the same profiles in the same order
            # in one request (one scene, ACM, attachment and Clearance); the
            # reply lists every attempt and is the last attempt's result.
            result=self.native_call(dict(req,lin_retry_scales=list(LIN_RETRY_SCALES)),folder,record+'-pilz-ladder',120,cancelled,client)
            ladder=result.get('lin_retry') or {}
            for attempt in (ladder.get('attempts') or [])[1:]:
                progress(f'{stage} 直线规划未通过，以 {attempt["velocity_scale"]:g} 倍速度/加速度重新原生规划（同一请求内）')
            if 'final_velocity_scale' in ladder:
                req.update(velocity_scale=float(ladder['final_velocity_scale']),acceleration_scale=float(ladder['final_acceleration_scale']))
        elif ompl_only:
            if deterministic_search(getattr(self,'site',None)):
                self.write_evidence(folder/(record+'-deterministic-search-note.json'),dict(stage=stage,record=record,
                    note='OMPL_SOLVE_AND_SIMPLIFICATION_ARE_WALL_CLOCK_BOUNDED_NOT_DETERMINISTIC'),'deterministic-search-note.json')
            if getattr(self,'fast_tier',False):
                # fast_planning (decision N): no OMPL in the fast tier; this goal is
                # not searched to completion (never infeasible).
                raise SegmentRejected(stage,f'{stage}:NATIVE_REJECTED:{FAST_TIER_NO_OMPL}',dict(status=FAST_TIER_NO_OMPL,record=record))
            result=dict(status='PILZ_SENT_PATH_REJECTED_BY_AUDIT')
            record=record+'-after-pilz-audit'
        elif via is not None:
            result=self.plan_via(context,goal,via,req,folder,record,progress,cancelled,client)
            if result is None:result=self.native_call(req,folder,record+'-pilz',120,cancelled,client)
        else:result=self.native_call(req,folder,record+'-pilz',120,cancelled,client)
        if result.get('status')!='SUCCESS' and linear and not self.site.get('native_lin_ladder') and not str(result.get('status','')).startswith('INVALID_START'):
            # Pilz LIN rejects a Cartesian profile whose joint acceleration
            # exceeds the limits at full scaling. A slower profile is a new
            # native plan on the same scene and line; the sent trajectory is
            # retimed by time_scale afterwards and fully rechecked either way.
            # An invalid start state does not depend on the speed profile.
            for factor in LIN_RETRY_SCALES:
                req.update(velocity_scale=factor,acceleration_scale=factor)
                progress(f'{stage} 直线规划未通过（{result.get("status")}），以 {factor:g} 倍速度/加速度重新原生规划')
                result=self.native_call(req,folder,f'{record}-pilz-s{factor:g}',120,cancelled,client)
                if result.get('status')=='SUCCESS':break
        if (result.get('status')!='SUCCESS' and not linear and not str(result.get('status','')).startswith('INVALID_START')
                and getattr(self,'fast_tier',False)):
            self.write_evidence(folder/(record+'-native.json'),dict(request=req,result=result,fast_tier=FAST_TIER_NO_OMPL),'segment-native.json')
            raise SegmentRejected(stage,f'{stage}:NATIVE_REJECTED:{FAST_TIER_NO_OMPL}',dict(status=FAST_TIER_NO_OMPL,pilz_status=result.get('status'),record=record))
        if result.get('status')!='SUCCESS' and not linear and not str(result.get('status','')).startswith('INVALID_START'):
            if not pose_search:
                # planning_early_stop.approach_ompl: the endpoint screen found no approach IK and the direct plan found
                # none either. Inconclusive like an exhausted search (budget.snapshot), never infeasible.
                self.write_evidence(folder/(record+'-native.json'),dict(request=req,result=result,ompl=planning_early_stop.OMPL_NOT_STARTED),'segment-native.json')
                progress(f'{stage} 直连未通过（{result.get("status")}），且没有找到逆解，未启动避让搜索')
                raise SegmentRejected(stage,f'{stage}:NATIVE_REJECTED:{planning_early_stop.OMPL_NOT_STARTED}',
                                      dict(status=planning_early_stop.OMPL_NOT_STARTED,pilz_status=result.get('status'),record=record))
            # A new native search, with the identical loaded scene, never reverse playback.
            # Optional OMPL-only budget (user decision 2026-11-21, 5 s in the field);
            # absent keeps the Pilz request's budget, i.e. native_solver_budget_s.
            req.update(pipeline_id='ompl',planner_id='RRTConnectkConfigDefault',
                       allowed_planning_time_s=planning_early_stop.ompl_budget(self.site,stage,'q_goal' in req,
                           self.site.get('native_ompl_budget_s',req['allowed_planning_time_s'])))
            # The OMPL request keeps the configured waypoint check (decision B covers Pilz only).
            if req.get('solution_path_check')==SOLUTION_CHECK_DEFERRED:
                if self.site.get('solution_path_check','PIPELINE')=='CLEARANCE_PREDICATE':req['solution_path_check']='CLEARANCE_PREDICATE'
                else:req.pop('solution_path_check')
            left=self.native_left()
            if (self.site.get('deadline_ompl_fallback','CAPPED_BY_DEADLINE')=='NOT_STARTED_WHEN_SHORT' and left is not None
                    and left<req['allowed_planning_time_s']):
                # Decision E (2026-11-23): a fallback that cannot get its full
                # budget is not started; this candidate is unsearched, not
                # infeasible, and the search goes on with the others.
                skipped=dict(status='NOT_DISPATCHED',reason=FALLBACK_NOT_STARTED,stage=stage,record=record,
                             remaining_native_s=left,ompl_budget_s=req['allowed_planning_time_s'],pilz_status=result.get('status'),
                             rule='UNIFIED_DEADLINE_LEFT_LESS_THAN_OMPL_BUDGET; CANDIDATE_UNSEARCHED_NOT_INFEASIBLE')
                self.write_evidence(folder/(record+'-ompl-native.json'),dict(request=req,**skipped),'native-record:not-dispatched')
                with self.pool_lock:self.fallback_not_started.setdefault(folder.name,[]).append(dict(stage=stage,record=record,remaining_native_s=left))
                progress(f'{stage} 直连未通过，剩余规划时间 {max(left,0.):.2f} s 不足 OMPL 预算 {req["allowed_planning_time_s"]:g} s，未启动避让搜索；本候选记为未搜索')
                raise SegmentRejected(stage,f'{stage}:NATIVE_REJECTED:{FALLBACK_NOT_STARTED}',dict(skipped,status=FALLBACK_NOT_STARTED))
            progress(f'{stage} 直连未通过（{result.get("status")}），正在搜索避让路径（{req["allowed_planning_time_s"]:g} 秒预算）')
            result=self.native_call(req,folder,record+'-ompl',120,cancelled,client)
        self.write_evidence(folder/(record+'-native.json'),dict(request=req,result=result),'segment-native.json')
        accepted={'PASS'}|({DEFERRED_OUTPUT} if req.get('defer_output_check_to_sent_path') else set())
        if result.get('status')!='SUCCESS' or result.get('native_output_status') not in accepted:
            raise SegmentRejected(stage,stage+':NATIVE_REJECTED:'+str(result.get('failure',result.get('status'))),result)
        def confirm_deferral(result):
            # Fail closed: a worker that did not confirm the deferral is not trusted.
            if req.get('solution_path_check')==SOLUTION_CHECK_DEFERRED and (result.get('solution_path_check') or {}).get('mode')!=SOLUTION_CHECK_DEFERRED:
                raise RuntimeError('SOLUTION_CHECK_DEFERRAL_NOT_CONFIRMED_BY_WORKER:'+str(result.get('solution_path_check')))
        confirm_deferral(result)
        prepared,lin_timing,result=self._segment_prepare(req,result,context,stage,record,folder,progress,scale,linear,cancelled,client,
                                                         preparers,accepted,confirm_deferral)
        return self._finish_segment(context,stage,record,req,result,prepared,lin_timing,scale,ompl_only,folder,progress)
    def _segment_prepare(self,req,result,context,stage,record,folder,progress,scale,linear,cancelled,client,preparers,accepted,confirm_deferral):
        """plan_segment after the native plan: the send-grid preparation (PATH_TOPP retime for a LIN, slowdown
        search, LIN re-plans at lower scales). Returns (prepared, lin_timing, result); ``req`` is updated in place."""
        payload_reach=0.
        if context.get('attachment'):
            a=context['attachment']
            payload_reach=float(np.linalg.norm(corners(a['pose'],a['size']),axis=1).max())
        # Send at the configured scale when the interpolated trajectory stays
        # within every joint limit; a native profile planned exactly at its
        # limits can overshoot between knots, so slow down only as needed.
        def prepare_sent(result):
            points,merged=merge_coincident_knots(result['points'])
            if merged:result['coincident_knots_merged']=merged
            return self.prepare_send(points,stage,record,folder,progress,scale,self.reach_bound+payload_reach,preparers)
        prepared=None;lin_timing=None
        if linear and (self.site.get('lin_time_parametrization') or {}).get('mode')=='PATH_TOPP':
            # Decision D (2026-11-23): the Pilz LIN waypoints retimed along the
            # line (lin_retiming.py), then the unchanged prepare() and audit;
            # any failure keeps the existing profile below.
            from .lin_retiming import retime,RetimingUnavailable
            try:
                points,_=merge_coincident_knots(result['points'])
                knots,lin_timing=self.retime_line(points)
                prepared=prepare_sent(dict(result,points=knots))
            except ValueError as error:
                if not isinstance(error,RetimingUnavailable) and not str(error).startswith(('INTERPOLATION_LIMIT','DISCRETE_COMMAND_LIMIT')):raise
                lin_timing=dict(lin_timing or {},fallback=str(error)[:200]);prepared=None
                progress(f'{record} 沿直线重新定时未采用（{str(error)[:80]}），保留原速度剖面')
        if prepared is None:
          try:prepared=prepare_sent(result)
          except ValueError as error:
            # A Cartesian LIN profile that still overshoots between knots after
            # uniform slowdown is planned again natively at a lower velocity /
            # acceleration scale (same scene, same line, same limits); its sent
            # trajectory is rechecked in full like every other segment.
            if not linear or not str(error).startswith(('INTERPOLATION_LIMIT','DISCRETE_COMMAND_LIMIT')):raise
            prepared=None
            for factor in [f for f in LIN_RETRY_SCALES if f<req['velocity_scale']]:
                req.update(velocity_scale=factor,acceleration_scale=factor)
                progress(f'{stage} 插值后仍超出关节限值（{error}），以 {factor:g} 倍速度/加速度重新原生规划')
                retry=self.native_call(req,folder,f'{record}-pilz-limit-s{factor:g}',120,cancelled,client)
                if retry.get('status')!='SUCCESS' or retry.get('native_output_status') not in accepted:continue
                confirm_deferral(retry)
                try:prepared=prepare_sent(retry)
                except ValueError as again:
                    if not str(again).startswith(('INTERPOLATION_LIMIT','DISCRETE_COMMAND_LIMIT')):raise
                    error=again;continue
                result=retry;self.write_evidence(folder/(record+'-native.json'),dict(request=req,result=result),'segment-native.json')
                break
            if prepared is None:raise error
        return prepared,lin_timing,result
    def _finish_segment(self,context,stage,record,req,result,prepared,lin_timing,scale,ompl_only,folder,progress,extra_planner=None):
        """plan_segment's checks of the prepared segment, its planner record and the pipelined audit hook."""
        if self.wrist_limits and self.wrist_reference is not None:
            violation=wrist_branch_violation(self.wrist_limits,self.wrist_reference,prepared['collision_path'])
            if violation:raise SegmentRejected(stage,stage+':WRIST_BRANCH_REJECTED:'+json.dumps(violation),dict(status='WRIST_BRANCH_REJECTED',failure=violation))
        if posture.front_only(self.posture_policy):
            # arm_facing=FRONT_ONLY on every probe and sent state (user 2026-11-28
            # "这种姿态以后不要再规划了"): no segment reaches over the arm's back.
            violation=posture.reach_over_violation(self.posture_policy,implementation=kernel_impl(self.site,"reach_over_implementation"),states=np.r_[np.asarray(prepared['collision_path'],float).reshape(-1,6),
                                                                              np.asarray([p['q'] for p in prepared['points']],float).reshape(-1,6)])
            if violation:raise SegmentRejected(stage,stage+':ARM_FACING_REACH_OVER_STATE:'+json.dumps(violation),
                                               dict(status='ARM_FACING_REACH_OVER_STATE',failure=violation))
        planner=dict(pipeline_id=req['pipeline_id'],planner_id=req['planner_id'],velocity_scale=req['velocity_scale'],
                     acceleration_scale=req['acceleration_scale'],goal='JOINT' if 'q_goal' in req else 'POSE',
                     configured_time_scale=scale,send_time_scale=prepared['time_scale'],
                     native_output_check='DEFERRED_TO_SENT_PATH_CHECK' if result['native_output_status']==DEFERRED_OUTPUT else 'PASS')
        if req.get('solution_path_check')==SOLUTION_CHECK_DEFERRED:planner['solution_path_check']=SOLUTION_CHECK_DEFERRED
        if ompl_only:planner['pilz_sent_path_ompl_fallback']='PILZ_PTP_SENT_PATH_REJECTED_BY_AUDIT_SAME_GOAL_OMPL'
        if result.get('approach_via'):planner['approach_via']=result['approach_via']
        if lin_timing is not None:planner['lin_time_parametrization']=dict(lin_timing,applied='fallback' not in lin_timing)
        if extra_planner:planner.update(extra_planner)
        if stage in ('return','transfer') and context.get('attachment'):
            # loaded_payload_layout_clearance: checked before the audit is queued,
            # so a loaded return below the minimum never occupies the check pool.
            verdict=self.payload_layout_verdict(prepared,context)
            if verdict is not None:
                planner['loaded_payload_layout_clearance']=verdict
                if verdict['status']=='BELOW_MINIMUM':
                    progress(f'{stage} 携箱离布局 {self.layout_text(verdict)}，不足 {verdict["minimum_m"]*100:.0f} cm，放弃这条')
                    raise SegmentRejected(stage,stage+':PAYLOAD_LAYOUT_CLEARANCE:'+json.dumps(verdict,ensure_ascii=False,default=str)[:300],
                                          dict(status='PAYLOAD_LAYOUT_CLEARANCE',failure=verdict))
                if verdict['status']=='MINIMUM_ONLY':
                    progress(f'{stage} 携箱离布局 {self.layout_text(verdict)}，未到 {verdict["preferred_m"]*100:.0f} cm，先作备用，继续找')
        segment=dict(stage=stage,record=record,prepared=prepared,context=context,native_result=result,planner=planner)
        # pipelined_audits: the scheduler queues this segment's unchanged audit now.
        hook=getattr(self,'segment_ready_hook',None)
        if hook is not None and getattr(_LOOP_REFERENCE,'planner',None)!=id(self):hook(folder,segment)
        return segment
    # -- candidate_loop_implementation, slice SEGMENT (round 2 section 4 step 1) ---------------------
    def native_segment_scope(self,context,stage,linear,via,ompl_only,client):
        """None when this segment is planned by sc_plan_segment, else the reason it stays in Python.

        The slice covers plan_segment for the field variant's settings (LIN ladder, PATH_TOPP, the native
        prepare with the slowdown search); a segment outside them is planned by the Python code (the
        reference), never by a partial native path."""
        if 'SEGMENT' not in candidate_loop_parts(getattr(self,'site',None)):return 'SWITCH_OFF'
        if getattr(_LOOP_REFERENCE,'planner',None)==id(self):return 'VERIFY_PYTHON_REFERENCE'
        if via is not None:return 'APPROACH_VIA'
        if ompl_only:return 'OMPL_ONLY'
        if getattr(self,'fast_tier',False):return 'FAST_TIER'
        if stage in ('return','transfer') and context.get('attachment'):return 'LOADED_LAYOUT_VERDICT'
        if getattr(client,'prepare_segment',None) is not None:return 'REPLAY_CLIENT'
        if linear and not self.site.get('native_lin_ladder'):return 'LIN_WITHOUT_LADDER'
        if self.site.get('prepare_implementation','PYTHON')!='NATIVE_LIBRARY' or not self.site.get('analytic_send_slowdown'):
            return 'PREPARE_NOT_NATIVE_SEARCH'
        return None
    def native_plan_segment(self,context,goal,stage,scale,folder,progress,linear,cancelled,record,client,req):
        """plan_segment with its native part (Pilz / OMPL fallback, PATH_TOPP retime, prepare search, LIN
        limit re-plans) in one sc_plan_segment request. Every sub-call record, progress message, exception
        and later check is the Python code's (records written from the reply in the same order and form;
        the exceptions raised where plan_segment raises them); the retime is bitwise lin_retiming.retime
        and the prepare is the native_prepare.h of libm710_prepare."""
        from dataclasses import asdict
        from . import native_kernels
        from . import native_prepare
        client=client or self.client
        lane_identity=dict(op='sc_plan_segment',implementation='NATIVE_IN_PROCESS',slice='SEGMENT')
        sent=self.with_scene_handle(req,client,folder,cancelled) if self.enabled('scene_handles') else req
        payload_reach=0.
        if context.get('attachment'):
            a=context['attachment']
            payload_reach=float(np.linalg.norm(corners(a['pose'],a['size']),axis=1).max())
        retime_spec=None
        if linear and (self.site.get('lin_time_parametrization') or {}).get('mode')=='PATH_TOPP':
            from .lin_retiming import RetimingUnavailable
            try:cartesian=self.lin_cartesian_limits()
            except RetimingUnavailable:cartesian=None
            if cartesian is not None:
                chain=native_kernels._tcp_chain(self.coordinate_model)
                _,_,vmax,amax=self.limits.arrays()
                retime_spec=dict(chain=dict(base=chain['base'].tolist(),origins=chain['origins'].tolist(),q_index=list(chain['q_index']),
                                            axes=chain['axes'].tolist(),types=list(chain['types']),link6=list(chain['link6']),
                                            world=chain['world'].tolist(),tool=chain['tool'].tolist()),
                                 velocity=np.asarray(vmax,float).tolist(),acceleration=np.asarray(amax,float).tolist(),cartesian=cartesian,
                                 fraction=float(self.site['lin_time_parametrization'].get('joint_limit_fraction',.95)))
        ompl_budget=planning_early_stop.ompl_budget(self.site,stage,'q_goal' in req,self.site.get('native_ompl_budget_s',req['allowed_planning_time_s']))
        op=dict(op='sc_plan_segment',identity=self.init['identity'],request=sent,record=record,stage=stage,linear=bool(linear),
                ladder=bool(linear and self.site.get('native_lin_ladder')),lin_retry_scales=list(LIN_RETRY_SCALES),
                lin_retry_scales_named=[[f,f'{f:g}'] for f in LIN_RETRY_SCALES],
                deferred_output_status=DEFERRED_OUTPUT,deferred_solution_check=SOLUTION_CHECK_DEFERRED,
                ompl=dict(planner_id='RRTConnectkConfigDefault',allowed_planning_time_s=ompl_budget,
                          deferred_replacement='CLEARANCE_PREDICATE' if self.site.get('solution_path_check','PIPELINE')=='CLEARANCE_PREDICATE' else None,
                          not_started_when_short=self.site.get('deadline_ompl_fallback','CAPPED_BY_DEADLINE')=='NOT_STARTED_WHEN_SHORT'),
                retime=retime_spec,
                prepare=dict(limits=asdict(self.limits),scale=float(scale),period_s=float(self.config['period_s']),
                             reach_bound_m=float(self.reach_bound+payload_reach),slowdown_steps=list(SEND_SLOWDOWN_STEPS),
                             probe_grid=self.site.get('sent_path_probe','SENT_GRID')),
                task_id=getattr(self,'task_id',None) or folder.name,journal_directory=str(Path(folder).resolve()),
                deadline=None if self.deadline is None else dict(deadline_monotonic_s=self.deadline,reply_reserve_s=DEADLINE_REPLY_RESERVE_S,
                                                                 reference_monotonic_s=self.deadline_reference))
        first=record+('-pilz-ladder' if op['ladder'] else '-pilz')
        pending_path=folder/(first+'-native.json')
        first_request=dict(sent,lin_retry_scales=list(LIN_RETRY_SCALES)) if op['ladder'] else sent
        pending=dict(request=first_request,status='PENDING_IN_SEGMENT_REQUEST',native_lane=lane_identity)
        timing.write_json(pending_path,pending,'native-record:pending')
        timeout=600.
        started=time.monotonic()
        try:
            with timing.span('plan.native_segment',stage=stage,record=record):
                if self.deadline is not None:
                    reply=self.bounded_request(client,self.deadline_fields(op,timeout-10.),timeout,cancelled,record+'-segment')
                else:reply=timing.native_request(client,dict(op,request_budget_s=timeout-10.),timeout=timeout,cancelled=cancelled,record=record+'-segment')
        except Exception as error:
            pending.update(status='REQUEST_FAILED',error=str(error),elapsed_s=time.monotonic()-started)
            self.write_evidence(pending_path,pending,'native-record:final')
            if isinstance(error,PlanningBudgetExhausted):raise
            if DEADLINE_EXPIRED in str(error):raise PlanningBudgetExhausted('NATIVE_DEADLINE',record+'-segment') from error
            raise RuntimeError(f'{record}-segment:{error}') from error
        if reply.get('status')!='SEGMENT_DONE':raise RuntimeError(f'{record}-segment:NATIVE_SEGMENT_REPLY_INVALID:{str(reply)[:300]}')
        # Sub-call records, in order, as native_call / deadline_native_call write them.
        result=None
        for sub in reply.get('subs') or []:
            name=sub['name'];path=folder/(name+'-native.json');res=sub['result']
            if self.deadline is not None:
                rec=dict(request=sub['request'],status='REPLIED',
                         ipc_timeout_s=min(120,self.deadline-sub['dispatched_monotonic_s']+DEADLINE_IPC_GRACE_S),
                         planning_deadline=dict(absolute_monotonic_s=self.deadline,reply_reserve_s=DEADLINE_REPLY_RESERVE_S,
                                                solver_budget_from_deadline=bool(sub['solver_budget_from_deadline'])))
            else:rec=dict(request=sub['request'],status='REPLIED',ipc_timeout_s=120)
            rec.update(result=res,elapsed_s=sub['elapsed_s'],native_lane=dict(lane_identity,index=sub['index']))
            if res.get('status')=='ERROR':
                detail=str(res.get('detail','MOVEIT2_ERROR'))
                rec.update(status='REQUEST_FAILED',error=detail);rec.pop('result',None)
                self.write_evidence(path,rec,'native-record:final')
                if DEADLINE_EXPIRED in detail:raise PlanningBudgetExhausted('NATIVE_DEADLINE',name)
                raise RuntimeError(f'{name}:{detail}；详情：{path.name}')
            if sub.get('deadline_outcome'):
                rec['status']='PLANNING_BUDGET_EXHAUSTED';self.write_evidence(path,rec,'native-record:final')
                raise PlanningBudgetExhausted('NATIVE_DEADLINE',name)
            self.write_evidence(path,rec,'native-record:final')
            if name==first and op['ladder']:
                ladder=res.get('lin_retry') or {}
                for attempt in (ladder.get('attempts') or [])[1:]:
                    progress(f'{stage} 直线规划未通过，以 {attempt["velocity_scale"]:g} 倍速度/加速度重新原生规划（同一请求内）')
                if 'final_velocity_scale' in ladder:
                    req.update(velocity_scale=float(ladder['final_velocity_scale']),acceleration_scale=float(ladder['final_acceleration_scale']))
                result=res
            elif name==first:result=res
            elif name==record+'-ompl':
                req.update(pipeline_id='ompl',planner_id=op['ompl']['planner_id'],allowed_planning_time_s=ompl_budget)
                if req.get('solution_path_check')==SOLUTION_CHECK_DEFERRED:
                    if op['ompl']['deferred_replacement']:req['solution_path_check']=op['ompl']['deferred_replacement']
                    else:req.pop('solution_path_check')
                result=res
            elif name.startswith(record+'-pilz-limit-s'):
                factor=float(sub['request']['velocity_scale'])
                req.update(velocity_scale=factor,acceleration_scale=factor)
        if reply.get('stopped'):
            stopped=str(reply['stopped'])
            if stopped=='PLANNING_BUDGET_EXHAUSTED_BEFORE_DISPATCH':raise PlanningBudgetExhausted('BEFORE_DISPATCH','plan')
            if 'BUDGET' in stopped or stopped=='DEADLINE_OUTCOME':raise PlanningBudgetExhausted('NATIVE_DEADLINE',record+'-segment')
            if stopped=='CANCELLED':raise ValueError('CANCELLED')
            raise RuntimeError(f'{record}-segment:NATIVE_SEGMENT_STOPPED:{stopped}')
        outcome=reply.get('outcome')
        if outcome=='OMPL_NOT_STARTED':
            info=reply['ompl_not_started']
            req.update(pipeline_id='ompl',planner_id=op['ompl']['planner_id'],allowed_planning_time_s=ompl_budget)
            if req.get('solution_path_check')==SOLUTION_CHECK_DEFERRED:
                if op['ompl']['deferred_replacement']:req['solution_path_check']=op['ompl']['deferred_replacement']
                else:req.pop('solution_path_check')
            left=float(info['remaining_native_s'])
            skipped=dict(status='NOT_DISPATCHED',reason=FALLBACK_NOT_STARTED,stage=stage,record=record,
                         remaining_native_s=left,ompl_budget_s=req['allowed_planning_time_s'],pilz_status=info.get('pilz_status'),
                         rule='UNIFIED_DEADLINE_LEFT_LESS_THAN_OMPL_BUDGET; CANDIDATE_UNSEARCHED_NOT_INFEASIBLE')
            self.write_evidence(folder/(record+'-ompl-native.json'),dict(request=req,**skipped),'native-record:not-dispatched')
            with self.pool_lock:self.fallback_not_started.setdefault(folder.name,[]).append(dict(stage=stage,record=record,remaining_native_s=left))
            progress(f'{stage} 直连未通过，剩余规划时间 {max(left,0.):.2f} s 不足 OMPL 预算 {req["allowed_planning_time_s"]:g} s，未启动避让搜索；本候选记为未搜索')
            raise SegmentRejected(stage,f'{stage}:NATIVE_REJECTED:{FALLBACK_NOT_STARTED}',dict(skipped,status=FALLBACK_NOT_STARTED))
        if result is None:raise RuntimeError(f'{record}-segment:NATIVE_SEGMENT_NO_PLAN_RESULT:{outcome}')
        after=reply.get('result_after_planning',result)
        self.write_evidence(folder/(record+'-native.json'),dict(request=req,result=after),'segment-native.json')
        accepted={'PASS'}|({DEFERRED_OUTPUT} if req.get('defer_output_check_to_sent_path') else set())
        if after.get('status')!='SUCCESS' or after.get('native_output_status') not in accepted:
            raise SegmentRejected(stage,stage+':NATIVE_REJECTED:'+str(after.get('failure',after.get('status'))),after)
        if outcome=='DEFERRAL_NOT_CONFIRMED':raise RuntimeError(reply['error'])
        if outcome=='RETIME_DELEGATED_TO_PYTHON':
            # A path the C++ retime does not cover (a three-point spline): the rest of plan_segment in Python.
            def confirm_deferral(result):
                if req.get('solution_path_check')==SOLUTION_CHECK_DEFERRED and (result.get('solution_path_check') or {}).get('mode')!=SOLUTION_CHECK_DEFERRED:
                    raise RuntimeError('SOLUTION_CHECK_DEFERRAL_NOT_CONFIRMED_BY_WORKER:'+str(result.get('solution_path_check')))
            prepared,lin_timing,after=self._segment_prepare(req,after,context,stage,record,folder,progress,scale,linear,cancelled,client,
                                                            self.send_preparers(client),accepted,confirm_deferral)
            return self._finish_segment(context,stage,record,req,after,prepared,lin_timing,scale,False,folder,progress,
                                        dict(candidate_loop=dict(lane_identity,retime='DELEGATED_TO_PYTHON_THREE_POINT_SPLINE')))
        for event in reply.get('events') or []:
            if event['event']=='RETIME_NOT_USED':progress(f'{record} 沿直线重新定时未采用（{str(event["error"])[:80]}），保留原速度剖面')
            elif event['event']=='LIN_LIMIT_REPLAN':
                progress(f'{stage} 插值后仍超出关节限值（{event["error"]}），以 {event["factor"]:g} 倍速度/加速度重新原生规划')
        final=reply.get('result')
        if outcome=='RAISE_VALUE_ERROR':
            if reply.get('result_coincident_knots_merged'):after['coincident_knots_merged']=reply['result_coincident_knots_merged']
            raise ValueError(reply['error'])
        if outcome!='PREPARED':raise RuntimeError(f'{record}-segment:NATIVE_SEGMENT_OUTCOME:{outcome}')
        if reply.get('limit_replan_record'):
            result=final
            self.write_evidence(folder/(record+'-native.json'),dict(request=req,result=result),'segment-native.json')
        else:result=after
        if reply.get('result_coincident_knots_merged'):result['coincident_knots_merged']=reply['result_coincident_knots_merged']
        p=reply['prepared'];_,identity=native_prepare.load()
        lin_timing=reply.get('lin_timing')
        source=p['source_points']
        if lin_timing is not None and 'fallback' not in lin_timing:
            # lin_retiming._knots builds each knot as dict(t, q, v, a); the reply's objects come key-sorted.
            source=[dict(t=k['t'],q=k['q'],v=k['v'],a=k['a']) for k in source]
        prepared=native_prepare.assemble(source,self.limits,float(p['time_scale']),float(op['prepare']['period_s']),
                                         op['prepare']['reach_bound_m'],op['prepare']['probe_grid'],p['t'],p['q'],p['v'],p['a'],
                                         p['collision_path'],p['speed_bounds'],p['per_interval'],p['scalars'],
                                         dict(identity,executed_in='WORKER_SC_PLAN_SEGMENT_SAME_HEADER'))
        factor=float(p['factor']);attempts=p.get('attempts') or []
        if factor!=SEND_SLOWDOWN_STEPS[0]:
            progress(f'{record} 插值后超出关节限值（'+'；'.join(f"×{a['factor']:g} {a['result']}" for a in attempts)+f'），发送时间放大到 ×{scale*factor:g}')
        segment=self._finish_segment(context,stage,record,req,result,prepared,lin_timing,scale,False,folder,progress,
                                     dict(candidate_loop=lane_identity))
        if os.environ.get('ECO65_VERIFY_CANDIDATE_LOOP')=='1':self.verify_native_segment(segment,context,goal,stage,scale,folder,linear,cancelled,record,client)
        return segment
    def verify_native_segment(self,segment,context,goal,stage,scale,folder,linear,cancelled,record,client):
        """ECO65_VERIFY_CANDIDATE_LOOP=1 (measurement only): the same segment again by the Python code (its
        own native requests, records under '<record>-loop-verify'); the prepared send, the native result's
        decision fields and the planner record must agree to rounding (D9, round 3: sent points 1e-12 rad,
        times 1e-9 s, every label and decision identical), else CANDIDATE_LOOP_MISMATCH."""
        try:
            _LOOP_REFERENCE.planner=id(self)
            reference=self.plan_segment(context,goal,stage,scale,folder,lambda _:None,linear,cancelled,record+'-loop-verify',client)
        finally:
            _LOOP_REFERENCE.planner=None
        def key(s):
            pr=s['prepared'];pl={k:v for k,v in s['planner'].items() if k!='candidate_loop'}
            if isinstance(pl.get('lin_time_parametrization'),dict):pl['lin_time_parametrization']=dict(pl['lin_time_parametrization'])
            return json.dumps(dict(points=pr['points'],collision_path=pr['collision_path'],time_scale=pr['time_scale'],
                                   send=pr['send_duration_s'],planner=pl,status=s['native_result'].get('status'),
                                   output=s['native_result'].get('native_output_status')),sort_keys=True,default=str)
        loop_verify_compare(self,folder,record,json.loads(key(segment)),json.loads(key(reference)))
    # (outward along the gripped face normal, up) moves of the carried carton.
    RETURN_RETRY_MOVES_M=((0.,.06),(0.,.12),(.06,0.),(.12,0.),(.06,.06),(.12,.06))
    def via_legs(self,context,knots,folder,name,cancelled,client,cache):
        """Joint-line checks of consecutive knots (loaded-return context), the
        first failing leg ending the list; ``cache`` reuses a leg already
        checked in this return search (same context, same end states)."""
        legs=[]
        for n in range(len(knots)-1):
            key=(tuple(np.round(knots[n],9)),tuple(np.round(knots[n+1],9)))
            if key not in cache:cache[key]=self.joint_line_check(context,knots[n],knots[n+1],folder,f'{name}-{n+1}',cancelled,client)
            legs.append(dict(cache[key]))
            if not legs[-1]['clear']:break
        return legs,len(legs)==len(knots)-1 and all(l['clear'] for l in legs)
    def return_retry_via(self,context,qe,goal,folder,cancelled=None,record='detach',client=None,world=None):
        """loaded_return_retry via points: the mirrored approach vias
        (return_via), then (loaded_return_centre_via, with the scene ``world``)
        the carried carton pulled out and moved to the free lane centre before
        it turns (return_centre_via), then a vertical lift of the carried carton first (TCP
        +6 / +12 cm, same orientation, the IK solution nearest the detach end),
        alone or followed by the mirrored via of the lifted configuration
        (attitude kept, any back tilt); also a further outward retreat along
        the gripped face normal (+6 / +12 cm, optionally lifted 6 cm).
        Implementer's values 2026-11-28 pending user review (layer 12 has
        269 mm free above the stack). None when no option's joint lines pass."""
        cache={}
        # Order (user decision 2026-11-30 "把中间点放回最前"): the mirrored vias
        # first, then the point above the release, then the lane centre and lift.
        found=self.return_via(context,qe,goal,folder,cancelled,record,client,cache)
        if found is not None:return found
        if return_above_release_enabled(self.site):
            found=self.return_above_release(context,qe,goal,folder,cancelled,record,client,cache)
            if found is not None:return found
        if world is not None and return_centre_via_enabled(self.site):
            found=self.return_centre_via(context,qe,goal,world,folder,cancelled,record,client,cache)
            if found is not None:return found
        if not return_lift_enabled(self.site):return None
        lower,upper,_,_=self.limits.arrays()
        T=np.asarray(self.coordinate_model.tcp(np.asarray(qe,float)),float);options=[]
        outward=-T[:3,2]   # the TCP z axis points into the gripped face
        for out,lift in self.RETURN_RETRY_MOVES_M:
            goal_pose=T.copy();goal_pose[:3,3]+=outward*out;goal_pose[2,3]+=lift
            tag=f'{int(out*1000)}-{int(lift*1000)}'
            sols,_=self.endpoint_ik(goal_pose,[list(qe)],folder,f'return-lift-{record}-{tag}mm-ik',cancelled,list(qe),client)
            if not sols:continue
            up=min(sols,key=lambda x:float(np.abs(np.asarray(x)-np.asarray(qe)).sum()))
            options.append((tag,None,[list(map(float,up))]))
            options+=[(tag,back,[list(map(float,up)),m]) for back,m in approach_vias(goal,up,lower,upper,*return_via_wrist(getattr(self,'site',None),up,goal))]
        rows=[]
        def evaluate(k,option,worker):
            lift,back,vias=option
            knots=[list(map(float,qe))]+vias+[list(map(float,goal))]
            legs,clear=self.via_legs(context,knots,folder,f'return-lift-{record}-{lift}-{len(vias)}-{k}',cancelled,worker,cache)
            return dict(vias=vias,outward_up_mm=lift,arm_back_deg=back,legs=legs,conclusion='PASS' if clear else 'RETURN_LIFT_VIA_REJECTED'),clear
        try:
            found=self.first_clear_option(options,evaluate,rows,client) if options else None
            return None if found is None else options[found][2]
        finally:self.write_evidence(folder/f'return-lift-{record}.json',rows,'return-lift.json',ensure_ascii=False)
    # ordered_parallel_via_screen (2026-11-30): at most this many options are
    # screened at once, each on its own native worker.
    VIA_SCREEN_WIDTH=6
    def first_clear_option(self,options,evaluate,rows,client=None):
        """Index of the first option, in the given order, whose ``evaluate(k,
        option, worker) -> (row, clear)`` is clear; None when none is. ``rows``
        receives the rows of the options up to that one, in order, exactly as
        the sequential loop appends them (a later option screened at the same
        time is not recorded). Options are screened sequentially on ``client``,
        or (ordered_parallel_via_screen) concurrently on up to VIA_SCREEN_WIDTH
        live native workers: every option's joint-line checks are the same
        deterministic requests, so the chosen option is the sequential one. An
        error of an option before the chosen one is raised as sequentially."""
        workers=[client if client is not None else getattr(self,'client',None)]
        if self.site.get('ordered_parallel_via_screen') and len(options)>1:
            workers+=[w for w in self.checkers() if w is not workers[0]][:self.VIA_SCREEN_WIDTH-1]
        if len(workers)==1:
            for k,option in enumerate(options):
                row,clear=evaluate(k,option,workers[0]);rows.append(row)
                if clear:return k
            return None
        free=queue.Queue()
        for w in workers:free.put(w)
        def run(k):
            worker=free.get()
            try:return evaluate(k,options[k],worker)
            finally:free.put(worker)
        executor=ThreadPoolExecutor(max_workers=len(workers),thread_name_prefix='via-screen')
        try:
            futures=[executor.submit(run,k) for k in range(len(options))]
            with timing.span('search.via_screen_parallel',options=len(options),workers=len(workers)):
                for k,future in enumerate(futures):
                    row,clear=future.result();rows.append(row)
                    if clear:return k
            return None
        finally:executor.shutdown(wait=True,cancel_futures=True)
    def return_above_release(self,context,qe,goal,folder,cancelled=None,record='detach',client=None,cache=None):
        """loaded_return_above_release (see return_above_release_enabled): via
        points ending at the configuration straight above the release (TCP
        ABOVE_RELEASE_HEIGHTS_M higher, same orientation, IK nearest the release
        configuration ``goal``), alone or after the mirrored attitude-keeping
        via of that configuration; the last leg is the short descent onto the
        release. The first option whose joint lines all pass the unchanged
        loaded-return screen; None otherwise."""
        rows=[];cache={} if cache is None else cache;lower,upper,_,_=self.limits.arrays()
        goal=list(map(float,goal));qe=list(map(float,qe))
        Tr=np.asarray(self.coordinate_model.tcp(np.asarray(goal)),float)
        try:
            highs=[]
            for height in ABOVE_RELEASE_HEIGHTS_M:
                tag=f'{int(round(height*1000))}';pose=Tr.copy();pose[2,3]+=height
                sols,_=self.endpoint_ik(pose,[goal],folder,f'return-above-{record}-{tag}mm-ik',cancelled,goal,client)
                if not sols:
                    rows.append(dict(height_m=height,conclusion='NO_IK_ABOVE_RELEASE'));continue
                high=list(map(float,min(sols,key=lambda x:float(np.abs(np.asarray(x)-np.asarray(goal)).sum()))))
                step=float(np.degrees(np.max(np.abs(np.asarray(high)-np.asarray(goal)))))
                if step>ABOVE_RELEASE_MAX_BRANCH_STEP_DEG:
                    rows.append(dict(height_m=height,q_above=high,max_joint_step_deg=step,conclusion='IK_BRANCH_JUMP_ABOVE_RELEASE'));continue
                highs.append((height,tag,high))
            # Every height directly first, then through the mirrored via of each.
            options=[(height,tag,high,None,[high]) for height,tag,high in highs]
            options+=[(height,tag,high,back,[m,high]) for height,tag,high in highs for back,m in approach_vias(high,qe,lower,upper,*return_via_wrist(getattr(self,'site',None),qe,high))]
            def evaluate(k,option,worker):
                height,tag,high,back,vias=option
                legs,clear=self.via_legs(context,[qe]+vias+[goal],folder,f'return-above-{record}-{tag}-{"d" if back is None else f"{back:g}"}',
                                         cancelled,worker,cache)
                return dict(height_m=height,q_above=high,vias=vias,arm_back_deg=back,legs=legs,
                            conclusion='PASS' if clear else 'RETURN_ABOVE_RELEASE_REJECTED'),clear
            found=self.first_clear_option(options,evaluate,rows,client)
            return None if found is None else options[found][4]
        finally:self.write_evidence(folder/f'return-above-{record}.json',rows,'return-above.json',ensure_ascii=False)
    def return_via(self,context,qe,goal,folder,cancelled=None,record='detach',client=None,cache=None):
        """approach_via_point, loaded return: the mirror of the approach vias
        (start posture with J1 and the wrist still at the detach end; upper arm
        tilted back toward the J1 axis and away from the stack, any angle up to
        the official J2 bound, 2026-11-28 "大臂向后倒不受限制"), J4 compensated
        so the carried carton keeps its detach-end attitude (2026-11-28 "中间点同步
        补偿 J4"); the first whose joint lines pass the unchanged loaded-return
        check, two legs before three; None keeps the direct return."""
        rows=[];cache={} if cache is None else cache;lower,upper,_,_=self.limits.arrays()
        mirrored=approach_vias(goal,qe,lower,upper,*return_via_wrist(getattr(self,'site',None),qe,goal))
        options=[(back,[m]) for back,m in mirrored]
        # Three legs: arm back to the start posture, then J1 alone (the wrist,
        # hence the carried carton's attitude, unchanged), then the wrist at
        # the start heading.
        options+=[(back,[m,[float(goal[0])]+list(m[1:])]) for back,m in mirrored]
        def evaluate(k,option,worker):
            back,vias=option
            knots=[list(map(float,qe))]+vias+[list(map(float,goal))]
            legs,clear=self.via_legs(context,knots,folder,f'return-via-{record}-{back:g}-{len(vias)}',cancelled,worker,cache)
            return dict(vias=vias,arm_back_deg=back,legs=legs,conclusion='PASS' if clear else 'RETURN_VIA_REJECTED'),clear
        try:
            found=self.first_clear_option(options,evaluate,rows,client)
            return None if found is None else options[found][1]
        finally:self.write_evidence(folder/f'return-via-{record}.json',rows,'return-via.json',ensure_ascii=False)
    # Largest joint change between two consecutive knots of one straight
    # Cartesian move (implementer's value 2026-11-29): a larger one is an IK
    # branch change, not a small step of the same motion.
    CENTRE_VIA_MAX_KNOT_STEP_DEG=30.
    def return_centre_via(self,context,qe,goal,world,folder,cancelled=None,record='detach',client=None,cache=None):
        """loaded_return_centre_via (see return_centre_via_enabled): IK knots
        of a straight retreat by CENTRE_VIA_RETREATS_M along the gripped face
        normal and then a straight sideways move (base Y, TCP orientation of
        the detach end kept) to the middle of the free lane around the carried
        carton; from the last knot the release goal directly, or through the
        mirrored attitude-keeping vias of return_via (two legs, then three).
        The first option whose joint lines all pass the unchanged loaded-return
        screen; None otherwise."""
        cache={} if cache is None else cache;rows=[];lower,upper,_,_=self.limits.arrays()
        attached=context.get('attachment')   # the carried carton {id, size, pose in the flange frame}
        if not attached:return None
        qe=list(map(float,qe));T=np.asarray(self.coordinate_model.tcp(np.asarray(qe)),float)
        flange=T@np.linalg.inv(self.coordinate_model.tool.matrix)
        lo,hi=object_aabb(dict(pose=flange@np.asarray(attached['pose'],float),size=attached['size']))
        outward=-T[:3,2]   # the TCP z axis points into the gripped face
        try:
            for retreat in CENTRE_VIA_RETREATS_M:
                tag=f'{int(round(retreat*1000))}';move=outward*retreat
                lane=free_lane(world,lo+move,hi+move,exclude={attached['id']})
                row=dict(retreat_m=retreat,lane_y_m=None if lane is None else list(lane))
                if lane is None:
                    rows.append(dict(row,conclusion='NO_BOUNDED_FREE_LANE'));continue
                shift=np.zeros(3);shift[1]=(lane[0]+lane[1])/2-float(lo[1]+hi[1])/2;row['shift_y_m']=float(shift[1])
                if abs(shift[1])<CENTRE_VIA_MIN_SHIFT_M:
                    rows.append(dict(row,conclusion='ALREADY_IN_LANE_CENTRE'));continue
                knots=[];seed=qe;failure=None
                for k,p in enumerate(centre_via_points(T[:3,3],outward,shift,retreat)):
                    pose=T.copy();pose[:3,3]=p
                    sols,_=self.endpoint_ik(pose,[seed],folder,f'return-centre-{record}-{tag}-{k}-ik',cancelled,seed,client)
                    if not sols:failure=f'NO_IK_KNOT_{k}';break
                    nxt=list(map(float,min(sols,key=lambda x:float(np.abs(np.asarray(x)-np.asarray(seed)).sum()))))
                    if float(np.degrees(np.max(np.abs(np.asarray(nxt)-np.asarray(seed)))))>self.CENTRE_VIA_MAX_KNOT_STEP_DEG:
                        failure=f'IK_BRANCH_JUMP_KNOT_{k}';break
                    knots.append(nxt);seed=nxt
                if failure is not None:
                    rows.append(dict(row,knots=knots,conclusion=failure));continue
                centre=knots[-1];mirrored=approach_vias(goal,centre,lower,upper,*return_via_wrist(getattr(self,'site',None),centre,goal))
                options=[(None,[])]+[(back,[m]) for back,m in mirrored]
                options+=[(back,[m,[float(goal[0])]+list(m[1:])]) for back,m in mirrored]
                for back,extra in options:
                    vias=knots+extra;path=[qe]+vias+[list(map(float,goal))]
                    legs,clear=self.via_legs(context,path,folder,f'return-centre-{record}-{tag}-{"d" if back is None else f"{back:g}"}-{len(extra)}',
                                             cancelled,client,cache)
                    rows.append(dict(row,vias=vias,centre_knots=len(knots),arm_back_deg=back,legs=legs,
                                     conclusion='PASS' if clear else 'RETURN_CENTRE_VIA_REJECTED'))
                    if clear:return vias
            return None
        finally:self.write_evidence(folder/f'return-centre-{record}.json',rows,'return-centre.json',ensure_ascii=False)
    def plan_via(self,context,goal,via,req,folder,record,progress,cancelled=None,client=None):
        """approach_via_point: two Pilz PTPs (start -> via, via -> goal; the
        approach, and its mirror for the loaded return) in the
        same scene and policy, joined at rest into one native result; None
        (the direct request follows) when either leg is not planned."""
        vias=[list(map(float,v)) for v in via] if np.asarray(via).ndim==2 else [list(map(float,via))]
        progress(f'{record} 经 {len(vias)} 个中间点规划：'+'；'.join('  '.join(f'{x:.1f}' for x in np.degrees(v))+'°' for v in vias))
        knots=[list(map(float,context['q_start']))]+vias+[list(map(float,goal))];legs=[]
        for n,(start,end) in enumerate(zip(knots[:-1],knots[1:]),1):
            leg=dict(self.plan_request(dict(context,q_start=list(map(float,start))),list(map(float,end)),False),
                     **{k:req[k] for k in ('defer_output_check_to_sent_path','solution_path_check') if k in req})
            result=self.native_call(leg,folder,f'{record}-via{n}-pilz',120,cancelled,client)
            accepted={'PASS'}|({DEFERRED_OUTPUT} if leg.get('defer_output_check_to_sent_path') else set())
            if result.get('status')!='SUCCESS' or result.get('native_output_status') not in accepted or len(result.get('points') or [])<2:
                progress(f'{record} 中间点第 {n} 段未规划出（{result.get("status")}），改走直连');return None
            legs.append(result)
        points=list(legs[0]['points'])
        for leg in legs[1:]:
            nxt=leg['points']
            if np.max(abs(np.asarray(points[-1]['q'])-np.asarray(nxt[0]['q'])))>1e-6:return None
            offset=float(points[-1]['t']);points+=[dict(p,t=float(p['t'])+offset) for p in nxt[1:]]
        status=next((l['native_output_status'] for l in legs if l['native_output_status']!='PASS'),'PASS')
        evidence=dict(via=vias,legs=[dict(status=l['status'],native_output_status=l['native_output_status'],
                                          points=len(l['points'])) for l in legs],
                      rule='TWO_PILZ_PTP_JOINED_AT_REST_ONE_SEGMENT_FULL_SENT_PATH_AUDIT')
        blended=self.blend_via_path(context,knots,folder,record,progress,cancelled,client)
        from .via_blend import policy as via_blend_policy
        if blended is None and (via_blend_policy(getattr(self,'site',None)) or {}).get('without_blend')=='NOT_USED':
            # via_blend.without_blend NOT_USED (user 2026-12-17 "用a"): no stop at a via; the direct request follows.
            progress(f'{record} 过中间点的圆角都没通过检查，不在中间点停车，改走直连');return None
        if blended is not None:
            points,evidence['blend']=blended
            evidence['rule']='VIAS_BLENDED_SCREENED_PATH_TOPP_ONE_SEGMENT_FULL_SENT_PATH_AUDIT'
        elif blended is None and getattr(self,'_last_blend',None):evidence['blend']=self._last_blend
        return dict(legs[-1],points=points,native_output_status=status,approach_via=evidence)
    def blend_via_path(self,context,knots,folder,record,progress,cancelled=None,client=None):
        """via_blend (via_blend.py): (points, evidence) of the corner-rounded,
        screened and retimed path through the vias, or None (joined at rest)."""
        from .via_blend import policy,blended_path,retime_joint_path,BlendUnavailable
        self._last_blend=None
        rule=policy(getattr(self,'site',None))
        if rule is None:return None
        tries=[];_,_,vmax,amax=self.limits.arrays()
        fraction=float(((getattr(self,'site',None) or {}).get('lin_time_parametrization') or {}).get('joint_limit_fraction',.95))
        for f in rule['fractions']:
            try:samples,info=blended_path(knots,f)
            except BlendUnavailable as error:tries.append(dict(fraction=f,conclusion=str(error)));continue
            check=dict(context,q_start=list(map(float,knots[0])),op='validate',probe_path=[list(map(float,x)) for x in samples])
            audit=self.audit_method(context)
            if audit in ('ADAPTIVE','ADAPTIVE_CONTACT'):
                check['sent_path_audit']=audit
                # This request had kept the PER_GROUP proof; near pairs need PER_BODY, like the other adaptive audits.
                near=near_pairs.fields(self.site)
                if near:check.update(near,adaptive_constraints='PER_BODY')
            with timing.span('plan.via_blend_screen',samples=len(samples)):
                result=self.native_call(check,folder,f'{record}-blend-{int(round(f*100))}',120,cancelled,client)
            clear=bool(result.get('native_valid') and result.get('legacy_intersection_valid') and result.get('path_failure') is None)
            row=dict(info,screen='PASS' if clear else 'REJECTED',
                     failure=None if clear else {k:v for k,v in (result.get('path_failure') or result.get('failure') or {}).items()
                                                 if k in ('pair','edge','fraction','surface_distance_m','reason')} if isinstance(result.get('path_failure') or result.get('failure'),dict) else None)
            if not clear:tries.append(row);continue
            try:points,timing_info=retime_joint_path(samples,vmax,amax,fraction)
            except BlendUnavailable as error:tries.append(dict(row,conclusion=str(error)));continue
            tries.append(dict(row,conclusion='USED',timing=timing_info))
            progress(f'{record} 过中间点不停（圆角 {f:.0%}，偏离中间点最多 {info["corner_offset_deg_max"]:.1f}°，运动 {timing_info["duration_s"]:.1f} s）')
            return points,dict(rule['mode'] and dict(mode=rule['mode'],tries=tries))
        self._last_blend=dict(mode=rule['mode'],tries=tries,conclusion='JOINED_AT_REST_NO_BLEND_PASSED')
        progress(f'{record} 过中间点圆滑过渡未通过检查，保留在中间点停顿')
        return None
    def lin_cartesian_limits(self):
        """The Cartesian limits the worker's Pilz planner is configured with (model parameters)."""
        from .lin_retiming import RetimingUnavailable
        params=(getattr(self,'init',None) or {}).get('parameters') or {}
        key='robot_description_planning.cartesian_limits.'
        if not all(key+k in params for k in ('max_trans_vel','max_trans_acc','max_rot_vel')):
            raise RetimingUnavailable('LIN_RETIME_CARTESIAN_LIMITS_UNKNOWN')
        return dict(velocity_m_s=float(params[key+'max_trans_vel']),acceleration_m_s2=float(params[key+'max_trans_acc']),
                    rotation_rad_s=float(params[key+'max_rot_vel']))
    def retime_line(self,points):
        """Decision D: knots of the time-optimal parametrisation of a Pilz LIN path (lin_retiming.retime).

        Joint limits: the execution limits (self.limits) times the configured
        fraction; TCP limits: the Cartesian limits the worker's Pilz planner is
        configured with (model parameters), never other values."""
        from .lin_retiming import retime,RetimingUnavailable
        policy=self.site['lin_time_parametrization']
        cartesian=self.lin_cartesian_limits()
        _,_,vmax,amax=self.limits.arrays()
        from .native_kernels import implementation
        # tcp_fk_implementation NATIVE_LIBRARY (decision D8): every waypoint and knot pose in one C++
        # call (bitwise identical to coordinate_model.tcp, self-tested at start).
        tcp_many=None
        if implementation(self.site,'tcp_fk_implementation')=='NATIVE_LIBRARY':
            from .native_kernels import tcp_poses
            tcp_many=lambda qs:tcp_poses(self.coordinate_model,qs)
        with timing.span('plan.lin_retime',waypoints=len(points)):
            return retime([p['q'] for p in points],self.coordinate_model.tcp,vmax,amax,cartesian,
                          fraction=float(policy.get('joint_limit_fraction',.95)),implementation=implementation(self.site,'topp_implementation'),
                          tcp_many=tcp_many)
    def sent_check_chunks(self,segment,folder,count):
        """The sent-path audit of one segment as ``count`` contiguous chunk requests.

        Chunks share their boundary state, so every edge of the probe path, and
        every sample the native checker inserts on it, is checked by exactly one
        request with the identical scene and policy. With compact_requests the
        probe path file is written here, before any chunk is dispatched.
        Returns (audit method, [(start state, end state, record name, request, native_call options)]).
        """
        record,context=segment['record'],segment['context']
        path=segment['prepared']['collision_path']
        edges=np.linspace(0,len(path)-1,count+1).round().astype(int)
        audit=self.audit_method(context)
        view=None
        if self.site.get('compact_requests'):
            # The exact probe path is persisted once per segment, before any
            # chunk is dispatched (float64 bit patterns, with its SHA-256);
            # each chunk record names its slice of that file.
            import hashlib,io
            buffer=io.BytesIO();np.save(buffer,np.asarray(path,dtype='<f8'));data=buffer.getvalue()
            probe_file=record+'-probe-path.npy';probe_sha=hashlib.sha256(data).hexdigest()
            with timing.span('sent_check.probe_path_file',record=record,bytes=len(data)):(folder/probe_file).write_bytes(data)
            def view(request):
                out={k:v for k,v in request.items() if k!='probe_path'}
                out['probe_path_ref']=dict(file=probe_file,sha256=probe_sha,start_state=request['_chunk'][0],end_state=request['_chunk'][1],
                                           format='NUMPY_FLOAT64_LITTLE_ENDIAN_STATES_X_JOINTS')
                out.pop('_chunk',None);return out
        chunks=[]
        # audit_parts (detach_transfer, loaded_motion 2026-12-02): contiguous parts of
        # one probe path, each checked in its own context (stage rules); every
        # part gets at least one chunk, the chunks share the part boundary state.
        parts=segment.get('audit_parts')
        checks=getattr(self,'layered_checks',None)
        compare_transfer=checks is not None and checks.eligible(record,context,parts)
        if parts:
            spans=[(int(x['start_state']),int(x['end_state'])) for x in parts]
            if spans[0][0]!=0 or spans[-1][1]!=len(path)-1 or any(spans[k][1]!=spans[k+1][0] or spans[k][0]>=spans[k][1] for k in range(len(spans)-1)):
                raise ValueError('AUDIT_PARTS_DO_NOT_COVER_THE_PROBE_PATH')
            # max(count, parts) chunks: one per part, the rest by part length.
            shares=[1]*len(parts);lengths=[b0-a0 for a0,b0 in spans]
            for _ in range(max(count,len(parts))-len(parts)):
                k=max(range(len(parts)),key=lambda j:(lengths[j]/shares[j] if shares[j]<lengths[j] else -1))
                if shares[k]>=lengths[k]:break
                shares[k]+=1
            plan=[];methods=[]
            for part,(a0,b0),n in zip(parts,spans,shares):
                method=self.audit_method(part['context']);methods.append(method)
                if compare_transfer and part['stage']=='transfer':
                    n=checks.transfer_count(record,part['context'],path,a0,b0,method,n)
                cuts=np.linspace(a0,b0,n+1).round().astype(int)
                plan+=[(int(cuts[k]),int(cuts[k+1]),part,method,n,k) for k in range(n)]
            audit='SAMPLED' if 'SAMPLED' in methods else 'ADAPTIVE_CONTACT' if 'ADAPTIVE_CONTACT' in methods else 'ADAPTIVE'
        else:
            plan=[(int(edges[k]),int(edges[k+1]),None,audit,count,k) for k in range(count)]
        for a,b,part,method,n,k in plan:
            name=record+'-sent'+('' if part is None else '-'+part.get('name',part['stage']))+('' if n==1 else f'-p{k}')
            check=dict(context if part is None else part['context'],op='validate',probe_path=path[a:b+1])
            if self.enabled('path_endpoint_reuse'):check['path_endpoint_reuse']=True
            if method in ('ADAPTIVE','ADAPTIVE_CONTACT'):
                check['sent_path_audit']=method
                # adaptive_constraints PER_BODY (2026-11-23): per-body skip constraints, same lemma.
                if self.site.get('adaptive_constraints','PER_GROUP')=='PER_BODY':check['adaptive_constraints']='PER_BODY'
                # adaptive_rule_transforms (2026-11-23): skipped samples update link transforms only (same rule inputs).
                if self.site.get('adaptive_rule_transforms','FULL_UPDATE')=='LINK_TRANSFORMS_ONLY':check['adaptive_rule_transforms']='LINK_TRANSFORMS_ONLY'
                check.update(near_pairs.fields(self.site))
            chunk_view=None if view is None else (lambda request,a=a,b=b:view(dict(request,_chunk=(a,b))))
            extra={} if chunk_view is None else dict(record_view=chunk_view)
            if compare_transfer and part['stage']=='transfer':
                extra['audit_interval']=(a,b,len(path),method)
            chunks.append((a,b,name,check,extra))
        return audit,chunks
    def sent_check_finish(self,segment,folder,audit,parts,started):
        """Combine the chunk replies of one segment's audit; sets its evidence or raises SegmentRejected."""
        stage,record,context=segment['stage'],segment['record'],segment['context']
        path=segment['prepared']['collision_path']
        valid=all(r.get('native_valid') and r.get('legacy_intersection_valid') and r.get('path_failure') is None for _,_,r in parts)
        path_failure=failure=None;failed_at=None
        for a,b,r in sorted(parts,key=lambda x:x[0]):
            if r.get('path_failure') is not None and path_failure is None:
                path_failure=dict(r['path_failure'],chunk_start_state=a,edge_in_path=a+int(r['path_failure'].get('edge',0)))
                failed_at=a if failed_at is None else failed_at
            if r.get('failure') is not None and failure is None:failure=r['failure'];failed_at=a if failed_at is None else failed_at
            if not (r.get('native_valid') and r.get('legacy_intersection_valid')) and failed_at is None:failed_at=a
        spec=segment.get('audit_parts')
        if spec and not valid and failed_at is not None:
            # detach_transfer: the rejection belongs to the part whose chunk failed
            # (detach: the profile; transfer: the release point, replan_after).
            stage=next(x['stage'] for x in spec if int(x['start_state'])<=failed_at<int(x['end_state']))
        checked=dict(native_valid=all(r.get('native_valid') for _,_,r in parts),
                     legacy_intersection_valid=all(r.get('legacy_intersection_valid') for _,_,r in parts),
                     path_failure=path_failure,failure=failure,probe_states=len(path),parallel_checkers=len(parts),
                     wall_s=time.monotonic()-started,chunks=[dict(states=[a,b],result=r) for a,b,r in parts])
        if spec:checked['audit_parts']=[dict(stage=x['stage'],states=[int(x['start_state']),int(x['end_state'])],
                                             audit_method=self.audit_method(x['context'])) for x in spec]
        checked['sent_path_audit']=self.audit_summary(audit,[r for _,_,r in parts],segment['prepared'],valid)
        self.write_evidence(folder/(record+'-sent-check.json'),checked,'sent-check.json')
        recorded=None
        if not valid and self.loaded_return_record_only(stage):
            # loaded_return_collision=RECORD_ONLY (user decision 2026-11-26
            # "带载返回段的碰撞只记录，不否决", scope "返回段所有碰撞"): the
            # finding is kept in the evidence; the segment is not rejected.
            recorded=dict(rule=LOADED_RETURN_RECORD_ONLY_RULE,stage=stage,path_failure=path_failure,failure=failure,
                          basis=self.site['loaded_return_collision']['basis'])
            self.write_evidence(folder/(record+'-collision-recorded.json'),dict(recorded,checked=checked),'collision-recorded.json')
        elif not valid:raise SegmentRejected(stage,stage+':SENT_PATH_REJECTED:'+str(path_failure or failure),checked)
        if spec:
            segment.pop('audit_parts',None);segment['audit_parts_checked']=checked['audit_parts']
            # payload_support_contact: the record re-check needs the parts' own contexts; plan_cycle
            # hands them to the record job and drops them before the plan is built.
            if self.payload_support_setting() is not None or self.payload_neighbour_setting() is not None:segment['record_audit_parts']=spec
        segment['evidence']=dict(native_plan='PASS',sent_path_collision='PASS' if recorded is None else 'COLLISION_RECORDED_NOT_VETOED',
                                 **({} if recorded is None else dict(collision_recorded=recorded)),planner=segment['planner'],
                                 native_result=segment['native_result'],collision_result=checked,context=context,hardware_execution='NOT_RUN')
        return segment
    def sent_check(self,segment,folder,progress,cancelled=None,workers=None):
        """Final dense validation of the exact sent path, split across checkers (see sent_check_chunks)."""
        stage,record=segment['stage'],segment['record']
        path=segment['prepared']['collision_path'];workers=self.checkers() if workers is None else workers
        count=max(1,min(len(workers),(len(path)-1)//CHECK_CHUNK_MIN_STATES))
        audit,chunks=self.sent_check_chunks(segment,folder,count)
        progress(f"检查 {stage} 最终发送轨迹：{len(segment['prepared']['points'])} 点，{len(path)} 个检查状态，{count} 个进程并行"
                 +('（自适应审计）' if audit=='ADAPTIVE' else '（自适应审计，接触/支撑规则逐点精确）' if audit=='ADAPTIVE_CONTACT' else ''))
        started=time.monotonic()
        with timing.span('sent_check',stage=stage,record=record,states=len(path),checkers=count):
            parts=self.run_chunks(chunks,folder,600,cancelled,workers[:max(count,1)])
        return self.sent_check_finish(segment,folder,audit,parts,started)
    def run_chunks(self,chunks,folder,timeout,cancelled,workers):
        """[(start, end, reply)] of sent_check_chunks requests in chunk order; one
        thread per worker runs its chunks (k, k+W, ...) one after another, so a
        worker never serves two requests at once (audit_parts may give one
        chunk more than workers)."""
        W=max(1,min(len(workers),len(chunks)))
        def group(j):
            out=[]
            for k in range(j,len(chunks),W):
                a,b,name,check,extra=chunks[k]
                out.append((k,(a,b,self.native_call(check,folder,name,timeout,cancelled,workers[j],**extra))))
            return out
        with ThreadPoolExecutor(max_workers=W) as executor:done=[x for g in executor.map(group,range(W)) for x in g]
        return [part for _,part in sorted(done,key=lambda x:x[0])]
    def concurrent_sent_checks(self,pending,sub,progress,cancelled,pool):
        """concurrent_audits: every pending segment's unchanged sent-path check at once.

        Every segment starts with one worker; each further worker goes to the
        segment with the largest estimated wall time (per-request cost plus
        probe states times a per-state cost for its audit method). Each segment's
        chunks still cover its exact probe path once, with the identical scene
        and policy. On a rejection the other checks are cancelled and the first
        rejected segment in the sequential (cheapest-first) order is raised.
        """
        if self.site.get('audit_chunking','SUBSETS')=='WORK_QUEUE':return self.queued_sent_checks(pending,sub,progress,cancelled,pool)
        methods=[self.audit_method(s['context']) for s in pending]
        states=[len(s['prepared']['collision_path']) for s in pending]
        # Scheduling estimate only (never affects a result): seconds per probe
        # state on one worker, from the 2026-11-22 field replays, plus a fixed
        # per-request cost; workers go one at a time to the slowest segment.
        unit=[AUDIT_UNIT_S.get(m,AUDIT_UNIT_S['SAMPLED']) for m in methods]
        most=[max(1,(n-1)//CHECK_CHUNK_MIN_STATES) for n in states]
        shares={k:1 for k in range(len(pending))}
        cost=lambda k,n:AUDIT_REQUEST_S+states[k]*unit[k]/n
        for _ in range(len(pool)-len(pending)):
            open_=[k for k in shares if shares[k]<most[k]]
            if not open_:break
            k=max(open_,key=lambda k:cost(k,shares[k]));shares[k]+=1
        subsets={};start=0
        for k in range(len(pending)):subsets[k]=pool[start:start+shares[k]];start+=shares[k]
        stop=threading.Event();local=lambda:stop.is_set() or bool(cancelled and cancelled())
        outcome={}
        def run(k):
            try:self.sent_check(pending[k],sub,progress,local,subsets[k]);outcome[k]=None
            except SegmentRejected as e:outcome[k]=e;stop.set()
            except Exception as e:
                outcome[k]=e
                if not stop.is_set():stop.set()
        with timing.span('sent_check.concurrent',segments=len(pending),workers=len(pool)):
            threads=[threading.Thread(target=run,args=(k,),daemon=True,name=f'audit-{pending[k]["stage"]}') for k in range(len(pending))]
            for thread in threads:thread.start()
            for thread in threads:thread.join()
        for k in range(len(pending)):
            if isinstance(outcome.get(k),SegmentRejected):raise outcome[k]
        for k in range(len(pending)):
            if outcome.get(k) is not None:raise outcome[k]
    def queued_sent_checks(self,pending,sub,progress,cancelled,pool):
        """audit_chunking WORK_QUEUE (2026-11-23, scheduling only): every pending
        segment's unchanged sent-path check as a shared queue of chunks.

        Each segment's probe path is split into contiguous chunks exactly as
        sent_check_chunks does (shared boundary states, identical scene, policy
        and request fields), about AUDIT_QUEUE_CHUNKS_PER_WORKER per worker in
        total, shared out by the same scheduling estimate and never below
        CHECK_CHUNK_MIN_STATES states. Chunks are queued largest estimate first;
        every worker takes the next one when it is free, so one slow region no
        longer holds a worker subset idle. A segment is concluded by
        sent_check_finish once all its chunks replied; on a rejection no new
        chunk starts, and the first rejected segment in the sequential
        (cheapest-first) order is raised, as with SUBSETS.
        """
        methods=[self.audit_method(s['context']) for s in pending]
        states=[len(s['prepared']['collision_path']) for s in pending]
        unit=[AUDIT_UNIT_S.get(m,AUDIT_UNIT_S['SAMPLED']) for m in methods]
        cost=[states[k]*unit[k] for k in range(len(pending))];total=sum(cost) or 1.
        target=max(len(pending),AUDIT_QUEUE_CHUNKS_PER_WORKER*len(pool))
        counts=[max(1,min((states[k]-1)//CHECK_CHUNK_MIN_STATES,int(round(target*cost[k]/total)))) for k in range(len(pending))]
        audits={};queue=[]
        for k,segment in enumerate(pending):
            audits[k],chunks=self.sent_check_chunks(segment,sub,counts[k])
            counts[k]=len(chunks)    # audit_parts may add one
            for c,chunk in enumerate(chunks):queue.append((cost[k]/counts[k],k,c,chunk))
        queue.sort(key=lambda item:(-item[0],item[1],item[2]))
        progress(f'并发检查 {len(pending)} 段最终发送轨迹：{len(queue)} 块，{len(pool)} 个进程按队列取块')
        lock=threading.Lock();stop=threading.Event();local=lambda:stop.is_set() or bool(cancelled and cancelled())
        parts={k:[None]*counts[k] for k in range(len(pending))};left=dict(enumerate(counts));outcome={};started=time.monotonic()
        def worker(client):
            while not local():
                with lock:
                    if not queue:return
                    _,k,c,(a,b,name,check,extra)=queue.pop(0)
                try:result=self.native_call(check,sub,name,600,local,client,**extra)
                except Exception as e:
                    with lock:outcome.setdefault(k,e)
                    stop.set();return
                with lock:
                    parts[k][c]=(a,b,result);left[k]-=1;done=left[k]==0 and k not in outcome
                if done:
                    try:self.sent_check_finish(pending[k],sub,audits[k],parts[k],started);outcome[k]=None
                    except SegmentRejected as e:outcome[k]=e;stop.set()
                    except Exception as e:outcome[k]=e;stop.set()
        with timing.span('sent_check.queued',segments=len(pending),workers=len(pool),chunks=len(queue)):
            threads=[threading.Thread(target=worker,args=(client,),daemon=True,name=f'audit-queue-{n}') for n,client in enumerate(pool)]
            for thread in threads:thread.start()
            for thread in threads:thread.join()
        for k in range(len(pending)):
            if isinstance(outcome.get(k),SegmentRejected):raise outcome[k]
        for k in range(len(pending)):
            if outcome.get(k) is not None:raise outcome[k]
        missing=[pending[k]['stage'] for k in range(len(pending)) if k not in outcome]
        if missing:raise RuntimeError('AUDIT_QUEUE_INCOMPLETE:'+','.join(missing))
    def audit_method(self,context):
        """ADAPTIVE only when configured and the segment has no contact permission and no support.

        Contact (seal/lip conditions) and loaded segments with supports (payload
        against the support plane) keep the SAMPLED audit; the worker refuses
        ADAPTIVE for them as well.
        """
        mode=self.site.get('sent_path_audit')
        if mode not in ('ADAPTIVE','ADAPTIVE_CONTACT'):return 'SAMPLED'
        spec=context['single_carton_contact']
        if not (spec['allow_contact'] or spec['supports']):return 'ADAPTIVE'
        # ADAPTIVE_CONTACT (2026-11-22): contact and support segments skip only
        # the pair distances proven from the last exact sample; every
        # single-carton contact/support rule is evaluated at every sample.
        return 'ADAPTIVE_CONTACT' if mode=='ADAPTIVE_CONTACT' else 'SAMPLED'
    @staticmethod
    def audit_summary(method,results,prepared,valid):
        """Method, checked/skipped samples and minimum distance lower bound of one segment's audit."""
        sampling=prepared.get('collision_sampling') or {}
        counts=[((r.get('clearance') or {}).get('counts') or {}).get('output') or {} for r in results]
        out=dict(audit_method=method,probe_states=len(prepared['collision_path']),
                 checked_states=sum(c.get('queries',0) for c in counts),
                 maximum_pair_displacement_between_probe_states_m=sampling.get('maximum_pair_displacement_between_checks_m'))
        if method in ('ADAPTIVE','ADAPTIVE_CONTACT'):
            audits=[(r.get('clearance') or {}).get('sent_path_audit') for r in results]
            if any(a is None for a in audits):raise ValueError('NATIVE_WORKER_DID_NOT_REPORT_ADAPTIVE_AUDIT')
            lows=[a['anchor_dynamic_pair_distance_lower_bound_m'] for a in audits if a['anchor_dynamic_pair_distance_lower_bound_m'] is not None]
            work=[a['anchor_workspace_margin_m'] for a in audits if a['anchor_workspace_margin_m'] is not None]
            out.update(sampled_states=sum(a['sampled_states'] for a in audits),skipped_states=sum(a['skipped_states'] for a in audits),
                       anchor_dynamic_pair_distance_lower_bound_m=min(lows) if lows else None,
                       anchor_workspace_margin_m=min(work) if work else None,margin_cap_m=audits[0]['margin_cap_m'],
                       proof_epsilon_m=audits[0]['proof_epsilon_m'],skip_rule=audits[0]['skip_rule'],
                       distance_evidence_scope='EXACT_ANCHORS_DYNAMIC_CONSTRAINTS_ONLY_EXCLUDES_SKIPPED_STATES_AND_FIXED_PAIRS',
                       whole_path_minimum_distance_status='NOT_COMPUTED')
        else:
            out.update(sampled_states=out['checked_states'],skipped_states=0,anchor_dynamic_pair_distance_lower_bound_m=None)
        # Every native sample of the sent path is checked exactly (>= its pair
        # limit, 2.4 mm) or, under ADAPTIVE, proven to keep its pair limit;
        # consecutive probe states move any body pair <= 1 mm (prepare), so
        # every state of the sent quintic keeps >= 1.4 mm, given prepare's
        # reach bound and analytic joint-speed bounds.
        out['continuous_swept_proof']='BOUNDED_DISPLACEMENT_1_4_MM' if valid else None
        return out
    def checked_segment(self,context,goal,stage,scale,folder,progress,linear=False,cancelled=None,record=None):
        segment=self.plan_segment(context,goal,stage,scale,folder,progress,linear,cancelled,record)
        self.sent_check(segment,folder,progress,cancelled)
        return dict(stage=stage,prepared=segment['prepared'],evidence=segment['evidence'])
    @staticmethod
    def detach_goals(actual,box,candidate,outward_clearance_m=.01,more_outward_m=(),rise='WORLD_Z',extent=None,rise_amount=DETACH_RISE_AMOUNT_M):
        """Deterministic detach TCP goals, tried in order.

        OUTWARD separates along the face normal by the box's largest extent with
        at least 10 mm of lift. When an observed obstacle stands just in front
        of the box bottom (e.g. a tray lip), a straight outward line cannot
        rise in time, so a 45-degree and a lift-first profile follow. Both
        still move outward. A final purely vertical withdrawal can clear a
        nearby front edge before the separately planned loaded return turns
        outward. Every profile keeps the full payload and all obstacle checks.
        """
        outward=np.asarray(candidate['face']['normal'],float);up=np.array([0.,0.,1.])
        # detach_pull_extent (2026-12-07): ``extent`` = the envelope's extent along the pull; None = its largest extent.
        pull=max(box['size_m']) if extent is None else extent
        far=rigid(actual).copy();far[:3,3]+=outward*(pull+outward_clearance_m)
        # detach_outward_rise (round 2, D5 5.7): the rise along world Z or the near-vertical edge.
        add_outward_rise(far,actual,box,rise,rise_amount)
        goals=[('OUTWARD',far)]
        for extra in more_outward_m:
            # Further straight profiles (detach_outward_clearance_m list, 2026-12-02).
            goal=rigid(actual).copy();goal[:3,3]+=outward*(pull+extra);add_outward_rise(goal,actual,box,rise,rise_amount)
            goals.append((f'OUTWARD_{int(round(extra*1000)):03d}MM',goal))
        for name,out,lift in DETACH_ALTERNATIVES:
            goal=rigid(actual).copy();goal[:3,3]+=outward*out+up*lift
            if min(np.linalg.norm(goal[:3,3]-g[:3,3]) for _,g in goals)>.005:goals.append((name,goal))
        # First reuse the existing lift-first height without its outward
        # component; a larger fallback clears one measured payload height.
        # A detached endpoint alone never suffices: the loaded return must
        # still be newly planned and all four sent paths audited.
        # Follow a near-vertical carton edge when present. A world-Z move of
        # a slightly tilted box otherwise drifts into its lateral neighbours.
        # Round 3 section 7: the one near-vertical edge rule (shared with the outward rise, D5 5.7).
        lift_axis=near_vertical_lift_axis(box)
        height=float(np.ptp(np.asarray(box['corners_m'])[:,2]))
        for name,lift in (('VERTICAL_CLEARANCE',DETACH_ALTERNATIVES[-1][2]),('VERTICAL_FULL_HEIGHT',height+.01)):
            vertical=rigid(actual).copy();vertical[:3,3]+=lift_axis*lift
            if min(np.linalg.norm(vertical[:3,3]-g[:3,3]) for _,g in goals)>.005:goals.append((name,vertical))
        return goals
    def allowed_detach_goals(self,actual,box,candidate):
        """detach_goals, filtered by detach_profile_policy (2026-11-28)."""
        clearances=detach_outward_clearances(self.site)
        rise=detach_outward_rise(self.site);amount=detach_outward_rise_amount(self.site)
        mode=detach_pull_extent(self.site)
        if mode!='LARGEST_EXTENT':
            # detach_pull_extent ALONG_PULL_DIRECTION (2026-12-07): thickness along the face normal + clearance.
            goals=self.detach_goals(actual,box,candidate,clearances[0],clearances[1:],rise=rise,extent=pull_extent(box,candidate,mode)[0],
                                    rise_amount=amount)
        else:
            goals=(self.detach_goals(actual,box,candidate,clearances[0],clearances[1:],rise_amount=amount) if rise=='WORLD_Z' else
                   self.detach_goals(actual,box,candidate,clearances[0],clearances[1:],rise=rise,rise_amount=amount))
        if detach_transfer_early_turn(self.site) is not None and cycle_structure.merged_loaded(self.cycle_policy):
            # detach_transfer_early_turn (2026-12-13): the LIN of the early-turn profile ends at the pull extent.
            extent=pull_extent(box,candidate,mode)[0] if mode!='LARGEST_EXTENT' else float(max(box['size_m']))
            outward=np.asarray(candidate['face']['normal'],float)
            goal=rigid(actual).copy();goal[:3,3]+=outward*extent;add_outward_rise(goal,actual,box,rise,amount)
            last=max(k for k,(name,_) in enumerate(goals) if name=='OUTWARD' or name.startswith('OUTWARD_'))
            goals=list(goals[:last+1])+[(EARLY_TURN_PROFILE,goal)]+list(goals[last+1:])
        top=((candidate.get('contact_search') or {}).get('top_contact') or {})
        if top.get('grip')=='TOP_FACE' and top.get('detach'):
            # contact_search.top_contact.detach (offline what-if 2026-12-11, implementer's proposal pending the user):
            # the top-gripped carton first slides out horizontally along its measured front (rebound local +X).
            from .geometry import top_detach_settings
            setting=top_detach_settings(top['detach'])
            front=rigid(box['pose'])[:3,0].copy();front[2]=0.;front/=np.linalg.norm(front)
            extent=float(np.sum(np.abs(front@rigid(box['pose'])[:3,:3])*np.asarray(box['size_m'],float)))
            pulls=[]
            for n,clearance in enumerate(setting.get('outward_clearance_m') or clearances[:1]):
                goal=rigid(actual).copy();goal[:3,3]+=front*(extent+clearance)+np.array([0.,0.,setting['rise_m']])
                pulls.append(('TOP_GRIP_FRONT_PULL' if n==0 else f'TOP_GRIP_FRONT_PULL_{int(round(clearance*1000)):03d}MM',goal))
            goals=pulls+list(goals)
        policy=detach_profile_policy(self.site)
        if policy is None:return goals
        n=np.asarray(candidate['face']['normal'],float);n=n/np.linalg.norm(n)
        if float(np.degrees(np.arcsin(min(1.,abs(n[2])))))>float(policy.get('max_normal_from_horizontal_deg',45.)):return goals
        return [(name,goal) for name,goal in goals if name=='OUTWARD' or name.startswith('OUTWARD_')]
    def screen_candidate(self,q,world,box,candidate,sub,cancelled=None,solutions=None,client=None):
        """Loaded q_start endpoint (rejecting) and task endpoints (ranking)."""
        tcp=rigid(candidate['tcp_pose']);flange=tcp@np.linalg.inv(self.coordinate_model.tool.matrix)
        attachment=np.linalg.inv(flange)@rigid(box['pose'])
        q_rel=self.release_pose(q)
        release=self.release_check(q_rel,attachment,box,world)
        # Full loaded endpoint (the release pose) is checked before any approach planning.
        release_supports=[dict(id=o['id'],top_world_m=self.object_top(o)) for o in world if o['id'] in release['region']['ids']]
        loaded_stage,record='return','loaded-start'
        if self.cycle_policy is not None:loaded_stage,record='transfer','loaded-release'
        skip=configured_release_screen(self.site)
        if skip is not None and observation_cycle(self):
            # configured_release_point_screen: under OBSERVATION_RELEASE_SEPARATE this check only ever wrote a record.
            self.write_evidence(sub/(record+'-not-run.json'),dict(rule=CONFIGURED_RELEASE_SCREEN_MODE,basis=skip['basis'],
                status='NOT_RUN_THE_RELEASE_POINT_IS_CHOSEN_PER_CANDIDATE_IN_THE_REGION'),'configured-point-not-run.json')
            screen=self.endpoint_precheck(q,world,box,candidate,attachment,sub,cancelled,solutions,client=client)
            return dict(release_supports=release_supports,screen=screen)
        start_loaded=self.context(q_rel,world,box,candidate,loaded_stage,attachment,release_supports)
        endcheck=self.native_call(dict(start_loaded,op='validate'),sub,record,120,cancelled,client)
        self.write_evidence(sub/(record+'-check.json'),dict(request=start_loaded,result=endcheck),'loaded-start-check.json')
        if (not endcheck.get('native_valid') or not endcheck.get('legacy_intersection_valid')) and observation_cycle(self):
            # OBSERVATION_RELEASE_SEPARATE: the release point is chosen per
            # candidate in the region (region_transfer checks each point's own
            # loaded endpoint); the configured point failing is recorded only.
            self.write_evidence(sub/(record+'-configured-point-rejected.json'),dict(rule='RELEASE_REGION_SEARCHED_PER_CANDIDATE',
                reason=self.loaded_start_failure(endcheck,world)),'configured-point-rejected.json')
        elif not endcheck.get('native_valid') or not endcheck.get('legacy_intersection_valid'):
            if not self.loaded_return_record_only(loaded_stage):raise ValueError(self.loaded_start_failure(endcheck,world))
            # loaded_return_collision=RECORD_ONLY: the loaded release endpoint
            # is the end of the loaded return; recorded, not rejected.
            self.write_evidence(sub/(record+'-collision-recorded.json'),dict(rule=LOADED_RETURN_RECORD_ONLY_RULE,stage=loaded_stage,
                reason=self.loaded_start_failure(endcheck,world),basis=self.site['loaded_return_collision']['basis']),'collision-recorded.json')
        screen=self.endpoint_precheck(q,world,box,candidate,attachment,sub,cancelled,solutions,client=client)
        return dict(release_supports=release_supports,screen=screen)
    def plan_candidate_segments(self,q,world,box,candidate,sub,screened,progress=lambda _:None,cancelled=None,
                                clients=None,reuse=None):
        """As _plan_candidate_segments; a failed approach path moves on to the
        next endpoint-clear IK branch of the same candidate (rank order).

        With defer_pilz_solution_check an approach waypoint rejection surfaces
        in the sent-path audit instead; replan_after then hands back
        ``reuse={'branch_retry': ...}`` and the remaining branches are tried
        here exactly as after a planning rejection."""
        screen=screened.get('screen') or {}
        retry=reuse.get('branch_retry') if isinstance(reuse,dict) else None
        pending=list(retry['pending'] if retry is not None else (screen.get('pending_branches') or []))
        if retry is None and (reuse is not None or not pending):
            try:return self._plan_candidate_segments(q,world,box,candidate,sub,screened,progress,cancelled,clients,reuse)
            except SegmentRejected as e:
                # detach_failure_next_branch: the last detach profile of this
                # branch failed after an audit rejection (replan_after).
                left=reuse.get('pending_branches') if isinstance(reuse,dict) else None
                if e.stage!='detach' or not detach_next_branch(self.site) or not left:raise
                branch=reuse.get('ik_branch') or {}
                retry=dict(pending=[list(b) for b in left],k=branch.get('fallback_index',0),error=e,
                           tried=list(branch.get('earlier_failures') or [])+[dict(stage='detach',approach_q=list(branch.get('approach_q') or []),
                                                                                  reason=str(e)[:200])])
                pending=list(retry['pending'])
        tried=list(retry['tried']) if retry is not None else [];attempt=screened
        k=int(retry['k']) if retry is not None else 0;error=retry['error'] if retry is not None else None
        if retry is not None and retry.get('ompl_approach_q') is not None:
            # pilz_sent_path_ompl_fallback: the same IK branch once more, its
            # approach planned by OMPL (unchanged request, budget and checks).
            progress('approach 直连路径未通过发送审计，同一逆解分支改用 OMPL 避让搜索')
            attempt=dict(screened,screen=dict(screen,approach_q=list(retry['ompl_approach_q']),approach_via=None),approach_ompl=True)
        while True:
            if error is None:
                try:
                    planned=self._plan_candidate_segments(q,world,box,candidate,sub,attempt,progress,cancelled,clients,None)
                    planned['ik_branch']=dict(fallback_index=k,approach_q=list(attempt['screen']['approach_q']),earlier_failures=tried)
                    if attempt.get('approach_ompl'):planned['ik_branch']['approach_planner']='OMPL_AFTER_PILZ_SENT_PATH_REJECTED'
                    if self.site.get('defer_pilz_solution_check') or contact_next_branch(self.site) or detach_next_branch(self.site):
                        planned['pending_branches']=[list(b) for b in pending]
                    return planned
                except SegmentRejected as e:
                    # contact_failure_next_branch (user decision 2026-11-25, "加上换分支"):
                    # a failed contact LIN moves on like a failed approach path.
                    # detach_failure_next_branch: so does a detach chain whose every profile failed.
                    if (e.stage!='approach' and not (e.stage=='contact' and contact_next_branch(self.site))
                            and not (e.stage=='detach' and detach_next_branch(self.site))):raise
                    tried.append(dict(stage=e.stage,approach_q=list(attempt['screen']['approach_q']),reason=str(e)[:200],
                                      **(dict(approach_planner='OMPL_AFTER_PILZ_SENT_PATH_REJECTED') if attempt.get('approach_ompl') else {})));error=e
            # Endpoint-check the next unchecked branch (same checks as the
            # screen), then plan with it; none left re-raises.
            tcp=rigid(candidate['tcp_pose']);flange=tcp@np.linalg.inv(self.coordinate_model.tool.matrix)
            attachment=np.linalg.inv(flange)@rigid(box['pose'])
            found=None
            while pending and found is None:
                k+=1;qa=pending.pop(0)
                progress(f'{getattr(error,"stage","approach")} 未通过，检查下一个逆解分支（还剩 {len(pending)} 个）')
                alt=self.endpoint_precheck(q,world,box,candidate,attachment,sub,cancelled,None,[qa],f'-alt{k}')
                if alt['conclusion']=='CLEAR':found=alt
            if found is None:raise error
            attempt=dict(screened,screen=dict(screen,approach_q=found['approach_q'],contact_q=found['contact_q'],
                                              approach_via=found.get('approach_via')));error=None
    def _plan_candidate_segments(self,q,world,box,candidate,sub,screened,progress=lambda _:None,cancelled=None,
                                 clients=None,reuse=None):
        """Plan all four native segments for one candidate; no dense sent check.

        With a screened approach configuration the contact/detach chain is
        planned from it first; approach and loaded return then run on two
        workers when two are given. Detach profiles are tried in order;
        ``reuse`` carries an earlier attempt's approach/contact and the profiles
        already rejected, so only a new detach + return are planned.
        """
        clients=list(clients or self.checkers())
        # START_RELEASE_SEPARATE with lane_clients >= 2: independent chains of
        # one candidate run concurrently on its own workers (fixed assignment):
        # clients[0] contact -> detach -> transfer, clients[1] withdraw ->
        # return_empty (after contact), clients[2] (if any) approach from the
        # start. Every segment is still planned and later audited unchanged.
        concurrent=self.cycle_policy is not None and len(clients)>=2 and reuse is None
        if not concurrent:clients=clients[:2]
        primary=clients[0];helper=clients[1] if len(clients)>1 and not concurrent else None
        plan=lambda *a,client=primary,**k:self.plan_segment(*a,client=client,**k)
        on=lambda client:(lambda *a,**k:self.plan_segment(*a,client=client,**k))
        scale=self.site['time_scale'];tcp=rigid(candidate['tcp_pose']);release_supports=screened['release_supports']
        local_stop=threading.Event();outer_cancelled=cancelled
        if concurrent:cancelled=lambda:local_stop.is_set() or bool(outer_cancelled and outer_cancelled())
        pool=ThreadPoolExecutor(max_workers=2,thread_name_prefix='candidate-chain') if concurrent else None
        approach_future=empty_future=None
        try:
            return self._plan_candidate_chain(q,world,box,candidate,sub,screened,progress,cancelled,clients,reuse,
                                              concurrent,primary,helper,plan,on,scale,tcp,release_supports,pool)
        except SegmentRejected as exc:
            trace=getattr(self,'direct_dispatch_ledger',None)
            if trace is not None and (self.site.get('layered_pick') or {}).get('wrist_across_poses'):
                trace.setdefault('branch_failures',[]).append(dict(candidate=sub.name,stage=exc.stage,
                    approach_q=screened.get('screen',{}).get('approach_q'),reason=str(exc)))
            raise
        finally:
            local_stop.set()
            if pool is not None:pool.shutdown(wait=True)
    def _plan_candidate_chain(self,q,world,box,candidate,sub,screened,progress,cancelled,clients,reuse,
                              concurrent,primary,helper,plan,on,scale,tcp,release_supports,pool,*,retry_zx=None):
        approach_future=empty_future=None
        approach_ompl=bool(screened.get('approach_ompl'))
        via=None if approach_ompl else (screened.get('screen') or {}).get('approach_via')
        layered_options=self.site.get('layered_pick') or {}
        trace=getattr(self,'direct_dispatch_ledger',None) if layered_options.get('wrist_across_poses') else None
        if reuse is None:
            screen=screened['screen'];known=screen.get('approach_q');approach=None
            if trace is not None:
                trace.setdefault('branches',[]).append(dict(candidate=sub.name,approach_q=known,
                    screened_contact_q=screen.get('contact_q'),ompl=approach_ompl))
            if approach_ompl and known is None:raise ValueError('OMPL_ONLY_APPROACH_REQUIRES_JOINT_GOAL')
            if concurrent and known is not None and len(clients)>2:
                approach_future=pool.submit(on(clients[2]),self.context(q,world,box,candidate,'approach'),list(known),'approach',scale,sub,progress,False,cancelled,ompl_only=approach_ompl,via=via)
            if known is None:
                search=dict(pose_search=False) if planning_early_stop.no_pose_search(self.site,screen) else {}
                approach=plan(self.context(q,world,box,candidate,'approach'),candidate['precontact_pose'],'approach',scale,sub,progress,cancelled=cancelled,**search)
                qpre=approach['prepared']['points'][-1]['q']
                # A pose-goal approach picks its own IK branch: the approach-
                # branch gates apply to it as to the screened branches (user
                # 2026-11-28: the field-default gates were bypassed here by the
                # C5 "仰泳" plan, "这种姿态以后不要再规划了").
                gates=gate_policy(getattr(self,'site',None),self.posture_policy,candidate)
                wrong=posture.goal_violation(gates,qpre,np.asarray(q,float))
                if not wrong and gates is not self.posture_policy:
                    # top_grip_upper_arm_gate: what the upper-arm gate would have said, recorded only.
                    would=posture.goal_violation(self.posture_policy,qpre,np.asarray(q,float))
                    if would:self.write_evidence(sub/'approach-upper-arm-gate-not-applied.json',dict(
                        rule=TOP_GRIP_UPPER_ARM_GATE_MODE,would_have_rejected=would,status='RECORD_ONLY_TOP_GRIP_CANDIDATE'),
                        'approach-upper-arm-gate-not-applied.json')
                if wrong:raise SegmentRejected('approach','approach:POSE_GOAL_POSTURE_GATE_REJECTED:'+json.dumps(wrong,default=float),
                                               dict(status='POSTURE_GATE_REJECTED',failure=wrong))
            else:qpre=list(known)
            contact=plan(self.context(qpre,world,box,candidate,'contact'),tcp,'contact',scale,sub,progress,True,cancelled)
            qc=contact['prepared']['points'][-1]['q'];actual=self.coordinate_model.tcp(qc)
            seal=candidate_contact_check(actual,candidate)
            if not seal['valid']:raise ValueError('ACTUAL_NATIVE_CONTACT_FK_SEAL_REJECTED')
            actual_flange=actual@np.linalg.inv(self.coordinate_model.tool.matrix)
            attachment=np.linalg.inv(actual_flange)@rigid(box['pose'])
            q_rel,rebranch,queue=(self.release_for_grasp(qc,world,box,candidate,attachment,release_supports,sub,cancelled,primary)
                                  if self.release_policy is not None and self.cycle_policy is None else (self.release_pose(q),None,[]))
            reuse=dict(approach=approach,known=known,qpre=qpre,contact=contact,qc=qc,actual=actual,seal=seal,attachment=attachment,
                       release=self.release_check(q_rel,attachment,box,world),original=self.detach_supports(world,box),rejected=[],
                       screened_contact_q=screen.get('contact_q'),
                       capacity_box=box,capacity_candidate=candidate,q_release=list(map(float,q_rel)),release_grasp_branch=rebranch,
                       release_queue=list(queue))
            if concurrent and not observation_cycle(self):
                empty_future=pool.submit(self.plan_empty_return,q,world,box,candidate,dict(reuse),sub,progress,cancelled,on(clients[1]),scale)
        r=dict(reuse);r['rejected']=list(r['rejected']);r['release_queue']=list(r.get('release_queue') or [])
        if r.pop('switch_release',None) is not None:
            # The loaded return to the current release failed its audit after
            # the retry (replan_after): the next release option, same profile.
            if not self.next_release(r,world,box,candidate,release_supports,sub,cancelled,primary,str(reuse.get('switch_release'))):
                r['rejected'].append(dict(profile=r['profile'],reason=str(reuse.get('switch_release'))[:400]))
        excluded={x['profile'] for x in r['rejected']}
        profiles=list(self.allowed_detach_goals(r['actual'],box,candidate))
        from .layered import low_detach, LOW_DETACH
        from . import detach_priority
        match=retry_path=None
        if getattr(self,'layered_active',False):
            from . import wrist_priority
            if layered_options.get(wrist_priority.KEY):
                preferred=wrist_priority.promote(self.site,profiles,q,box,candidate,
                    dict(contact_q=r.get('screened_contact_q')),r['qc'],r['actual'])
                if preferred:
                    r['front_preference']=preferred
                    if trace is not None:trace.setdefault('front_matches',[]).append(preferred)
            zx=low_detach(self.site['layered_pick'],box)
            if zx is not None:
                profiles.insert(0,(LOW_DETACH,zx))
            refs=self.site['layered_pick'].get(detach_priority.KEY)
            if refs:
                match=detach_priority.promote(refs,profiles,box,r['qc'],bool(self.drop_obstacle))
                if match:
                    self.write_evidence(sub/'detach-priority.json',match,'detach-priority.json')
                    progress(f"实测方案匹配 {match['source']}，优先验证 {match['profile']}")
        side_setting=side_detach.policy(self.site) if (observation_cycle(self) and cycle_structure.merged_loaded(self.cycle_policy)) else None
        if side_setting is not None:
            # detach_side_step (user decision 2026-12-10 "按这个做"): after every straight profile, a wall-side carton
            # may first step away from the wall, then be pulled out (rounded corner, no stop).
            if r.get('side_step') is None:r['side_step']=side_detach.side_step(world,box,candidate,side_setting)
            if r['side_step'].get('applies'):profiles.append((side_detach.PROFILE,None))
        for name,goal in profiles:
            if name in excluded:continue
            # Each profile uses fresh native LINs in the same scene with the full
            # attached box; the first whose whole chain passes is used.
            record='detach' if name=='OUTWARD' else 'detach-'+name.lower()
            if trace is not None:
                trace.setdefault('profiles',[]).append(dict(candidate=sub.name,profile=name,
                    contact_q=list(r['qc']),goal=goal.tolist() if isinstance(goal,np.ndarray) else None))
            try:
                if name==LOW_DETACH and retry_zx is not None and self.conditional_layer_detach:
                    # The occupied-scene audit actually failed on this landing.
                    # Re-check the same knots under the existing before-grip gate.
                    context=self.context(r['qc'],world,box,candidate,'detach',r['attachment'],r['original'])
                    extraction=detach_priority.fresh_check(retry_zx,context)
                    hook=getattr(self,'segment_ready_hook',None)
                    if hook is not None and getattr(_LOOP_REFERENCE,'planner',None)!=id(self):
                        hook(sub,extraction)
                    progress('同一候选复用刚生成的抬升外拉路径，重新检查清空后的场景')
                elif name==LOW_DETACH:
                    extraction=self.plan_corner_detach(r,world,box,candidate,goal,scale,sub,progress,cancelled,plan,primary)
                elif name==side_detach.PROFILE:
                    extraction=self.plan_side_detach(r,world,box,candidate,r['side_step'],scale,sub,progress,cancelled,plan,primary)
                else:
                    extraction=plan(self.context(r['qc'],world,box,candidate,'detach',r['attachment'],r['original']),goal,'detach',scale,sub,progress,True,cancelled,record)
            except SegmentRejected as e:
                failure=(e.native_result or {}).get('failure')
                if str((e.native_result or {}).get('status','')).startswith('INVALID_START') and self.payload_world_blocked(failure,box,world):
                    raise TargetBlocked(self.target_blocked_message(failure,box,'带箱脱离起点')) from e
                r['rejected'].append(dict(profile=name,reason=str(e)[:400]));continue
            qe=extraction['prepared']['points'][-1]['q']
            if observation_cycle(self):
                # OBSERVATION_RELEASE_SEPARATE (user decision 2026-12-02): the
                # approach as planned/screened, then the loaded transfer straight
                # to the first region point that passes (no via, no OMPL).
                if r['approach'] is None:
                    if approach_future is not None:r['approach']=approach_future.result()
                    else:r['approach']=plan(self.context(q,world,box,candidate,'approach'),r['known'],'approach',scale,sub,progress,False,cancelled,
                                            ompl_only=approach_ompl,via=via,client=helper if helper is not None else primary)
                    if np.max(abs(np.asarray(r['approach']['prepared']['points'][-1]['q'])-r['qpre']))>1e-7:
                        raise ValueError('APPROACH_END_NOT_SCREENED_CONFIGURATION')
                try:
                    returning=self.region_transfer(q,qe,r,name,world,box,candidate,sub,progress,cancelled,plan,scale,primary,release_supports,
                                                   clients=clients,extraction=extraction)
                except DetachAuditRejected as e:
                    # Same outcome as the final audit's rejection (replan_after): this profile is rejected.
                    refusal=dict(profile=name,reason=str(e.error)[:400])
                    r['rejected'].append(refusal)
                    if (name==LOW_DETACH and self.can_retry_after_clearing()
                            and self.drop_obstacle['object']['id'] in refusal['reason']):
                        # Retry with the same existing wait-before-grip condition
                        # before searching other profiles. No change to approach,
                        # contact, or the execution gate for the previous carton.
                        if (match and match['wait_for_landing'] and not extraction.get('audit_parts')
                                and detach_priority.landing_conflict(e.error,box['id'],self.drop_obstacle['object']['id'])):
                            retry_path=extraction
                        progress('先抬升再外拉受上箱落点限制，复核空载等清空后的路径')
                        break
                    progress(f'脱垛 {name} 的发送审计未通过，放弃这一档（未再为它选释放点）')
                    if self.clearing_retry_due(name,refusal['reason']):
                        # Only the previous landing is in the way. Go to the existing wait-before-grip retry now
                        # instead of after every other profile; that retry still offers all remaining profiles.
                        progress('前拉只受上一箱落点限制，先复核空载等清空后的路径')
                        break
                    continue
                if returning is None:continue
                return dict(r,extraction=extraction,returning=returning,profile=name,
                            withdrawal=r['empty']['withdrawal'],empty_return=r['empty']['empty_return'])
            # Original cycle: loaded return to q_start. START_RELEASE_SEPARATE:
            # loaded transfer to q_release in the configured J1 direction.
            loaded_stage='return' if self.cycle_policy is None else 'transfer'
            loaded_goal=list(map(float,r.get('q_release') or self.release_pose(q)))
            if self.cycle_policy is not None:
                wrong=cycle_structure.goal_violation(self.cycle_policy,'transfer_j1',qe,loaded_goal)
                if wrong:
                    r['rejected'].append(dict(profile=name,reason='transfer:'+json.dumps(wrong)));continue
            return_context=self.context(qe,world,box,candidate,loaded_stage,r['attachment'],release_supports)
            # loaded_payload_layout_clearance (user request 2026-12-01 "携箱段箱子离挡板至少2cm，
            # 如果轨迹规划不出来，再减少至1cm"): a loaded return reaching only the
            # minimum is kept here while the other options look for the preferred one.
            layout_fallback=None
            while True:
                # loaded_return_retry: this profile's direct Pilz return failed
                # (planning, or the audit through replan_after).
                retry_return=r.get('return_retry')==name;ret={}
                return_via=None
                order=loaded_return_order(self.site);step=None
                if order is not None and order[0]=='VIA':
                    # VIA_THEN_DIRECT_THEN_OMPL (2026-12-01): mirrored vias, direct, OMPL.
                    k,step=return_step(r,name,order);retry_return=k>0
                    if step=='VIA':
                        if self.cycle_policy is None:
                            # The approach is planned beside the via screen (the direct
                            # return used to be planned beside it; offline f2482243 the
                            # screen first delayed the approach audit by ~5 s).
                            early=approach_job=None
                            if r['approach'] is None and approach_future is None:
                                early=ThreadPoolExecutor(max_workers=1,thread_name_prefix='approach-beside-via')
                                approach_job=early.submit(plan,self.context(q,world,box,candidate,'approach'),r['known'],'approach',scale,sub,
                                                          progress,False,cancelled,ompl_only=approach_ompl,via=via)
                            try:
                                return_via=self.return_retry_via(return_context,qe,loaded_goal,sub,cancelled,record+'-retry',
                                                                 helper if helper is not None else primary,world=world)
                            finally:
                                if early is not None:early.shutdown(wait=True)
                            if approach_job is not None:
                                r['approach']=approach_job.result()
                                if np.max(abs(np.asarray(r['approach']['prepared']['points'][-1]['q'])-r['qpre']))>1e-7:
                                    raise ValueError('APPROACH_END_NOT_SCREENED_CONFIGURATION')
                        if return_via is None:
                            advance_return_step(r,name,order,loaded_stage+':NO_CLEAR_VIA_OPTION');continue
                        ret=dict(record=loaded_stage+'-retry-via')
                    elif step=='OMPL':ret=dict(ompl_only=True,record=loaded_stage+'-retry-ompl')
                elif via is not None and self.cycle_policy is None and not retry_return and not loaded_return_retry(self.site):
                    # approach_via_point without loaded_return_retry (2026-11-26):
                    # an approach planned through a via returns loaded through its
                    # mirror. With loaded_return_retry the direct return is always
                    # tried first and the mirror is its retry (user decision
                    # 2026-11-28, "回程一律先试直连，过不了才用中间点").
                    return_via=self.return_via(return_context,qe,loaded_goal,sub,cancelled,record,primary)
                elif retry_return:
                    # First the mirrored via points, else OMPL (same goal and budget).
                    if self.cycle_policy is None:return_via=self.return_retry_via(return_context,qe,loaded_goal,sub,cancelled,record+'-retry',primary,world=world)
                    ret=dict(record=loaded_stage+'-retry-via') if return_via is not None else dict(ompl_only=True,record=loaded_stage+'-retry-ompl')
                try:
                    if concurrent:
                        returning=plan(return_context,loaded_goal,loaded_stage,scale,sub,progress,cancelled=cancelled,via=return_via,**ret)
                        if r['approach'] is None:
                            if approach_future is not None:r['approach']=approach_future.result()
                            else:r['approach']=plan(self.context(q,world,box,candidate,'approach'),r['known'],'approach',scale,sub,progress,False,cancelled,ompl_only=approach_ompl,via=via)
                            if np.max(abs(np.asarray(r['approach']['prepared']['points'][-1]['q'])-r['qpre']))>1e-7:
                                raise ValueError('APPROACH_END_NOT_SCREENED_CONFIGURATION')
                    elif r['approach'] is None and helper is None:
                        # One worker: fixed order keeps its OMPL request history reproducible.
                        r['approach']=plan(self.context(q,world,box,candidate,'approach'),r['known'],'approach',scale,sub,progress,False,cancelled,ompl_only=approach_ompl,via=via)
                        if np.max(abs(np.asarray(r['approach']['prepared']['points'][-1]['q'])-r['qpre']))>1e-7:
                            raise ValueError('APPROACH_END_NOT_SCREENED_CONFIGURATION')
                        returning=plan(return_context,loaded_goal,loaded_stage,scale,sub,progress,cancelled=cancelled,via=return_via,**ret)
                    elif r['approach'] is None:
                        with ThreadPoolExecutor(max_workers=2) as executor:
                            first=executor.submit(plan,self.context(q,world,box,candidate,'approach'),r['known'],'approach',scale,sub,progress,False,cancelled,ompl_only=approach_ompl,via=via)
                            second=executor.submit(plan,return_context,loaded_goal,loaded_stage,scale,sub,progress,False,cancelled,client=helper,via=return_via,**({'record':None}|ret))
                            approach_error=first.exception()
                            if approach_error is not None:raise approach_error
                            r['approach']=first.result()
                            if np.max(abs(np.asarray(r['approach']['prepared']['points'][-1]['q'])-r['qpre']))>1e-7:
                                raise ValueError('APPROACH_END_NOT_SCREENED_CONFIGURATION')
                            returning=second.result()
                    else:returning=plan(return_context,loaded_goal,loaded_stage,scale,sub,progress,cancelled=cancelled,via=return_via,**ret)
                    if self.cycle_policy is not None:self.check_j1_direction(returning,'transfer_j1')
                    check_layout=getattr(self,'check_payload_layout_clearance',None)   # test doubles may not have it
                    verdict=None if check_layout is None else check_layout(returning,world,box,r['attachment'])
                    if verdict is not None and verdict['status']!='PREFERRED':
                        if verdict['status']=='MINIMUM_ONLY' and layout_fallback is None:
                            layout_fallback=dict(returning=returning,goal=list(loaded_goal),retry=retry_return,via=return_via,step=step,
                                                 failures=list((r.get('return_step') or {}).get('failures') or []),
                                                 release={k:r.get(k) for k in ('q_release','release_grasp_branch','release')})
                        raise SegmentRejected(loaded_stage,loaded_stage+':PAYLOAD_LAYOUT_CLEARANCE:'+json.dumps(verdict,ensure_ascii=False,default=str)[:300],
                                              dict(status='PAYLOAD_LAYOUT_CLEARANCE',failure=verdict))
                except SegmentRejected as e:
                    if e.stage=='approach':raise
                    if e.stage==loaded_stage and step is not None and advance_return_step(r,name,order,str(e)):continue
                    if e.stage==loaded_stage and step is None and not retry_return and loaded_return_retry(self.site):
                        r['return_retry']=name;r['return_retry_after']=str(e)[:400];continue
                    if (e.stage==loaded_stage and self.cycle_policy is None
                            and self.next_release(r,world,box,candidate,release_supports,sub,cancelled,primary,str(e))):
                        # Next release option: direct return first again.
                        loaded_goal=list(map(float,r['q_release']));r.pop('return_retry',None);r.pop('return_step',None);continue
                    if layout_fallback is not None:
                        # No option reached the preferred clearance: the one that
                        # reached the minimum, with its own release option.
                        returning=layout_fallback['returning'];loaded_goal=layout_fallback['goal']
                        retry_return=layout_fallback['retry'];return_via=layout_fallback['via'];r.update(layout_fallback['release'])
                        step=layout_fallback['step']
                        if step is not None:r['return_step']=dict(profile=name,failures=layout_fallback['failures'])
                        returning['planner']['loaded_payload_layout_clearance']['used_as']='MINIMUM_FALLBACK_AFTER_ALL_OPTIONS_FAILED_PREFERRED'
                        progress(f'带载返回：没有离布局 ≥ {self.payload_layout_policy["preferred_m"]*100:.0f} cm 的路径，'
                                 f'采用 ≥ {self.payload_layout_policy["minimum_m"]*100:.0f} cm 的那条')
                        break
                    r['rejected'].append(dict(profile=name,reason=str(e)[:400]));returning=None
                break
            if returning is None:continue
            if np.max(abs(np.asarray(returning['prepared']['points'][-1]['q'])-np.asarray(loaded_goal)))>1e-7:
                raise ValueError('RETURN_NOT_LOCKED_Q_START' if self.cycle_policy is None else 'TRANSFER_NOT_AT_Q_RELEASE')
            if self.cycle_policy is not None and r.get('empty') is None:
                # Withdraw + empty return depend on the actual contact (the
                # released carton's pose) and q_release only, not on the detach
                # profile: planned once per candidate; a failure ends the candidate.
                r['empty']=empty_future.result() if empty_future is not None else self.plan_empty_return(q,world,box,candidate,r,sub,progress,cancelled,plan,scale)
            out=dict(r,extraction=extraction,returning=returning,profile=name)
            if step is not None:
                failures=list((r.get('return_step') or {}).get('failures') or []) if (r.get('return_step') or {}).get('profile')==name else []
                returning.setdefault('planner',{})['loaded_return_retry']=dict(
                    order=list(order),planner=LOADED_RETURN_STEP_PLANNER[step],failures=failures,
                    after=next((f['after'] for f in failures if f['step']=='DIRECT'),failures[-1]['after'] if failures else None))
            elif retry_return:returning.setdefault('planner',{})['loaded_return_retry']=dict(
                after=r.get('return_retry_after'),planner='MIRRORED_VIA_POINTS' if return_via is not None else 'OMPL_SAME_GOAL')
            if self.cycle_policy is not None:out.update(withdrawal=r['empty']['withdrawal'],empty_return=r['empty']['empty_return'])
            return out
        # R5: retry only a path rejected against this exact previous landing.
        # Approach/contact stay bound to the occupied scene. The merged
        # segment is executable only behind the cycle's receiver gate.
        if self.can_retry_after_clearing():
            identity = self.drop_obstacle['object']['id']
            blocked = [x for x in r['rejected'] if identity in x['reason']]
            if blocked:
                if cancelled():raise ValueError('CANCELLED')
                self.preplan_stop_new_work('CONDITIONAL_DETACH',box['id'])
                self.conditional_layer_detach=True
                self.drop_conflicts=blocked
                r['rejected']=[x for x in r['rejected'] if x not in blocked]
                r['region_tried']=[x for x in r.get('region_tried',[]) if x['profile'] not in {y['profile'] for y in blocked}]
                return self._plan_candidate_chain(q,world,box,candidate,sub,screened,progress,cancelled,clients,r,
                                                  concurrent,primary,helper,plan,on,scale,tcp,release_supports,pool,retry_zx=retry_path)
        raise SegmentRejected('detach','detach:ALL_PROFILES_REJECTED:'+json.dumps(r['rejected'],ensure_ascii=False))
    def clearing_retry_due(self,name,reason):
        return bool(self.site.get('layered_pick',{}).get('clearing_retry_first') and name.startswith('TOP_GRIP_FRONT_PULL')
                    and self.can_retry_after_clearing() and self.drop_obstacle['object']['id'] in reason)
    def can_retry_after_clearing(self):
        return (getattr(self,'layered_active',False) and self.drop_obstacle and not self.landing_cleared_by_operator() and
                self.site['layered_pick'].get('direct_layer_pair') and
                (self.drop_obstacle.get('offline_layer_pair') or
                 (self.site['layered_pick']['mode']=='FIELD_LAYERED_PICK' and self.drop_obstacle.get('field_layer_pair')
                  and getattr(self,'in_batch_preplan',False))) and not self.conditional_layer_detach)
    @property
    def payload_layout_policy(self):
        from .payload_clearance import policy
        return policy(self.site)
    @staticmethod
    def layout_text(verdict):
        d=verdict.get('min_lower_bound_m');near=(verdict.get('nearest') or {})
        return ('≥ 7 cm' if d is None else f'{d*1000:.1f} mm')+(f'（{near.get("name") or near.get("id")}）' if near else '')
    def payload_layout_verdict(self,prepared,context):
        """loaded_payload_layout_clearance: the carried envelope's lower-bound
        distance to the STEP layout over every sent state; PREFERRED /
        MINIMUM_ONLY / BELOW_MINIMUM (None when the policy is off)."""
        policy=self.payload_layout_policy
        if policy is None:return None
        from .payload_clearance import check
        from .payload_clearance import carried_box,checked_size_index
        spec=context.get('single_carton_contact') or {}
        # thickness_check (2026-12-07 section 3): the carton's per-axis type assignment, else unchanged.
        index=checked_size_index(spec.get('geometry_uncertainty'))
        # carton_types (user decision 2026-12-08): a carton matched to another type than the first is
        # judged with that type's size; the first type keeps the measured real size of carton_size_m
        # (user decision 2026-12-01 "按真实箱子尺寸 177×134×113 来算").
        chosen=(((spec.get('geometry_uncertainty') or {}).get('thickness_check') or {}).get('carton_type') or {}) if index is not None else {}
        carton=chosen['size_m'] if chosen.get('index',0)>0 and policy.get('carton_size_m') is not None else policy.get('carton_size_m')
        A,size=(carried_box(context['attachment']['pose'],context['attachment']['size'],(spec.get('face') or {}).get('normal',[1.,0.,0.]),
                            spec.get('target_pose',np.eye(4)),carton) if index is None else
                carried_box(context['attachment']['pose'],context['attachment']['size'],(spec.get('face') or {}).get('normal',[1.,0.,0.]),
                            spec.get('target_pose',np.eye(4)),carton,size_index=index))
        m=self.coordinate_model;W=np.asarray(getattr(m,'world_from_base',np.eye(4)),float)
        pose=lambda q:W@m.frames(np.asarray(q,float))['link_6']@A
        states=[p['q'] for p in prepared['points']]
        with timing.span('search.payload_layout_clearance',states=len(states)):
            # Batched source-URDF FK of the posture chain (same joints and
            # origins as coordinate_model.frames; checked equal in tests),
            # instead of one Python FK per sent state (1.3-2.3 s per return).
            poses=None
            if self.posture_policy is not None and len(states):
                frames=posture._batch_transforms(self.posture_policy,np.asarray(states,float)).get('link_6')
                if frames is not None:poses=W[None]@frames@A[None]
            from .native_kernels import implementation
            out=check(states,pose,size,context['world'],policy['preferred_m'],poses=poses,
                      implementation=implementation(self.site,'payload_layout_implementation'))
        out['judged_box_m']=np.asarray(size,float).tolist()
        out['judged_box_source']='USER_REAL_CARTON_SIZE_FRONT_FACE_ON_MEASURED_FACE' if policy.get('carton_size_m') else 'PLANNING_ENVELOPE'
        d=out['min_lower_bound_m']
        out['status']=('PREFERRED' if d is None or d>=policy['preferred_m'] else 'MINIMUM_ONLY' if d>=policy['minimum_m'] else 'BELOW_MINIMUM')
        out.update(preferred_m=policy['preferred_m'],minimum_m=policy['minimum_m'],basis=policy['basis'])
        return out
    def check_payload_layout_clearance(self,segment,world,box,attachment):
        """The verdict plan() recorded on this loaded segment (BELOW_MINIMUM never gets here)."""
        return (segment.get('planner') or {}).get('loaded_payload_layout_clearance')
    def check_j1_direction(self,segment,key):
        """Raw J1 direction of every state of the exact sent path (START_RELEASE_SEPARATE)."""
        states=segment['prepared']['collision_path'];sent=[p['q'] for p in segment['prepared']['points']]
        summary=cycle_structure.j1_summary(states);segment['j1_direction']=dict(summary,rule=self.cycle_policy[key],key=key,
            checked='PROBE_PATH_AND_SENT_POINTS')
        # Both the probe path and the 5 ms sent points (with a GEOMETRIC probe
        # grid the sent samples are not probe states).
        wrong=cycle_structure.path_violation(self.cycle_policy,key,states) or cycle_structure.path_violation(self.cycle_policy,key,sent)
        if wrong:raise SegmentRejected(segment['stage'],segment['stage']+':J1_DIRECTION_REJECTED:'+json.dumps(wrong),
                                       dict(status='J1_DIRECTION_REJECTED',failure=wrong))
        return summary
    def plan_empty_return(self,q,world,box,candidate,r,sub,progress,cancelled,plan,scale):
        """Withdraw (empty LIN off the released carton) and return to q_start (START_RELEASE_SEPARATE).

        The released carton's full envelope stays a collision object at its
        release pose (``cycle_structure.released_task``). The withdraw LIN keeps
        the native contact-stage rules on it (permitted lips only, 0.4 mm
        penetration and normal guards; rigid inserts and every other body keep
        their pair clearances). The withdraw distance is this candidate's own approach standoff, so it is
        the approach->contact LIN reversed in the carton frame. The empty
        return has no exemption and must move J1 in the configured direction.
        """
        q_rel=np.asarray(r.get('q_release') or self.q_release,float)
        q=self.return_goal(q)    # q_start, or the observation arm with q_start's J1 (return_to)
        rbox,rcandidate,release_world,released=cycle_structure.released_task(box,candidate,world,r['release']['pose'])
        if not cycle_structure.withdraws(self.cycle_policy):
            # withdraw NONE (user decision 2026-12-02 "去掉退离6cm"): the empty
            # return starts at q_release; the released carton has dropped.
            try:landing,drop=cycle_structure.landing_pose(r['release']['pose'],box['size_m'],world,exclude={box['id']})
            except ValueError as e:raise SegmentRejected('return_empty','return_empty:'+str(e),dict(status='NO_LANDING_SURFACE')) from e
            rbox,rcandidate,dropped,released=cycle_structure.released_task(box,candidate,world,landing)
            released=dict(released,released_carton_in_return_world=drop,withdraw_basis=self.cycle_policy.get('withdraw_basis'))
            wrong=cycle_structure.goal_violation(self.cycle_policy,'return_j1',q_rel,q)
            if wrong:raise SegmentRejected('return_empty','return_empty:J1_DIRECTION_REJECTED:'+json.dumps(wrong),dict(status='J1_DIRECTION_REJECTED',failure=wrong))
            empty_return=plan(self.context(q_rel,dropped,rbox,rcandidate,'return_empty'),list(q),'return_empty',scale,sub,progress,False,cancelled,
                              **(dict(via=[r['return_empty_via']]) if r.get('return_empty_via') else {}))
            self.check_j1_direction(empty_return,'return_j1')
            if np.max(abs(np.asarray(empty_return['prepared']['points'][-1]['q'])-np.asarray(q)))>1e-7:raise ValueError('RETURN_EMPTY_NOT_AT_Q_START')
            return dict(withdrawal=None,empty_return=empty_return,released_carton=released,withdraw_distance_m=0.)
        standoff=float(np.linalg.norm(np.asarray(candidate['precontact_pose'])[:3,3]-np.asarray(candidate['tcp_pose'])[:3,3]))
        goal=cycle_structure.withdraw_goal(self.coordinate_model.tcp(q_rel),r['actual'],candidate['face']['normal'],standoff)
        withdrawal=plan(self.context(q_rel,release_world,rbox,rcandidate,'withdraw'),goal,'withdraw',scale,sub,progress,True,cancelled)
        withdrawal['j1_direction']=cycle_structure.j1_summary(withdrawal['prepared']['collision_path'])
        qw=withdrawal['prepared']['points'][-1]['q']
        # The LIN was audited against the carton at release. All offline
        # transverse returns, including an explicitly requested lower-layer
        # withdrawal, now need the carton at its verified landing.
        from .layered_release import transverse
        if getattr(self,'layered_active',False) and transverse(box['layer_measurement']):
            landing,drop=cycle_structure.landing_pose(r['release']['pose'],box['size_m'],world,exclude={box['id']})
            rbox,rcandidate,release_world,landed=cycle_structure.released_task(box,candidate,world,landing)
            released.update(released_carton_in_return_world=drop,landed=landed)
        wrong=cycle_structure.goal_violation(self.cycle_policy,'return_j1',qw,q)
        if wrong:raise SegmentRejected('return_empty','return_empty:J1_DIRECTION_REJECTED:'+json.dumps(wrong),dict(status='J1_DIRECTION_REJECTED',failure=wrong))
        empty_return=plan(self.context(qw,release_world,rbox,rcandidate,'return_empty'),list(q),'return_empty',scale,sub,progress,False,cancelled)
        self.check_j1_direction(empty_return,'return_j1')
        if np.max(abs(np.asarray(empty_return['prepared']['points'][-1]['q'])-np.asarray(q)))>1e-7:raise ValueError('RETURN_EMPTY_NOT_AT_Q_START')
        return dict(withdrawal=withdrawal,empty_return=empty_return,released_carton=released,withdraw_distance_m=standoff)
    def empty_return_via(self,context,start,goal,folder,tag,cancelled=None,client=None):
        """layered_pick.empty_return_via (user 2026-12-23 "改并离线验证"; job 9a2843e6: from a release with J6 at 126 deg the
        joint line home turned the wrist 213 deg while the arm rose, and the tool passed a side panel at 1.497 mm of the
        required 1.5 mm; the same grip turned half round passed). One via of the empty return: arm up first, wrist last,
        wrist first. Both legs take the unchanged return check; the plan through it takes the unchanged sent-path audit."""
        rows=[]
        try:
            for name,via in empty_return_vias(start,goal):
                legs,clear=self.via_legs(context,[list(map(float,start)),via,list(map(float,goal))],folder,f'return-empty-via-{tag}-{name}',cancelled,client,{})
                rows.append(dict(name=name,via=via,legs=legs,conclusion='PASS' if clear else 'REJECTED'))
                if clear:return via
            return None
        finally:self.write_evidence(folder/f'return-empty-via-{tag}.json',rows,'return-via.json',ensure_ascii=False)
    def return_goal(self,q):
        """Where the empty return ends: q_start, or with cycle_structure
        return_to OBSERVATION_START_KEEP_J1 (user decision 2026-12-02, manual
        starts are rough) the configured observation_start arm with q_start's J1."""
        q=np.asarray(q,float)
        if not cycle_structure.returns_to_observation(getattr(self,'cycle_policy',None)):return q.copy()
        goal=observation_start(self.site)
        if goal is None:raise ValueError('RETURN_TO_OBSERVATION_START_REQUIRES_OBSERVATION_START')
        lower,upper,_,_=self.limits.arrays()
        j1=getattr(self,'return_j1_rad',None)
        if j1 is not None:
            # Planned from the previous carton's release pose (batch next_carton_start RELEASE_POSE_DIRECT,
            # user decision 2026-12-09): back to the observation arm with the batch head's J1.
            q=q.copy();q[0]=float(j1)
        return cycle_structure.observation_return(q,goal['q_deg'],lower,upper)
    def belt_at_lift(self,receiver):
        """A transverse belt with its recorded top at this plan's lift height (no measured lift: unchanged)."""
        offset=getattr(self,'belt_lift_offset_m',0.)
        return receiver if not offset else dict(receiver,top_z_m=receiver['top_z_m']+offset)
    def region_release_option(self,point,qe,seeds,T_contact,drop,sub,tag,cancelled=None,client=None,box=None,receiver=None,note=None):
        """(q_release, goal_tcp, check) of one region point, or None.

        The release_pose rule of derive_tool_down_release at this point: the
        tool faces -Z, turned from the contact orientation about base Z by the
        azimuth from the contact point to the point, at the configured height
        lowered by ``drop`` (the configured point's height rule); among the
        native IK solutions matching it by FK the one with the least raw travel
        from the detach end ``qe`` (the transfer is one direct PTP).

        release_pose edge_alignment (user decision 2026-12-09 "释放时要求箱子的边要平行于x轴或y轴"):
        that pose turned about the vertical through the TCP so that the carried carton ``box`` has its
        horizontal edges along base X/Y, the smallest turn first, the others only when it has no
        valid solution; the FK check also proves the edge angle.

        release_pose transverse_belts (user 2026-12-11 "0号和1号可以放横带"): for a belt point (``receiver``) a turn
        is used only when the carried carton's footprint at that goal lies inside the belt rectangle shrunk by the
        reserve (checked before its IK); ``note`` (a dict) receives the footprint evidence. With
        transverse_belts.tool_orientation (user 2026-12-13) a belt point is solved by belt_release_tool_yz instead."""
        from . import release_pose as rp
        if receiver is not None and rp.belt_tool_yz(self.release_policy) is not None:
            return self.belt_release_tool_yz(point,qe,seeds,T_contact,drop,sub,tag,cancelled,client,box,receiver,note)
        position=np.array([point[0],point[1],self.release_policy['start_height_m']],float)
        C=np.asarray(T_contact,float);turn=float(np.arctan2(position[1],position[0])-np.arctan2(C[1,3],C[0,3]))
        Rz=np.array([[np.cos(turn),-np.sin(turn),0.],[np.sin(turn),np.cos(turn),0.],[0.,0.,1.]])
        R_from=Rz@C[:3,:3];T0=rp.oriented_goal(position,R_from);goal=rp.oriented_goal(position,R_from,drop)
        edges=rp.edge_alignment(self.release_policy)
        if edges is None:
            turns=[None]
        else:
            if box is None:raise ValueError('RELEASE_EDGE_ALIGNMENT_NEEDS_THE_CARRIED_CARTON')
            R_rel=C[:3,:3].T@rigid(box['pose'])[:3,:3]     # the carton in the TCP frame, rigid from the contact
            turns=rp.edge_turns(goal[:3,:3],R_rel)
        if receiver is not None:
            if box is None:raise ValueError('RELEASE_TRANSVERSE_BELT_NEEDS_THE_CARRIED_CARTON')
            # The carton that lands is the measured one (the envelope's uncertainty pads are a collision volume).
            carton=box.get('measured_box') or box
            T_rel=np.linalg.inv(C)@rigid(carton['pose']);fits=[]
            for angle in turns:
                f=rp.footprint_on_belt(goal if angle is None else rp.turned(goal,angle),T_rel,carton['size_m'],self.belt_at_lift(receiver))
                fits.append(dict(f,turn_deg=None if angle is None else float(np.degrees(angle)),
                                 carton='MEASURED_BOX' if box.get('measured_box') else 'PLANNING_BOX'))
            if note is not None:note['footprint']=fits
            turns=[a for a,f in zip(turns,fits) if f['inside']]
            if not turns:
                if note is not None:note['reason']='CARRIED_CARTON_FOOTPRINT_NOT_INSIDE_THE_TRANSVERSE_BELT'
                return None
        qe=np.asarray(qe,float);best=None
        for k,angle in enumerate(turns):
            g=goal if angle is None else rp.turned(goal,angle);t0=T0 if angle is None else rp.turned(T0,angle)
            name='release-region-ik-'+tag+('' if angle is None else f'-edge{k}')
            solutions=SinglePlanner.release_side_ik(self,g,seeds,sub,name,cancelled,qe,client)   # through the class: test doubles
            for sol in solutions:
                sol=np.asarray(sol,float);T=self.coordinate_model.tcp(sol);c=rp.check(t0,T,drop)
                if angle is not None:
                    e=rp.edge_check(T,R_rel)
                    c=dict(c,edge_alignment=dict(e,mode=edges['mode'],turn_deg=float(np.degrees(angle)),option=k,options=len(turns)),
                           valid=bool(c['valid'] and e['valid']))
                if c['valid'] and (best is None or np.abs(sol-qe).sum()<np.abs(best[0]-qe).sum()):best=(sol,g,c)
            if best is not None:break
        return best
    def release_side(self):
        """release_side_cache (user decision 2026-12-16): the store shared with the other planning process, or None."""
        from . import release_side
        site=getattr(self,'site',None);setting=release_side.policy(site) if isinstance(site,dict) else None
        folder=getattr(self,'release_side_folder',None)
        if setting is None or folder is None:return None
        holder=getattr(self,'release_side_caches',None)
        if holder is None:holder=self.release_side_caches={}
        key=(str(folder),self.config_digest())
        if key not in holder:holder[key]=release_side.ReleaseSideCache(Path(folder)/setting['store'],setting,release_side.static_digest(site))
        return holder[key]
    def release_side_ik(self,goal,seeds,sub,name,cancelled,qe,client):
        """The native IK solutions of a tool-down release pose; with release_side_cache solved once per release point
        (all branches, with the fixed spread seeds) and turned about J6 for every later carton, each checked by FK."""
        seeds=[list(map(float,x)) for x in seeds];reference=list(map(float,qe));cache=self.release_side() if hasattr(self,'release_side') else None
        if cache is None:return self.endpoint_ik(goal,seeds,sub,name,cancelled,reference,client=client)[0]
        view=getattr(_SCREEN_VIEW,'release_side',None)
        if view is not None and view.cache is cache:cache=view   # release_region_point_dispatch: a point screened ahead
        lower,upper,_,_=self.limits.arrays();solutions=cache.solutions(goal,self.coordinate_model.tcp,lower,upper)
        if not solutions:
            solutions=self.endpoint_ik(goal,seeds+self.spread_seeds(),sub,name,cancelled,reference,client=client)[0]
            cache.store(goal,solutions);return solutions
        # endpoint_ik's own handling of the solutions (winding nearest the reference, posture order, wrist limits).
        if ik_winding_nearest(self.site):solutions,_=nearest_windings(solutions,np.asarray(reference,float),lower,upper)
        solutions=posture.order(self.posture_policy,solutions,np.asarray(reference,float))
        if self.wrist_limits and self.wrist_reference is not None:
            solutions=[x for x in solutions if not wrist_branch_violation(self.wrist_limits,self.wrist_reference,[x])]
        return solutions
    def belt_release_tool_yz(self,point,qe,seeds,T_contact,drop,sub,tag,cancelled,client,box,receiver,note):
        """release_pose transverse_belts tool_orientation TOOL_FACE_PARALLEL_TO_BASE_YZ (user 2026-12-13 "改为脱垛后以吸具
        平行于yz平面的姿态释放到横带上"): (q_release, goal_tcp, check) of one belt point, or None.

        The goal is release_pose.tool_yz_goal (tool axis base -X, the carried measured carton upright, its footprint centre
        at the point, its bottom at the tool-down rule's height: start_height_m lowered by ``drop``, or at
        tool_orientation.carton_bottom_z_m when given); the footprint must lie inside the belt shrunk by the reserve before
        the IK (unchanged rule); among the native IK solutions matching it by FK (release_pose.check_tool_yz) the one with
        the least raw travel from the detach end ``qe``, which is also the first seed. Every later check (loaded endpoint,
        transfer line, layout clearance, empty return) is the caller's, unchanged."""
        from . import release_pose as rp
        if box is None:raise ValueError('RELEASE_TRANSVERSE_BELT_NEEDS_THE_CARRIED_CARTON')
        C=np.asarray(T_contact,float);carton=box.get('measured_box') or box
        T_rel=np.linalg.inv(C)@rigid(carton['pose'])
        goal,evidence=rp.tool_yz_goal(point,C,T_rel,carton['size_m'],float(self.release_policy['start_height_m'])-float(drop),
                                      rp.belt_tool_yz(self.release_policy).get('carton_bottom_z_m'))
        f=rp.footprint_on_belt(goal,T_rel,carton['size_m'],self.belt_at_lift(receiver))
        if note is not None:
            note['footprint']=[dict(f,turn_deg=None,carton='MEASURED_BOX' if box.get('measured_box') else 'PLANNING_BOX')]
            note['tool_orientation']=evidence
        if not f['inside']:
            if note is not None:note['reason']='CARRIED_CARTON_FOOTPRINT_NOT_INSIDE_THE_TRANSVERSE_BELT'
            return None
        qe=np.asarray(qe,float);best=None
        solutions,_=self.endpoint_ik(goal,[list(map(float,qe))]+[list(map(float,x)) for x in seeds],sub,'release-belt-tool-yz-ik-'+tag,
                                     cancelled,list(map(float,qe)),client=client)
        for sol in solutions:
            sol=np.asarray(sol,float);c=rp.check_tool_yz(goal,self.coordinate_model.tcp(sol),T_rel[:3,:3])
            c=dict(c,lowered_by_m=float(drop),tool_orientation=evidence)
            if c['valid'] and (best is None or np.abs(sol-qe).sum()<np.abs(best[0]-qe).sum()):best=(sol,goal,c)
        if best is None and note is not None:note['reason']='NO_IK_SOLUTION_TOOL_PARALLEL_TO_BASE_YZ'
        return best
    def region_transfer(self,q,qe,r,name,world,box,candidate,sub,progress,cancelled,plan,scale,primary,release_supports,clients=None,
                        extraction=None):
        """OBSERVATION_RELEASE_SEPARATE loaded transfer of detach profile ``name``.

        Region points in release_pose.region_points order (the configured point
        first, then by distance from it; points already rejected for this
        profile skipped). Per point, cheapest first: the release IK (least
        travel from the detach end), its full loaded endpoint, the direct
        transfer joint line (native screen as approach_line_check, the
        reach-over gate and the carried-carton layout clearance on the line),
        then the withdraw goal and the empty return line to q_start with the
        released carton at its release pose. The first pending point is
        screened alone, the others in batches of one point per given worker
        client at once (the lane's own clients);
        the results are taken in region order, so the outcome is that of the
        sequential screen. The first point passing all of it is planned: the
        transfer as one direct Pilz PTP (same request as every loaded segment),
        then the withdraw LIN and the empty return. A planning rejection moves
        on to the next point; an audit rejection comes back through
        replan_after. A transfer reaching only the minimum layout clearance is
        kept while the other points look for the preferred one. Returns the
        transfer segment, r updated (q_release, release, empty, release_region),
        or None (reason in r['rejected']) when no point is left. Every check,
        clearance and the full sent-path audit are unchanged.

        With pipelined audits the detach segment ``extraction`` is already
        being audited: when its audit has failed (checked before every batch,
        before the transfer and before the empty return; never waited for),
        DetachAuditRejected ends this profile at once - the rejection the
        final audit would give, without choosing a point for a detach that
        cannot be used."""
        from . import release_pose as rp
        def detach_failed():
            hook=getattr(self,'segment_audit_rejection',None)
            error=None if hook is None or extraction is None else hook(extraction)
            if error is not None:raise DetachAuditRejected(error)
        # release_pose transverse_belts (user 2026-12-11): the belt points after the region's (absent = region points only).
        layered=getattr(self,'layered_active',False)
        compact=layered and (self.site.get('layered_pick') or {}).get('compact_candidates')
        if layered:
            if compact and len(box['layered_points'])>2:
                raise ValueError('DIRECT_RELEASE_POINT_LIMIT')
            points=[v['xy'] for v in box['layered_points']]
            receivers={tuple(np.round(v['xy'],6)):v['receiver'] for v in box['layered_points'] if v['receiver']}
        else:points,receivers=rp.release_points(self.release_policy)
        tried=r.setdefault('region_tried',[])
        warm=getattr(self,'region_warm_start_point',None)
        if not layered and warm is not None and release_region_warm_start(getattr(self,'site',None)):
            # release_region_warm_start PREVIOUS_POINT_FIRST (round 2 3.5, report only): the previous
            # carton's chosen point first, the rest in the configured order (the chosen plan may change).
            key=(round(float(warm[0]),6),round(float(warm[1]),6))
            if key in [(round(x[0],6),round(x[1],6)) for x in points]:
                points=[warm]+[x for x in points if (round(x[0],6),round(x[1],6))!=key]
        # cross_cycle_inheritance release_point INHERITED_FIRST (user decision 2026-12-16): the release points of the plans
        # matched to this grip first, the others in the unchanged order behind them.
        points,inherited_points=inherited_release_points(inheritance_policy(getattr(self,'site',None) or {}),getattr(self,'inherited',None),points)
        done={tuple(t['point']) for t in tried if t.get('profile')==name}
        drop=float((self.release_evidence or {}).get('lowered_by_m',0.) or 0.)
        seeds=[list(self.q_release)]+[o['q'] for o in (self.release_evidence or {}).get('branch_options') or []]
        T_contact=rigid(candidate['tcp_pose']);qe=np.asarray(qe,float);q=self.return_goal(q)
        # release_pose edge_alignment (2026-12-09): the carried carton turns the release; absent = the unchanged call.
        edge_box=dict(box=box) if rp.edge_alignment(self.release_policy) is not None else {}
        standoff=float(np.linalg.norm(np.asarray(candidate['precontact_pose'])[:3,3]-np.asarray(candidate['tcp_pose'])[:3,3]))
        transfer_context=self.context(qe,world,box,candidate,'transfer',r['attachment'],release_supports)
        # detach_transfer_early_turn (2026-12-13): the early-turn profile's transfer is screened along the path it would
        # send - the turn at the LIN end (first tail whose turn stays inside the joint limits) and the joint line from the
        # turn to q_release - instead of the joint line from the LIN end; no such tail: that joint line (the at-rest join
        # plan_detach_transfer then uses). Absent switch or another profile: the unchanged joint line.
        yz_transfer = layered and box.get('layer_measurement', {}).get('upper_followup_transverse', False)
        from .loaded_merge import lead_enabled, top_transfer
        lead = layered and lead_enabled(box,name,self.site['layered_pick'])
        early_turn=None;early_paths={}
        if name==EARLY_TURN_PROFILE and extraction is not None and cycle_structure.merged_loaded(self.cycle_policy):
            from . import loaded_merge as lm
            knots_,_=merge_coincident_knots(extraction['native_result']['points'])
            early_turn=dict(lin=[list(map(float,p_['q'])) for p_ in knots_],straight_min=self.detach_transfer_straight_min(box,candidate,name),
                            limits=self.limits.arrays()[:2])
        def transfer_path(qR):
            """(dense states from the LIN end to q_release, tail_m) of the early-turn profile; (None, None) otherwise."""
            if lead:
                return top_transfer(qe,qR,np.deg2rad(.05)),None
            if yz_transfer:
                from .loaded_merge import yz_transfer as yz_path
                return yz_path(qe,qR,np.deg2rad(.05)),None
            if early_turn is None:return None,None
            key_=tuple(np.round(np.asarray(qR,float),12))
            if key_ not in early_paths:
                early_paths[key_]=(None,None)
                for tail in lm.EARLY_TURN_TAILS_M:
                    try:path=lm.early_turn_path(early_turn['lin'],self.coordinate_model.tcp,qR,tail,early_turn['straight_min'],*early_turn['limits'])
                    except lm.MergeUnavailable:continue
                    coarse=np.asarray(path['samples'][path['split']:],float)
                    dense=[coarse[0]]
                    for a_,b_ in zip(coarse[:-1],coarse[1:]):
                        n_=max(1,int(np.ceil(np.max(np.abs(b_-a_))/np.deg2rad(.05))))
                        dense.extend(a_+(b_-a_)*t_ for t_ in np.linspace(0.,1.,n_+1)[1:])
                    early_paths[key_]=(np.asarray(dense),tail);break
            return early_paths[key_]
        def line_request_of(qR,row):
            """joint_line_request of the transfer (the early-turn path as its probe path for that profile)."""
            check,audit=self.joint_line_request(transfer_context,qe,qR)
            states,tail=transfer_path(qR)
            if states is not None:
                if lead:row['screen']['transfer_curve']='TOP_ROLL_LEAD'
                elif yz_transfer:row['screen']['transfer_curve']='YZ_SYNCHRONIZED_J1_J5'
                else:row['screen']['early_turn_tail_m']=tail
                check['probe_path']=[list(map(float,x)) for x in states]
            return check,audit
        def screened_states(qR):
            states,_=transfer_path(qR)
            return line_states(qe,qR) if states is None else states
        workers=[c for c in (clients or [primary])] or [primary]
        # release_side_cache (2026-12-16); a withdraw changes where the return starts: not used with one.
        release_side=None if cycle_structure.withdraws(self.cycle_policy) else self.release_side() if hasattr(self,'release_side') else None
        coarse_policy=transfer_line_coarse_check(getattr(self,'site',None))
        rows=[];fallback=None;started=time.monotonic()
        def reject(row,reason):
            row.update(result='REJECTED',reason=str(reason)[:400])
        def release_option(row,key,tag,client,cancelled=cancelled):
            """region_release_option of one point (a belt point: footprint on its belt); None with the row rejected."""
            receiver=receivers.get((round(float(key[0]),6),round(float(key[1]),6)))
            if layered:
                if compact:
                    detach_failed()
                    hook=getattr(self,'segment_audit_rejection',None)
                    for segment in (r.get('approach'),r.get('contact')):
                        error=hook(segment) if hook is not None and segment is not None else None
                        if error is not None:raise error
                from .layered_release import option as layered_option
                if receiver:row['receiver']=receiver['id']
                option=layered_option(self,box,T_contact,r['actual'],key,receiver,qe,sub,tag,client,cancelled,row)
                if option is None:reject(row,row['reason'])
                return option
            if receiver is None:
                option=self.region_release_option(key,qe,seeds,T_contact,drop,sub,tag,cancelled,client,**edge_box)
                if option is None:reject(row,'NO_IK_SOLUTION_AT_THE_RELEASE_HEIGHT')
                return option
            note={};row['receiver']=receiver['id']
            option=self.region_release_option(key,qe,seeds,T_contact,drop,sub,tag,cancelled,client,box=box,receiver=receiver,note=note)
            row['belt_footprint']=note.get('footprint')
            if note.get('tool_orientation') is not None:row['belt_tool_orientation']=note['tool_orientation']
            if option is None:reject(row,note.get('reason') or 'NO_IK_SOLUTION_AT_THE_RELEASE_HEIGHT')
            return option
        def landing_for(row,release):
            pose,drop=cycle_structure.landing_pose(release['pose'],box['size_m'],world,exclude={box['id']})
            if layered and row.get('receiver'):
                row['landing']=drop
                if drop['support_id']!='site_layout_'+row['receiver']:
                    raise ValueError('TRANSVERSE_LANDING_OBSTRUCTED:'+str(drop['support_id']))
            return pose
        def line_states(a,b,step=np.deg2rad(.05)):
            n=max(2,int(np.ceil(np.max(np.abs(b-a))/step))+1)
            return a+(b-a)*np.linspace(0.,1.,n)[:,None]
        around=self.site['layered_pick'].get('empty_return_via') if layered else None
        def return_refused(row,qR):
            """empty_return_via: the empty return starts at the release and does not depend on the pull: a release whose
            line and vias were refused for another pull of this grip is not checked again."""
            if not around:return False
            for known,reason in list(r.get('return_refused') or ()):
                if np.max(np.abs(np.asarray(known)-qR))<=EMPTY_RETURN_SAME_RELEASE_RAD:
                    reject(row,'RETURN_EMPTY_REFUSED_FOR_ANOTHER_PULL:'+reason);return True
            return False
        def return_around(row,context,qw,back,tag,client,cancelled):
            """The empty return's straight joint line is refused: True with row['return_via'] when a line through one via
            passes the same check, else False with the row rejected."""
            reason='RETURN_EMPTY_LINE:'+json.dumps(back['failure'],default=str)
            via=self.empty_return_via(context,qw,q,sub,tag,cancelled,client) if around else None
            if via is None:
                if around:r.setdefault('return_refused',[]).append((np.asarray(qw,float).tolist(),reason))
                reject(row,reason);return False
            row['return_via']=via;row['screen']['return_line']='CLEAR_THROUGH_A_VIA';return True
        consulted=set()   # points whose screen read the return-line reuse flag (release_region_point_dispatch)
        region_cancelled=cancelled
        def screen(k,key,client,line_reused=None,stop=None):
            """Cheap checks of one point on one worker; the row, with the
            screened objects in row['_'] when every check passed. ``line_reused``: the return-line reuse flag this
            point's batch would see (None: read it now, the batches). ``stop``: this screen is no longer wanted
            (release_region_point_dispatch; None: only the task's own cancellation)."""
            cancelled=region_cancelled if stop is None else (lambda:stop() or (region_cancelled is not None and region_cancelled()))
            row=dict(point=list(key),order=k,screen={});tag=f'{name.lower()}-{k}'
            if cancelled is not None and cancelled():reject(row,'CANCELLED');return row
            with timing.span('search.release_region_point',order=k):
                option=release_option(row,key,tag,client,cancelled)
                if option is None:return row
                qR,goal,check=option;row.update(q_release=qR.tolist(),check=check)
                if return_refused(row,qR):return row
                release=self.release_check(qR,r['attachment'],box,world)
                def loaded_endpoint():
                    at_release=self.native_call(dict(self.context(qR,world,box,candidate,'transfer',r['attachment'],release_supports),op='validate'),
                                                sub,'release-region-loaded-'+tag,120,cancelled,client)
                    valid=bool(at_release.get('native_valid') and at_release.get('legacy_intersection_valid'))
                    row['screen']['loaded_endpoint']='PASS' if valid else at_release.get('failure')
                    if not valid and not self.loaded_return_record_only('transfer'):
                        reject(row,'LOADED_ENDPOINT:'+str(at_release.get('failure')));return False
                    return True
                # release_region_screen_order LINE_FIRST (round 2 3.3): the same checks, the loaded
                # endpoint state after the transfer line and its cheap checks; a point passes iff
                # every check passes, the first passing point in order is kept, as before.
                line_first=release_region_screen_order(getattr(self,'site',None))=='LINE_FIRST'
                if line_first:row['screen_order']='LINE_FIRST'
                if not line_first and not loaded_endpoint():return row
                wrong=cycle_structure.goal_violation(self.cycle_policy,'transfer_j1',qe,qR)
                if wrong:reject(row,'TRANSFER_J1:'+json.dumps(wrong));return row
                coarse=coarse_policy if k>0 and early_turn is None and not yz_transfer and not lead else None
                if coarse is not None:
                    # transfer_line_coarse_check: a few samples of the full check first; a failing one rejects the line.
                    hit=self.coarse_line_failure(transfer_context,qe,qR,coarse['states'],sub,'release-region-transfer-coarse-'+tag,cancelled,client)
                    row['screen']['transfer_line_coarse']='PASS' if hit is None else hit
                    if hit is not None:
                        row['screen']['transfer_line']=hit;reject(row,'TRANSFER_LINE:'+json.dumps(hit,default=str));return row
                if early_turn is None and not yz_transfer and not lead:line=self.joint_line_check(transfer_context,qe,qR,sub,'release-region-transfer-line-'+tag,cancelled,client)
                else:
                    check_,audit_=line_request_of(qR,row);started_=time.monotonic()
                    with timing.span('search.approach_line_check'):
                        line=self.joint_line_result(self.native_call(check_,sub,'release-region-transfer-line-'+tag,120,cancelled,client),
                                                    audit_,started_)
                row['screen']['transfer_line']=line['conclusion'] if line['clear'] else line['failure']
                if not line['clear']:reject(row,'TRANSFER_LINE:'+json.dumps(line['failure'],default=str));return row
                states=screened_states(qR)
                if posture.front_only(self.posture_policy):
                    over=posture.reach_over_violation(self.posture_policy,implementation=kernel_impl(self.site,"reach_over_implementation"),states=states)
                    if over:row['screen']['reach_over']=over;reject(row,'TRANSFER_LINE_REACH_OVER');return row
                verdict=self.payload_layout_verdict(dict(points=[dict(q=x) for x in states]),transfer_context)
                if verdict is not None:
                    row['screen']['layout_clearance']={k:verdict.get(k) for k in ('status','min_lower_bound_m','nearest')}
                    if verdict['status']=='BELOW_MINIMUM':reject(row,'TRANSFER_LINE_LAYOUT_CLEARANCE_BELOW_MINIMUM');return row
                if line_first and not loaded_endpoint():return row
                rbox,rcandidate,release_world,_=cycle_structure.released_task(box,candidate,world,release['pose'])
                if cycle_structure.withdraws(self.cycle_policy):
                    if layered and row.get('receiver'):
                        try:landing=landing_for(row,release)
                        except ValueError as e:reject(row,str(e));return row
                        rbox,rcandidate,release_world,_=cycle_structure.released_task(box,candidate,world,landing)
                    withdraw=cycle_structure.withdraw_goal(self.coordinate_model.tcp(qR),r['actual'],candidate['face']['normal'],standoff)
                    sols,_=self.endpoint_ik(withdraw,[qR.tolist()],sub,'release-region-withdraw-ik-'+tag,cancelled,qR.tolist(),client=client)
                    if not sols:reject(row,'NO_IK_SOLUTION_AT_THE_WITHDRAW_GOAL');return row
                    qw=np.asarray(min(sols,key=lambda x:float(np.abs(np.asarray(x,float)-qR).max())),float)
                else:
                    # withdraw NONE: the empty return from q_release, released carton at its landing pose.
                    qw=qR
                    try:landing=landing_for(row,release)
                    except ValueError as e:reject(row,str(e));return row
                    rbox,rcandidate,release_world,_=cycle_structure.released_task(box,candidate,world,landing)
                wrong=cycle_structure.goal_violation(self.cycle_policy,'return_j1',qw,q)
                if wrong:reject(row,'RETURN_J1:'+json.dumps(wrong));return row
                if release_side is not None:consulted.add(k)
                reused_flag=r.get('return_line_reused') if line_reused is None else line_reused
                side=getattr(_SCREEN_VIEW,'release_side',None) or release_side
                if release_side is not None and not reused_flag and side.return_line_passed(qw,q):
                    # release_side_cache: this return line passed before; the planned return and its full audit decide.
                    row['screen']['return_line']='PASSED_BEFORE_RELEASE_SIDE_CACHE_FULL_AUDIT_DECIDES'
                    row['_']=dict(qR=qR,goal=goal,release=release,minimum=verdict is not None and verdict['status']=='MINIMUM_ONLY',return_line_reused=True)
                    return row
                back_context=self.context(qw,release_world,rbox,rcandidate,'return_empty')
                back=self.joint_line_check(back_context,qw,q,sub,'release-region-return-line-'+tag,cancelled,client)
                row['screen']['return_line']=back['conclusion'] if back['clear'] else back['failure']
                if not back['clear'] and not return_around(row,back_context,qw,back,tag,client,cancelled):return row
            row['_']=dict(qR=qR,goal=goal,release=release,minimum=verdict is not None and verdict['status']=='MINIMUM_ONLY')
            return row
        # A compact lane already owns three clients. Its first point is a
        # singleton, so their existing executor is idle. Keep 5f ahead of IK,
        # and keep the sequential coarse-subset rejection on later points.
        same_point=(compact and self.site['layered_pick'].get('streamline_planning')
                    and len(workers)>=3 and not cycle_structure.withdraws(self.cycle_policy))
        grouped=(not compact and concurrent_native_checks(getattr(self,'site',None))=='REGION_POINT_AND_DETACH_END'
                 and not cycle_structure.withdraws(self.cycle_policy))
        precheck_holder={}
        def screen_group(k,key,client):
            """concurrent_native_checks (decision D8): ``screen`` with the point's native checks (and,
            for the first point, the 5f detach end precheck) as one sc_validate_group request; the
            decisions walk the unchanged sequential order on the replies. Rows are identical to
            ``screen``; checks the walk does not reach are listed in row['speculative_checks']."""
            row=dict(point=list(key),order=k,screen={});tag=f'{name.lower()}-{k}'
            if cancelled is not None and cancelled():reject(row,'CANCELLED');return row
            with timing.span('search.release_region_point',order=k,grouped=True):
                option=release_option(row,key,tag,client)
                if option is None:return row
                qR,goal,check=option;row.update(q_release=qR.tolist(),check=check)
                if return_refused(row,qR):return row
                release=self.release_check(qR,r['attachment'],box,world)
                line_first=release_region_screen_order(getattr(self,'site',None))=='LINE_FIRST'
                if line_first:row['screen_order']='LINE_FIRST'
                # Pure Python steps of the sequential screen, computed up front (no side effects).
                wrong_transfer=cycle_structure.goal_violation(self.cycle_policy,'transfer_j1',qe,qR)
                landing_error=None
                try:
                    landing=landing_for(row,release)
                    rbox,rcandidate,release_world,_=cycle_structure.released_task(box,candidate,world,landing)
                except ValueError as e:landing_error=str(e)
                qw=qR
                wrong_return=None if landing_error is not None else cycle_structure.goal_violation(self.cycle_policy,'return_j1',qw,q)
                items=[];slots={}
                def add(key_,request,record,view=None):
                    slots[key_]=len(items);items.append((request,record,view))
                if not (line_first and wrong_transfer):
                    add('endpoint',dict(self.context(qR,world,box,candidate,'transfer',r['attachment'],release_supports),op='validate'),
                        'release-region-loaded-'+tag)
                line_request=None
                if not wrong_transfer:
                    line_request,line_audit=line_request_of(qR,row)
                    add('line',line_request,'release-region-transfer-line-'+tag)
                    if landing_error is None and not wrong_return:
                        back_context=self.context(qw,release_world,rbox,rcandidate,'return_empty')
                        back_request,back_audit=self.joint_line_request(back_context,qw,q)
                        add('back',back_request,'release-region-return-line-'+tag)
                pre=precheck_holder.get('prepared') if precheck_holder.get('point')==k else None
                if pre is not None:
                    audit_,name_,check_,extra_=pre;add('precheck',check_,name_,extra_.get('record_view'))
                replies=[];started=time.monotonic()
                if items:
                    with timing.span('search.region_point_group',order=k,requests=len(items)):
                        if same_point:
                            # No additional pool or native group threads. Never submit
                            # another point until this point and its path have failed.
                            def existing_lane(item):
                                index,(request,record,view)=item
                                return self.native_call(request,sub,record,120,cancelled,workers[index],view)
                            replies=list(pool.map(existing_lane,enumerate(items)))
                            row['same_point_workers']=len(items)
                        else:
                            replies=self.native_group_call(items,sub,'release-region-group-'+tag,120,cancelled,client)
                if pre is not None:precheck_holder['reply']=replies[slots['precheck']]
                used=set()
                def reply(key_):
                    used.add(key_);return self.group_reply(replies[slots[key_]],items[slots[key_]][1])
                def finish():
                    row['speculative_checks']=sorted(x for x in slots if x not in used and x!='precheck') or None
                    if row['speculative_checks'] is None:row.pop('speculative_checks')
                def loaded_endpoint():
                    at_release=reply('endpoint')
                    valid=bool(at_release.get('native_valid') and at_release.get('legacy_intersection_valid'))
                    row['screen']['loaded_endpoint']='PASS' if valid else at_release.get('failure')
                    if not valid and not self.loaded_return_record_only('transfer'):
                        reject(row,'LOADED_ENDPOINT:'+str(at_release.get('failure')));return False
                    return True
                if not line_first and not loaded_endpoint():finish();return row
                if wrong_transfer:reject(row,'TRANSFER_J1:'+json.dumps(wrong_transfer));finish();return row
                line=self.joint_line_result(reply('line'),line_audit,started)
                row['screen']['transfer_line']=line['conclusion'] if line['clear'] else line['failure']
                if not line['clear']:reject(row,'TRANSFER_LINE:'+json.dumps(line['failure'],default=str));finish();return row
                states=screened_states(qR)
                if posture.front_only(self.posture_policy):
                    over=posture.reach_over_violation(self.posture_policy,implementation=kernel_impl(self.site,"reach_over_implementation"),states=states)
                    if over:row['screen']['reach_over']=over;reject(row,'TRANSFER_LINE_REACH_OVER');finish();return row
                verdict=self.payload_layout_verdict(dict(points=[dict(q=x) for x in states]),transfer_context)
                if verdict is not None:
                    row['screen']['layout_clearance']={k_:verdict.get(k_) for k_ in ('status','min_lower_bound_m','nearest')}
                    if verdict['status']=='BELOW_MINIMUM':reject(row,'TRANSFER_LINE_LAYOUT_CLEARANCE_BELOW_MINIMUM');finish();return row
                if line_first and not loaded_endpoint():finish();return row
                if landing_error is not None:reject(row,landing_error);finish();return row
                if wrong_return:reject(row,'RETURN_J1:'+json.dumps(wrong_return));finish();return row
                back=self.joint_line_result(reply('back'),back_audit,started)
                row['screen']['return_line']=back['conclusion'] if back['clear'] else back['failure']
                if not back['clear'] and not return_around(row,back_context,qw,back,tag,client,cancelled):finish();return row
                finish()
            row['_']=dict(qR=qR,goal=goal,release=release,minimum=verdict is not None and verdict['status']=='MINIMUM_ONLY')
            return row
        chained=('REGION_POINT' in candidate_loop_parts(getattr(self,'site',None)) and not cycle_structure.withdraws(self.cycle_policy)
                 and getattr(_LOOP_REFERENCE,'planner',None)!=id(self) and getattr(primary,'prepare_segment',None) is None)
        def screen_chain(k,key,client):
            """candidate_loop_implementation slice REGION_POINT: ``screen`` with the point's native checks as one
            sc_validate_chain request. The Python steps are computed first (no side effects); the chain holds the
            native checks in the order the sequential screen reaches them, up to the first Python-side rejection,
            and the worker stops at the first native check that does not pass. The decisions then walk the
            unchanged sequential order on the replies, so rows, records and outcome are those of ``screen``."""
            row=dict(point=list(key),order=k,screen={});tag=f'{name.lower()}-{k}'
            if cancelled is not None and cancelled():reject(row,'CANCELLED');return row
            with timing.span('search.release_region_point',order=k,chain=True):
                option=release_option(row,key,tag,client)
                if option is None:return row
                qR,goal,check=option;row.update(q_release=qR.tolist(),check=check)
                if return_refused(row,qR):return row
                release=self.release_check(qR,r['attachment'],box,world)
                line_first=release_region_screen_order(getattr(self,'site',None))=='LINE_FIRST'
                if line_first:row['screen_order']='LINE_FIRST'
                record_only=self.loaded_return_record_only('transfer')
                # The Python steps of the sequential screen, in its order (no side effects).
                wrong_transfer=cycle_structure.goal_violation(self.cycle_policy,'transfer_j1',qe,qR)
                states=screened_states(qR)
                over=(posture.reach_over_violation(self.posture_policy,implementation=kernel_impl(self.site,"reach_over_implementation"),states=states)
                      if posture.front_only(self.posture_policy) else None)
                verdict=self.payload_layout_verdict(dict(points=[dict(q=x) for x in states]),transfer_context)
                landing_error=None
                try:
                    landing=landing_for(row,release)
                    rbox,rcandidate,release_world,_=cycle_structure.released_task(box,candidate,world,landing)
                except ValueError as e:landing_error=str(e)
                qw=qR
                wrong_return=None if landing_error is not None else cycle_structure.goal_violation(self.cycle_policy,'return_j1',qw,q)
                endpoint_request=dict(self.context(qR,world,box,candidate,'transfer',r['attachment'],release_supports),op='validate')
                line_request,line_audit=line_request_of(qR,row)
                back_context=self.context(qw,release_world,rbox,rcandidate,'return_empty') if landing_error is None else None
                back_request,back_audit=self.joint_line_request(back_context,qw,q) if back_context is not None else (None,None)
                # The native checks the sequential walk reaches when every earlier native check passes.
                items=[]
                def add(key_,request,name_,rule,stop=True):
                    items.append(dict(key=key_,request=request,name=name_,rule=rule,stop_on_failure=stop))
                def plan_items():
                    if not line_first:add('endpoint',endpoint_request,'release-region-loaded-'+tag,'state',not record_only)
                    if wrong_transfer:return
                    add('line',line_request,'release-region-transfer-line-'+tag,'line')
                    if over:return
                    if verdict is not None and verdict['status']=='BELOW_MINIMUM':return
                    if line_first:add('endpoint',endpoint_request,'release-region-loaded-'+tag,'state',not record_only)
                    if landing_error is not None or wrong_return:return
                    add('back',back_request,'release-region-return-line-'+tag,'line')
                plan_items()
                replies={}
                if items:
                    lane_identity=dict(op='sc_validate_chain',implementation='NATIVE_IN_PROCESS',slice='REGION_POINT')
                    sent=[]
                    for it in items:
                        request=self.with_scene_handle(it['request'],client,sub,cancelled) if self.enabled('scene_handles') else it['request']
                        sent.append(dict(name=it['name'],rule=it['rule'],stop_on_failure=it['stop_on_failure'],request=request))
                    op=dict(op='sc_validate_chain',identity=self.init['identity'],items=sent,task_id=getattr(self,'task_id',None) or sub.name,
                            journal_directory=str(Path(sub).resolve()),
                            deadline=None if self.deadline is None else dict(deadline_monotonic_s=self.deadline,reply_reserve_s=DEADLINE_REPLY_RESERVE_S,
                                                                             reference_monotonic_s=self.deadline_reference))
                    started=time.monotonic()
                    # The composite request is persisted once before dispatch (all items, in order); each check
                    # that ran gets its own record under its usual name, as the sequential screen writes it.
                    chain_path=sub/('release-region-chain-'+tag+'-native.json')
                    chain_request=dict(op='sc_validate_chain',items=sent)
                    with timing.span('search.region_point_chain',order=k,requests=len(items)):
                        reply=self.lane_request(op,client,sub,'release-region-chain-'+tag,cancelled,[(chain_path,chain_request)],lane_identity)
                    if reply.get('status')!='VALIDATE_CHAIN_DONE':raise RuntimeError(f'release-region-chain-{tag}:NATIVE_CHAIN_REPLY_INVALID:{str(reply)[:300]}')
                    ran=reply.get('subs') or []
                    self.write_evidence(chain_path,dict(request=chain_request,status='REPLIED',native_lane=lane_identity,
                                                        ran=[x['name'] for x in ran],passed=reply.get('passed'),
                                                        not_reached=[it['name'] for it in items[len(ran):]],stopped=reply.get('stopped'),
                                                        rule='STOPS_AT_THE_FIRST_CHECK_THAT_DOES_NOT_PASS_AS_THE_SEQUENTIAL_SCREEN'),
                                        'native-record:final')
                    for it,x in zip(items,ran):
                        if x['name']!=it['name']:raise RuntimeError(f'release-region-chain-{tag}:NATIVE_CHAIN_ORDER_MISMATCH')
                        replies[it['key']]=self.lane_sub_record(x,sub,lane_identity)
                    if reply.get('stopped'):self.lane_stopped(reply,'release-region-chain-'+tag)
                else:started=time.monotonic()
                def reached(key_):
                    if key_ not in replies:raise RuntimeError(f'release-region-chain-{tag}:NATIVE_CHAIN_CHECK_NOT_RUN:{key_}')
                    return replies[key_]
                def loaded_endpoint():
                    at_release=reached('endpoint')
                    valid=bool(at_release.get('native_valid') and at_release.get('legacy_intersection_valid'))
                    row['screen']['loaded_endpoint']='PASS' if valid else at_release.get('failure')
                    if not valid and not record_only:
                        reject(row,'LOADED_ENDPOINT:'+str(at_release.get('failure')));return False
                    return True
                if not line_first and not loaded_endpoint():return row
                if wrong_transfer:reject(row,'TRANSFER_J1:'+json.dumps(wrong_transfer));return row
                line=self.joint_line_result(reached('line'),line_audit,started)
                row['screen']['transfer_line']=line['conclusion'] if line['clear'] else line['failure']
                if not line['clear']:reject(row,'TRANSFER_LINE:'+json.dumps(line['failure'],default=str));return row
                if over:row['screen']['reach_over']=over;reject(row,'TRANSFER_LINE_REACH_OVER');return row
                if verdict is not None:
                    row['screen']['layout_clearance']={k_:verdict.get(k_) for k_ in ('status','min_lower_bound_m','nearest')}
                    if verdict['status']=='BELOW_MINIMUM':reject(row,'TRANSFER_LINE_LAYOUT_CLEARANCE_BELOW_MINIMUM');return row
                if line_first and not loaded_endpoint():return row
                if landing_error is not None:reject(row,landing_error);return row
                if wrong_return:reject(row,'RETURN_J1:'+json.dumps(wrong_return));return row
                back=self.joint_line_result(reached('back'),back_audit,started)
                row['screen']['return_line']=back['conclusion'] if back['clear'] else back['failure']
                if not back['clear'] and not return_around(row,back_context,qw,back,tag,client,cancelled):return row
            row['_']=dict(qR=qR,goal=goal,release=release,minimum=verdict is not None and verdict['status']=='MINIMUM_ONLY')
            return row
        pending=[(k,(round(p[0],6),round(p[1],6))) for k,p in enumerate(points) if (round(p[0],6),round(p[1],6)) not in done]
        if pending and extraction is not None and detach_end_precheck(getattr(self,'site',None)) is not None:
            if grouped:
                # concurrent_native_checks: the 5f request goes with the first point's group; it is decided
                # (DetachAuditRejected) before any point's row is used, as in the sequential order.
                prepared=self.detach_end_request(extraction,sub)
                if prepared is not None:precheck_holder.update(prepared=prepared,point=pending[0][0],reply=None)
            else:
                # 5f: the detach end before any region point (same rules as its audit).
                error=self.detach_end_check(extraction,sub,cancelled,primary)
                if error is not None:raise DetachAuditRejected(error)
        def precheck_decision():
            if not precheck_holder:return
            prepared,answer=precheck_holder['prepared'],precheck_holder.get('reply');precheck_holder.clear()
            if answer is None:error=self.detach_end_check(extraction,sub,cancelled,primary)   # the first point never reached its group
            else:
                with timing.span('search.detach_end_precheck',record=extraction['record'],grouped=True):
                    error=self.detach_end_result(self.group_reply(answer,prepared[1]),extraction,prepared[0],sub)
            if error is not None:raise DetachAuditRejected(error)
        if grouped:screen=screen_group
        elif chained:screen=screen_chain
        chosen=None;i=0;switched=None
        switch_k=detach_profile_switch(getattr(self,'site',None))
        def take(row):
            """One screened row in point order (the unchanged batch loop body); True when it is chosen."""
            nonlocal fallback,chosen
            rows.append(row)
            if layered and self.site['layered_pick'].get('wrist_across_poses') and hasattr(self,'direct_dispatch_ledger'):
                self.direct_dispatch_ledger.setdefault('point_checks',[]).append(dict(
                    candidate=sub.name,profile=name,contact_q=list(r['qc']),detach_q=qe.tolist(),
                    **{k:row[k] for k in ('point','receiver','screen','reason','q_release','landing') if k in row}))
            if row.get('result')=='REJECTED':
                if row.get('reason')=='CANCELLED':raise ValueError('CANCELLED')
                tried.append(dict(profile=name,point=row['point'],reason=row['reason']));return False
            found=row.pop('_')
            if found['minimum'] and fallback is not None:
                reject(row,'TRANSFER_LINE_LAYOUT_CLEARANCE_MINIMUM_ONLY_FALLBACK_ALREADY_KEPT')
                tried.append(dict(profile=name,point=row['point'],reason=row['reason']));return False
            k=row['order'];option_r=dict(r,q_release=found['qR'].tolist(),release=found['release'],return_empty_via=row.get('return_via'))
            # Tried once per target: after a later rejection every return line is checked again.
            if found.get('return_line_reused'):r['return_line_reused']=True
            detach_failed()
            try:
                if cycle_structure.merged_loaded(self.cycle_policy):
                    # loaded_motion DETACH_TRANSFER_ONE_SEGMENT: detach + transfer as one segment.
                    # detach_pull_extent (2026-12-07): the profile decides the straight minimum (switch off: unchanged call).
                    pull=dict(profile=name) if detach_pull_extent(getattr(self,'site',None))!='LARGEST_EXTENT' else {}
                    returning=self.plan_detach_transfer(extraction,option_r,found['qR'],world,box,candidate,release_supports,sub,progress,
                                                        cancelled,primary,'detach-transfer' if k==0 else f'detach-transfer-region-{k}',**pull)
                else:
                    returning=plan(transfer_context,found['qR'].tolist(),'transfer',scale,sub,progress,False,cancelled,
                                   'transfer' if k==0 else f'transfer-region-{k}')
                    self.check_j1_direction(returning,'transfer_j1')
                status=(returning['planner'].get('loaded_payload_layout_clearance') or {}).get('status')
                if status=='MINIMUM_ONLY':
                    if fallback is None:fallback=dict(row=row,returning=returning,option=option_r,goal=found['goal'])
                    row.update(result='MINIMUM_LAYOUT_CLEARANCE_KEPT_AS_FALLBACK');return False
                detach_failed()
                empty=self.plan_empty_return(q,world,box,candidate,option_r,sub,progress,cancelled,plan,scale)
            except SegmentRejected as e:
                reject(row,e);tried.append(dict(profile=name,point=row['point'],reason=row['reason']));return False
            row.update(result='CHOSEN');chosen=(row,returning,option_r,found['goal'],empty);return True
        # release_region_point_dispatch IN_ORDER_WINDOW (2026-12-18): plain screens, no 5f group, no profile switch, no job cache.
        job_cache_on=getattr(getattr(self,'job_cache',None),'scope',None) is not None
        window=(not compact and release_region_point_dispatch(getattr(self,'site',None)) is not None and not grouped and not chained
                and switch_k is None and not job_cache_on and len(workers)>1)
        dispatch=dict(mode=REGION_POINT_DISPATCH_MODE if window else 'BATCHES',workers=len(workers))
        if window:dispatch['batches_first']=release_region_point_dispatch(getattr(self,'site',None)).get('batches_first',REGION_POINT_BATCHES_FIRST)
        with ThreadPoolExecutor(max_workers=len(workers),thread_name_prefix='release-region') if len(workers)>1 else nullcontext() as pool:
            if window and pending:
                # take() plans a row unless it is rejected or only keeps the minimum layout clearance with a fallback kept.
                plans=lambda row:row.get('result')!='REJECTED' and not ((row.get('_') or {}).get('minimum') and fallback is not None)
                SinglePlanner.region_point_window(self,pending,workers,pool,screen,take,detach_failed,precheck_decision,consulted,r,cancelled,
                                                  dispatch,plans)   # through the class: test doubles
            while i<len(pending) and chosen is None and switched is None and not window:
                if cancelled is not None and cancelled():raise ValueError('CANCELLED')
                # With the 5f precheck in the first point's group, the pipelined detach audit is
                # consulted after the precheck's decision, as in the sequential order.
                audit_after_precheck=bool(precheck_holder)
                if not audit_after_precheck:detach_failed()
                # The first pending point (normally the configured one) alone:
                # in a parallel batch it waited for the others and shared the
                # Python time of their screens (~1 s on the field records).
                size=1 if compact or i==0 else len(workers)
                batch=pending[i:i+size];i+=len(batch)
                if same_point and batch[0][0]==0:
                    results=[screen_group(*batch[0],workers[0])]
                elif pool is None or len(batch)==1:results=[screen(k,key,workers[0]) for k,key in batch]
                else:results=list(pool.map(lambda a:screen(*a),[(k,key,workers[j]) for j,(k,key) in enumerate(batch)]))
                precheck_decision()
                if audit_after_precheck:detach_failed()
                for row in results:
                    if take(row):break
                # detach_profile_switch (round 3 6.1, report only): the first k points all own-support transfer line rejects.
                if (chosen is None and switch_k is not None and len(rows)>=switch_k
                        and all(own_support_transfer_reject(x,box['id']) for x in rows[:switch_k])):
                    switched=dict(k=switch_k,points=[x['point'] for x in rows[:switch_k]],screened=len(rows))
        if switched is not None:
            for row in rows:row.pop('_',None)
            region=dict(policy=self.release_policy.get('position_region'),profile=name,points=len(points),screened=rows,
                        workers=len(workers),wall_s=time.monotonic()-started,detach_profile_switch=switched)
            self.write_evidence(sub/f'release-region-{name.lower()}.json',dict(region,result='SWITCHED_AFTER_K_OWN_SUPPORT_TRANSFER_LINE_REJECTS'),
                                'release-region.json')
            r['rejected'].append(dict(profile=name,reason=f'transfer:DETACH_PROFILE_SWITCH_AFTER_{switch_k}_OWN_SUPPORT_TRANSFER_LINE_REJECTS'))
            return None
        if chosen is None and fallback is not None:
            row=fallback['row']
            try:
                empty=self.plan_empty_return(q,world,box,candidate,fallback['option'],sub,progress,cancelled,plan,scale)
                fallback['returning']['planner']['loaded_payload_layout_clearance']['used_as']='MINIMUM_FALLBACK_AFTER_ALL_POINTS_FAILED_PREFERRED'
                row.update(result='CHOSEN_MINIMUM_LAYOUT_CLEARANCE_FALLBACK');chosen=(row,fallback['returning'],fallback['option'],fallback['goal'],empty)
            except SegmentRejected as e:
                reject(row,e);tried.append(dict(profile=name,point=row['point'],reason=row['reason']))
        for row in rows:row.pop('_',None)
        region=dict(policy=self.release_policy.get('position_region'),configured_point=list(self.release_policy['position_xy_m']),
                    height_m=self.release_policy['start_height_m'],lowered_by_m=drop,profile=name,points=len(points),screened=rows,
                    workers=len(workers),wall_s=time.monotonic()-started,basis=(self.release_policy.get('position_region') or {}).get('basis'))
        if inherited_points:region['inherited_points_first']=inherited_points
        if dispatch['mode']!='BATCHES':region['point_dispatch']=dispatch
        if receivers:
            # release_pose transverse_belts (2026-12-11): the belts and, per belt, the screened points' outcomes.
            region['transverse_belts']=rp.belts(self.release_policy)
            region['belt_summary']={b['id']:dict(points=sum(1 for v in receivers.values() if v['id']==b['id']),
                                                 screened=sum(1 for x in rows if x.get('receiver')==b['id']),
                                                 reasons=dict(Counter(str(x.get('reason') or x.get('result'))[:60] for x in rows if x.get('receiver')==b['id'])))
                                    for b in region['transverse_belts']['belts']}
        if chosen is None:
            self.write_evidence(sub/f'release-region-{name.lower()}.json',dict(region,result='NO_REGION_POINT_PASSED'),'release-region.json')
            belt_note=('' if not receivers else ' | transverse_belts:'+json.dumps({k:v['reasons'] for k,v in region['belt_summary'].items()},
                                                                                   ensure_ascii=False,default=str)[:400])
            r['rejected'].append(dict(profile=name,reason='transfer:NO_RELEASE_REGION_POINT_PASSED:'+
                                      json.dumps([dict(point=x['point'],reason=x.get('reason')) for x in rows][:6],ensure_ascii=False,default=str)[:600]
                                      +belt_note))
            return None
        row,returning,option_r,goal,empty=chosen
        region['chosen']=dict(point=row['point'],order=row['order'],q_release=row['q_release'],check=row['check'],goal_tcp=np.asarray(goal).tolist(),
                              release_point_m=[*row['point'],float(self.release_policy['start_height_m'])-drop],
                              **({} if row.get('receiver') is None else dict(receiver=row['receiver'],belt_footprint=row.get('belt_footprint'))))
        if layered:
            region['chosen'].update(release_point_m=np.asarray(goal)[:3,3].tolist(),
                                    coordinates='MEASURED_FOOTPRINT_CENTRE' if receivers else 'TCP')
            region.update(height_m=float(goal[2,3]),policy='SHARED_LAYERED_POINTS')
            if row.get('landing'):region['chosen']['landing']=row['landing']
        self.write_evidence(sub/f'release-region-{name.lower()}.json',dict(region,result=row['result']),'release-region.json')
        progress(f'释放点 ({row["point"][0]:+.2f}, {row["point"][1]:+.2f}) m{"（横带 "+row["receiver"]+"）" if row.get("receiver") else ""}：带载直连通过（筛了 {len(rows)} 个点，{region["wall_s"]:.1f} s）')
        r.update(q_release=option_r['q_release'],release=option_r['release'],empty=empty,release_region=region)
        returning['planner']['release_region']=dict(point=row['point'],order=row['order'],screened=len(rows),
                                                    **({} if row.get('receiver') is None else dict(receiver=row['receiver'])))
        return returning
    def region_point_window(self,pending,workers,pool,screen,take,detach_failed,precheck_decision,consulted,r,cancelled,dispatch,plans):
        """release_region_point_dispatch IN_ORDER_WINDOW (see release_region_point_dispatch): the batch loop's points, screened
        as workers free up, used in point order. Reproduces what the batches leave behind: the first point alone with the
        flag read live; a point's return-line reuse flag as at the start of its batch (re-screened when it read another
        value); detach_failed at every batch start; release_side_cache stores of a point only once it is taken, and those
        of the points after the last taken one in its batch (the batch screened them); nothing running while a passing
        point is planned (``plans(row)``: take() plans it): screens beyond its batch (the batches had not started them) are
        stopped, their results dropped, and screened again if they are needed after all."""
        import heapq
        from concurrent.futures import wait,FIRST_COMPLETED
        from .release_side import SpeculativeView
        n=len(workers);ahead=4*n
        warm=1+n*int(dispatch.get('batches_first',REGION_POINT_BATCHES_FIRST))   # before it: one batch at a time, as before
        cache=self.release_side() if hasattr(self,'release_side') else None
        batch_of=lambda pos:0 if pos==0 else 1+(pos-1)//n
        last_of=lambda b:0 if b==0 else b*n
        def run(k,key,client,flag,stop=None):
            view=None if cache is None else SpeculativeView(cache)
            _SCREEN_VIEW.release_side=view
            try:return screen(k,key,client,flag,None if stop is None else stop.is_set),view
            except Exception:
                if stop is not None and stop.is_set():return None,None      # stopped: dropped, screened again if needed
                raise
            finally:_SCREEN_VIEW.release_side=None
        free=list(workers);running={};ready={};flags={};redo=[]
        record=dict(rescreened=[],batch_mates_committed=[],stopped_ahead=[])
        def collect(block):
            done=[pos for pos,(f,_,_,_) in running.items() if f.done()]
            if not done and block and running:
                wait([f for f,_,_,_ in running.values()],return_when=FIRST_COMPLETED)
                done=[pos for pos,(f,_,_,_) in running.items() if f.done()]
            for pos in sorted(done):
                f,w,flag,stop=running.pop(pos);free.append(w)
                row,view=f.result()
                if stop.is_set():heapq.heappush(redo,pos);continue
                ready[pos]=(row,view,flag)
        def drain():
            while running:collect(True)
        nxt=[1]
        def submit(pos):
            flag=bool(r.get('return_line_reused'));w=free.pop(0);stop=threading.Event()
            running[pos]=(pool.submit(run,*pending[pos],w,flag,stop),w,flag,stop)
        def fill(upto):
            """Every free worker takes the next unscreened point before ``upto`` (stopped ones first)."""
            while free:
                if redo and redo[0]<upto:submit(heapq.heappop(redo))
                elif nxt[0]<min(len(pending),upto):submit(nxt[0]);nxt[0]+=1
                else:break
        def sync(pos,flag):
            if pos in redo:redo.remove(pos);heapq.heapify(redo)
            drain();return run(*pending[pos],free[0],flag)
        def result_at(pos,flag,upto=None):
            """The row of ``pos`` screened with the reuse flag ``flag`` (screened again when it read another value); while
            waiting for it, free workers take the next points before ``upto``."""
            if pos not in ready and pos not in running:ready[pos]=sync(pos,flag)+(flag,)
            while pos not in ready:
                collect(True)
                if pos not in ready and pos not in running:ready[pos]=sync(pos,flag)+(flag,)
                if upto is not None:fill(upto)
            row,view,seen=ready.pop(pos)
            if row['order'] in consulted and seen!=flag:
                record['rescreened'].append(row['order'])
                row,view=sync(pos,flag)
            return row,view
        def complete_batch(pos):
            """The points after ``pos`` in its batch were screened by the batches: their release_side_cache stores stay. One
            not screened yet is screened now, after ``pos`` was planned; it reads the same cache as before that plan (IK is
            stored per release point, return lines only after PLAN_READY)."""
            b=batch_of(pos)
            for m in range(pos+1,min(len(pending),last_of(b)+1)):
                _,view=result_at(m,flags.get(b,bool(r.get('return_line_reused'))))
                if view is not None:view.commit()
                record['batch_mates_committed'].append(pending[m][0])
        j=0;started=time.monotonic()
        try:
            while j<len(pending):
                if cancelled is not None and cancelled():raise ValueError('CANCELLED')
                b=batch_of(j)
                if b not in flags:
                    detach_failed()                                   # as before every batch
                    flags[b]=bool(r.get('return_line_reused'))       # the flag every screen of this batch read
                if j==0:
                    # The first pending point alone, the flag read live and its stores direct, as the batches.
                    row,view=screen(*pending[0],workers[0]),None
                    precheck_decision()
                else:
                    upto=last_of(b)+1 if j<warm else j+ahead
                    fill(upto)
                    row,view=result_at(j,flags[b],upto)
                if plans(row):
                    # Planned next, as the batches: its batch-mates finish, screens beyond its batch stop.
                    for pos,(_,_,_,stop) in running.items():
                        if pos>last_of(b):stop.set();record['stopped_ahead'].append(pending[pos][0])
                    drain()
                if view is not None:view.commit()
                try:
                    if take(row):complete_batch(j);break
                except DetachAuditRejected:
                    complete_batch(j);raise
                j+=1
        finally:
            for _,_,_,stop in running.values():stop.set()
            dispatch.update(record,ahead=ahead,wall_s=time.monotonic()-started,
                            speculative_not_used=sorted(pending[p][0] for p in list(ready)+list(running)+list(redo)))
    def detach_end_check(self,extraction,folder,cancelled,client):
        """detach_end_precheck: the last edge of the detach sent probe path as one chunk of its audit.

        Built by sent_check_chunks itself (same context, policy, audit method
        and request options), restricted to the final edge. Returns the
        SegmentRejected of that chunk, or None when it passes."""
        # Through the class: test doubles call this function unbound on a plain namespace.
        prepared=SinglePlanner.detach_end_request(self,extraction,folder)
        if prepared is None:return None
        audit,name,check,extra=prepared
        with timing.span('search.detach_end_precheck',record=extraction['record']):
            reply=self.native_call(check,folder,name,120,cancelled,client,**extra)
        return SinglePlanner.detach_end_result(self,reply,extraction,audit,folder)
    def detach_end_request(self,extraction,folder):
        """detach_end_check's request: (audit method, record name, validate request, native_call options), or None."""
        path=extraction['prepared']['collision_path']
        if len(path)<2:return None
        tail=dict(extraction,record=extraction['record']+'-end-precheck',
                  prepared=dict(extraction['prepared'],collision_path=path[-2:]))
        # A detach audited in parts (detach_side_step lift_m, 2026-12-13): the final edge lies in the last part.
        if extraction.get('audit_parts'):tail['context']=extraction['audit_parts'][-1]['context']
        tail.pop('audit_parts',None)
        audit,chunks=self.sent_check_chunks(tail,folder,1)
        a,b,name,check,extra=chunks[0]
        return audit,name,check,extra
    def detach_end_result(self,reply,extraction,audit,folder):
        """detach_end_check's conclusion from the reply: the SegmentRejected, or None when it passes."""
        path=extraction['prepared']['collision_path']
        valid=bool(reply.get('native_valid') and reply.get('legacy_intersection_valid') and reply.get('path_failure') is None)
        record=dict(rule='DETACH_END_PRECHECK_BEFORE_RELEASE_REGION',segment=extraction['record'],probe_states=[len(path)-2,len(path)-1],
                    audit_method=audit,result='PASS' if valid else 'REJECTED',path_failure=reply.get('path_failure'),failure=reply.get('failure'),
                    basis=detach_end_precheck(self.site)['basis'])
        self.write_evidence(folder/(extraction['record']+'-end-precheck.json'),record,'detach-end-precheck.json')
        if valid:return None
        failure=reply.get('path_failure') or reply.get('failure')
        if isinstance(failure,dict):failure=dict(failure,precheck='DETACH_END_EDGE_BEFORE_RELEASE_REGION',edge_in_path=len(path)-2+int(failure.get('edge',0)))
        return SegmentRejected('detach','detach:SENT_PATH_REJECTED:'+str(failure),record)
    @staticmethod
    def after_lift_supports(original,side):
        """detach_side_step lift_m (2026-12-13): the detach supports after the lift - without the own adjacent contact
        planes the lifted carton passes over (side['own_planes_passed_over']); those pieces stay world objects."""
        passed=set(side.get('own_planes_passed_over') or ())
        return [x for x in original if x['id'] not in passed]
    def lift_split(self,collision_path,q_contact,side,back_m):
        """The first state of ``collision_path`` from which the after-lift rules apply: the TCP risen at least lift_m less
        the first corner's back distance above the contact (the corner into the side step starts there; the lifted
        carton's bottom is then lift_m - back_m above its rest, the passed-over pieces at least LIFT_PASS_MARGIN_M below
        its fully lifted bottom). None when no inner state qualifies."""
        tcp=self.coordinate_model.tcp;z0=float(np.asarray(tcp(q_contact),float)[2,3])
        need=float(side['lift_m'])-float(back_m);many=batched_tcp(self)
        if many is None:many=lambda Q:np.array([np.asarray(tcp(q),float) for q in Q])
        for at in range(0,len(collision_path),512):
            z=many(np.asarray(collision_path[at:at+512],float))[:,2,3];up=np.flatnonzero(z-z0>=need-1e-9)
            if len(up):
                i=at+int(up[0])
                return None if not 0<i<len(collision_path)-1 else dict(state=int(i),rise_m=need)
        return None
    def plan_side_detach(self,r,world,box,candidate,side,scale,sub,progress,cancelled,plan,client=None):
        """detach_side_step (user decision 2026-12-10 "按这个做"): the side step LIN (TCP moved ``side['step_m']`` along
        ``side['direction']``, attitude kept) and the outward LIN from its end (the OUTWARD profile's pull: extent along
        the pull + the first clearance, with its rise), both native, joined by a rounded corner without stopping
        (loaded_merge.corner_path) and timed as one path. Returns the detach segment ``detach-side`` (the profile's own
        detach, audited in full under the detach rules like a straight detach LIN; it joins the transfer as one).
        With ``side['lift_m']`` (2026-12-13) a vertical lift LIN comes first and the three LINs are joined by two rounded
        corners (loaded_merge.chain_corner_path); everything else unchanged."""
        return self.plan_corner_detach(r,world,box,candidate,side,scale,sub,progress,cancelled,plan,client)
    def plan_corner_detach(self,r,world,box,candidate,side,scale,sub,progress,cancelled,plan,client=None):
        """Join native LINs without an intermediate stop. Full detach and merged-path audits apply."""
        from . import loaded_merge as lm
        from .layered import LOW_DETACH
        from .native_kernels import implementation as kernel_implementation
        zx=side.get('mode')==LOW_DETACH
        tcp=self.coordinate_model.tcp;record='detach-zx' if zx else 'detach-side'
        if zx:
            base=np.asarray(self.coordinate_model.world_from_base,float)[:3,:3]
            direction=base[:,2];step=side['rise_m']
        else:
            direction=np.asarray(side['direction'],float);step=float(side['step_m'])
        context=self.context(r['qc'],world,box,candidate,'detach',r['attachment'],r['original'])
        lift=float(side.get('lift_m') or 0.);lifted=None
        if lift>0:
            # detach_side_step lift_m (2026-12-13 "机械臂底座的位置只能有一个"): first straight up by lift_m (a LIN, attitude
            # kept), then the side step from there; the three LINs are joined by rounded corners without stopping.
            lift_goal=rigid(r['actual']).copy();lift_goal[2,3]+=lift
            progress(f'脱垛 先抬起 {lift*100:.1f} cm')
            lifted=plan(context,lift_goal,'detach',scale,sub,progress,True,cancelled,record+'-lift')
            ql=lifted['prepared']['points'][-1]['q'];start_side=tcp(ql)
            # The own adjacent contact planes the lifted carton passes over (side_detach.side_step) are half-space rules
            # in the worker (every payload corner on the piece's side of the plane); above the piece they would forbid
            # any side step. After the lift they leave the detach supports: an adjacent contact plane is then an ordinary
            # obstacle with the full pair clearance (stricter); a piece payload_support_contact (12-07) already allows
            # record-only stays so. The lift itself keeps them as before.
            after_lift=self.after_lift_supports(r['original'],side)
            context_side=self.context(ql,world,box,candidate,'detach',r['attachment'],after_lift)
        else:
            start_side=r['actual'];context_side=context;after_lift=None
        side_goal=rigid(start_side).copy();side_goal[:3,3]+=direction*step
        if zx:progress(f"脱垛 沿 +Z 抬升 {step*100:.1f} cm 再沿 +X 外拉 {side['outward_m']*100:.1f} cm")
        else:progress(f'脱垛 横移 {step*100:.1f} cm（离开{"左" if side.get("wall")=="LEFT" else "右"}壁）再外拉')
        first=plan(context_side,side_goal,'detach',scale,sub,progress,True,cancelled,record+('-lift' if zx else '-step'))
        qa=first['prepared']['points'][-1]['q'];actual_a=tcp(qa)
        far=rigid(actual_a).copy()
        if zx:
            far[:3,3]+=base[:,0]*side['outward_m']
        else:
            mode=detach_pull_extent(self.site)
            pull=float(pull_extent(box,candidate,mode)[0]) if mode!='LARGEST_EXTENT' else float(max(box['size_m']))
            outward=np.asarray(candidate['face']['normal'],float)
            far[:3,3]+=outward*(pull+detach_outward_clearances(self.site)[0])
            add_outward_rise(far,actual_a,box,detach_outward_rise(self.site),detach_outward_rise_amount(self.site))
        second=plan(self.context(qa,world,box,candidate,'detach',r['attachment'],r['original'] if after_lift is None else after_lift),far,'detach',
                    scale,sub,progress,True,cancelled,record+'-outward')
        wa=[p['q'] for p in merge_coincident_knots(first['native_result']['points'])[0]]
        wb=[p['q'] for p in merge_coincident_knots(second['native_result']['points'])[0]]
        reject=lambda status,reason:SegmentRejected('detach',f'detach:{status}:{reason}',dict(status=status,failure=dict(reason=reason)))
        try:
            if lifted is None:path=lm.corner_path(wa,wb,tcp)
            else:path=lm.chain_corner_path([[p['q'] for p in merge_coincident_knots(lifted['native_result']['points'])[0]],wa,wb],tcp)
        except lm.MergeUnavailable as error:raise reject('SIDE_STEP_CORNER',str(error)) from error
        _,_,vmax,amax=self.limits.arrays()
        fraction=float((self.site.get('lin_time_parametrization') or {}).get('joint_limit_fraction',.95))
        try:
            cartesian=self.lin_cartesian_limits()
            knots,timed=lm.retime(path,tcp,vmax,amax,cartesian,fraction,tcp_many=batched_tcp(self),
                                  implementation=kernel_implementation(self.site,'topp_implementation'))
        except (ValueError,lm.MergeUnavailable) as error:raise reject('SIDE_STEP_NOT_TIMED',str(error)) from error
        a=context['attachment'];payload_reach=float(np.linalg.norm(corners(a['pose'],a['size']),axis=1).max())
        prepared=self.prepare_send(knots,'detach',record,sub,progress,scale,self.reach_bound+payload_reach,self.send_preparers(client))
        if self.wrist_limits and self.wrist_reference is not None:
            violation=wrist_branch_violation(self.wrist_limits,self.wrist_reference,prepared['collision_path'])
            if violation:raise reject('WRIST_BRANCH_REJECTED',json.dumps(violation))
        if posture.front_only(self.posture_policy):
            violation=posture.reach_over_violation(self.posture_policy,implementation=kernel_impl(self.site,"reach_over_implementation"),
                                                   states=np.r_[np.asarray(prepared['collision_path'],float).reshape(-1,6),
                                                                np.asarray([p['q'] for p in prepared['points']],float).reshape(-1,6)])
            if violation:raise reject('ARM_FACING_REACH_OVER_STATE',json.dumps(violation))
        corner={k:path[k] for k in ('side_m','outward_m','corner_back_m','corner_cut_m','corner_angle_deg')}
        if lifted is not None:corner.update(leg_lengths_m=path['leg_lengths_m'],corners=path['corners'])
        evidence=dict(side,corner=corner,step_record=first['record'],outward_record=second['record'],
                      rule='SIDE_STEP_LIN_ROUNDED_CORNER_OUTWARD_LIN_NO_STOP_AUDITED_AS_ONE_DETACH')
        if zx:
            evidence['rule']='BASE_Z_LIN_ROUNDED_CORNER_BASE_X_LIN_NO_STOP_AUDITED_AS_ONE_DETACH'
            evidence['lift_record']=evidence.pop('step_record')
        audit_parts=None
        if lifted is not None:
            evidence.update(lift_record=lifted['record'],rule='LIFT_LIN_SIDE_STEP_LIN_OUTWARD_LIN_ROUNDED_CORNERS_NO_STOP_AUDITED_AS_ONE_DETACH')
            split=self.lift_split(prepared['collision_path'],r['qc'],side,path['corners'][0]['back_m'])
            if split is None:raise reject('SIDE_STEP_LIFT_SPLIT','NO_STATE_PAST_THE_LIFT_INSIDE_THE_PATH')
            evidence.update(after_lift=dict(rise_m=split['rise_m'],state=split['state'],
                                            supports_removed=[x['id'] for x in r['original'] if x not in after_lift],
                                            rule='PASSED_OVER_ADJACENT_PLANES_ORDINARY_OBSTACLES_AFTER_THE_LIFT'))
            audit_parts=[dict(stage='detach',name='detach-lift',context=context,start_state=0,end_state=split['state']),
                         # q_start of this part's requests: its first state (the carton is clear of the passed-over
                         # pieces there; at the contact pose it rests on them).
                         dict(stage='detach',context=self.context(list(map(float,prepared['collision_path'][split['state']])),world,box,candidate,
                                                                  'detach',r['attachment'],after_lift),
                              start_state=split['state'],end_state=len(prepared['collision_path'])-1)]
        profile_key='low_carton_detach' if zx else 'side_step'
        timing_key='low_carton_timing' if zx else 'side_step_timing'
        pipeline='BASE_Z_LIN_CORNER_BASE_X_LIN' if zx else ('SIDE_STEP_LIN_CORNER_OUTWARD_LIN' if lifted is None
                                                            else 'LIFT_LIN_CORNER_SIDE_STEP_LIN_CORNER_OUTWARD_LIN')
        planner=dict(pipeline_id=pipeline,planner_id=timed.get('method'),
                     velocity_scale=float(timed.get('velocity_fraction',fraction)),acceleration_scale=float(timed.get('acceleration_fraction',fraction)),
                     goal='POSE',configured_time_scale=scale,send_time_scale=prepared['time_scale'],
                     native_output_check=second['planner'].get('native_output_check'))
        planner[profile_key]=evidence
        planner[timing_key]={k:v for k,v in timed.items() if k!='index'}
        rule=evidence['rule'] if zx else 'COMPOSED_FROM_THE_SIDE_STEP_LIN_AND_THE_OUTWARD_LIN_ROUNDED_CORNER'
        segment=dict(stage='detach',record=record,prepared=prepared,context=context,planner=planner,
                     native_result=dict(status='SUCCESS',native_output_status=second['native_result'].get('native_output_status'),
                                        points=knots,rule=rule))
        segment[profile_key]=evidence
        if audit_parts is not None:segment['audit_parts']=audit_parts
        suffix='-profile.json' if zx else '-side-step.json'
        self.write_evidence(sub/(record+suffix),dict(evidence,timing=planner[timing_key]),'detach'+suffix if not zx else 'detach-zx-profile.json')
        hook=getattr(self,'segment_ready_hook',None)
        if hook is not None and getattr(_LOOP_REFERENCE,'planner',None)!=id(self):hook(sub,segment)
        return segment
    def plan_detach_transfer(self,extraction,r,qR,world,box,candidate,release_supports,sub,progress,cancelled=None,client=None,
                             record='detach-transfer',profile=None):
        """cycle_structure.loaded_motion DETACH_TRANSFER_ONE_SEGMENT (user decision
        2026-12-02 "合成一段"): the planned detach LIN and the direct joint line to
        q_release (the region point region_transfer screened) as ONE loaded
        segment ``detach_transfer`` (loaded_merge.py).

        The straight pull is the planned LIN up to the turn; the turn leaves it
        tangentially BLEND_BACK_M before its end (never before the carton's
        largest extent) and joins the screened joint line, without stopping.
        Each turn is screened first (native validate of its dense states under
        the transfer rules, as the via blend is screened); the first that passes
        is timed (one time-optimal parametrisation, joint limits everywhere,
        the LIN's Cartesian limits on the straight part, acceleration fraction
        lowered until the sent interpolation stays inside the limits). None
        passing: the straight detach and the line joined at rest in the segment.
        Then the unchanged prepare(), the posture, layout-clearance and J1
        checks of a loaded transfer on the part after the turn, and the full
        sent-path audit in two parts: up to the turn under the detach rules
        (the detach context), from the turn on under the transfer rules.
        A rejection here raises SegmentRejected('transfer', ...): the next
        region point (the straight part is the detach profile's own LIN, whose
        separate audit still decides the profile)."""
        from . import loaded_merge as lm
        qR=np.asarray(qR,float);tcp=self.coordinate_model.tcp
        waypoints,_=merge_coincident_knots(extraction['native_result']['points'])
        lin=[list(map(float,p['q'])) for p in waypoints]
        if np.max(abs(np.asarray(lin[-1])-np.asarray(extraction['prepared']['points'][-1]['q'])))>1e-7:
            raise ValueError('DETACH_TRANSFER_LIN_END_NOT_THE_DETACH_END')
        _,_,vmax,amax=self.limits.arrays()
        fraction=float((self.site.get('lin_time_parametrization') or {}).get('joint_limit_fraction',.95))
        try:cartesian=self.lin_cartesian_limits()
        except ValueError as error:raise SegmentRejected('transfer','transfer:DETACH_TRANSFER_'+str(error)) from error
        transfer=lambda q:self.context(list(map(float,q)),world,box,candidate,'transfer',r['attachment'],release_supports)
        straight_min=self.detach_transfer_straight_min(box,candidate,profile);tries=[];chosen=None;knots=None
        zx=extraction.get('low_carton_detach')
        side=extraction.get('side_step')
        curved=zx is not None or side is not None
        if zx is not None:
            # Rising does not count towards extraction along X.
            straight_min=float(zx['corner']['side_m'])+zx['extent_x_m']
        elif side is not None:
            # detach_side_step (2026-12-10): the turn into the transfer never starts before the side step plus the
            # pull extent along the pull (the composed detach's own path length counts the side step).
            straight_min=float(side['corner']['side_m'])+float(pull_extent(box,candidate,detach_pull_extent(self.site))[0]
                                                                if detach_pull_extent(self.site)!='LARGEST_EXTENT' else max(box['size_m']))
        pull_mode=detach_pull_extent(self.site)
        from .native_kernels import implementation as kernel_implementation
        topp_impl=kernel_implementation(self.site,'topp_implementation')
        tcp_many=None
        if self.posture_policy is not None:
            # Batched source-URDF FK (the payload clearance's chain; equal to coordinate_model.tcp, tested there).
            W=np.asarray(getattr(self.coordinate_model,'world_from_base',np.eye(4)),float);tool=np.asarray(self.coordinate_model.tool.matrix,float)
            def tcp_many(Q):
                frames=posture._batch_transforms(self.posture_policy,np.asarray(Q,float)).get('link_6')
                return np.array([tcp(q) for q in Q]) if frames is None else W[None]@frames@tool[None]
        early=profile==EARLY_TURN_PROFILE
        yz = getattr(self,'layered_active',False) and box.get('layer_measurement', {}).get('upper_followup_transverse', False)
        lead=getattr(self,'layered_active',False) and lm.lead_enabled(box,profile,self.site['layered_pick'])
        if yz or lead:
            chosen,tries,knots,timed,prepared,scale=self._detach_transfer_python(
                lin,qR,straight_min,transfer,record,sub,progress,cancelled,client,cartesian,fraction,
                extraction,vmax,amax,topp_impl,tcp_many,tries,curved=curved,yz=yz,lead=lead)
        elif early:
            chosen,tries,knots,timed,prepared,scale=self._detach_transfer_python(lin,qR,straight_min,transfer,record,sub,progress,cancelled,client,
                                                                               cartesian,fraction,extraction,vmax,amax,topp_impl,tcp_many,tries,
                                                                               early=True)
        elif not curved and self.native_detach_transfer_scope(client) is None:
            # candidate_loop_implementation slice DETACH_TRANSFER: the loop below, the at-rest join and the
            # preparation in one sc_detach_transfer request; records, rows and checks as below.
            chosen,tries,knots,timed,prepared,scale=self.native_detach_transfer(lin,qR,straight_min,transfer,record,sub,progress,cancelled,client,
                                                                              cartesian,fraction,extraction,vmax,amax)
        else:
            chosen,tries,knots,timed,prepared,scale=self._detach_transfer_python(lin,qR,straight_min,transfer,record,sub,progress,cancelled,client,
                                                                               cartesian,fraction,extraction,vmax,amax,topp_impl,tcp_many,tries,
                                                                               curved=curved)
        q_split=knots[timed['split_knot']]['q']
        try:k=lm.split_state(prepared['collision_path'],q_split)
        except lm.MergeUnavailable as error:raise ValueError(str(error)) from error
        t_split=float(timed['split_time_s'])*float(prepared['time_scale'])
        after=dict(collision_path=prepared['collision_path'][k:],points=[p for p in prepared['points'] if p['t']>=t_split-1e-12])
        reject=lambda status,failure:SegmentRejected('transfer',f'transfer:{status}:'+json.dumps(failure,ensure_ascii=False,default=str)[:300],
                                                     dict(status=status,failure=failure))
        if self.wrist_limits and self.wrist_reference is not None:
            violation=wrist_branch_violation(self.wrist_limits,self.wrist_reference,prepared['collision_path'])
            if violation:raise reject('WRIST_BRANCH_REJECTED',violation)
        if posture.front_only(self.posture_policy):
            violation=posture.reach_over_violation(self.posture_policy,implementation=kernel_impl(self.site,"reach_over_implementation"),states=np.r_[np.asarray(prepared['collision_path'],float).reshape(-1,6),
                                                                              np.asarray([p['q'] for p in prepared['points']],float).reshape(-1,6)])
            if violation:raise reject('ARM_FACING_REACH_OVER_STATE',violation)
        context=transfer(q_split)
        planner=dict(pipeline_id='DETACH_LIN_THEN_DIRECT_JOINT_LINE_ONE_SEGMENT',planner_id=timed.get('method'),
                     velocity_scale=float(timed.get('velocity_fraction',fraction)),acceleration_scale=float(timed.get('acceleration_fraction',fraction)),
                     goal='JOINT',configured_time_scale=scale,send_time_scale=prepared['time_scale'],
                     native_output_check=extraction['planner'].get('native_output_check'),
                     loaded_motion=dict(mode=lm.MODE,basis=(self.cycle_policy or {}).get('loaded_motion_basis'),
                                        turn=chosen,joined_at_rest=chosen is None,tries=tries,
                                        timing={k:v for k,v in timed.items() if k not in ('detach_timing','transfer_timing')},
                                        straight_part_probe_states=[0,k],transfer_part_probe_states=[k,len(prepared['collision_path'])-1],
                                        detach_record=extraction['record'],q_release=qR.tolist(),
                                        **({} if side is None else dict(side_step=side,straight_min_m=straight_min)),
                                        **({} if zx is None else dict(low_carton_detach=zx,straight_min_m=straight_min)),
                                        **({} if not early else dict(early_turn=dict(detach_transfer_early_turn(self.site),
                                                                                     tails_m=list(lm.EARLY_TURN_TAILS_M)))),
                                        rule='STRAIGHT_PART_DETACH_RULES_FROM_THE_TURN_TRANSFER_RULES_FULL_SENT_PATH_AUDIT'))
        if lead:
            planner['pipeline_id']='DETACH_LIN_THEN_TOP_ROLL_LEAD'
            planner['loaded_motion']['roll_progress']='t + 6*t^2*(1-t)^3'
        if yz:
            planner['pipeline_id']='DETACH_LIN_THEN_YZ_SYNCHRONIZED_J1_J5'
        if chosen is None:planner['loaded_motion']['at_rest_timing']={k:timed[k] for k in ('detach_timing','transfer_timing')}
        if zx is not None:
            planner['pipeline_id']='BASE_Z_LIN_CORNER_BASE_X_LIN_THEN_DIRECT_JOINT_LINE'
            planner['loaded_motion']['detach_pull_extent']=dict(profile=profile,extent_m=zx['extent_x_m'],
                straight_min_m=straight_min,straight_min_rule='LIFT_PLUS_ENVELOPE_PROJECTION_ON_BASE_X')
        elif pull_mode!='LARGEST_EXTENT':
            # detach_pull_extent (2026-12-07): the pull extent and the straight minimum of this segment.
            planner['loaded_motion']['detach_pull_extent']=dict(pull_extent_record(self.site,box,candidate),profile=profile,
                straight_min_m=straight_min,straight_min_rule=('PULL_EXTENT' if str(profile).startswith('OUTWARD')
                                                               else 'LARGEST_EXTENT_NOT_AN_OUTWARD_PROFILE'))
        verdict=self.payload_layout_verdict(after,context)
        if verdict is not None:
            planner['loaded_payload_layout_clearance']=dict(verdict,judged_states='FROM_THE_TURN')
            if verdict['status']=='BELOW_MINIMUM':
                progress(f'{record} 携箱离布局 {self.layout_text(verdict)}，不足 {verdict["minimum_m"]*100:.0f} cm，放弃这条')
                raise reject('PAYLOAD_LAYOUT_CLEARANCE',verdict)
            if verdict['status']=='MINIMUM_ONLY':
                progress(f'{record} 携箱离布局 {self.layout_text(verdict)}，未到 {verdict["preferred_m"]*100:.0f} cm，先作备用，继续找')
        native=dict(status='SUCCESS',native_output_status=extraction['native_result'].get('native_output_status'),
                    rule='DETACH_LIN_AND_TOP_ROLL_LEAD' if lead else 'DETACH_LIN_AND_YZ_SYNCHRONIZED_J1_J5' if yz else 'COMPOSED_FROM_THE_PLANNED_DETACH_LIN_AND_THE_SCREENED_TRANSFER_JOINT_LINE',
                    detach_native_status=extraction['native_result'].get('status'),points=knots)
        segment=dict(stage=cycle_structure.MERGED_STAGE,record=record,prepared=prepared,context=context,native_result=native,planner=planner,
                     audit_parts=[dict(stage='detach',context=extraction['context'],start_state=0,end_state=k),
                                  dict(stage='transfer',context=context,start_state=k,end_state=len(prepared['collision_path'])-1)])
        if side is not None and side.get('after_lift') is not None:
            # detach_side_step lift_m (2026-12-13): the detach part split at the lift as the side detach's own audit was.
            split=self.lift_split(prepared['collision_path'][:k+1],r['qc'],side,side['corner']['corners'][0]['back_m'])
            if split is None:raise reject('SIDE_STEP_LIFT_SPLIT',dict(reason='NO_STATE_PAST_THE_LIFT_BEFORE_THE_TURN'))
            after=self.context(list(map(float,prepared['collision_path'][split['state']])),world,box,candidate,'detach',r['attachment'],
                               self.after_lift_supports(r['original'],side))
            segment['audit_parts']=[dict(stage='detach',name='detach-lift',context=extraction['context'],start_state=0,end_state=split['state']),
                                    dict(stage='detach',context=after,start_state=split['state'],end_state=k)]+segment['audit_parts'][1:]
            planner['loaded_motion']['after_lift']=dict(side['after_lift'],state=split['state'])
        if self.cycle_policy.get('transfer_j1') is not None:
            view=dict(segment,prepared=after);self.check_j1_direction(view,'transfer_j1');segment['j1_direction']=view['j1_direction']
        hook=getattr(self,'segment_ready_hook',None)
        if hook is not None:hook(sub,segment)
        return segment
    def detach_transfer_straight_min(self,box,candidate,profile):
        """The merged segment's straight minimum: the turn never starts before the carton is out by its
        largest extent; with detach_pull_extent ALONG_PULL_DIRECTION (2026-12-07) an OUTWARD profile's
        turn may start once the carton is out by its extent along the pull (that profile pulls exactly
        that plus the clearance); the other profiles keep the largest extent."""
        mode=detach_pull_extent(getattr(self,'site',None))
        if mode!='LARGEST_EXTENT' and str(profile).startswith('OUTWARD'):return float(pull_extent(box,candidate,mode)[0])
        return float(max(box['size_m']))
    def native_detach_transfer_scope(self,client):
        """None when plan_detach_transfer's loop runs in sc_detach_transfer, else the reason it stays in Python."""
        if 'DETACH_TRANSFER' not in candidate_loop_parts(getattr(self,'site',None)):return 'SWITCH_OFF'
        if getattr(_LOOP_REFERENCE,'planner',None)==id(self):return 'VERIFY_PYTHON_REFERENCE'
        if getattr(client,'prepare_segment',None) is not None:return 'REPLAY_CLIENT'
        from .native_kernels import implementation as kernel_implementation
        if kernel_implementation(self.site,'topp_implementation')!='NATIVE_LIBRARY':return 'TOPP_NOT_NATIVE'
        if self.site.get('prepare_implementation','PYTHON')!='NATIVE_LIBRARY' or not self.site.get('analytic_send_slowdown'):
            return 'PREPARE_NOT_NATIVE_SEARCH'
        return None
    def lane_sub_record(self,sub,folder,lane_identity):
        """One sub-call of a lane request, recorded as native_call / deadline_native_call record it; a
        failed or deadline-ended sub-call raises as native_call raises."""
        name=sub['name'];path=folder/(name+'-native.json');res=sub['result']
        if self.deadline is not None:
            rec=dict(request=sub['request'],status='REPLIED',
                     ipc_timeout_s=min(120,self.deadline-sub['dispatched_monotonic_s']+DEADLINE_IPC_GRACE_S),
                     planning_deadline=dict(absolute_monotonic_s=self.deadline,reply_reserve_s=DEADLINE_REPLY_RESERVE_S,
                                            solver_budget_from_deadline=bool(sub['solver_budget_from_deadline'])))
        else:rec=dict(request=sub['request'],status='REPLIED',ipc_timeout_s=120)
        rec.update(result=res,elapsed_s=sub['elapsed_s'],native_lane=dict(lane_identity,index=sub['index']))
        if res.get('status')=='ERROR':
            detail=str(res.get('detail','MOVEIT2_ERROR'))
            rec.update(status='REQUEST_FAILED',error=detail);rec.pop('result',None)
            self.write_evidence(path,rec,'native-record:final')
            if DEADLINE_EXPIRED in detail:raise PlanningBudgetExhausted('NATIVE_DEADLINE',name)
            raise RuntimeError(f'{name}:{detail}；详情：{path.name}')
        if sub.get('deadline_outcome'):
            rec['status']='PLANNING_BUDGET_EXHAUSTED';self.write_evidence(path,rec,'native-record:final')
            raise PlanningBudgetExhausted('NATIVE_DEADLINE',name)
        self.write_evidence(path,rec,'native-record:final')
        return res
    def lane_request(self,op,client,folder,name,cancelled,pending_paths,lane_identity,timeout=600.):
        """Dispatch one lane request (sc_plan_segment / sc_detach_transfer) under the unified deadline; the
        given records are persisted as pending before dispatch and finalised as failed on an IPC error."""
        pending=[]
        for path,request in pending_paths:
            rec=dict(request=request,status='PENDING_IN_LANE_REQUEST',native_lane=lane_identity)
            timing.write_json(path,rec,'native-record:pending');pending.append((path,rec))
        started=time.monotonic()
        try:
            if self.deadline is not None:return self.bounded_request(client,self.deadline_fields(op,timeout-10.),timeout,cancelled,name)
            return timing.native_request(client,dict(op,request_budget_s=timeout-10.),timeout=timeout,cancelled=cancelled,record=name)
        except Exception as error:
            for path,rec in pending:
                rec.update(status='REQUEST_FAILED',error=str(error),elapsed_s=time.monotonic()-started)
                self.write_evidence(path,rec,'native-record:final')
            if isinstance(error,PlanningBudgetExhausted):raise
            if DEADLINE_EXPIRED in str(error):raise PlanningBudgetExhausted('NATIVE_DEADLINE',name) from error
            raise RuntimeError(f'{name}:{error}') from error
    def lane_stopped(self,reply,name):
        stopped=str(reply['stopped'])
        if stopped=='PLANNING_BUDGET_EXHAUSTED_BEFORE_DISPATCH':raise PlanningBudgetExhausted('BEFORE_DISPATCH',name)
        if 'BUDGET' in stopped or stopped=='DEADLINE_OUTCOME':raise PlanningBudgetExhausted('NATIVE_DEADLINE',name)
        if stopped=='CANCELLED':raise ValueError('CANCELLED')
        raise RuntimeError(f'{name}:NATIVE_LANE_STOPPED:{stopped}')
    def native_detach_transfer(self,lin,qR,straight_min,transfer,record,sub,progress,cancelled,client,cartesian,fraction,extraction,vmax,amax):
        """plan_detach_transfer's turn loop, at-rest join and preparation in one sc_detach_transfer request
        (loaded_merge.h, bitwise loaded_merge.py; the turn screens are the same validate requests through
        the worker's dispatch). Records, tries rows, progress messages and exceptions as the Python loop."""
        from dataclasses import asdict
        from . import loaded_merge as lm
        from . import native_kernels
        from . import native_prepare
        client=client or self.client
        lane_identity=dict(op='sc_detach_transfer',implementation='NATIVE_IN_PROCESS',slice='DETACH_TRANSFER')
        context=transfer(qR)
        check=dict(context,op='validate',probe_path=[])
        audit=self.audit_method(context)
        if audit in ('ADAPTIVE','ADAPTIVE_CONTACT'):
            check['sent_path_audit']=audit
            if self.site.get('adaptive_constraints','PER_GROUP')=='PER_BODY':check['adaptive_constraints']='PER_BODY'
            if self.site.get('adaptive_rule_transforms','FULL_UPDATE')=='LINK_TRANSFORMS_ONLY':check['adaptive_rule_transforms']='LINK_TRANSFORMS_ONLY'
            check.update(near_pairs.fields(self.site))
        if self.enabled('scene_handles'):check=self.with_scene_handle(check,client,sub,cancelled)
        a=extraction['context']['attachment'];payload_reach=float(np.linalg.norm(corners(a['pose'],a['size']),axis=1).max())
        scale=self.site['time_scale']
        backs=list(lm.BLEND_BACK_M);names=[f'{record}-turn-{int(round(back*1000)):02d}mm' for back in backs]
        geometry=dict(chain=native_kernels.lane_chain(self.coordinate_model),posture=native_kernels.lane_posture(self.posture_policy),
                      waypoints=lin,q_release=np.asarray(qR,float).tolist(),straight_min_m=float(straight_min),step=float(lm.SAMPLE_STEP_RAD),
                      velocity=np.asarray(vmax,float).tolist(),acceleration=np.asarray(amax,float).tolist(),cartesian=cartesian,fraction=float(fraction))
        op=dict(op='sc_detach_transfer',identity=self.init['identity'],record=record,geometry=geometry,blend_back_m=backs,turn_records=names,
                turn_check=check,
                prepare=dict(limits=asdict(self.limits),scale=float(scale),period_s=float(self.config['period_s']),
                             reach_bound_m=float(self.reach_bound+payload_reach),slowdown_steps=list(SEND_SLOWDOWN_STEPS),
                             probe_grid=self.site.get('sent_path_probe','SENT_GRID')),
                task_id=getattr(self,'task_id',None) or sub.name,journal_directory=str(Path(sub).resolve()),
                deadline=None if self.deadline is None else dict(deadline_monotonic_s=self.deadline,reply_reserve_s=DEADLINE_REPLY_RESERVE_S,
                                                                 reference_monotonic_s=self.deadline_reference))
        with timing.span('plan.native_detach_transfer',record=record):
            reply=self.lane_request(op,client,sub,record+'-detach-transfer-lane',cancelled,[],lane_identity)
        if reply.get('status')!='DETACH_TRANSFER_DONE':raise RuntimeError(f'{record}:NATIVE_DETACH_TRANSFER_REPLY_INVALID:{str(reply)[:300]}')
        results=[self.lane_sub_record(x,sub,lane_identity) for x in reply.get('subs') or []]
        if reply.get('stopped'):self.lane_stopped(reply,record+'-detach-transfer-lane')
        outcome=reply.get('outcome')
        if outcome=='DELEGATED_TO_PYTHON':
            # A path the C++ spline does not cover (three points): the whole loop in Python.
            from .native_kernels import implementation as kernel_implementation
            tcp=self.coordinate_model.tcp;W=np.asarray(getattr(self.coordinate_model,'world_from_base',np.eye(4)),float)
            tool=np.asarray(self.coordinate_model.tool.matrix,float);tcp_many=None
            if self.posture_policy is not None:
                def tcp_many(Q):
                    frames=posture._batch_transforms(self.posture_policy,np.asarray(Q,float)).get('link_6')
                    return np.array([tcp(q) for q in Q]) if frames is None else W[None]@frames@tool[None]
            return self._detach_transfer_python(lin,qR,straight_min,transfer,record,sub,progress,cancelled,client,cartesian,fraction,extraction,
                                                vmax,amax,kernel_implementation(self.site,'topp_implementation'),tcp_many,[])
        if outcome=='RAISE_VALUE_ERROR':raise ValueError(reply['error'])
        tries=[];chosen=None
        for att in reply.get('attempts') or []:
            row=dict(back_m=att['back_m'])
            if 'unavailable' in att:tries.append(dict(row,conclusion=att['unavailable']));continue
            row.update({k:att['path'][k] for k in ('straight_m','pull_m','joint_turn_rad','corner_offset_deg','turn_angle_deg')})
            result=results[att['screen_index']]
            clear=bool(result.get('native_valid') and result.get('legacy_intersection_valid') and result.get('path_failure') is None)
            if clear!=bool(att['clear']):raise RuntimeError(f'{record}:NATIVE_DETACH_TRANSFER_SCREEN_DECISION_MISMATCH')
            failure=result.get('path_failure') or (None if clear else result.get('failure'))
            if isinstance(failure,dict):failure={k:failure[k] for k in ('pair','edge','fraction','surface_distance_m','reason') if k in failure}
            row.update(screen='PASS' if clear else 'REJECTED',screen_states=att['screen_states'],failure=failure)
            if not clear:tries.append(dict(row,conclusion='TURN_REJECTED_BY_THE_TRANSFER_RULES'));continue
            if 'retime_unavailable' in att:tries.append(dict(row,conclusion=att['retime_unavailable']));continue
            chosen=dict(row,conclusion='USED');tries.append(chosen)
        if outcome=='NOT_TIMED':
            reason=str(reply['not_timed'])
            raise SegmentRejected('transfer','transfer:DETACH_TRANSFER_NOT_TIMED:'+reason,
                                  dict(status='DETACH_TRANSFER_NOT_TIMED',failure=dict(reason=reason,tries=tries)))
        if outcome!='PREPARED':raise RuntimeError(f'{record}:NATIVE_DETACH_TRANSFER_OUTCOME:{outcome}')
        knots=[dict(t=k['t'],q=k['q'],v=k['v'],a=k['a']) for k in reply['knots']]
        timed=self.lane_timing_dict(reply['timing'])
        if chosen is None:
            progress(f'{record} 转弯都未通过检查，直线脱垛与转运在同一段内停一下再走（{timed["duration_s"]:.1f} s）')
        else:
            progress(f'{record} 直线拉出 {chosen["straight_m"]*100:.1f} cm 后不停车转入直连（转弯 {chosen["back_m"]*100:.1f} cm，'
                     f'运动 {timed["duration_s"]:.1f} s，加速度取限值 {timed["acceleration_fraction"]:.2f}）')
        p=reply['prepared'];_,identity=native_prepare.load()
        prepared=native_prepare.assemble(knots,self.limits,float(p['time_scale']),float(op['prepare']['period_s']),op['prepare']['reach_bound_m'],
                                         op['prepare']['probe_grid'],p['t'],p['q'],p['v'],p['a'],p['collision_path'],p['speed_bounds'],
                                         p['per_interval'],p['scalars'],dict(identity,executed_in='WORKER_SC_DETACH_TRANSFER_SAME_HEADER'))
        factor=float(p['factor']);attempts=p.get('attempts') or []
        if factor!=SEND_SLOWDOWN_STEPS[0]:
            progress(f'{record} 插值后超出关节限值（'+'；'.join(f"×{x['factor']:g} {x['result']}" for x in attempts)+f'），发送时间放大到 ×{scale*factor:g}')
        if os.environ.get('ECO65_VERIFY_CANDIDATE_LOOP')=='1':
            # Measurement only: the same loop by the Python code (own turn screens, records '<record>-loop-verify-turn-*').
            from .native_kernels import implementation as kernel_implementation
            tcp=self.coordinate_model.tcp;W=np.asarray(getattr(self.coordinate_model,'world_from_base',np.eye(4)),float)
            tool=np.asarray(self.coordinate_model.tool.matrix,float);tcp_many=None
            if self.posture_policy is not None:
                def tcp_many(Q):
                    frames=posture._batch_transforms(self.posture_policy,np.asarray(Q,float)).get('link_6')
                    return np.array([tcp(q) for q in Q]) if frames is None else W[None]@frames@tool[None]
            ref=self._detach_transfer_python(lin,qR,straight_min,transfer,record+'-loop-verify',sub,lambda _:None,cancelled,client,cartesian,fraction,
                                             extraction,vmax,amax,kernel_implementation(self.site,'topp_implementation'),tcp_many,[])
            key=lambda c,t,k,tm,pr:json.dumps(dict(chosen=c,tries=t,knots=k,timed=tm,points=pr['points'],collision_path=pr['collision_path'],
                                                   time_scale=pr['time_scale']),sort_keys=True,default=str)
            loop_verify_compare(self,sub,record,json.loads(key(chosen,tries,knots,timed,prepared)),json.loads(key(*ref[:5])))
        return chosen,tries,knots,timed,prepared,scale
    @staticmethod
    def lane_timing_dict(t):
        """loaded_merge.retime / joined_at_rest info dicts in the Python key order."""
        def retimed(x):
            out={k:x[k] for k in ('duration_s','split_knot','split_time_s','speed_at_turn_rad_s','knots')}
            out.update(method=x['method'],grid_points=x['grid_points'],joint_limit_fraction=x['joint_limit_fraction'],
                       velocity_fraction=x['velocity_fraction'],acceleration_fraction=x['acceleration_fraction'],
                       fraction_tries=[{k:r[k] for k in ('velocity_fraction','acceleration_fraction','duration_s','interpolated_peak_velocity_ratio',
                                                        'interpolated_peak_acceleration_ratio')} for r in x['fraction_tries']],
                       cartesian_limits={k:x['cartesian_limits'][k] for k in ('velocity_m_s','acceleration_m_s2','rotation_rad_s')},
                       straight_knot_max_line_deviation_m=x['straight_knot_max_line_deviation_m'],joint_path_length_rad=x['joint_path_length_rad'])
            return out
        if t.get('method')=='STRAIGHT_DETACH_THEN_JOINT_LINE_EACH_PATH_TOPP_JOINED_AT_REST':
            return dict(method=t['method'],knots=t['knots'],duration_s=t['duration_s'],split_knot=t['split_knot'],split_time_s=t['split_time_s'],
                        speed_at_turn_rad_s=t['speed_at_turn_rad_s'],detach_timing=retimed(t['detach_timing']),transfer_timing=retimed(t['transfer_timing']))
        return retimed(t)
    def _detach_transfer_python(self,lin,qR,straight_min,transfer,record,sub,progress,cancelled,client,cartesian,fraction,extraction,vmax,amax,
                                topp_impl,tcp_many,tries,curved=False,early=False,yz=False,lead=False):
        """plan_detach_transfer's turn loop, at-rest join and preparation (the Python reference). ``early``:
        detach_transfer_early_turn (2026-12-13), the turn at the LIN end, tails loaded_merge.EARLY_TURN_TAILS_M."""
        from . import loaded_merge as lm
        tcp=self.coordinate_model.tcp;chosen=None;knots=None
        lower,upper=self.limits.arrays()[:2]
        for back in (lm.EARLY_TURN_TAILS_M if early else lm.BLEND_BACK_M):
            row=dict(back_m=0.,tail_m=back) if early else dict(back_m=back)
            try:path=(lm.early_turn_path(lin,tcp,qR,back,straight_min,lower,upper) if early else
                      lm.blended_path(lin,tcp,qR,back,straight_min,curved=curved,yz=yz,lead=lead))
            except lm.MergeUnavailable as error:tries.append(dict(row,conclusion=str(error)));continue
            row.update({k:path[k] for k in ('straight_m','pull_m','joint_turn_rad','corner_offset_deg','turn_angle_deg')})
            if early:row['turn_tcp_further_out_m']=path['turn_tcp_further_out_m']
            end = len(path['samples']) if yz or lead else path['turn_end']+1
            states=[list(map(float,x)) for x in path['samples'][path['split']:end]]
            context=transfer(states[0]);check=dict(context,op='validate',probe_path=states)
            audit=self.audit_method(context)
            if audit in ('ADAPTIVE','ADAPTIVE_CONTACT'):
                check['sent_path_audit']=audit
                if self.site.get('adaptive_constraints','PER_GROUP')=='PER_BODY':check['adaptive_constraints']='PER_BODY'
                if self.site.get('adaptive_rule_transforms','FULL_UPDATE')=='LINK_TRANSFORMS_ONLY':check['adaptive_rule_transforms']='LINK_TRANSFORMS_ONLY'
                check.update(near_pairs.fields(self.site))
            with timing.span('plan.detach_transfer_turn_screen',states=len(states)):
                result=self.native_call(check,sub,f'{record}-{"early-turn" if early else "turn"}-{int(round(back*1000)):02d}mm',120,cancelled,client)
            clear=bool(result.get('native_valid') and result.get('legacy_intersection_valid') and result.get('path_failure') is None)
            failure=result.get('path_failure') or (None if clear else result.get('failure'))
            if isinstance(failure,dict):failure={k:failure[k] for k in ('pair','edge','fraction','surface_distance_m','reason') if k in failure}
            row.update(screen='PASS' if clear else 'REJECTED',screen_states=len(states),failure=failure)
            if not clear:tries.append(dict(row,conclusion='TURN_REJECTED_BY_THE_TRANSFER_RULES'));continue
            try:
                with timing.span('plan.detach_transfer_retime',grid=len(path['samples'])):
                    knots,timed=lm.retime(path,tcp,vmax,amax,cartesian,fraction,tcp_many=tcp_many,implementation=topp_impl)
            except lm.MergeUnavailable as error:tries.append(dict(row,conclusion=str(error)));knots=None;continue
            chosen=dict(row,conclusion='USED');tries.append(chosen);break
        if chosen is None and lead:
            raise SegmentRejected('transfer','transfer:TOP_ROLL_LEAD_REJECTED',dict(tries=tries))
        if chosen is None and yz:
            raise SegmentRejected('transfer','transfer:YZ_CURVE_REJECTED',dict(tries=tries))
        if chosen is None:
            try:knots,timed=lm.joined_at_rest(lin,tcp,qR,vmax,amax,cartesian,fraction,tcp_many=tcp_many,implementation=topp_impl,curved=curved)
            except lm.MergeUnavailable as error:
                raise SegmentRejected('transfer','transfer:DETACH_TRANSFER_NOT_TIMED:'+str(error),
                                      dict(status='DETACH_TRANSFER_NOT_TIMED',failure=dict(reason=str(error),tries=tries))) from error
            progress(f'{record} 转弯都未通过检查，直线脱垛与转运在同一段内停一下再走（{timed["duration_s"]:.1f} s）')
        else:
            prefix='抬升及外拉路径长' if extraction.get('low_carton_detach') else '直线拉出'
            progress(f'{record} {prefix} {chosen["straight_m"]*100:.1f} cm 后不停车转入直连（'
                     +(f'在直线末端转身，转角按再外拉 {chosen["tail_m"]*100:.1f} cm 外推，' if early else f'转弯 {chosen["back_m"]*100:.1f} cm，')+
                     f'运动 {timed["duration_s"]:.1f} s，加速度取限值 {timed["acceleration_fraction"]:.2f}）')
        a=extraction['context']['attachment'];payload_reach=float(np.linalg.norm(corners(a['pose'],a['size']),axis=1).max())
        scale=self.site['time_scale']
        prepared=self.prepare_send(knots,'detach_transfer',record,sub,progress,scale,self.reach_bound+payload_reach,self.send_preparers(client))
        return chosen,tries,knots,timed,prepared,scale
    def loaded_return_record_only(self,stage):
        """loaded_return_collision=RECORD_ONLY covers the loaded return
        (``return``; ``transfer`` in START_RELEASE_SEPARATE) only."""
        from .cycle import dry_run_policy
        # User decision 2026-11-26 ("带载时恢复否决"): only in a no-vacuum dry
        # run, where nothing is carried; a loaded run rejects again.
        return (stage in ('return','transfer') and loaded_return_policy(self.site) is not None
                and dry_run_policy(self.site) is not None)
    def segment_keys(self):
        """The planned segments that are executed, in order."""
        keys=['approach','contact','extraction','returning']
        if self.cycle_policy is None:return keys
        # loaded_motion DETACH_TRANSFER_ONE_SEGMENT: 'returning' is the one detach_transfer segment.
        if cycle_structure.merged_loaded(self.cycle_policy):keys=['approach','contact','returning']
        return keys+(['withdrawal','empty_return'] if cycle_structure.withdraws(self.cycle_policy) else ['empty_return'])
    def audit_keys(self):
        """The planned segments whose sent paths are audited: the executed ones,
        and with loaded_motion DETACH_TRANSFER_ONE_SEGMENT also the detach
        profile's own LIN ('extraction', not executed): its audit decides the
        profile as before (and rejects it early through detach_failed); the
        executed detach_transfer segment is audited in full besides."""
        keys=self.segment_keys()
        return keys+(['extraction'] if 'extraction' not in keys else [])
    def loaded_evidence(self,planned,segments):
        """Detach profile and rejected profiles on the segment that carries the detach."""
        planned['extraction']['evidence'].update(detach_profile=planned['profile'],rejected_detach_profiles=planned['rejected'])
        rise=None
        from .wrist_priority import HIGH
        rise_site=self.site
        if planned['profile']==HIGH:
            rise_site=dict(self.site,detach_outward_rise=dict(self.site.get('detach_outward_rise') or {'mode':'WORLD_Z'},
                amount_m=planned['front_preference']['requested_rise_m'],
                amount_basis='Verified current upper-front branch',basis='Measured front pull'))
        if ((detach_outward_rise(rise_site)!='WORLD_Z' or detach_outward_rise_amount(rise_site)!=DETACH_RISE_AMOUNT_M)
                and str(planned['profile']).startswith('OUTWARD')):
            # Round 2 (2.7): the rise direction and the user decision date are recorded with the profile.
            rise=detach_rise_record(rise_site,planned.get('capacity_box') or {})
            if planned.get('front_preference'):
                rise.setdefault('amount_m',detach_outward_rise_amount(rise_site))
            planned['extraction']['evidence']['detach_outward_rise']=rise
        merged=planned['returning'] if planned['returning'].get('stage')==cycle_structure.MERGED_STAGE else None
        if merged is not None:
            ev=planned['extraction']['evidence']
            if rise is not None:merged['evidence']['detach_outward_rise']=rise
            merged['evidence'].update(detach_profile=planned['profile'],rejected_detach_profiles=planned['rejected'],
                straight_detach_lin=dict(record=planned['extraction']['record'],executed=False,sent_path_collision=ev.get('sent_path_collision'),
                                         rule='THE_PROFILE_LIN_AUDITED_AS_PLANNED_ITS_STRAIGHT_PART_EXECUTED_INSIDE_DETACH_TRANSFER'))
    def holding_evaluate(self,planned):
        """The holding-capacity post-check result of a planned candidate (no record, no decision)."""
        from .holding_capacity import evaluate,sent_poses
        poses,times=sent_poses(planned,self.coordinate_model)
        args=(planned['capacity_box'],planned['capacity_candidate'],self.source['tool'],self.site)
        static=evaluate(*args,contact_tcp=planned['actual'])
        dynamic=evaluate(*args,poses=poses,times=times,contact_tcp=planned['actual'])
        return dict(static_actual_contact=static,loaded_sent_states=dynamic,
            valid=static['valid'] and dynamic['valid'],hardware_validation='NOT_RUN')
    def holding_start(self,planned):
        """holding_evaluate on a helper thread (2-second planning, 2026-11-23).

        It reads only the prepared sent states, never an audit result, so it may
        run while the audits run; ``holding_postcheck(..., started=)`` takes its
        result (or re-raises its error) at the unchanged point of the decision,
        after every audit passed. A discarded result writes nothing.
        """
        out={}
        def run():
            try:out['result']=self.holding_evaluate(planned)
            except BaseException as error:out['error']=error
        thread=threading.Thread(target=run,daemon=True,name='holding-postcheck');thread.start()
        return thread,out
    def holding_postcheck(self,planned,sub,started=None):
        if started is None:result=self.holding_evaluate(planned)
        else:
            thread,out=started
            with timing.span('holding.wait_started_postcheck'):thread.join()
            if 'error' in out:raise out['error']
            result=out['result']
        self.write_evidence(sub/'holding-capacity-final.json',result,'holding-capacity-final.json')
        from .holding_capacity import enforced
        if not result['valid']:
            if enforced(self.site):
                raise SegmentRejected('holding_capacity','HOLDING_CAPACITY_INSUFFICIENT:'+json.dumps(result))
            result['check_mode']='RECORD_ONLY_DISABLED_BY_USER'
        return result
    def verify_candidate(self,planned,sub,progress=lambda _:None,cancelled=None,workers=None):
        """Final dense sent-path checks of a planned candidate, cheapest first.

        A segment checked in an earlier detach-profile attempt (approach and
        contact) keeps its evidence. Raises SegmentRejected on any failure.
        """
        segments=[planned[k] for k in self.segment_keys()]
        audited=[planned[k] for k in self.audit_keys()]
        pending=[s for s in sorted(audited,key=lambda s:len(s['prepared']['collision_path'])) if s.get('evidence') is None]
        pool=workers if workers is not None else self.checkers()
        # early_holding_postcheck: computed during the audits, applied after them.
        started=self.holding_start(planned) if self.site.get('early_holding_postcheck') else None
        # digest_memo: the sent trajectories' subtree digests are computed while
        # the audits run (issue side only; checks always re-read everything).
        prewarm=None
        if self.digest_memo() is not None:
            values=[s['prepared'][k] for s in segments for k in ('points','collision_path','source_points') if k in s['prepared']]
            prewarm=threading.Thread(target=self.authority.prewarm,args=(values,),daemon=True,name='digest-prewarm');prewarm.start()
        try:
            if self.site.get('concurrent_audits') and not self.native_planning() and 1<len(pending)<=len(pool):
                self.concurrent_sent_checks(pending,sub,progress,cancelled,pool)
            else:
                for segment in pending:self.sent_check(segment,sub,progress,cancelled,workers)
        finally:
            if prewarm is not None:prewarm.join()
        capacity=self.holding_postcheck(planned,sub) if started is None else self.holding_postcheck(planned,sub,started)
        for segment in segments:segment['evidence']['holding_capacity']=capacity
        self.loaded_evidence(planned,segments)
        for segment in segments:
            if segment.get('j1_direction') is not None:segment['evidence']['j1_direction']=segment['j1_direction']
        if self.cycle_policy is not None:
            planned['empty_return']['evidence'].update(released_carton=planned['empty']['released_carton'],
                withdraw_distance_m=planned['empty']['withdraw_distance_m'])
        self.finish_candidate_release(planned)
        # record_audit_parts (payload_support_contact only): the detach_transfer parts' contexts for
        # the record re-check; plan_cycle drops them before the plan is built.
        return dict(segments=[dict(stage=s['stage'],prepared=s['prepared'],evidence=s['evidence'],
                                   **({} if s.get('record_audit_parts') is None else dict(record_audit_parts=s['record_audit_parts'])))
                              for s in segments],
                    attachment=planned['attachment'],release=planned['release'],seal=planned['seal'])
    def replan_after(self,planned,error):
        """reuse for the next detach profile after a detach/return sent-path rejection."""
        if (error.stage=='approach' and self.site.get('pilz_sent_path_ompl_fallback') and self.site.get('defer_pilz_solution_check')
                and 'SENT_PATH_REJECTED' in str(error)
                and ((planned.get('approach') or {}).get('planner') or {}).get('pipeline_id')=='pilz_industrial_motion_planner'):
            # pilz_sent_path_ompl_fallback (user decision 2026-11-25, "加 OMPL 回退"):
            # before decision B a Pilz PTP whose waypoints failed the worker's
            # check went on to the OMPL fallback of the same goal; with the
            # check deferred to this audit, its rejection does the same before
            # the next IK branch. The OMPL path gets the full audit as usual.
            branch=planned.get('ik_branch') or {}
            return dict(branch_retry=dict(pending=[list(b) for b in planned.get('pending_branches') or []],k=branch.get('fallback_index',0),
                        tried=list(branch.get('earlier_failures') or [])+[dict(approach_q=list(map(float,planned['qpre'])),approach_planner='PILZ_PTP',
                                                                               reason=str(error)[:200])],
                        error=None,ompl_approach_q=list(map(float,planned['qpre']))))
        if error.stage=='approach' and self.site.get('defer_pilz_solution_check') and planned.get('pending_branches'):
            # Decision B: approach waypoints are checked by this audit, so its
            # rejection moves on to the next endpoint-clear IK branch exactly
            # like a planning rejection did (user decision 2026-11-21).
            branch=planned.get('ik_branch') or {}
            return dict(branch_retry=dict(pending=[list(b) for b in planned['pending_branches']],k=branch.get('fallback_index',0),
                        tried=list(branch.get('earlier_failures') or [])+[dict(approach_q=list(branch.get('approach_q') or []),reason=str(error)[:200])],
                        error=error))
        if error.stage=='contact' and contact_next_branch(self.site) and planned.get('pending_branches'):
            # contact_failure_next_branch: a contact sent-path rejection moves on
            # to the next endpoint-clear IK branch exactly like an approach one.
            branch=planned.get('ik_branch') or {}
            return dict(branch_retry=dict(pending=[list(b) for b in planned['pending_branches']],k=branch.get('fallback_index',0),
                        tried=list(branch.get('earlier_failures') or [])+[dict(stage='contact',approach_q=list(branch.get('approach_q') or []),
                                                                               reason=str(error)[:200])],
                        error=error))
        if (observation_cycle(self) and error.stage in ('transfer','withdraw','return_empty')
                and (planned.get('release_region') or {}).get('chosen')):
            # OBSERVATION_RELEASE_SEPARATE: the same detach profile, the next region point.
            chosen=planned['release_region']['chosen']
            out=dict(planned,rejected=list(planned['rejected']))
            out['region_tried']=list(planned.get('region_tried') or [])+[dict(profile=planned['profile'],point=chosen['point'],
                                                                             reason='AUDIT:'+str(error)[:300])]
            for key in ('empty','release_region'):out.pop(key,None)
            return out
        if error.stage in ('approach','contact','holding_capacity','withdraw','return_empty'):raise error
        order=loaded_return_order(self.site)
        if (error.stage in ('return','transfer') and order is not None and order[0]=='VIA' and 'SENT_PATH_REJECTED' in str(error)):
            # VIA_THEN_DIRECT_THEN_OMPL: the same profile from its next loaded-return step.
            out=dict(planned,rejected=list(planned['rejected']))
            if advance_return_step(out,planned['profile'],order,str(error)):return out
        elif (error.stage in ('return','transfer') and loaded_return_retry(self.site) and 'SENT_PATH_REJECTED' in str(error)
                and ((planned.get('returning') or {}).get('planner') or {}).get('pipeline_id')=='pilz_industrial_motion_planner'
                and planned.get('return_retry')!=planned['profile']):
            # loaded_return_retry: the same profile once more, its loaded return via points, else OMPL.
            return dict(planned,rejected=list(planned['rejected']),return_retry=planned['profile'],
                        return_retry_after=str(error)[:400])
        if error.stage=='return' and planned.get('release_queue'):
            # release_branch NEAREST_GRASP_BRANCH: the next release option of
            # this candidate, the same profile from its direct return again.
            out=dict(planned,rejected=list(planned['rejected']),switch_release=str(error)[:400]);out.pop('return_retry',None);out.pop('return_step',None)
            return out
        return dict(planned,rejected=planned['rejected']+[dict(profile=planned['profile'],reason=str(error)[:400])])
    def plan_candidate(self,q,world,box,candidate,sub,screened,progress=lambda _:None,cancelled=None,clients=None,workers=None):
        """Four native segments for one candidate, planned then densely checked; no permit."""
        planned=self.plan_candidate_segments(q,world,box,candidate,sub,screened,progress,cancelled,clients)
        while True:
            try:return self.verify_candidate(planned,sub,progress,cancelled,workers)
            except SegmentRejected as e:
                planned=self.plan_candidate_segments(q,world,box,candidate,sub,screened,progress,cancelled,clients,self.replan_after(planned,e))
    def parallel_candidates(self,q,world,box,order,progress,cancelled,failures):
        """Plan candidates concurrently, verify them strictly in priority order.

        Candidate ranks are assigned to lanes round-robin (rank % lanes); each
        lane plans its own candidates in rank order on its own native worker,
        so every worker's request history, and therefore every OMPL result,
        is reproducible. Lanes plan only. The main thread checks candidates in
        rank order with all workers and accepts the first that passes, exactly
        like the sequential search; a detach/return rejection sends the
        candidate back to its own lane for the next detach profile. New lane
        work pauses while a check runs. Any exit stops and joins every lane.
        """
        workers=self.checkers();group=int(self.site.get('lane_clients',1)) if self.cycle_policy is not None else 1
        count=max(1,min(int(self.site.get('parallel_candidate_lanes',1)),len(workers)//group))
        lanes=[workers[k*group:(k+1)*group] for k in range(count)] if group>1 else workers[:count]
        stop=threading.Event();idle=threading.Event();idle.set()
        lane_cancelled=lambda:stop.is_set() or bool(cancelled())
        import queue
        results={rank:queue.Queue() for rank in range(len(order))};commands={rank:queue.Queue() for rank in range(len(order))}
        progress(f'{len(order)} 个候选分配到 {count} 个原生进程同时规划；按优先级逐个检查发送路径')
        def lane(index):
            client=lanes[index]
            for rank in range(index,len(order),count):
                while not idle.wait(.05):
                    if lane_cancelled():break
                if lane_cancelled():results[rank].put(('STOPPED',None));continue
                i,candidate,sub,screened=order[rank]
                late=self.preplan_candidate_not_started(box,i,sub)
                if late is not None:results[rank].put(('FAILED',late));continue
                say=lambda text,i=i,rank=rank:progress(f'规划候选 {i+1}（{rank+1}/{len(order)}，进程 {index}）：{text}')
                reuse=None
                while True:
                    try:
                        with timing.span('lane.plan_candidate',lane=index,rank=rank,candidate=i,replan=reuse is not None):
                            planned=self.plan_candidate_segments(q,world,box,candidate,sub,screened,say,lane_cancelled,
                                                                 list(client) if isinstance(client,list) else [client],reuse)
                        results[rank].put(('PLANNED',planned))
                    except TargetBlocked as e:results[rank].put(('TARGET_BLOCKED',e));break
                    except ValueError as e:results[rank].put(('FAILED',e));break
                    except Exception as e:
                        # This lane's worker is closed; later ranks report it too.
                        results[rank].put(('ERROR',e))
                        for later in range(rank+count,len(order),count):results[later].put(('ERROR',e))
                        return
                    command=commands[rank].get()
                    if command[0]!='REPLAN':break
                    reuse=command[1]
        threads=[threading.Thread(target=lane,args=(k,),daemon=True,name=f'candidate-lane-{k}') for k in range(count)]
        for thread in threads:thread.start()
        def receive(rank):
            while True:
                if cancelled():raise ValueError('CANCELLED')
                wait=.1
                if self.deadline is not None:
                    left=self.deadline-time.monotonic()
                    if left<=0:raise PlanningBudgetExhausted('WAITING_FOR_CANDIDATE_LANE',f'rank {rank}')
                    wait=min(wait,left)
                try:return results[rank].get(timeout=wait)
                except queue.Empty:continue
        try:
            for rank,(i,candidate,sub,screened) in enumerate(order):
                with timing.span('main.wait_planned_candidate',rank=rank,candidate=i):kind,value=receive(rank)
                while kind=='PLANNED':
                    idle.clear()
                    try:
                        with timing.span('main.verify_candidate',rank=rank,candidate=i):result=self.verify_candidate(value,sub,lambda text,i=i,rank=rank:progress(f'检查候选 {i+1}（{rank+1}/{len(order)}）：{text}'),cancelled)
                    except SegmentRejected as e:
                        try:reuse=self.replan_after(value,e)
                        except SegmentRejected as fatal:kind,value='FAILED',fatal;commands[rank].put(('DONE',));break
                        commands[rank].put(('REPLAN',reuse));idle.set()
                        with timing.span('main.wait_replanned_candidate',rank=rank,candidate=i):kind,value=receive(rank)
                        continue
                    finally:idle.set()
                    commands[rank].put(('DONE',))
                    return dict(result,index=i,candidate=candidate,screen=screened['screen'],lanes=count)
                if kind=='TARGET_BLOCKED':raise value
                if kind=='ERROR':raise value
                if kind=='FAILED':failures.append(dict(target=box['id'],candidate=i,reason=str(value)))
            return None
        finally:
            stop.set();idle.set()
            for rank in commands:commands[rank].put(('STOP',))
            for thread in threads:thread.join()
    def parallel_screening_enabled(self):
        return bool(self.site.get('parallel_screening')) and not self.native_planning()
    def parallel_screen(self,q,world,box,candidates,candidate_filter,folder,progress,cancelled,failures):
        """Screen every candidate concurrently over the resident workers (parallel_screening).

        Candidate i runs on worker i % n with IK seeds of its own only (q_start,
        the fixed spread seeds and its own solutions), so each screen depends
        on nothing but its candidate and the outcome is independent of thread
        timing. The checks themselves are unchanged. Results and failures are
        kept in candidate order; a target-level block (TargetBlocked) of the
        lowest blocked candidate is raised after every screen has stopped.
        """
        clients=self.checkers();rows=[i for i in range(len(candidates)) if candidate_filter is None or i in candidate_filter]
        stop=threading.Event();lane_cancelled=lambda:stop.is_set() or bool(cancelled())
        progress(f'并行预检 {len(rows)} 个候选（{len(clients)} 个原生进程）：带载释放位姿及接近 / 接触 / 脱离终态')
        def one(i):
            sub=folder/(box['id']+'-'+str(i));sub.mkdir()
            try:
                with timing.span('search.screen_candidate',candidate=i,parallel=True):
                    return ('OK',sub,self.screen_candidate(q,world,box,candidates[i],sub,lane_cancelled,[],clients[i%len(clients)]))
            except TargetBlocked as e:stop.set();return ('BLOCKED',sub,e)
            except ValueError as e:return ('FAILED',sub,e)
            except Exception as e:
                # A request cancelled because another screen blocked the target
                # (or the task was cancelled) raises RuntimeError: that screen
                # stopped, it did not fail. Any other error is kept and raised
                # after every lane has ended (2026-11-23: an escaping
                # RuntimeError ended the lane thread unrecorded, then KeyError).
                if lane_cancelled():return ('STOPPED',sub,e)
                return ('ERROR',sub,e)
        # One thread per worker, each serving its own candidates in rank order.
        results={}
        def lane(k):
            for i in rows[k::len(clients)]:
                if lane_cancelled():results[i]=('STOPPED',None,None);continue
                # preplan_early_end: no screen starts once no OMPL fallback could (no chain could follow it).
                if self.preplan_work_closed() is not None:results[i]=('LATE',None,None);continue
                results[i]=one(i)
        threads=[threading.Thread(target=lane,args=(k,),daemon=True,name=f'screen-lane-{k}') for k in range(min(len(clients),len(rows)))]
        for thread in threads:thread.start()
        for thread in threads:thread.join()
        screened=[]
        for i in rows:
            kind,sub,value=results[i]
            if kind=='BLOCKED':raise value
        if cancelled():raise ValueError('CANCELLED')
        for i in rows:
            kind,sub,value=results[i]
            if kind in ('ERROR','STOPPED'):raise value if value is not None else RuntimeError('SCREEN_STOPPED_WITHOUT_BLOCK')
        late=[i for i in rows if results[i][0]=='LATE']
        if late:self.preplan_stop_new_work('SCREENING_REST',f"{box['id']} {len(late)} of {len(rows)} candidates not screened")
        for i in rows:
            kind,sub,value=results[i]
            if kind=='OK':screened.append((i,candidates[i],sub,value))
            elif kind=='FAILED':failures.append(dict(target=box['id'],candidate=i,reason=str(value)))
        return screened
    def lazy_top_screening(self,candidates,considered):
        """top_grip_screening for this target: dict(policy, most, tops) or None (off, no cap, no top-grip candidate, or
        a flow without parallel_screening / with planning_module NATIVE, which config.issues refuses)."""
        policy=top_grip_screening(self.site)
        if policy is None or self.native_planning() or not self.parallel_screening_enabled():return None
        place=((((self.site or {}).get('contact_search') or {}).get('top_contact') or {}).get('placement') or {})
        most=place.get('max_placements')
        tops=[i for i in considered if is_top_grip(candidates[i])]
        if most is None or not tops:return None
        return dict(policy=policy,most=int(most),tops=tops)
    def lazy_parallel_screen(self,q,world,box,candidates,candidate_filter,folder,progress,cancelled,failures,lazy):
        """parallel_screen under top_grip_screening (see top_grip_screening).

        The same lanes, worker assignment (candidate i on worker i % n) and per-candidate IK seeds as parallel_screen,
        so a screened candidate's result does not depend on which others were screened. A top-grip candidate is
        started only while the cap is undecided or when it stands at a chosen TCP position; once placement_cap_spots
        decides, running screens of the other top-grip candidates are cancelled and the rest are not started.
        Candidates that are not top grips are all screened. A target-level block (TargetBlocked) of any screened
        candidate is raised as in parallel_screen; ``lazy['evidence']`` records what was and was not searched."""
        clients=self.checkers();rows=[i for i in range(len(candidates)) if candidate_filter is None or i in candidate_filter]
        tops=set(lazy['tops']);top_rows=[i for i in rows if i in tops];most=lazy['most']
        spot=lambda i:top_spot(candidates[i])
        stop=threading.Event();lock=threading.Lock();row_stop={i:threading.Event() for i in rows}
        results={};running=set();chosen=[None];started_s=time.monotonic();decided_s=[None]
        progress(f'逐位置预检 {len(rows)} 个候选（其中顶吸 {len(top_rows)} 个，按生成顺序，{len(clients)} 个原生进程）：'
                 f'前 {most} 个终态通过的吸附位置确定后不再检查其余顶吸候选')
        def status(i):
            if i not in results:return None
            kind,_,value=results[i]
            return kind=='OK' and value['screen']['conclusion']=='CLEAR'
        def needed(i):
            return chosen[0] is None or i not in tops or spot(i) in chosen[0]
        def one(i):
            sub=folder/(box['id']+'-'+str(i));sub.mkdir()
            mine=lambda:stop.is_set() or bool(cancelled()) or row_stop[i].is_set()
            try:
                with timing.span('search.screen_candidate',candidate=i,parallel=True,lazy=True):
                    return ('OK',sub,self.screen_candidate(q,world,box,candidates[i],sub,mine,[],clients[i%len(clients)]))
            except TargetBlocked as e:stop.set();return ('BLOCKED',sub,e)
            except Exception as e:
                # A screen cancelled because the cap was decided without it stopped, it did not fail.
                if row_stop[i].is_set() and not stop.is_set() and not cancelled():return ('CANCELLED',sub,e)
                if isinstance(e,ValueError):return ('FAILED',sub,e)
                if stop.is_set() or cancelled():return ('STOPPED',sub,e)
                return ('ERROR',sub,e)
        def lane(k):
            for i in rows[k::len(clients)]:
                with lock:
                    if stop.is_set() or cancelled():results[i]=('STOPPED',None,None);continue
                    if not needed(i):results[i]=('NOT_STARTED',None,None);continue
                    # preplan_early_end: no screen starts once no OMPL fallback could (no chain could follow it).
                    if self.preplan_work_closed() is not None:results[i]=('LATE',None,None);continue
                    running.add(i)
                result=one(i)
                with lock:
                    running.discard(i);results[i]=result
                    if chosen[0] is None:
                        spots=placement_cap_spots(top_rows,status,spot,most)
                        if spots is not None:
                            chosen[0]=spots;decided_s[0]=time.monotonic()-started_s
                            for j in running:
                                if not needed(j):row_stop[j].set()
        threads=[threading.Thread(target=lane,args=(k,),daemon=True,name=f'lazy-screen-lane-{k}') for k in range(min(len(clients),len(rows)))]
        for thread in threads:thread.start()
        for thread in threads:thread.join()
        for i in rows:
            kind,sub,value=results[i]
            if kind=='BLOCKED':raise value
        if cancelled():raise ValueError('CANCELLED')
        for i in rows:
            kind,sub,value=results[i]
            if kind in ('ERROR','STOPPED'):raise value if value is not None else RuntimeError('SCREEN_STOPPED_WITHOUT_BLOCK')
        late=[i for i in rows if results[i][0]=='LATE']
        if late:self.preplan_stop_new_work('SCREENING_REST',f"{box['id']} {len(late)} of {len(rows)} candidates not screened")
        screened=[]
        for i in rows:
            kind,sub,value=results[i]
            if kind=='OK':screened.append((i,candidates[i],sub,value))
            elif kind=='FAILED':failures.append(dict(target=box['id'],candidate=i,reason=str(value)))
        label=dict(OK='SCREENED',FAILED='SCREENED_FAILED',NOT_STARTED='NOT_SEARCHED_CAP_DECIDED',CANCELLED='CANCELLED_IN_FLIGHT_CAP_DECIDED')
        states={i:label[results[i][0]] for i in rows}
        counts={}
        for state in states.values():counts[state]=counts.get(state,0)+1
        groups={}
        for i in top_rows:groups.setdefault(spot(i),[]).append(i)
        evidence=dict(mode=lazy['policy']['mode'],basis=lazy['policy']['basis'],max_placements=most,
                      decided=chosen[0] is not None,decided_after_s=decided_s[0],
                      chosen_tcp_m=[list(s) for s in chosen[0]] if chosen[0] is not None else None,
                      rule=('CAP_DECIDED_EVERY_EARLIER_TOP_GRIP_CANDIDATE_AND_EVERY_CANDIDATE_AT_THE_CHOSEN_POSITIONS_SCREENED'
                            if chosen[0] is not None else 'FEWER_CLEAR_POSITIONS_THAN_THE_CAP_EVERY_CANDIDATE_SCREENED'),
                      candidates=[dict(index=i,top_grip=i in tops,state=states[i],
                                       **(dict(tcp_m=list(spot(i))) if i in tops else {}),
                                       **(dict(conclusion=results[i][2]['screen']['conclusion']) if results[i][0]=='OK' else {}))
                                  for i in rows],
                      placements=[dict(tcp_m=list(s),candidates=v) for s,v in groups.items()],counts=counts)
        lazy['evidence']=evidence
        self.write_evidence(folder/(box['id']+'-top-grip-screening.json'),evidence,'top-grip-screening.json',ensure_ascii=False)
        skipped=counts.get('NOT_SEARCHED_CAP_DECIDED',0)+counts.get('CANCELLED_IN_FLIGHT_CAP_DECIDED',0)
        if skipped:progress(f'吸附位置已确定：{skipped} 个其余顶吸候选未检查（不是不可行）')
        return screened
    def native_screen(self,q,world,box,candidates,candidate_filter,folder,cancelled=None):
        """planning_module NATIVE: the sc_endpoint_screen composite; returns its replay client."""
        from .native_flow import NativeFlow
        considered=[i for i in range(len(candidates)) if candidate_filter is None or i in candidate_filter]
        return NativeFlow(self).screen(q,world,box,candidates,considered,folder,cancelled)
    def top_placement_cap(self,box,order,folder):
        """contact_search.top_contact.placement.max_placements (user 2026-12-17 "第 1 项照改", then "按这两条改" on job 0869155c:
        the placement with the most sealing cups was farther than the upper-arm gate allows): of the screened candidates
        (``order``: rows (index, candidate, sub, screen)), only those at the first max_placements TCP positions in
        generation order (most sealing cups first) go on to path planning, taken among the CLEAR ones (every endpoint
        passed) when any, else among all screened. Absent, a front grip or no top candidate = ``order`` unchanged."""
        place=((((self.site or {}).get('contact_search') or {}).get('top_contact') or {}).get('placement') or {})
        most=place.get('max_placements')
        tops=[r for r in order if ((r[1].get('contact_search') or {}).get('top_contact') or {}).get('grip')=='TOP_FACE']
        if most is None or not tops:return order
        spot=lambda r:tuple(np.round(np.asarray(r[1]['tcp_pose'],float)[:3,3],6))
        clear=[r for r in tops if r[3]['screen']['conclusion']=='CLEAR']
        spots=[]
        for r in sorted(clear or tops,key=lambda r:r[0]):
            if spot(r) not in spots and len(spots)<most:spots.append(spot(r))
        kept=[r for r in order if r not in tops or spot(r) in spots]
        self.write_evidence(folder/(box['id']+'-top-placement-cap.json'),dict(
            max_placements=most,basis=place.get('max_placements_basis'),chosen_from='CLEAR' if clear else 'ALL_SCREENED',
            screened=[r[0] for r in order],clear=[r[0] for r in clear],kept=[r[0] for r in kept],
            kept_tcp_m=[list(s) for s in spots]),'top-placement-cap.json',ensure_ascii=False)
        return kept
    def search_box(self,q,world,box,folder,progress=lambda _:None,cancelled=lambda:False,failures=None,candidate_filter=None):
        """Two-phase search for one target; returns the first complete plan.

        A candidate-independent payload check at the box's rest pose runs
        first. Phase 1 screens every candidate cheaply, so a blocked tool pose
        never costs a full path-search budget. Phase 2 plans all-endpoints-clear
        candidates first, preserving the seal-count order inside each group.
        A target-level payload failure stops this target's search at once.
        Every failure is appended to ``failures``. No permit is issued here.
        """
        failures=[] if failures is None else failures
        if ((getattr(self,'site',None) or {}).get('layered_pick') or {}).get('mode') in ('OFFLINE_LAYERED_PICK','FIELD_LAYERED_PICK') and not getattr(self,'layered_active',False):
            raise ValueError('FRESH_OFFLINE_PREPARATION_REQUIRED')
        self.wrist_reference=list(q)
        if self.cycle_policy is not None:
            if self.native_planning():raise ValueError('CYCLE_STRUCTURE_REQUIRES_PLANNING_MODULE_PYTHON')
            if not observation_cycle(self):
                lower,upper,_,_=self.limits.arrays()
                self.q_release=cycle_structure.release_q(self.cycle_policy,q,lower,upper).tolist()
        with timing.span('search.payload_rest_check'):rest=self.payload_rest_check(world,box)
        self.write_evidence(folder/(box['id']+'-payload-rest-check.json'),rest,'payload-rest-check.json')
        if rest['intersections'] or rest['outside_workspace']:
            hit=rest['intersections'][0] if rest['intersections'] else None
            seam=seam_band_contacts(world,box,rest)
            if seam:rest['coplanar_seam_contact']=seam
            if seam and seam['all_within_seam_band'] and not rest['outside_workspace']:
                # Not merged into the generic overlap: the user decides whether
                # a payload-only seam contact rule may be added (none exists).
                reason=('COPLANAR_SEAM_CONTACT_NOT_PERMITTED: 接缝策略外界与共面邻物重叠，全部位于接缝带内：'+
                        '；'.join(f"{c['id']} {c['overlap_depth_m']*1000:.3f} mm" for c in seam['contacts'])+
                        '；本轮未增加接缝接触规则，未进行候选/路径搜索')
            elif rest.get('geometry_basis')=='CONSERVATIVE_UNCERTAINTY_ENVELOPE':
                reason=('GEOMETRY_UNCERTAINTY_OVERLAP_AT_REST: 保守不确定性包络与 '+
                        (f"{hit['id']} 的模型包络重叠 {hit['overlap_depth_m']*1000:.3f} mm" if hit else '现场工作范围边界重叠')+
                        '；当前观测尚不能证明带载路径安全，不代表实物穿入或全部几何假设均不可行；未进行候选/路径搜索')
            else:reason=('TARGET_PAYLOAD_INTERSECTS_AT_REST: 箱体在原位时碰撞包络已与 '+
                    (f"{hit['id']} 相交 {hit['overlap_depth_m']*1000:.1f} mm" if hit else '现场工作范围边界相交')+
                    f"（共 {len(rest['intersections'])} 处）；带箱脱离的起点与吸取候选无关，本目标所有候选都无法脱离，未进行路径规划")
            progress(reason);failures.append(dict(target=box['id'],reason=reason,evidence=rest));return None
        if self.site.get('early_scene_upload'):self.start_scene_uploads(folder,cancelled)
        # Bookkeeping for the searched / unsearched summary only.
        if getattr(self,'layered_active',False) and box['id'] in self.search_counts:
            self.search_counts[box['id']].update(phase='CANDIDATE_GENERATION',accepted=None)
        else:
            self.search_counts[box['id']]=dict(candidates=None,phase='CANDIDATE_GENERATION',screened=0,considered=None)
        try:
            with timing.span('search.contact_candidates'):
                candidates=(self.contact_candidates(box,cancelled) if getattr(self,'layered_active',False)
                            else self.contact_candidates(box))
        except ValueError as e:
            if cancelled is not None and cancelled():raise
            failures.append(dict(target=box['id'],reason=str(e)));return None
        if getattr(self,'layered_active',False):
            from .layered import search
            if self.site['layered_pick'].get('direct_lazy_poses'):
                from .layered_direct import search
            return search(self,q,world,box,candidates,folder,progress,cancelled,failures)
        if self.release_policy is not None and (self.cycle_policy is None or observation_cycle(self)) and candidates:
            # The release orientation follows this target's contact orientation
            # (all candidates of one target share it; in-face shifts only).
            try:self.derive_tool_down_release(q,folder,cancelled,rigid(candidates[0]['tcp_pose']))
            except ValueError as e:failures.append(dict(target=box['id'],reason=str(e)));return None
        self.select_inherited(box,candidates,folder)
        considered=[i for i in range(len(candidates)) if candidate_filter is None or i in candidate_filter]
        viable=[]
        from .holding_capacity import evaluate,enforced
        holding_enforced=enforced(self.site)
        passive_policy=passive_cup_policy(self.site)
        def ranking_inputs(i):
            try:capacity=evaluate(box,candidates[i],self.source['tool'],self.site)
            except ValueError as e:capacity=dict(valid=False,status='HOLDING_CAPACITY_INSUFFICIENT',invalid_evidence=str(e))
            candidates[i]['holding_capacity']=capacity
            if passive_policy is not None:
                with timing.span('search.passive_cup_neighbour',candidate=i):
                    candidates[i]['passive_cup_neighbour']=passive_cups_facing(candidates[i],world,box,passive_policy)
            return capacity
        # Ranking inputs after the screen (user 2026-12-17 "按方案改", on "承载能力评估和被动吸盘邻箱判断对 28–36 个候选
        # 全都算一遍" being unreasonable): with holding_capacity RECORD_ONLY neither value removes a candidate; both only
        # order the screened CLEAR candidates, and top_placement_cap keeps placements by generation order and CLEAR alone.
        # So they are computed for the candidates that reach path planning only; kept set and order are unchanged. With
        # ENFORCED (a holding failure removes the candidate before the screen) or the NATIVE flow (its composite reads them)
        # every considered candidate is evaluated first, as before.
        deferred=not holding_enforced and not self.native_planning()
        for i in considered:
            if deferred:
                candidates[i]['holding_capacity']=dict(status='DEFERRED_UNTIL_AFTER_SCREEN',
                    note='只记录模式：只对通过预检并进入完整规划的候选计算，见 ranking-inputs')
                viable.append(i);continue
            with timing.span('search.ranking_inputs',candidate=i):capacity=ranking_inputs(i)
            if capacity['valid'] or not holding_enforced:viable.append(i)
            else:failures.append(dict(target=box['id'],candidate=i,reason='HOLDING_CAPACITY_INSUFFICIENT',evidence=capacity))
        self.write_evidence(folder/(box['id']+'-candidates.json'),[
            dict(index=i,active_ids=c['active_ids'],commanded_cup_ids=c['commanded_cup_ids'],
                 expected_passively_closed_ids=c['expected_passively_closed_ids'],tcp_pose=c['tcp_pose'],
                 precontact_pose=c['precontact_pose'],seal_check=c['seal_check'],
                 contact_search=c.get('contact_search'),rings_tcp=c['rings_tcp'],holding_capacity=c.get('holding_capacity'),
                 **({'passive_cup_neighbour':c['passive_cup_neighbour']} if 'passive_cup_neighbour' in c else {}))
            for i,c in enumerate(candidates)],'contact-candidates.json')
        # Bookkeeping for the searched / unsearched summary only.
        self.search_counts[box['id']]=dict(candidates=len(candidates),phase='SCREENING',screened=0,
            considered=considered,holding_capacity_rejected=len(considered)-len(viable))
        candidate_filter=viable
        # top_grip_screening (holding capacity untouched: computed above as before, or wherever another switch puts it).
        lazy=self.lazy_top_screening(candidates,viable)
        if not viable:
            self.search_counts[box['id']]['phase']='DONE'
            return None
        # preplan_early_end: this target's candidates are not screened once no OMPL fallback could start.
        self.preplan_stop_new_work('SCREENING',box['id'])
        screened=[];solutions=[]
        try:
            # planning_module NATIVE: one composite screens every candidate; the
            # unchanged loop below then runs against its recorded results.
            replay=self.native_screen(q,world,box,candidates,candidate_filter,folder,cancelled) if self.native_planning() else None
            main_client=self.client
            if replay is not None:self.client=replay
            try:
                if self.parallel_screening_enabled():
                    if int(self.site.get('native_check_workers',0))>0:self.wait_check_pool()
                    if lazy is not None:
                        screened=self.lazy_parallel_screen(q,world,box,candidates,candidate_filter,folder,progress,cancelled,
                                                           failures,lazy)
                        self.search_counts[box['id']]['not_searched_after_the_placement_cap_was_decided']=(
                            lazy['evidence']['counts'].get('NOT_SEARCHED_CAP_DECIDED',0)
                            +lazy['evidence']['counts'].get('CANCELLED_IN_FLIGHT_CAP_DECIDED',0))
                    else:screened=self.parallel_screen(q,world,box,candidates,candidate_filter,folder,progress,cancelled,failures)
                else:
                  for i,candidate in enumerate(candidates):
                    if candidate_filter is not None and i not in candidate_filter:continue
                    if cancelled():raise ValueError('CANCELLED')
                    sub=folder/(box['id']+'-'+str(i));sub.mkdir()
                    progress(f'预检候选 {i+1}/{len(candidates)}：带载返回起点及接近 / 接触 / 脱离终态')
                    try:
                        with timing.span('search.screen_candidate',candidate=i):
                            screened.append((i,candidate,sub,self.screen_candidate(q,world,box,candidate,sub,cancelled,solutions)))
                    except TargetBlocked:raise
                    except ValueError as e:failures.append(dict(target=box['id'],candidate=i,reason=str(e)))
            finally:self.client=main_client
            if replay is not None and replay.unused():
                from .native_flow import NativeFlowDiverged
                raise NativeFlowDiverged(f'NATIVE_FLOW_DIVERGED: {replay.unused()} recorded screening results not requested')
            line=screen_policy(self.site) is not None;families=family_policy(self.site) is not None
            def candidate_priority(row):
                from .holding_capacity import priority
                screen=row[3]['screen'];clear=screen['conclusion']=='CLEAR'
                preferred=posture.key(self.posture_policy,screen['approach_q'],q) if self.posture_policy and clear else ()
                key=priority(clear,row[1]['holding_capacity']['minimum_margin'],preferred)
                # screen_approach_path: a clear approach joint line ranks first among CLEAR candidates.
                if line:key=(key[0],clear and screen.get('approach_path_screen') not in ('PASS','VIA_PASS'))+key[1:]
                # front_branch_first: among CLEAR candidates a front-facing approach ranks before a line-clear reach-over one.
                if line and clear and front_branch_first(self.site,self.posture_policy):
                    key=(key[0],not faces_front(self.posture_policy,screen['approach_q'],q))+key[1:]
                elif line and front_branch_first(self.site,self.posture_policy):key=(key[0],False)+key[1:]
                # passive_cup_neighbour (user decision 2026-11-25): among CLEAR candidates,
                # fewer passive cups facing a neighbouring object rank first.
                if passive_policy is not None:key=(key[0],row[1]['passive_cup_neighbour']['count'] if clear else 0)+key[1:]
                return key
            if deferred:
                # Same kept set as sort-then-cap (the cap ignores the ranking key), and a stable sort of the kept
                # subset gives the same relative order as filtering the fully sorted list.
                order=self.top_placement_cap(box,sorted(screened,key=lambda r:r[0]),folder)
                with timing.span('search.ranking_inputs',candidates=len(order)):
                    for row in order:ranking_inputs(row[0])
                self.write_evidence(folder/(box['id']+'-ranking-inputs.json'),dict(
                    scope='RECORD_ONLY_HOLDING_EVALUATED_FOR_CANDIDATES_REACHING_PATH_PLANNING_ONLY',
                    screened=[r[0] for r in screened],evaluated=[r[0] for r in order],
                    not_evaluated=[i for i in considered if i not in {r[0] for r in order}],
                    candidates=[dict(index=r[0],holding_capacity=r[1]['holding_capacity'],
                        **({'passive_cup_neighbour':r[1]['passive_cup_neighbour']} if 'passive_cup_neighbour' in r[1] else {}))
                        for r in order]),'ranking-inputs.json',ensure_ascii=False)
                order=sorted(order,key=candidate_priority);ranks=None
            else:
                order=sorted(screened,key=candidate_priority);ranks=None
                order=self.top_placement_cap(box,order,folder)
            if families:
                # candidate_family_order: near-duplicate lift siblings are interleaved
                # inside each (screen, path, holding tier) class; nothing is removed.
                width=(3 if line else 2)+(passive_policy is not None)
                order,ranks=interleave_families(order,lambda row:candidate_priority(row)[:width],lambda row:family_key(row[0],row[1]))
            self.write_evidence(folder/'candidate-priority.json',[
                dict(candidate=i,screen=s['screen']['conclusion'],
                     holding_capacity_tier=c['holding_capacity']['tier'],holding_capacity_margin=c['holding_capacity']['minimum_margin'],
                     posture=posture.metrics(self.posture_policy,s['screen']['approach_q'],q)
                     if self.posture_policy and s['screen']['conclusion']=='CLEAR' else None,
                     **(dict(approach_path_screen=s['screen'].get('approach_path_screen','NOT_CHECKED')) if line else {}),
                     **(dict(passive_cups_facing_neighbour=c['passive_cup_neighbour']['count']) if passive_policy is not None else {}),
                     **(dict(family=family_label(i,c),family_rank=ranks[n]) if ranks is not None else {}))
                for n,(i,c,sub,s) in enumerate(order)],'candidate-priority.json')
            self.search_counts[box['id']].update(phase='PLANNING',screened=len(order))
            clear=sum(s[3]['screen']['conclusion']=='CLEAR' for s in order)
            progress(f'预检完成：{clear} 个候选终态全部通过，{len(order)-clear} 个逆解未定论，'
                     f'{len(candidates)-len(order)} 个已排除；按此顺序完整规划')
            if self.native_planning() and order:
                if int(self.site.get('native_check_workers',0))>0:self.wait_check_pool()
                if self.deadline is not None and time.monotonic()>=self.deadline:
                    raise PlanningBudgetExhausted('WAITING_FOR_CHECK_POOL')
                from .native_flow import NativeFlow
                with timing.span('search.native_candidates',candidates=len(order)):
                    return NativeFlow(self).plan_ranks(q,world,box,order,progress,cancelled,failures)
            if self.site.get('pipelined_audits') and order:
                self.wait_check_pool()
                if self.deadline is not None and time.monotonic()>=self.deadline:
                    raise PlanningBudgetExhausted('WAITING_FOR_CHECK_POOL')
                from .pipeline import pipelined_candidates
                with timing.span('search.pipelined_candidates',candidates=len(order)):
                    return pipelined_candidates(self,q,world,box,order,progress,cancelled,failures)
            if int(self.site.get('parallel_candidate_lanes',1))>1 and len(order)>1:
                self.wait_check_pool()
                if self.deadline is not None and time.monotonic()>=self.deadline:
                    raise PlanningBudgetExhausted('WAITING_FOR_CHECK_POOL')
                if len(self.checkers())>1:
                    with timing.span('search.parallel_candidates',candidates=len(order)):
                        return self.parallel_candidates(q,world,box,order,progress,cancelled,failures)
            for rank,(i,candidate,sub,screened_candidate) in enumerate(order):
                if cancelled():raise ValueError('CANCELLED')
                late=self.preplan_candidate_not_started(box,i,sub)
                if late is not None:failures.append(dict(target=box['id'],candidate=i,reason=str(late)));continue
                say=lambda text,i=i,rank=rank:progress(f'规划候选 {i+1}（{rank+1}/{len(order)}）：{text}')
                try:
                    with timing.span('search.sequential_plan_candidate',rank=rank,candidate=i):
                        result=self.plan_candidate(q,world,box,candidate,sub,screened_candidate,say,cancelled)
                except TargetBlocked:raise
                except ValueError as e:failures.append(dict(target=box['id'],candidate=i,reason=str(e)));continue
                return dict(result,index=i,candidate=candidate,screen=screened_candidate['screen'],lanes=1)
        except TargetBlocked as e:
            progress(str(e));failures.append(dict(target=box['id'],reason=str(e)))
        return None
    def budget_summary(self,boxes,failures,selected,error):
        from .budget import snapshot
        return snapshot(self,boxes,failures,selected,error)
    def background_close(self,folder):
        """Under a deadline: record the pool, then close every worker off this thread.

        A worker ignores SIGTERM, so each ResidentMoveItClient.close waits 5 s
        before SIGKILL; sequential closes must not delay the classified result.
        Closed workers never receive another request.
        """
        with self.pool_lock:
            self.pool_closed=True;pool,self.pool=list(self.pool),[]
            executors,self.ipc_executors=dict(self.ipc_executors),{}
        status=[dict(s) for s in self.pool_status]
        threading.Thread(target=timing.write_json,args=(folder/'native-check-pool.json',status,'native-check-pool.json'),
                         kwargs=dict(ensure_ascii=False),daemon=True,name='native-pool-record').start()
        clients=[c for c in [self.client]+pool if c is not None];self.client=None
        self.cleanup_errors=[]
        def close(client):
            try:
                entry=executors.get(id(client))
                if entry is not None:entry[1].shutdown(wait=True)
                client.close()
            except Exception as error:
                self.cleanup_errors.append(dict(worker=getattr(client,'name','worker'),error=str(error)))
        self.cleanup_threads=[]
        for client in clients:
            thread=threading.Thread(target=close,args=(client,),daemon=True,name='native-close')
            self.cleanup_threads.append(thread);thread.start()
    def cycle_mode(self):
        return (self.cycle_policy or {}).get('mode','FOUR_SEGMENT')
    def select_inherited(self,box,candidates,folder):
        """cross_cycle_inheritance match GRIP_POSE: this target's entries (candidate_strategy.match_grip_pose); else unchanged."""
        policy=inheritance_policy(self.site)
        if not by_grip_pose(policy):return
        self.inherited,rows=match_grip_pose(policy,self.inheritance_pool,[c['tcp_pose'] for c in candidates])
        evidence=dict(target=box['id'],available=len(self.inheritance_pool),matched=rows,
                      status='USED' if rows else 'NO_MATCHING_ENTRY',scope='SEEDS_AND_ORDER_ONLY_EVERY_CHECK_ON_THE_CURRENT_TASK')
        if self.inheritance_evidence is not None:self.inheritance_evidence.setdefault('targets',[]).append(evidence)
        self.write_evidence(folder/(box['id']+'-inherited.json'),evidence,'inherited.json')
    def record_inheritance(self,policy,folder,q,index,candidate,segments):
        """Store this PLAN_READY plan's approach/contact configurations for later tasks."""
        last={s['stage']:s['package']['prepared']['points'][-1]['q'] for s in segments if s['stage'] in ('approach','contact')}
        entry=dict(task_id=folder.name,q_start=list(map(float,q)),approach_q=list(map(float,last['approach'])),
                   contact_q=list(map(float,last['contact'])),candidate_index=int(index),active_ids=list(candidate['active_ids']),
                   lift_along_face_m=(candidate.get('contact_search') or {}).get('lift_along_face_m'),cycle_mode=self.cycle_mode())
        if by_grip_pose(policy):
            entry['contact_tcp']=np.asarray(candidate['tcp_pose'],float).tolist()
            region=(getattr(self,'release_evidence',None) or {}).get('release_region') or {};chosen=region.get('chosen')
            if chosen:entry['release']=dict(point=[float(x) for x in chosen['point']],receiver=chosen.get('receiver'),
                                            q_release=list(map(float,chosen['q_release'])),profile=region.get('profile'))
        try:return dict(status='RECORDED',store=str(inherit_record(policy,folder,entry)),entry=entry)
        except OSError as error:return dict(status='STORE_WRITE_FAILED',error=str(error)[:200])
    def plan_cycle(self,observation,boxes,folder,progress=lambda _:None,selected=None,cancelled=lambda:False,scene=None,deadline=None,finalize=None):
        from .lifecycle import run_task
        return run_task(self,observation,boxes,folder,progress,selected,cancelled,scene,deadline,finalize)
    def plan_cycle_isolated(self,observation,boxes,folder,progress=lambda _:None,selected=None,cancelled=lambda:False,scene=None,deadline=None,finalize=None,
                            fast_only=False,layer_drop=None,layer_cycle=None):
        """Task 2026-12-03 step 6a: the same planning task in its own context while
        another plan may execute; returns a lifecycle.PrePlan (promote/discard)."""
        from .lifecycle import run_task
        # in_batch_preplan: plan_cycle_isolated plans only in-batch cartons (runtime.preplan, plan_process); read by
        # preplan_early_end.
        options=dict(fast_only=bool(fast_only),in_batch_preplan=True,preplan_folder=folder)
        if layer_drop is not None:
            from .layered import settings
            if not (settings(self.site) or {}).get('direct_layer_pair') or not layer_drop.get('offline_layer_pair'):
                raise ValueError('PREDICTED_DROP_OFFLINE_ONLY')
            options.update(next_drop_obstacle=layer_drop,cycle_policy=layer_cycle)
        return run_task(self,observation,boxes,folder,progress,selected,cancelled,scene,deadline,finalize,isolated=True,
                        options=options)
    def _plan_cycle(self,observation,boxes,folder,progress=lambda _:None,selected=None,cancelled=lambda:False,scene=None,deadline=None):
        """Full search and permit registration; ``deadline`` is the optional absolute
        time.monotonic() planning deadline (None keeps the original behaviour)."""
        self.task_cancelled=cancelled
        # deterministic_search (round 2 3.4, test only): no wall-clock planning deadline.
        if deterministic_search(self.site):deadline=None
        # Round 2 3.1: the steps before the search, timed one after another (measurement only).
        lap=timing.Laps('plan_cycle.pre.')
        from ..contracts import Source,HOST_SESSION
        if (observation.frame.stamp.source!=Source.LIVE or observation.frame.stamp.host_session!=HOST_SESSION or
                observation.robot_sample.get('source')!='LIVE'):
            raise ValueError('PHYSICAL_PLANNER_REQUIRES_CURRENT_SESSION_LIVE_CAPTURE')
        self.deadline=deadline;self.abandoned=set();self.search_counts={};self.search_thread=None;self.fallback_not_started={}
        self.authority.invalidate();self.cycle_binding=None
        from .budget import selected_targets
        from .layered import settings as layered_settings
        self.layered_active=layered_settings(self.site) is not None
        if self.layered_active:
            from .layered_job import validate_prepared
            from . import field_layered
            if field_layered.enabled(self.site):
                field_layered.validate(self.site,observation,scene,selected_targets(boxes,selected),
                                       bool(getattr(self,'in_batch_preplan',False)))
                self.direct_pose_ledgers = {}
            else:
                validate_prepared(observation,scene,selected_targets(boxes,selected))
            self.layered_blocked=set()
            from .layered_audit import IdenticalChecks
            self.layered_checks=IdenticalChecks(lambda:(self.scene_world,self.scene_fingerprint)) if self.site['layered_pick'].get('reuse_identical_audits') else None
            if self.site['layered_pick'].get('direct_lazy_poses'):
                self.direct_observation_id=scene['observation_id']
        self.conditional_layer_detach=False
        self.drop_obstacle,self.next_drop_obstacle=self.next_drop_obstacle,None
        self.wait_previous_audits(deadline)
        lap('start_and_previous_audits')
        if self.drop_obstacle is not None and self.native_planning():raise ValueError('RECEIVER_DROP_OBSTACLE_NEEDS_PYTHON_PLANNING_FLOW')
        from .size_policy import unmodeled_cartons
        if scene and unmodeled_cartons(scene):
            raise ValueError('UNBOUNDED_INSTANCE_GEOMETRY: 未知箱体缺少保守现场障碍表示；未开始路径搜索')
        qualification=release_policy_evidence(self.site)
        with timing.span('plan_cycle.build'):self.build()
        # A global configuration failure is not 32 independent infeasible
        # grasps. Retain the explicit measured policy without silently deferring.
        if not qualification['qualification_deferred']:self.receiver()
        lap('policy_build_receiver')
        if self.site.get('site') and scene is None:raise ValueError('FROZEN_REAL_SITE_SCENE_REQUIRED')
        world=deepcopy(scene['world']) if scene else [deepcopy(x) for x in self.world if x.get('category')!='carton']
        lap('world_copy')
        self.check_world_registration(observation,scene,world)
        # The transverse belts ride on the lift: their configured top is at the reference height (record only).
        lift_state=getattr(observation,'lift_state',None)
        self.belt_lift_offset_m=0. if lift_state is None else float(lift_state['h_m'])-float(self.site['site_layout']['lift']['reference_h_m'])
        lap('layout_check_and_track')
        world += [dict(id=b['id'],size=b['size_m'],pose=b['pose'],category='carton') for b in boxes]
        # User decision 2026-11-24 debug mode (default absent: unchanged).
        world=self.debug_world(world,selected_targets(boxes,selected),folder,progress)
        lap('debug_world')
        self.task_world=world  # plan_reset (operator reset after a stop) plans in this task's scene
        self.task_world_folder=folder.name  # plan_move_to (move to the observation start) checks it
        q=np.array(observation.q_start);failures=[];self.task_failures=failures
        # None (every task but a carton planned from the previous release pose): the return keeps q_start's J1.
        self.return_j1_rad=getattr(observation,'return_j1_rad',None)
        if self.return_j1_rad is not None and not cycle_structure.returns_to_observation(self.cycle_policy):
            raise ValueError('RETURN_J1_NEEDS_RETURN_TO_OBSERVATION_START')
        # cross_cycle_inheritance (user decision 2026-11-25, default absent: none).
        self.inherited=[];self.inheritance_evidence=None;self.inheritance_pool=[]
        self.release_side_folder=folder.parent
        if self.release_side() is not None:self.release_side().refresh()
        inheritance=inheritance_policy(self.site)
        if inheritance is not None:
            self.inherited,self.inheritance_evidence=inherit_load(inheritance,folder,q,self.cycle_mode())
            if by_grip_pose(inheritance):
                # match GRIP_POSE (user decision 2026-12-16): chosen per target once its contact candidates exist.
                self.inheritance_pool,self.inherited=self.inherited,[]
            timing.write_json(folder/'cross-cycle-inheritance-input.json',self.inheritance_evidence,'cross-cycle-inheritance-input.json',ensure_ascii=False)
        lap('inheritance')
        # Unified deadline for every native request of this plan (None: unchanged).
        self.deadline=deadline;self.deadline_reference=None if deadline is None else time.monotonic()
        self.start_task_services(world,folder)
        lap('task_services')
        self.start_main_worker(folder)
        try:
            self.acquire_workers(folder,boxes)
            # compact_check_context: the uploads run beside the start check and the target's rest check (same
            # handles; a target that changes the scene registers and uploads its own, as before).
            if self.site.get('early_scene_upload') and compact_context.enabled(self.site):self.start_scene_uploads(folder,cancelled)
            lap('acquire_workers')
            from .site_layout import check_layout_start
            check_layout_start(self,q,world,boxes,folder,cancelled)
            lap('layout_start_check')
            shared_world=world
            fast=fast_planning(self.site);self.fast_record=None
            share=target_time_share(self.site);self.time_share_record=None
            targets=selected_targets(boxes,selected)
            # grip_face_policy other_face (user decision 2026-12-14 item 4): the other face of the same carton right
            # after its preferred one, in its own search folder.
            from .top_grip import ALTERNATE_KEY
            targets=[x for b in targets for x in ((b,b[ALTERNATE_KEY]) if b.get(ALTERNATE_KEY) else (b,))]
            if fast is None:
                tiers=[(None,b) for b in targets]
                if share is not None and self.deadline is not None:
                    self.time_share_record=dict(policy=share,cartons=list(dict.fromkeys(b['id'] for b in targets)),share_ends={},targets=[])
            else:
                tiers=[('FAST',b) for b in targets]+([] if getattr(self,'fast_only',False) else [('FULL',b) for b in targets])
                self.fast_record=dict(policy=fast,fast_only=bool(getattr(self,'fast_only',False)),targets=[])
            def search_one(owner,tier,box,base,progress,cancelled,failures):
                # One target of the order (the serial loop body; multi_target_planning
                # also runs it on a speculative copy of this planner, decision 5c).
                if self.layered_active and box['id'] in owner.layered_blocked:return None,shared_world
                if self.layered_active and field_layered.enabled(self.site):
                    field_layered.configure_cycle(owner,box)
                owner.fast_tier=tier=='FAST'
                if tier=='FULL' and not owner.fast_record.get('full_chain_fallback'):
                    owner.fast_record['full_chain_fallback']='FULL_CHAIN_FALLBACK'
                    progress('快速档整帧无解：同一帧改走完整规划链（慢档）')
                # Measured touching neighbours (user decision 2026-11-26): this
                # target's own world, the neighbour clipped to its contact plane.
                # preplan_early_end: no new target or other grip face once no OMPL fallback could start.
                owner.preplan_stop_new_work('TARGET' if box.get('grip_face_order')!=2 else 'OTHER_GRIP_FACE',box['id'])
                world=owner.target_world(shared_world,box,boxes,scene,base)
                # The full-chain fallback searches the same targets again: its records go to their own folder.
                search_folder=base
                if tier=='FULL':
                    search_folder=base/'full-chain-fallback';search_folder.mkdir(exist_ok=True)
                if box.get('grip_face_order')==2:
                    search_folder=search_folder/('other-face-'+str(box.get('grip_face')));search_folder.mkdir(exist_ok=True)
                    progress(f"{box['id']}：首选吸面无解，改搜{dict(top='顶面',front='正面').get(box.get('grip_face'),'另一面')}")
                with timing.span('plan_cycle.search_box',target=box['id'],tier=tier):
                    try:
                        if tier=='FAST':found=owner.fast_search(q,world,box,search_folder,progress,cancelled,failures,fast)
                        elif owner.deadline is None:found=owner.search_box(q,world,box,search_folder,progress,cancelled,failures)
                        else:
                            shares=getattr(owner,'time_share_record',None)
                            left=0 if shares is None else len(shares['cartons'])-shares['cartons'].index(box['id'])
                            if left>1:found=owner.share_search(q,world,box,search_folder,progress,cancelled,failures,left)
                            else:found=owner.bounded_search(q,world,box,search_folder,progress,cancelled,failures)
                    except RuntimeError as error:
                        # User 2026-12-17 "按这两条改" (job 0869155c): a native refusal of this target's request content
                        # (SINGLE_CARTON_*) is this target's failure; the next target is searched. Every other error
                        # (worker failure, cancellation, budget) still ends the task as before.
                        if ':SINGLE_CARTON_' not in str(error):raise
                        progress(f"{box['id']}：原生程序拒绝本目标的请求，跳过此目标：{str(error)[:160]}")
                        failures.append(dict(target=box['id'],reason='TARGET_REQUEST_REFUSED_BY_NATIVE: '+str(error)[:500],
                                             grip_face=box.get('grip_face'),grip_face_order=box.get('grip_face_order')))
                        found=None
                if box['id'] in owner.search_counts:
                    owner.search_counts[box['id']].update(phase='DONE' if found is None else 'SEARCH_SUCCEEDED',
                                                        accepted=None if found is None else found['index'])
                owner.job_cache_check()
                return found,world
            # multi_target_planning (task 2026-12-03 5c; absent = the serial loop, unchanged).
            from . import multi_target
            multi=multi_target.policy(self.site);self.multi_target_record=None
            if multi is None:results=((tier,box)+search_one(self,tier,box,folder,progress,cancelled,failures) for tier,box in tiers)
            else:
                results=multi_target.iterate(self,tiers,search_one,lambda b:self.target_world(shared_world,b,boxes,scene,folder),
                                             multi,folder,progress,cancelled,failures)
            for tier,box,found,world in results:
                if found is None:continue
                if multi is not None:results.close()   # the accepted target: speculative searches stop now
                i,candidate,screen,result=found['index'],found['candidate'],found['screen'],found
                attachment,release=result['attachment'],result['release']
                self.cycle_binding=dict(task_id=folder.name,observation=observation.metadata(),target=box,world=digest(world),candidate=candidate,
                    attachment=attachment.tolist(),release=release,expected_attachment='PLANNED_NOT_PHYSICALLY_CONFIRMED',
                    debug_near_target_obstacles=None if self.debug_obstacles is None else dict(policy=self.debug_obstacles['policy'],removed=[o['id'] for o in self.debug_obstacles['removed']]))
                self.cycle_binding['site_scene']=scene
                if self.drop_obstacle is not None:self.cycle_binding['previous_drop_obstacle']=self.drop_obstacle
                self.cycle_binding['release_world']=world
                self.task_world=world  # plan_reset plans in the accepted target's scene
                from .measured_envelope import payload_mass_properties
                self.cycle_binding['payload_mass_properties']=payload_mass_properties(box,self.site['carton_mass_kg'])
                with timing.span('plan_cycle.binding'):binding=self.binding()
                segments=result['segments']
                if [s['stage'] for s in segments]!=list(cycle_structure.stages(self.cycle_policy)):raise ValueError('INVALID_STAGE_CHAIN')
                # A segment is registered only with its exact sent path checked;
                # a deferred worker waypoint check is never accepted on its own.
                # PASS, or (loaded_return_collision=RECORD_ONLY, field
                # 2026-11-26 tasks 85ac057f / f263e028) the loaded return's
                # recorded collision; every other segment still needs PASS.
                if any(not (s['evidence'].get('sent_path_collision')=='PASS' or
                            (self.loaded_return_record_only(s['stage']) and sent_path_accepted(s['evidence'])))
                       for s in segments):raise ValueError('SENT_PATH_CHECK_MISSING')
                native_checks=sorted({s['evidence']['planner'].get('native_output_check','PASS') for s in segments})
                # A user-disabled start check is bound into the first segment's
                # package (and therefore its digest), never applied implicitly.
                start_policy=start_joint_check(self.site)
                segments[0]['prepared']['start_joint_check']=start_policy
                # Final audit of every sent state against the wrist limits.
                for segment in segments:
                    violation=wrist_branch_violation(self.wrist_limits,q,segment['prepared']['collision_path'])
                    if violation:raise ValueError('WRIST_BRANCH_REJECTED_AT_AUDIT:'+segment['stage']+':'+json.dumps(violation))
                # A configured execution lock travels inside every package, so
                # the motion engine refuses it even if another path submits it.
                lock=execution_lock(self.site)
                if lock:
                    for segment in segments:segment['prepared']['execution_lock']=lock
                # target_cup_approach_contact: record (never decide) where the
                # approach cups come closer to the target than the clearance.
                deferred=record_audits_after_plan_ready(self.site)
                record_jobs=[]
                for segment in segments:
                    if segment['stage']=='approach' and self.target_cup_links('approach'):
                        if deferred:record_jobs.append(('target_cup_approach_contact',segment))
                        else:
                            with timing.span('plan_cycle.target_cup_record'):
                                segment['evidence']['target_cup_approach_contact']=self.record_target_cup_contacts(segment,folder)
                # layout_lip_contact: record (never decide) where a cup lip comes closer to a layout part.
                if self.layout_lip_setting():
                    for segment in segments:
                        if deferred:record_jobs.append(('layout_lip_contact',segment))
                        else:
                            with timing.span('plan_cycle.layout_lip_record',stage=segment['stage']):
                                segment['evidence']['layout_lip_contact']=self.record_layout_lip_contacts(segment,folder)
                # mast_contact: record (never decide) where any segment comes
                # closer to the vision mast than the clearance.
                if self.mast_contact_setting():
                    for segment in segments:
                        if deferred:record_jobs.append(('mast_contact',segment))
                        else:
                            with timing.span('plan_cycle.mast_record',stage=segment['stage']):
                                segment['evidence']['mast_contact']=self.record_mast_contacts(segment,folder)
                # payload_support_contact: record (never decide) where a loaded segment's carried
                # carton breaks the unchanged support rules.
                if self.payload_support_setting():
                    for segment in segments:
                        ctx=segment.get('context') or segment['evidence'].get('context') or {}
                        if not ('payload_support_record_only' in ctx or any('payload_support_record_only' in (x.get('context') or {})
                                                                         for x in segment.get('audit_parts') or [])):continue
                        if deferred:record_jobs.append(('payload_support_contact',segment))
                        else:
                            with timing.span('plan_cycle.payload_support_record',stage=segment['stage']):
                                segment['evidence']['payload_support_contact']=self.record_payload_support_contacts(segment,folder)
                # payload_neighbour_contact: record (never decide) where a detach's carried carton breaks the
                # unchanged rules against its neighbouring cartons.
                if self.payload_neighbour_setting():
                    for segment in segments:
                        ctx=segment.get('context') or segment['evidence'].get('context') or {}
                        if not ('payload_neighbour_record_only' in ctx or any('payload_neighbour_record_only' in (x.get('context') or {})
                                                                           for x in segment.get('audit_parts') or segment.get('record_audit_parts') or [])):continue
                        if deferred:record_jobs.append(('payload_neighbour_contact',segment))
                        else:
                            with timing.span('plan_cycle.payload_neighbour_record',stage=segment['stage']):
                                segment['evidence']['payload_neighbour_contact']=self.record_payload_neighbour_contacts(segment,folder)
                record_jobs=[(kind,dict(stage=s['stage'],record=s.get('record'),context=s.get('context'),
                                         audit_parts=s.get('audit_parts') or (s.get('record_audit_parts') if kind in ('payload_support_contact','payload_neighbour_contact') else None),
                                         prepared=s['prepared'],evidence=s['evidence'])) for kind,s in record_jobs]
                for segment in segments:segment.pop('record_audit_parts',None)     # never in the plan
                for segment in segments:
                    with timing.span('plan_cycle.register',stage=segment['stage']):
                        segment['package']=self.authority.register(segment.pop('prepared'),binding,segment.pop('evidence'))
                plan=dict(binding=binding,segments=segments,target=box,candidate=candidate,release=release,start_joint_check=start_policy,
                    execution_lock=lock,wrist_branch_limits=self.wrist_limits,posture_preference=self.posture_policy,
                    contact_search=self.site.get('contact_search'),tool_robot_clearance=self.clearance.get('tool_robot_clearance'),
                    q_start=q.tolist(),T_world_tcp_start=observation.world_tcp_start,full_path_validated=True,
                    candidate_index=i,endpoint_screen=screen['conclusion'],candidate_lanes=found.get('lanes',1),
                    native_output_check=native_checks,cycle_structure=self.cycle_policy,
                    q_release=None if self.cycle_policy is None and self.release_policy is None else list(self.q_release),
                    **(dict(q_return=self.return_goal(q).tolist(),observation_return=dict(
                        rule='OBSERVATION_START_ARM_WITH_Q_START_J1',basis=self.cycle_policy.get('return_to_basis'),
                        observation_start_q_deg=observation_start(self.site)['q_deg'],
                        **({} if getattr(self,'return_j1_rad',None) is None else dict(
                            j1_rule=cycle_structure.BATCH_HEAD_J1_RULE,j1_rad=float(self.return_j1_rad)))))
                       if cycle_structure.returns_to_observation(self.cycle_policy) else {}),
                    release_pose=None if self.release_policy is None else dict(self.release_policy,q_release=list(self.q_release),
                                                                               evidence=self.release_evidence),
                    duration_s=sum(s['package']['prepared']['send_duration_s'] for s in segments),hardware_execution='NOT_RUN')
                if self.binding_evidence is not None:plan['binding_hash_evidence']=self.binding_evidence
                if record_jobs:
                    name='record-only-audits.json'
                    plan['record_only_audits']=dict(mode='AFTER_PLAN_READY_ASYNC',basis=self.site['record_only_audits']['basis'],
                        status='PENDING_AFTER_PLAN_READY',file=name,decision='RECORD_ONLY_NEVER_A_DECISION_NOT_IN_REGISTERED_PACKAGES',
                        jobs=[dict(kind=k,stage=s['stage']) for k,s in record_jobs])
                    self.start_record_audits(record_jobs,[(s['stage'],s['package'].get('plan_id'),getattr(self.authority,'_plans',{}).get(s['package'].get('plan_id')))
                                                         for s in segments],folder,name)
                if self.fast_record is not None:
                    plan['fast_planning']=dict(self.fast_record,tier='FAST' if self.fast_tier else 'FULL_CHAIN_FALLBACK')
                if self.time_share_record is not None and self.time_share_record['targets']:
                    plan['target_time_share']={k:v for k,v in self.time_share_record.items() if k!='share_ends'}
                if self.multi_target_record is not None:plan['multi_target_planning']=self.multi_target_record
                if self.drop_obstacle is not None:
                    plan['receiver_drop_assumption']=dict(previous_drop=self.drop_obstacle,stages_with_previous_drop=list(self.drop_stages()),
                        stages_previous_drop_cleared=[s['stage'] for s in segments if s['stage'] not in self.drop_stages()],
                        gate='TRANSFER_NOT_COMMITTED_BEFORE_T_RELEASE_PLUS_CLEARING_TIME',basis=self.drop_obstacle.get('basis'))
                    if self.landing_cleared_by_operator():
                        plan['receiver_drop_assumption'].update(gate='LANDING_CLEARED_BY_OPERATOR_NOT_MEASURED',
                            basis=self.landing_cleared_by_operator()['basis'])
                    if self.conditional_layer_detach:
                        plan['receiver_drop_assumption'].update(conditional_detach=True,conflicts=self.drop_conflicts)
                if self.release_side() is not None:
                    side=self.release_side();back=next((s for s in segments if s['stage']=='return_empty'),None)
                    if back is not None and not cycle_structure.withdraws(self.cycle_policy):
                        side.store_return_line(self.q_release,back['package']['prepared']['points'][-1]['q'])
                    plan['release_side_cache']=dict(side.setting,store=str(side.path),counts=dict(side.counts),save_error=side.save())
                if inheritance is not None:
                    plan['cross_cycle_inheritance']=dict(input=self.inheritance_evidence,recorded=self.record_inheritance(inheritance,folder,q,i,candidate,segments))
                if self.task_start is not None:plan['resident_task_start']=self.task_start
                # Round 2 (2.6): the C++ libraries this plan was made with (path, SHA-256, interface version).
                if getattr(self,'native_library_identities',None):plan['native_libraries']=[dict(x) for x in self.native_library_identities]
                # Round 3 4.3 step 3: the numeric library versions this plan ran with (record only).
                from .numeric_versions import identity as numeric_identity
                plan['numeric_libraries']=numeric_identity()
                if getattr(self,'cpu_roles_record',None) is not None:plan['cpu_roles']=self.cpu_roles_record
                if self.site.get('structured_plan_digest'):plan['plan_digest_method']='CANONICAL_TREE_SHA256'
                record_path=getattr(self,'complete_plan_path',folder/'complete-plan.json')
                binary=bool(self.site.get('binary_plan_record'))
                if failures:
                    # Record only (user request 2026-12-09 "把规划不出来的原因做到三维查看器里"): the targets searched before
                    # the planned one and the failed candidates, which planning-failures.json keeps only when nothing plans.
                    skipped=dict(outcome='PLAN_READY',planned_target=box['id'],failures=failures,
                                 scope='RECORD_ONLY_EARLIER_TARGETS_AND_FAILED_CANDIDATES_NOT_A_DECISION')
                    if self.evidence is None:timing.write_json(folder/SKIPPED_FAILURES_FILE,skipped,SKIPPED_FAILURES_FILE,ensure_ascii=False)
                    else:self.evidence.write_json(folder/SKIPPED_FAILURES_FILE,skipped,SKIPPED_FAILURES_FILE)
                if self.evidence is None:
                    if binary:
                        from ..plan_record import write
                        with timing.span('plan_record.write',file='complete-plan.json'):write(record_path,plan)
                    else:timing.write_json(record_path,plan,'complete-plan.json')
                    return plan
                # PLAN_READY needs the plan evidence on disk: everything queued
                # for this task, then the plan itself, before returning.
                if binary:self.evidence.write_binary_plan(record_path,plan,'complete-plan.json')
                else:self.evidence.write_json(record_path,plan,'complete-plan.json')
                with timing.span('plan_cycle.evidence_flush'):
                    self.evidence.flush(timeout=120 if deadline is None else max(0.,deadline-time.monotonic()),cancelled=cancelled)
                return plan
            # Keep every concrete failure on disk; one task-status label must
            # not grow into 32 copies of the full native collision JSON.
            searched=None
            if self.deadline is None:
                timing.write_json(folder/'planning-failures.json',failures,'planning-failures.json',ensure_ascii=False,indent=2)
            else:
                searched=self.budget_summary(boxes,failures,selected,None)
                skipped=sum(t.get('ompl_fallback_not_started_candidates') or 0 for t in searched['targets'])
                if skipped:
                    # Decision E: candidates whose OMPL fallback did not fit in
                    # the deadline are unsearched, so this is budget exhaustion,
                    # never NO_COMPLETE_FEASIBLE (recorded by the handler below).
                    raise PlanningBudgetExhausted('OMPL_FALLBACK_NOT_STARTED',f'{skipped} candidates')
                cut=sorted({f['target'] for f in failures if f.get('reason')==TARGET_TIME_SHARE})
                if cut:
                    # target_time_share: a carton cut at its share is unsearched, so the frame's end is budget
                    # exhaustion, never NO_COMPLETE_FEASIBLE (as decision E above).
                    raise PlanningBudgetExhausted('TARGET_TIME_SHARE',f'{len(cut)} cartons')
                timing.write_json(folder/'planning-failures.json',dict(failures=failures,planning_budget=searched),
                                  'planning-failures.json',ensure_ascii=False,indent=2)
            counts=Counter(failure_category(f['reason']) for f in failures)
            summary='；'.join(f'{reason} × {count}' for reason,count in counts.items())
            first=failures[0]['reason'][:600] if failures else '没有符合所选编号的目标'
            if searched is not None:
                summary+='；'+'；'.join(f"{t['target']}: 已搜索 {t['searched']}，未搜索 {t['unsearched']}" for t in searched['targets'])
            if self.layered_active:
                status='WHOLE_CARTON_BLOCKED' if self.layered_blocked else 'LAYERED_POLICY_EXHAUSTED'
                raise ValueError(f'{status}: {summary}；{first}')
            raise ValueError(f'NO_COMPLETE_FEASIBLE_SINGLE_CARTON_PLAN: {summary}；首项：{first}；详情：planning-failures.json')
        except PlanningBudgetExhausted as error:
            # Not an infeasibility verdict and not an IPC failure: record what
            # was and was not searched, then report the expiry as such. A
            # released search thread may still append to ``failures``, so the
            # summary is taken from a snapshot of what was concluded by now.
            concluded=list(failures)
            error.evidence=self.budget_summary(boxes,concluded,selected,error)
            # The classification is complete here; its record is written off
            # this thread, so lanes still writing their own records cannot
            # delay the return (AGENTS 2026-11-16 3e: evidence may be async).
            record=dict(failures=concluded,planning_budget=error.evidence)
            error.record_thread=threading.Thread(target=timing.write_json,args=(folder/'planning-failures.json',record,'planning-failures.json'),
                kwargs=dict(ensure_ascii=False,indent=2),daemon=True,name='planning-budget-record')
            error.record_thread.start()
            progress('规划预算耗尽：'+'；'.join(f"{t['target']} 已搜索 {t['searched']}、未搜索 {t['unsearched']}（未搜索的不算不可行）"
                                          for t in error.evidence['targets']))
            raise
        finally:
            self.fast_tier=False   # a later reset / move plan is never in the fast tier
            # Decision M: the record-only audits start once the plan record and the plan evidence are
            # written (here, after the flush), never during them - they competed with the plan record
            # write for the interpreter (0a kernels3: plan_record.write 0.44 s vs 0.12 s without them).
            gate=getattr(self,'record_start_gate',None)
            if gate is not None:self.record_start_gate=None;gate.set()
            # Deferred record-only audits release the workers themselves when done
            # (on their own process, round 2 DEDICATED_PROCESS, they hold none).
            if (getattr(self,'record_thread',None) is None or not self.record_thread.is_alive()
                    or record_audit_worker(self.site)=='DEDICATED_PROCESS'):
                with timing.span('plan_cycle.close_workers'):self.release_workers(folder)
            # A released search thread keeps its (past) deadline until it ends.
            if self.search_thread is None or not self.search_thread.is_alive():self.deadline=None;self.deadline_reference=None
    def record_worker(self):
        """The dedicated record-only audit worker pool (main only, nice +10), started on first use."""
        holder=self.record_worker_holder
        with holder['lock']:
            pool=holder['pool']
            if pool is None or pool.is_closed():
                from .resident import WorkerPool
                logs=Path(self.site['record_root'])/'native-workers';logs.mkdir(parents=True,exist_ok=True)
                command=lambda name:['env','ROS_LOG_DIR='+str(logs),'nice','-n',str(RECORD_WORKER_NICE),str(ROOT/'ros2/m710_moveit_backend/worker.sh')]
                self.build()
                with timing.span('native.record_worker_pool_created'):
                    pool=WorkerPool(command,self.init,0,logs,binary=self.binary_transport());pool.start()
                holder['pool']=pool;holder['pools_started']+=1
            return pool
    def record_runner_copy(self):
        """A copy of this task's planner for the dedicated record-only audits: no deadline, its
        own scene handles, records written directly (as lifecycle.run_task, methods rebound)."""
        import copy as _copy
        import types as _types
        rec=_copy.copy(self)
        rec.deadline=None;rec.deadline_reference=None;rec.evidence=None;rec.job_cache=None;rec.client=None
        rec.scene_handles={};rec.scene_lock=threading.Lock();rec.abandoned=set();rec.ipc_executors={}
        for key,value in list(self.__dict__.items()):   # methods bound to this task act on the copy (as lifecycle.run_task)
            if isinstance(value,_types.MethodType) and value.__self__ is self:setattr(rec,key,_types.MethodType(value.__func__,rec))
        return rec
    def run_dedicated_record_audits(self,rec,jobs,digests,folder,name,count,status_extra=None):
        """The record-only audits on the dedicated worker, in this thread (see start_dedicated_record_audits)."""
        holder=self.record_worker_holder
        results=[];started=time.monotonic();status=dict(worker='DEDICATED_PROCESS',nice=RECORD_WORKER_NICE,**(status_extra or {}))
        try:
            with holder.setdefault('serial',threading.Lock()):   # one task's audits at a time on the one process
                waited=time.monotonic()
                pool=rec.record_worker()
                with timing.span('native.record_worker_wait_ready'):pool.wait_ready(240.)
                # cpu_affinity (round 3 4.2): the record-only audit worker on the audit CPUs.
                from .cpu_roles import policy as cpu_policy,assign as cpu_assign
                setting=cpu_policy(self.site)
                if setting is not None:status['cpu_roles']=cpu_assign(setting,(),[pool.main])
                status['task_start']=pool.begin_task()
                workers=[pool.main]*count
                rec.checkers=lambda:workers
                # resident_upkeep: these records wait, between their requests, while this process plans a carton.
                hold=getattr(self,'record_yield',None)
                if hold is not None:
                    call=rec.native_call
                    def yielding(*args,**kwargs):
                        hold();return call(*args,**kwargs)
                    rec.native_call=yielding
                status.update(queue_wait_s=waited-started,chunks_per_segment_limit=count)
                try:
                    for kind,segment in jobs:
                        if hold is not None:hold()
                        with timing.span('plan_cycle.record_after_plan_ready',kind=kind,stage=segment['stage'],worker='DEDICATED_PROCESS'):
                            try:
                                out=rec.record_runner(kind)(segment,folder)
                            except Exception as e:
                                out=dict(status='RECORD_FAILED_NOT_A_DECISION',error=f'{type(e).__name__}: {e}'[:500])
                        results.append(dict(kind=kind,stage=segment['stage'],result=out))
                finally:pool.end_task()
        except Exception as e:
            status['error']=f'{type(e).__name__}: {e}'[:500]
        rec.write_evidence(folder/name,dict(schema='eco65_record_only_audits_v1',mode='AFTER_PLAN_READY_ASYNC',worker=status,
            packages=[dict(stage=s,plan_id=i,digest=d) for s,i,d in digests],results=results,wall_s=time.monotonic()-started,
            decision='RECORD_ONLY_NEVER_A_DECISION'),name,ensure_ascii=False)
        return dict(results=len(results),error=status.get('error'),wall_s=time.monotonic()-started)
    def start_dedicated_record_audits(self,jobs,digests,folder,name):
        """record_only_audits.worker DEDICATED_PROCESS (round 2, task 2026-12-05 2.4, option b):
        the same record-only audits on the dedicated worker. A copy of this task's planner runs
        them: no deadline, its own scene handles, records written directly, every chunk of the
        planning count sent to the one process in turn. The planning pool is released by the
        task as usual; this thread never touches it and is not a task cleanup step.
        record_only_audits.runner PLAN_PROCESS (round 3 3.2): the same jobs, with this task's
        scene world and fingerprint, are pickled once and run by the planning process."""
        count=max(1,len(self.checkers()))
        gate=self.record_start_gate=threading.Event()
        # In the planning process itself (in_plan_process, set by plan_process.serve) its own plans' audits
        # run here, on its dedicated record worker, as before; only the UI process hands them over.
        if record_audit_runner(self.site)=='PLAN_PROCESS' and not getattr(self,'in_plan_process',False):
            remote=getattr(self,'remote_record_audits',None)
            scene=(getattr(self,'scene_world',None),getattr(self,'scene_fingerprint',None))
            def run_remote():
                gate.wait()   # after the plan evidence is on disk (set at the end of _plan_cycle)
                started=time.monotonic()
                try:
                    if remote is None:raise RuntimeError('PLAN_PROCESS_NOT_AVAILABLE')
                    done=remote(jobs,digests,folder,name,count,scene)
                    done.wait()   # on a socket reply: this thread holds no interpreter time meanwhile
                    if done.error is not None:raise RuntimeError(done.error)
                except Exception as e:
                    # Never run here instead (this process must stay free while the cycle runs); never a decision.
                    try:
                        timing.write_json(folder/name,dict(schema='eco65_record_only_audits_v1',mode='AFTER_PLAN_READY_ASYNC',
                            worker=dict(worker='DEDICATED_PROCESS',runner='PLAN_PROCESS',error=f'{type(e).__name__}: {e}'[:500]),
                            packages=[dict(stage=s,plan_id=i,digest=d) for s,i,d in digests],results=[],status='RECORD_FAILED_NOT_A_DECISION',
                            wall_s=time.monotonic()-started,decision='RECORD_ONLY_NEVER_A_DECISION'),name,ensure_ascii=False)
                    except Exception:
                        pass
            self.record_thread=threading.Thread(target=run_remote,daemon=True,name='record-only-audits-plan-process-'+folder.name[:8])
            self.record_thread.start()
            return
        rec=self.record_runner_copy()
        def run():
            gate.wait()   # after the plan evidence is on disk (set at the end of _plan_cycle)
            self.run_dedicated_record_audits(rec,jobs,digests,folder,name,count)
        self.record_thread=threading.Thread(target=run,daemon=True,name='record-only-audits-dedicated-'+folder.name[:8])
        self.record_thread.start()
    def start_record_audits(self,jobs,digests,folder,name):
        """record_only_audits AFTER_PLAN_READY_ASYNC (user decision M 2026-12-03): the
        record-only audits (target cup, mast) run after PLAN_READY on this task's
        workers, write their usual per-segment files and one summary keyed by the
        registered package digests, then release the workers. Never a decision;
        nothing enters a registered package."""
        if record_audit_worker(self.site)=='DEDICATED_PROCESS':return self.start_dedicated_record_audits(jobs,digests,folder,name)
        gate=self.record_start_gate=threading.Event()
        def run():
            gate.wait()   # after the plan evidence is on disk (set at the end of _plan_cycle)
            results=[];started=time.monotonic()
            try:
                for kind,segment in jobs:
                    with timing.span('plan_cycle.record_after_plan_ready',kind=kind,stage=segment['stage']):
                        try:
                            out=self.record_runner(kind)(segment,folder)
                        except Exception as e:
                            out=dict(status='RECORD_FAILED_NOT_A_DECISION',error=f'{type(e).__name__}: {e}'[:500])
                    results.append(dict(kind=kind,stage=segment['stage'],result=out))
                self.write_evidence(folder/name,dict(schema='eco65_record_only_audits_v1',mode='AFTER_PLAN_READY_ASYNC',
                    packages=[dict(stage=s,plan_id=i,digest=d) for s,i,d in digests],results=results,wall_s=time.monotonic()-started,
                    decision='RECORD_ONLY_NEVER_A_DECISION'),name,ensure_ascii=False)
            finally:
                with timing.span('plan_cycle.close_workers',deferred=True):self.release_workers(folder)
        self.record_thread=threading.Thread(target=run,daemon=True,name='record-only-audits-'+folder.name[:8])
        cleanup=getattr(self,'cleanup_threads',None)
        if isinstance(cleanup,list):cleanup.append(self.record_thread)
        self.record_thread.start()
    def wait_record_audits(self,timeout=None):
        thread=getattr(self,'record_thread',None)
        if thread is not None:thread.join(timeout)
        return thread is None or not thread.is_alive()
    # -- step 4: worker lifecycle per task -------------------------------------------------
    def start_task_services(self,world,folder):
        """Per-task evidence writer and scene registration (each only when enabled)."""
        if self.enabled('async_evidence'):
            from .evidence import EvidenceWriter
            if self.evidence is not None:self.evidence.close()
            self.evidence=EvidenceWriter('planning-evidence')
        if self.enabled('scene_handles'):self.register_scene(world,folder)
        else:self.scene_world=self.scene_fingerprint=None
        if self.site.get('process_geometry_ref'):
            # Requests carry only this digest; the geometry is persisted once, before any dispatch.
            timing.write_json(folder/'native-contact-geometry.json',dict(process_geometry_digest=self.contact_geometry_digest,
                digest='SHA256_CANONICAL_JSON',geometry=self.contact_geometry,scope='BOUND_AT_WORKER_INIT_REQUESTS_CARRY_THE_DIGEST'),
                'native-contact-geometry.json')
    def prepare_pool(self):
        """The prepare_processes child pool, started (and warmed) on first use."""
        holder=self.prepare_holder
        with PREPARE_POOL_LOCK:   # one lock for every copy (prewarm, task) sharing the holder
            if holder.get('pool') is None:
                from .prepare_pool import PreparePool
                holder['pool']=PreparePool(int(self.site['prepare_processes']))
            return holder['pool']
    def resident_pool(self):
        """The resident main worker and checker pool, started on first use."""
        if self.site.get('prepare_processes'):self.prepare_pool()
        with self.build_lock:
            with self.task_lock:
                if self.closed:raise RuntimeError('PLANNER_CLOSED')
                if self.resident is not None:return self.resident
            if self.resident is None:
                from .resident import WorkerPool
                logs=Path(self.site['record_root'])/'native-workers';logs.mkdir(parents=True,exist_ok=True)
                command=lambda name:['env','ROS_LOG_DIR='+str(logs),str(ROOT/'ros2/m710_moveit_backend/worker.sh')]
                self.build()
                with timing.span('native.resident_pool_created'):
                    pool=WorkerPool(command,self.init,int(self.site.get('native_check_workers',0)),logs,binary=self.binary_transport())
                with self.task_lock:
                    if self.closed:
                        pool.close();raise RuntimeError('PLANNER_CLOSED')
                    self.resident=pool;pool.start()
            return self.resident
    def prime_layout_hashes(self):
        """binding_track_reuse (round 4): the STEP layout inputs hashed once in the background at entry start, so that
        even the first plan's track() finds reusable entries. Entries follow the track()/current_file_hashes rule
        (unchanged during hashing, not racy); an existing entry is never replaced. Returns the number added."""
        if not (self.enabled('binding_hash_cache') and binding_track_reuse(self.site) and self.site.get('site_layout')):return 0
        from .lift_height import reference_layout
        layout=reference_layout(self.site,ROOT)
        if layout is None:return 0
        fresh={}
        for p in layout['inputs']:
            path=str(Path(p).resolve());before=self.file_identity(path)
            if before is None:continue
            value=file_hash(path);after=self.file_identity(path)
            if self.cacheable(before,after):fresh[path]=(after,value)
        with self.task_lock:
            added=0
            for k,v in fresh.items():
                if k not in self.hash_cache:self.hash_cache[k]=v;added+=1
        return added
    def prewarm(self):
        """Build on isolated state; a late prewarm cannot overwrite an active task."""
        if binding_track_reuse(self.site) and self.site.get('site_layout'):
            threading.Thread(target=self.prime_layout_hashes,daemon=True,name='binding-prime').start()
        if not self.enabled('resident_workers'):return None
        import copy
        with self.task_lock:
            if self.closed:return None
            generation=self.task_generation;warm=copy.copy(self)
            warm.files=dict(self.files);warm.hash_cache=dict(self.hash_cache)
            warm.build_lock=threading.RLock();warm.resident=None
        def run():
            pool=None
            try:
                pool=warm.resident_pool()
                # record_only_audits.worker DEDICATED_PROCESS (round 2): its worker starts with the task pool.
                if record_audits_after_plan_ready(warm.site) and record_audit_worker(warm.site)=='DEDICATED_PROCESS':warm.record_worker()
                # multi_target_planning (5c): the speculative pools start with the task pool.
                from .multi_target import prewarm as multi_prewarm
                try:multi_prewarm(warm,0.)
                except Exception as error:
                    if 'NOT_READY' not in str(error):raise
                with self.task_lock:
                    if not self.closed and self.task_generation==generation and self.resident is None:
                        # A task may reuse it; acquire_workers bounds readiness.
                        self.resident=pool
                        return
                pool.close()
                if hasattr(pool,'wait_closed') and not pool.wait_closed(240.):
                    raise RuntimeError('PREWARM_CLEANUP_INCOMPLETE:'+str(pool.cleanup_errors))
            except Exception as error:
                with self.task_lock:self.prewarm_errors.append(str(error))
        thread=threading.Thread(target=run,daemon=True,name='resident-prewarm');thread.start()
        return thread
    def start_main_worker(self,folder):
        """Default path: start this task's main worker process (outside the task's try block, as before)."""
        self.task_start=None
        if self.enabled('resident_workers'):return
        from unloading_sim.moveit2_backend import ResidentMoveItClient
        with timing.span('native.main_worker_process_start'):
            self.client=ResidentMoveItClient(['env','ROS_LOG_DIR='+str(folder),str(ROOT/'ros2/m710_moveit_backend/worker.sh')],log_path=folder/'moveit.log',binary=self.binary_transport())
    def acquire_workers(self,folder,boxes):
        """Main worker and checker pool for one task (resident or started for this task)."""
        if self.enabled('resident_workers'):
            pool=self.resident_pool()
            wait=240. if self.deadline is None else max(0.,self.deadline-time.monotonic())
            with timing.span('native.resident_wait_ready'):ready=pool.wait_ready(wait)
            with timing.span('native.resident_begin_task'):self.task_start=pool.begin_task(deadline=self.deadline,cancelled=getattr(self,'task_cancelled',lambda:False))
            if self.deadline is not None and time.monotonic()>=self.deadline:raise PlanningBudgetExhausted('RESIDENT_TASK_START')
            self.client=pool.main;self.pool=pool.checkers();self.pool_threads=[];self.pool_status=pool.snapshot()
            self.worker_ready(ready,boxes);self.require_mechanism_capabilities(ready)
            return
        if self.deadline is None:ready=timing.native_request(self.client,self.init,record='main-init')
        else:
            initialising=time.monotonic()
            ready=self.bounded_request(self.client,self.init,120.,None,'main-init')
            self.worker_init_s=time.monotonic()-initialising
        self.worker_ready(ready,boxes);self.require_mechanism_capabilities(ready)
        self.start_check_pool(folder)
    def require_mechanism_capabilities(self,ready):
        """An enabled mechanism needs the worker to declare it; never silently ignored."""
        capabilities=ready.get('capabilities',{})
        needed=[n for n in ('scene_handles','path_endpoint_reuse') if self.enabled(n)]
        if self.site.get('collision_check_mode')=='TWO_LEVEL':needed.append('two_level_collision')
        if self.site.get('sent_path_audit') in ('ADAPTIVE','ADAPTIVE_CONTACT'):needed.append('adaptive_sent_path_audit')
        if self.site.get('sent_path_audit')=='ADAPTIVE_CONTACT':needed.append('adaptive_contact_sent_path_audit')
        if self.site.get('solution_path_check','PIPELINE')=='CLEARANCE_PREDICATE':needed.append('clearance_predicate_solution_check')
        if self.site.get('native_ik_batch'):needed.append('sc_ik_batch')
        if self.site.get('process_geometry_ref'):needed.append('process_geometry_ref')
        if self.site.get('native_lin_ladder'):needed.append('lin_retry_ladder')
        if self.site.get('workspace_pair_cache'):needed.append('workspace_pair_cache')
        if self.site.get('adaptive_constraints','PER_GROUP')=='PER_BODY':needed.append('adaptive_per_body_constraints')
        if self.site.get('adaptive_rule_transforms','FULL_UPDATE')=='LINK_TRANSFORMS_ONLY':needed.append('adaptive_rule_link_transforms')
        if near_pairs.fields(self.site):needed.append('adaptive_near_pairs_v1')
        if compact_context.enabled(self.site):needed+=compact_context.CAPABILITIES
        if self.site.get('defer_pilz_solution_check'):needed+=['pilz_solution_check_deferral','single_carton_output_check_deferral']
        if self.site.get('prepare_implementation','PYTHON')=='NATIVE_LIBRARY':
            from . import native_prepare
            native_prepare.load()   # fails closed at task start: missing library or ABI mismatch
        from . import native_kernels
        if any(native_kernels.implementation(self.site,k)=='NATIVE_LIBRARY' for k in native_kernels.SWITCHES):
            native_kernels.load()   # fails closed at task start: missing library or ABI mismatch
        if self.native_planning():needed+=['composite_requests','native_prepare','attempt_journal']
        for name in needed:
            if not capabilities.get(name):raise ValueError('NATIVE_WORKER_UPDATE_REQUIRED_FOR_'+name.upper())
    def release_workers(self,folder):
        if self.enabled('resident_workers') and self.resident is not None:
            # Workers stay; every one is reset in the background for the next task.
            status=dict(resident=True,pool=self.resident.snapshot(),task_start=self.task_start)
            self.write_evidence(folder/'native-check-pool.json',status,'native-check-pool.json',ensure_ascii=False)
            self.client=None;self.pool=[];self.resident.end_task()
        elif self.deadline is None:
            self.close_check_pool()
            timing.write_json(folder/'native-check-pool.json',self.pool_status,'native-check-pool.json',ensure_ascii=False)
            if self.client is not None:self.client.close()
            self.client=None
        else:self.background_close(folder)
        self.scene_world=None
    def close(self):
        with self.task_lock:
            self.closed=True;self.task_generation+=1
            resident,self.resident=self.resident,None
            evidence,self.evidence=self.evidence,None
            client,self.client=self.client,None
        # No slow close holds the lifecycle lock. Late prewarm/task results
        # see the closed state/generation and cannot publish resources.
        if resident is not None:resident.close()
        if client is not None:client.close()
        self.close_check_pool()
        if evidence is not None:evidence.close()
        pool=self.prepare_holder.pop('pool',None) if isinstance(getattr(self,'prepare_holder',None),dict) else None
        if pool is not None:pool.close()
        holder=getattr(self,'record_worker_holder',None)
        record_pool=holder.get('pool') if isinstance(holder,dict) else None
        if record_pool is not None:holder['pool']=None;record_pool.close()
        multi=getattr(self,'multi_target_holder',None)
        if multi is not None:multi.close()


def seam_band_contacts(world,box,rest):
    """Classify at-rest overlaps against the coplanar seam band (report only).

    The band of a seam edge lies between the seam position (RGB line / mask
    boundary) and its outer bound (+uncertainty). An overlap lies entirely in
    the band when the envelope with every seam edge retracted to its seam
    position no longer overlaps that object beyond PAYLOAD_REST_DEPTH_M.
    Returns None when the envelope has no seam edge. No permission is granted.
    """
    u=box.get('uncertainty') or {}
    seams=[i for i in u.get('intervals',[]) if i.get('method')=='COPLANAR_SEAM_MASK_RGB_EDGE_POLICY']
    if not seams or not rest['intersections']:return None
    lo=np.asarray(u['lower_m'],float).copy();hi=np.asarray(u['upper_m'],float).copy()
    for i in seams:
        retracted=i['outer_m']-i['side']*i['uncertainty_m']
        if i['side']<0:lo[i['axis']]=retracted
        else:hi[i['axis']]=retracted
    T=np.asarray((box.get('measured_box') or box)['pose'],float);pose=T.copy();pose[:3,3]+=T[:3,:3]@((lo+hi)/2)
    objects={o['id']:o for o in world};contacts=[]
    for hit in rest['intersections']:
        o=objects.get(hit['id'])
        inner=obb_overlap_depth(pose,(hi-lo)/2,o['pose'],np.asarray(o['size'])/2) if o and 'size' in o else np.inf
        contacts.append(dict(id=hit['id'],category=hit.get('category'),overlap_depth_m=hit['overlap_depth_m'],
            overlap_without_seam_band_m=float(inner),within_seam_band=bool(inner<=PAYLOAD_REST_DEPTH_M)))
    return dict(contacts=contacts,all_within_seam_band=all(c['within_seam_band'] for c in contacts),
        seam_edges=[dict(axis=i['axis'],side=i['side'],outer_m=i['outer_m'],uncertainty_m=i['uncertainty_m']) for i in seams],
        rule='ENVELOPE_WITH_SEAM_EDGES_RETRACTED_TO_SEAM_POSITION',permission_granted=False)
