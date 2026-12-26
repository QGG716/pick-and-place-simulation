"""Explicit field parameters; missing values are reported, never guessed."""
import json
from pathlib import Path
import math
import numpy as np
import hashlib
from ..controlled.planner import ROOT,load_config as load_execution

STEP4_SWITCHES=('resident_workers','scene_handles','async_evidence','path_endpoint_reuse','binding_hash_cache')
REQUIRED_VACUUM=('grip_below_kpa','release_above_kpa','hold_below_kpa',
                'grip_dwell_s','release_dwell_s','grip_timeout_s','release_timeout_s',
                'max_age_s','establish_commands','release_commands','field_basis')


def release_policy_evidence(c):
    policy=c.get('release_policy')
    if policy=='MEASURED_SITE_RECEIVER_REQUIRED':
        return dict(policy=policy,qualification_deferred=False,basis='MEASURED_SITE_GEOMETRY_REQUIRED')
    if policy=='USER_DEFERRED_RECEIVER_QUALIFICATION':
        basis=c.get('receiver_qualification_basis')
        if not isinstance(basis,str) or not basis.strip():
            raise ValueError('RECEIVER_DEFERRAL_BASIS_REQUIRED: 延期承接区资格核验须保留用户明确要求的依据')
        return dict(policy=policy,qualification_deferred=True,basis=basis,
                    status='RECEIVER_QUALIFICATION_DEFERRED_BY_USER',support_confirmed=False)
    raise ValueError('INVALID_RELEASE_POLICY: 必须明确选择实测承接检查或用户已要求的资格核验延期策略')


# Pressure gate approved on 2026-11-11 (two fresh heartbeats over >= 1 s, 3 s
# grip/release timeouts) and the reviewed freshness bound of the example file.
# User decision 2026-11-26 ("超时改 4 s"): grip/release timeout cap 4 s. The
# board heartbeat is ~1 Hz (0.979-1.01 s measured), so two heartbeats spanning
# >= 1 s often need a third; on the 32 bench valve actions with the pressure met,
# the 3 s timeout gave 9 false timeouts, 4 s none
# (docs/evidence/20261126_vacuum_bench_test). Dwell and freshness unchanged.
VACUUM_MIN_DWELL_S=1.
PRESSURE_HEARTBEAT_MODE='TWO_CONSECUTIVE_HEARTBEATS'
VACUUM_MAX_TIMEOUT_S=4.
VACUUM_MAX_AGE_S=3.


def pre_execute_visual_recheck(c):
    """Whether execute re-captures RGB-D and compares it with the planning frame.

    ENABLED (default when absent) keeps the stationary re-capture plus the
    whole-scene and target-local depth/appearance comparison. TARGET_ONLY keeps
    the re-capture, session/start/camera checks and the target-local comparison.
    DISABLED_BY_USER skips the re-capture. Both non-default values require a
    recorded basis. The non-visual interlocks are never disabled:
    task record, session generation, file binding, and Cycle.start()'s fresh
    live joints within the configured start tolerance, enabled and alarm-free.
    """
    value=c.get('pre_execute_visual_recheck','ENABLED')
    if value=='ENABLED':return dict(enabled=True,scope='SCENE_AND_TARGET')
    if value=='TARGET_ONLY':
        # Skips only the whole-view depth comparison, which far-range depth
        # noise trips on a static scene; the target-local check remains.
        basis=c.get('pre_execute_visual_recheck_basis')
        if not isinstance(basis,str) or not basis.strip():
            raise ValueError('PRE_EXECUTE_RECHECK_SCOPE_BASIS_REQUIRED: 只复核目标须记录依据')
        return dict(enabled=True,scope='TARGET_ONLY',basis=basis)
    if value=='DISABLED_BY_USER':
        basis=c.get('pre_execute_visual_recheck_basis')
        if not isinstance(basis,str) or not basis.strip():
            raise ValueError('PRE_EXECUTE_RECHECK_DISABLE_BASIS_REQUIRED: 关闭执行前画面复核须记录用户要求的依据')
        return dict(enabled=False,status='VISUAL_RECHECK_DISABLED_BY_USER',basis=basis,
                    retained=['TASK_RECORD_LIVE','SESSION_GENERATION','FILE_VERSION_BINDING',
                              'FRESH_LIVE_JOINTS_CONFIGURED_START_TOLERANCE_ENABLED_NO_ALARM'])
    raise ValueError('PRE_EXECUTE_RECHECK_POLICY_INVALID: ENABLED、TARGET_ONLY 或 DISABLED_BY_USER')


def start_joint_check(c):
    """Whether the cycle compares fresh live joints with the frozen q_start.

    ENABLED (default when absent): configured tolerance (default 0.01 deg).
    DISABLED_BY_USER needs a recorded basis; the live sample must still be
    fresh, enabled, alarm-free and stationary, and every later segment keeps
    the arrival / tracking / feedback / stop supervision.
    """
    from ..controlled.start_policy import start_limits
    policy=dict(tolerance_deg=c.get('start_joint_tolerance_deg',.01),
        hard_cap_deg=c.get('start_hard_cap_deg',.5),
        tolerance_basis=c.get('start_joint_tolerance_basis','Historical default 0.01 degree'),
        hard_cap_basis=c.get('start_hard_cap_basis','User decision 2026-11-19: non-waivable 0.5 degree cap'))
    start_limits(policy)
    for key in ('tolerance_basis','hard_cap_basis'):
        if not isinstance(policy[key],str) or not policy[key].strip():raise ValueError('START_JOINT_LIMIT_BASIS_REQUIRED')
    if 'start_joint_tolerance_deg' in c and not c.get('start_joint_tolerance_basis'):
        raise ValueError('START_JOINT_LIMIT_BASIS_REQUIRED')
    if 'start_hard_cap_deg' in c and not c.get('start_hard_cap_basis'):
        raise ValueError('START_JOINT_LIMIT_BASIS_REQUIRED')
    if policy['tolerance_deg']>.02:raise ValueError('START_JOINT_TOLERANCE_LOOSER_THAN_USER_APPROVED')
    value=c.get('start_joint_check','ENABLED')
    if value=='ENABLED':return dict(policy,enabled=True)
    if value=='DISABLED_BY_USER':
        basis=c.get('start_joint_check_basis')
        if not isinstance(basis,str) or not basis.strip():
            raise ValueError('START_JOINT_CHECK_DISABLE_BASIS_REQUIRED: 取消起点核对须记录用户要求的依据')
        return dict(policy,enabled=False,status='START_JOINT_CHECK_DISABLED_BY_USER',basis=basis)
    raise ValueError('START_JOINT_CHECK_POLICY_INVALID: ENABLED 或 DISABLED_BY_USER')


def plan_validity(c):
    value=c.get('plan_validity_s',120.)
    basis=c.get('plan_validity_basis','User decision 2026-11-19: frozen exposure receipt, at most 120 s')
    if (type(value) not in (int,float) or not math.isfinite(value) or not 0<value<=120
            or not isinstance(basis,str) or not basis.strip()):raise ValueError('PLAN_VALIDITY_INVALID')
    if 'plan_validity_s' in c and not c.get('plan_validity_basis'):raise ValueError('PLAN_VALIDITY_BASIS_REQUIRED')
    return dict(seconds=float(value),basis=basis,clock='HOST_MONOTONIC_FROZEN_EXPOSURE_RECEIPT')


def observation_mode(c):
    """observation_mode (user decision 2026-11-25, default unchanged).

    OPERATOR_BUTTON (absent): the operator's observe button freezes q_start and
    one RGB-D, then detection, segmentation, geometry and scene run in order.
    CONTINUOUS_STANDING: from start-up the continuous detection/segmentation
    loop itself takes frames that pass the identical stationary/pairing gate
    (perception.FreezeGate), and keeps one immutable standing observation
    (q_start, frame, masks, boxes, scene). It is rebuilt only when missing,
    after a session change, when a joint leaves q_start by more than the
    existing 0.02 deg stationary range, or after ``refresh_s``. Planning binds
    the standing observation and only then writes its records. It pauses while
    a task is active, a load may be held, a stop is unconfirmed, or a failed or
    cancelled cycle still offers the reset to its q_start.
    """
    mode=c.get('observation_mode','OPERATOR_BUTTON')
    if mode not in ('OPERATOR_BUTTON','CONTINUOUS_STANDING'):raise ValueError('OBSERVATION_MODE_INVALID')
    if mode=='OPERATOR_BUTTON':
        if 'standing_observation' in c:raise ValueError('STANDING_OBSERVATION_REQUIRES_CONTINUOUS_STANDING')
        return dict(mode=mode)
    standing=c.get('standing_observation')
    if not isinstance(standing,dict):raise ValueError('STANDING_OBSERVATION_SETTINGS_REQUIRED')
    refresh=standing.get('refresh_s');basis=standing.get('basis')
    validity=plan_validity(c)['seconds']
    if (type(refresh) not in (int,float) or not math.isfinite(refresh) or not 1<=refresh<validity):
        raise ValueError('STANDING_OBSERVATION_REFRESH_INVALID')
    if not isinstance(basis,str) or not basis.strip():raise ValueError('STANDING_OBSERVATION_BASIS_REQUIRED')
    # after_cycle (user decision Q 2026-12-03, absent = AFTER_COMPLETE, unchanged):
    # RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE lets the unchanged FreezeGate
    # prove rest with joint samples received after the release pressure
    # confirmation (the return's arrival dwell included; the frame itself is
    # still received after that confirmation) and starts the capture at COMPLETE.
    after=standing.get('after_cycle') or dict(mode='AFTER_COMPLETE')
    if not isinstance(after,dict) or after.get('mode') not in AFTER_CYCLE_MODES:
        raise ValueError('STANDING_OBSERVATION_AFTER_CYCLE_INVALID: '+'|'.join(AFTER_CYCLE_MODES))
    if after['mode']!='AFTER_COMPLETE' and not str(after.get('basis','')).strip():raise ValueError('STANDING_OBSERVATION_AFTER_CYCLE_BASIS_REQUIRED')
    # start_rebind (user decision 2026-12-07 "观测起点不要做那么严格的要求 ... 重点不是回到
    # 观测点，重点是尽快开展下一轮观测和规划"; absent = unchanged): LIVE_JOINTS_AT_BIND keeps
    # the standing frame while the joints stay within max_drift_deg of its q_start
    # (0.02-0.5 deg, at most the existing non-waivable start hard cap and arrival
    # tolerance), and at planning a drift beyond 0.02 deg re-binds the task's q_start
    # to the fresh live joints. The frame, q_capture and the camera pose are unchanged
    # (the camera is on link_1; perception uses q_capture). The execute start check
    # (tolerance and hard cap) is unchanged against the re-bound q_start.
    rebind=standing.get('start_rebind')
    if rebind is not None:
        drift=rebind.get('max_drift_deg') if isinstance(rebind,dict) else None
        if (not isinstance(rebind,dict) or rebind.get('mode')!='LIVE_JOINTS_AT_BIND' or type(drift) not in (int,float)
                or not math.isfinite(drift) or not .02<drift<=.5 or not str(rebind.get('basis','')).strip()):
            raise ValueError('STANDING_OBSERVATION_START_REBIND_INVALID: {mode: LIVE_JOINTS_AT_BIND, max_drift_deg 0.02-0.5, basis}')
        rebind=dict(mode='LIVE_JOINTS_AT_BIND',max_drift_deg=float(drift),basis=str(rebind['basis']))
    return dict(mode=mode,refresh_s=float(refresh),basis=basis,
                joint_drift_deg=.02,joint_drift_basis='EXISTING_STATIONARY_RANGE_0_02_DEG',
                after_cycle=dict(mode=after['mode'],basis=after.get('basis')),
                **({} if rebind is None else dict(start_rebind=rebind)))
AFTER_CYCLE_MODES=('AFTER_COMPLETE','RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE')


def scene_build(c):
    """scene_build (user decision 2026-11-25): SEQUENTIAL (absent) or SPLIT_PARALLEL.

    SPLIT_PARALLEL computes the mask-independent part of the site scene (voxel
    free space, base_link points, robot self-ownership of every valid return
    and every voxel at q_capture) in a child process as soon as the frame is
    frozen, while detection and segmentation run; the mask-dependent part then
    reuses those per-pixel/per-voxel results. Same functions, same thresholds.
    """
    mode=c.get('scene_build','SEQUENTIAL')
    if mode not in ('SEQUENTIAL','SPLIT_PARALLEL'):raise ValueError('SCENE_BUILD_INVALID')
    return mode


def execution_lock(c):
    """Hard lock after the 2026-11-14 incident: no motion may be submitted.

    Absent or {"locked": false} = unlocked. Locked needs a basis. Planning and
    preview stay available; stop paths are never affected. Unlocking is an
    explicit configuration change followed by a restart.
    """
    lock=c.get('execution_lock')
    if lock is None:return None
    if not isinstance(lock,dict) or type(lock.get('locked'))!=bool:raise ValueError('EXECUTION_LOCK_INVALID')
    if not lock['locked']:return None
    if not isinstance(lock.get('basis'),str) or not lock['basis'].strip():raise ValueError('EXECUTION_LOCK_BASIS_REQUIRED')
    return dict(locked=True,status='EXECUTION_LOCKED_BY_USER',basis=lock['basis'])


def tool_robot_clearance(c,tool_links=None):
    """Clearance between owned tool solids and non-tool robot links (metres).

    Absent = the source policy's 2.4 mm. Exemptions must name the fixed mount
    link and specific motion-invariant (tool part, link) pairs only.
    """
    t=c.get('tool_robot_clearance')
    if t is None:return None
    if (not isinstance(t,dict) or not isinstance(t.get('clearance_m'),(int,float)) or not math.isfinite(t['clearance_m'])
            or not .0024<=t['clearance_m']<=.1 or not isinstance(t.get('basis'),str) or not t['basis'].strip()):
        raise ValueError('TOOL_ROBOT_CLEARANCE_INVALID: clearance_m 0.0024～0.1 m，并须记录依据')
    links=t.get('exempt_robot_links',[]);pairs=t.get('exempt_pairs',[])
    if not isinstance(links,list) or not all(isinstance(x,str) for x in links) or not isinstance(pairs,list) or \
            not all(isinstance(x,list) and len(x)==2 and all(isinstance(y,str) for y in x) for x in pairs):
        raise ValueError('TOOL_ROBOT_CLEARANCE_EXEMPTIONS_INVALID')
    if tool_links is not None:
        tools=set(tool_links)
        if any(x in tools for x in links) or any(a not in tools or b in tools for a,b in pairs):
            raise ValueError('TOOL_ROBOT_CLEARANCE_EXEMPTIONS_NOT_TOOL_ROBOT')
    return dict(clearance_m=float(t['clearance_m']),exempt_robot_links=sorted(links),exempt_pairs=[list(x) for x in pairs],basis=t['basis'])


def pair_clearance(c):
    """pair_clearance (user decision 2026-11-25, "把要求2.4mm，降低为1.5mm"): the
    required gap of every collision pair (self pairs included) in the physical
    single-carton planning, {clearance_m 0.0005-0.0024, basis}. Absent = the
    source policy's 2.4 mm. The tool/robot reserve and the seal rules are
    separate and unchanged. PYTHON flow only."""
    p=c.get('pair_clearance')
    if p is None:return None
    if (not isinstance(p,dict) or set(p)!={'clearance_m','basis'} or type(p['clearance_m']) not in (int,float)
            or not math.isfinite(p['clearance_m']) or not .0005<=p['clearance_m']<=.0024
            or not isinstance(p['basis'],str) or not p['basis'].strip()):
        raise ValueError('PAIR_CLEARANCE_INVALID: {clearance_m: 0.0005～0.0024 m, basis: 依据}')
    if c.get('planning_module')=='NATIVE':raise ValueError('PAIR_CLEARANCE_PYTHON_FLOW_ONLY')
    return dict(clearance_m=float(p['clearance_m']),basis=p['basis'])


def absent_tool_parts(c,tool_links=None):
    """absent_tool_parts (user decision 2026-11-25, "把吸具零件 part_001从layout中去掉";
    confirmed "实物没有，去掉"): rigid tool solids of the CAD model that the
    field tool does not have, {parts: [ids], basis}. They take part in no
    collision pair (native absent_tool_parts_v1); every other solid is
    unchanged. Cup lips can never be named. PYTHON flow only."""
    a=c.get('absent_tool_parts')
    if a is None:return None
    if (not isinstance(a,dict) or set(a)!={'parts','basis'} or not isinstance(a['parts'],list) or not a['parts']
            or not all(isinstance(x,str) and x.startswith('part_') and '_lip' not in x for x in a['parts'])
            or len(set(a['parts']))!=len(a['parts']) or not isinstance(a['basis'],str) or not a['basis'].strip()):
        raise ValueError('ABSENT_TOOL_PARTS_INVALID: {parts: [吸具刚性零件 id], basis: 依据}')
    if tool_links is not None and not set(a['parts'])<=set(tool_links):raise ValueError('ABSENT_TOOL_PARTS_NOT_TOOL_LINKS')
    if c.get('planning_module')=='NATIVE':raise ValueError('ABSENT_TOOL_PARTS_PYTHON_FLOW_ONLY')
    return dict(parts=list(a['parts']),basis=a['basis'])


WRIST_DEFAULTS=dict(keep_j5_sign=True,j5_min_abs_deg=10.,max_j4_travel_deg=90.,max_j6_travel_deg=180.)


def wrist_branch_limits(c):
    """Wrist-branch limits relative to the frozen q_start, for every sent state.

    Absent = no limit (historical). keep_j5_sign forbids crossing the wrist
    singularity J5=0 (a wrist flip); travel limits bound J4/J6 rotation.
    Explicit max_j4_travel_deg=null or max_j6_travel_deg=null disables only that
    relative travel gate (user decisions 2026-11-18 for J4, 2026-11-21 for J6).
    Official joint bounds are checked independently in native FK/planning.
    """
    w=c.get('wrist_branch_limits')
    if w is None:return None
    if not isinstance(w,dict) or set(w)-set(WRIST_DEFAULTS)-{'basis'}:raise ValueError('WRIST_BRANCH_LIMITS_INVALID')
    out=dict(WRIST_DEFAULTS,**{k:v for k,v in w.items() if k!='basis'})
    if (type(out['keep_j5_sign'])!=bool or not all((k in ('max_j4_travel_deg','max_j6_travel_deg') and out[k] is None) or
            (type(out[k]) in (int,float) and math.isfinite(out[k]) and out[k]>=0)
            for k in ('j5_min_abs_deg','max_j4_travel_deg','max_j6_travel_deg')) or out['j5_min_abs_deg']>60
            or not isinstance(w.get('basis'),str) or not w['basis'].strip()):
        raise ValueError('WRIST_BRANCH_LIMITS_INVALID')
    out['basis']=w['basis'];return out


def wrist_branch_violation(limits,q_start,states):
    """First violation of the wrist limits along states, or None."""
    if not limits:return None
    q0=np.rad2deg(np.asarray(q_start,float));q=np.rad2deg(np.asarray(states,float)).reshape(-1,6)
    if limits['keep_j5_sign']:
        if abs(q0[4])<limits['j5_min_abs_deg']:return dict(reason='Q_START_J5_INSIDE_SINGULAR_BAND',j5_deg=float(q0[4]))
        bad=np.flatnonzero((np.sign(q[:,4])!=np.sign(q0[4]))|(abs(q[:,4])<limits['j5_min_abs_deg']))
        if len(bad):k=int(bad[0]);return dict(reason='J5_WRIST_FLIP_OR_SINGULAR',index=k,j5_deg=float(q[k,4]),j5_start_deg=float(q0[4]),
                                              j5_min_abs_deg=limits['j5_min_abs_deg'])
    for j,key in ((3,'max_j4_travel_deg'),(5,'max_j6_travel_deg')):
        if limits[key] is None:continue
        travel=abs(q[:,j]-q0[j]);k=int(np.argmax(travel))
        if travel[k]>limits[key]:return dict(reason=f'J{j+1}_TRAVEL_EXCEEDED',index=k,travel_deg=float(travel[k]),limit_deg=limits[key])
    return None


# Official ECO65-B joint bounds (rad), as in every prepared package's limits.
OFFICIAL_LOWER_RAD=(-3.106,-3.106,-2.792,-3.106,-3.106,-6.28)
OFFICIAL_UPPER_RAD=(3.106,2.356,2.53,3.106,3.106,6.28)


def observation_start(c):
    """observation_start (user decision 2026-11-25, "你来把机械臂挪到J1 68.7°、
    J2 8.6°、J3 −93.4°、J4 78.3°、J5 95.8°、J6 −8.9°"): the operator-confirmed
    goal of the "移到观测起点" move, {q_deg: six joint angles, basis}. Absent:
    None (no such move). Only a planning goal; never a gate."""
    value=c.get('observation_start')
    if value is None:return None
    q=value.get('q_deg') if isinstance(value,dict) else None
    if (not isinstance(value,dict) or set(value)-{'q_deg','basis'} or not isinstance(q,list) or len(q)!=6
            or any(type(x) not in (int,float) or not math.isfinite(x) for x in q)
            or any(not lo<=math.radians(x)<=hi for x,lo,hi in zip(q,OFFICIAL_LOWER_RAD,OFFICIAL_UPPER_RAD))
            or not str(value.get('basis','')).strip()):
        raise ValueError('OBSERVATION_START_INVALID: {q_deg: 六个关节角（度，官方关节范围内）, basis: 依据}')
    return dict(q_deg=[float(x) for x in q],basis=value['basis'])


def issues(c):
    errors=[]
    from .layered import settings as layered_settings
    try:layered_settings(c)
    except (ValueError, KeyError, TypeError, AttributeError) as exc:errors.append('layered_pick: '+str(exc))
    from .site_layout import registration_limits,load_layout
    try:
        registration_limits(c)
        from .lift_height import reference_config,issues as lift_issues
        if c.get('site_layout') is not None:load_layout(reference_config(c),ROOT)
        errors+=lift_issues(c)
    except (ValueError,KeyError,OSError) as e:errors.append('site_layout: '+str(e))
    age=c.get('scene_max_age_s',300.)
    if type(age) not in (int,float) or not math.isfinite(age) or not 0<age<=300:
        errors.append('scene_max_age_s: INVALID_OR_LOOSER_THAN_300_S')
    if 'scene_max_age_s' in c and (not isinstance(c.get('scene_max_age_basis'),str) or not c['scene_max_age_basis'].strip()):
        errors.append('scene_max_age_s: BASIS_REQUIRED')
    from .holding_capacity import settings as capacity_settings
    try:capacity_settings(c)
    except ValueError as e:errors.append('holding_capacity: '+str(e))
    try:release_policy_evidence(c)
    except ValueError as e:errors.append('release_policy：'+str(e))
    try:pre_execute_visual_recheck(c)
    except ValueError as e:errors.append('pre_execute_visual_recheck：'+str(e))
    try:start_joint_check(c)
    except ValueError as e:errors.append('start_joint_check：'+str(e))
    ll=c.get('layout_lip_contact')
    if ll is not None and (not isinstance(ll,dict) or set(ll)!={'mode','basis'} or ll['mode']!='CUP_LIPS_MAY_TOUCH_SITE_LAYOUT_RECORD_ONLY'
                           or not isinstance(ll['basis'],str) or not ll['basis'].strip()):
        errors.append('layout_lip_contact：LAYOUT_LIP_CONTACT_INVALID {mode: CUP_LIPS_MAY_TOUCH_SITE_LAYOUT_RECORD_ONLY, basis}')
    if ll is not None and c.get('planning_module')=='NATIVE':errors.append('layout_lip_contact：PYTHON_FLOW_ONLY')
    ad=c.get('allowed_pairs_derivation')
    if ad is not None and (not isinstance(ad,dict) or set(ad)!={'mode','basis'} or ad['mode']!='NATIVE_FROM_SPEC'
                           or not isinstance(ad['basis'],str) or not ad['basis'].strip()):
        errors.append('allowed_pairs_derivation：INVALID {mode: NATIVE_FROM_SPEC, basis}')
    if ad is not None and c.get('planning_module')=='NATIVE':errors.append('allowed_pairs_derivation：PYTHON_FLOW_ONLY')
    sr=c.get('approach_search_layout_reserve')
    if sr is not None:
        r=sr.get('reserve_m') if isinstance(sr,dict) else None
        if (not isinstance(sr,dict) or set(sr)!={'mode','reserve_m','basis'} or sr['mode']!='APPROACH_SEARCH_KEEPS_MORE_FROM_SITE_LAYOUT'
                or type(r) not in (int,float) or not 0<r<=.002 or not isinstance(sr['basis'],str) or not sr['basis'].strip()):
            errors.append('approach_search_layout_reserve：INVALID {mode: APPROACH_SEARCH_KEEPS_MORE_FROM_SITE_LAYOUT, reserve_m (0, 0.002], basis}')
        if c.get('planning_module')=='NATIVE':errors.append('approach_search_layout_reserve：PYTHON_FLOW_ONLY')
    from .stacked_mask_split import policy as stacked_split_policy
    try:stacked_split_policy(c.get('geometry'))
    except ValueError as e:errors.append('geometry.stacked_mask_split：'+str(e))
    for name,check in (('plan_validity',plan_validity),('observation_start',observation_start),('observation_mode',observation_mode),('scene_build',scene_build),('execution_lock',execution_lock),('tool_robot_clearance',tool_robot_clearance),('pair_clearance',pair_clearance),('absent_tool_parts',absent_tool_parts),('wrist_branch_limits',wrist_branch_limits)):
        try:check(c)
        except ValueError as e:errors.append(name+'：'+str(e))
    from .posture import settings as posture_settings
    from .geometry import contact_search_settings
    for name,check in (('posture_preference',posture_settings),('contact_search',lambda x:contact_search_settings(x.get('contact_search')))):
        try:check(c)
        except ValueError as e:errors.append(name+'：'+str(e))
    # The C++ composite (planning_module NATIVE) implements neither the J6-null
    # travel gate nor the wrist-down preference term: fail closed instead of
    # letting the native order or wrist filter differ from the Python flow.
    if c.get('planning_module')=='NATIVE':
        w=c.get('wrist_branch_limits') or {}
        if 'max_j6_travel_deg' in w and w['max_j6_travel_deg'] is None:
            errors.append('wrist_branch_limits：max_j6_travel_deg=null 仅 PYTHON 规划流程支持（planning_module=NATIVE 的复合请求未实现）')
        if 'wrist_down_weight' in (c.get('posture_preference') or {}):
            errors.append('posture_preference：wrist_down_weight 仅 PYTHON 规划流程支持（planning_module=NATIVE 的复合请求未实现）')
        if 'single_contact' in (c.get('contact_search') or {}):
            errors.append('contact_search：single_contact 仅 PYTHON 规划流程支持')
        if 'top_contact' in (c.get('contact_search') or {}):
            errors.append('contact_search：top_contact 仅 PYTHON 规划流程支持')
        if 'arm_facing' in (c.get('posture_preference') or {}):
            errors.append('posture_preference：arm_facing 仅 PYTHON 规划流程支持（planning_module=NATIVE 的复合请求未实现）')
        if 'wrist_down_priority' in (c.get('posture_preference') or {}):
            errors.append('posture_preference：wrist_down_priority 仅 PYTHON 规划流程支持（planning_module=NATIVE 的复合请求未实现）')
        if 'tolerance_deg' in (c.get('posture_preference') or {}):
            errors.append('posture_preference：tolerance_deg 仅 PYTHON 规划流程支持（planning_module=NATIVE 的复合请求未实现）')
        if (c.get('posture_preference') or {}).get('wrist_cluster','ANY')!='ANY':
            errors.append('posture_preference：wrist_cluster 仅 PYTHON 规划流程支持（planning_module=NATIVE 的复合请求未实现）')
        if (c.get('posture_preference') or {}).get('wrist_flip','ANY')!='ANY':
            errors.append('posture_preference：wrist_flip 仅 PYTHON 规划流程支持（planning_module=NATIVE 的复合请求未实现）')
        if 'upper_arm_max_from_vertical_deg' in (c.get('posture_preference') or {}):
            errors.append('posture_preference：upper_arm_max_from_vertical_deg 仅 PYTHON 规划流程支持（planning_module=NATIVE 的复合请求未实现）')
    # Start/release separated cycle (user decision 2026-11-22): PYTHON flow only.
    from .cycle_structure import settings as cycle_settings
    try:
        cycle_policy=cycle_settings(c)
        if cycle_policy is not None and c.get('planning_module')=='NATIVE':
            errors.append('cycle_structure：'+cycle_policy['mode']+' 仅 PYTHON 规划流程支持（planning_module=NATIVE 的复合请求未实现）')
        # OBSERVATION_RELEASE_SEPARATE (user decision 2026-12-02): R comes from
        # release_pose (a fixed point, optionally a region), S is the observation start.
        if cycle_policy is not None and cycle_policy['mode']=='OBSERVATION_RELEASE_SEPARATE':
            value=c.get('release_pose')
            if not isinstance(value,dict) or value.get('mode') in (None,'DISABLED') or 'position_xy_m' not in value:
                errors.append('cycle_structure：OBSERVATION_RELEASE_SEPARATE 需要 release_pose（TOOL_DOWN_SAME_POSITION，含 position_xy_m / start_height_m）')
            if cycle_policy.get('return_to')=='OBSERVATION_START_KEEP_J1':
                try:
                    if observation_start(c) is None:errors.append('cycle_structure：return_to OBSERVATION_START_KEEP_J1 需要 observation_start（观测姿态关节角）')
                except ValueError as e:errors.append('observation_start：'+str(e))
    except ValueError as e:errors.append('cycle_structure：'+str(e))
    # configured_release_point_screen / top_grip_screening (user 2026-12-17 "开始改"), top_grip_upper_arm_gate (user
    # 2026-12-17 "顶吸时，关闭大臂门"); absent = unchanged.
    try:
        from .planner import configured_release_screen,top_grip_screening,top_grip_upper_arm_gate
        python_flow=c.get('planning_module','PYTHON')=='PYTHON'
        if top_grip_upper_arm_gate(c) is not None and not python_flow:
            errors.append('top_grip_upper_arm_gate: NEEDS_PLANNING_MODULE_PYTHON（NATIVE 复合请求的姿态门不分顶吸 / 正吸）')
        if configured_release_screen(c) is not None and (
                (c.get('cycle_structure') or {}).get('mode')!='OBSERVATION_RELEASE_SEPARATE' or not python_flow):
            errors.append('configured_release_point_screen: NEEDS_CYCLE_STRUCTURE_OBSERVATION_RELEASE_SEPARATE_AND_PLANNING_MODULE_PYTHON'
                          '（其他结构下该检查会否决候选，不能跳过）')
        if top_grip_screening(c) is not None:
            place=(((c.get('contact_search') or {}).get('top_contact') or {}).get('placement') or {})
            if place.get('max_placements') is None:
                errors.append('top_grip_screening: NEEDS_CONTACT_SEARCH_TOP_CONTACT_PLACEMENT_MAX_PLACEMENTS')
            if c.get('parallel_screening') is not True or not python_flow:
                errors.append('top_grip_screening: NEEDS_PARALLEL_SCREENING_AND_PLANNING_MODULE_PYTHON')
    except ValueError as e:errors.append('top_grip_screening / configured_release_point_screen / top_grip_upper_arm_gate: '+str(e))
    # release_region_point_dispatch (2026-12-18, user 2026-12-17 "开始改…2、3、5" item 5); absent = batches, unchanged.
    try:
        from .planner import release_region_point_dispatch
        if release_region_point_dispatch(c) is not None and c.get('planning_module','PYTHON')!='PYTHON':
            errors.append('release_region_point_dispatch: NEEDS_PLANNING_MODULE_PYTHON')
    except ValueError as e:errors.append('release_region_point_dispatch: '+str(e))
    # continuous_job.batch.preplan_early_end (2026-12-18, user 2026-12-17 "开始改…2、3、5" item 3); absent = unchanged.
    try:
        from .planner import preplan_early_end
        if preplan_early_end(c) is not None:
            if c.get('deadline_ompl_fallback','CAPPED_BY_DEADLINE')!='NOT_STARTED_WHEN_SHORT':
                errors.append('continuous_job.batch.preplan_early_end: NEEDS_DEADLINE_OMPL_FALLBACK_NOT_STARTED_WHEN_SHORT'
                              '（否则后备规划会被截短而不是不启动，"后备启动不了"的时刻不成立）')
            if c.get('planning_module','PYTHON')!='PYTHON':
                errors.append('continuous_job.batch.preplan_early_end: NEEDS_PLANNING_MODULE_PYTHON')
    except ValueError as e:errors.append('continuous_job.batch.preplan_early_end: '+str(e))
    geometry=c.get('geometry',{})
    from .stack_support import policy as stack_policy
    try:stack_policy(geometry)
    except ValueError as e:errors.append('geometry.confirmed_stack_support：'+str(e))
    from .coplanar_seam import policy as seam_policy
    try:seam_policy(geometry)
    except ValueError as e:errors.append('geometry.coplanar_seam_policy: '+str(e))
    from .stereo_shadow import policy as shadow_policy
    try:shadow_policy(geometry)
    except ValueError as e:errors.append('geometry.stereo_shadow_boundary_policy: '+str(e))
    from .rgb_color_boundary import policy as colour_policy
    try:colour_policy(geometry)
    except ValueError as e:errors.append('geometry.rgb_color_boundary_policy: '+str(e))
    from .release_pose import policy as release_pose_policy
    try:
        if release_pose_policy(c) is not None and c.get('planning_module')=='NATIVE':
            errors.append('release_pose：TOOL_DOWN_SAME_POSITION 仅 PYTHON 规划流程支持')
    except ValueError as e:errors.append('release_pose: '+str(e))
    from .planner import loaded_return_policy,detach_outward_clearances
    try:loaded_return_policy(c)
    except ValueError as e:errors.append('loaded_return_collision: '+str(e))
    try:detach_outward_clearances(c)
    except ValueError as e:errors.append('detach_outward_clearance_m: '+str(e))
    from .rest_overlap import policy as rest_overlap_policy
    try:rest_overlap_policy(geometry)
    except ValueError as e:errors.append('geometry.unresolved_rest_overlap_policy: '+str(e))
    from .measured_envelope import max_carton_extent
    try:max_carton_extent(geometry)
    except ValueError as e:errors.append('geometry.max_carton_extent_m: '+str(e))
    lip=c.get('neighbor_lip_contact')
    if lip is not None and (not isinstance(lip,dict) or lip.get('mode') not in ('DISABLED','CUP_LIPS_MAY_TOUCH_NEIGHBOUR_CARTONS')
                            or (lip.get('mode')!='DISABLED' and not str(lip.get('basis','')).strip())):
        errors.append('neighbor_lip_contact: NEIGHBOR_LIP_CONTACT_POLICY_INVALID')
    if isinstance(lip,dict) and 'observed_support_basis' in lip and (lip.get('mode')!='CUP_LIPS_MAY_TOUCH_NEIGHBOUR_CARTONS'
            or not isinstance(lip['observed_support_basis'],str) or not lip['observed_support_basis'].strip()):
        errors.append('neighbor_lip_contact.observed_support_basis：非空依据，且仅在 mode=CUP_LIPS_MAY_TOUCH_NEIGHBOUR_CARTONS 时可用（唇边可碰目标下方实测支撑）')
    if isinstance(lip,dict) and 'cup_body_basis' in lip and (lip.get('mode')!='CUP_LIPS_MAY_TOUCH_NEIGHBOUR_CARTONS'
            or not isinstance(lip['cup_body_basis'],str) or not lip['cup_body_basis'].strip()):
        errors.append('neighbor_lip_contact.cup_body_basis：非空依据，且仅在 mode=CUP_LIPS_MAY_TOUCH_NEIGHBOUR_CARTONS 时可用（整个吸盘体可碰邻箱）')
    if isinstance(lip,dict) and 'cup_body_basis' in lip and c.get('planning_module')=='NATIVE':
        errors.append('neighbor_lip_contact.cup_body_basis 仅 PYTHON 规划流程支持')
    nb=c.get('contact_failure_next_branch')
    if nb is not None and (not isinstance(nb,dict) or nb.get('mode') not in ('DISABLED','NEXT_IK_BRANCH') or set(nb)-{'mode','basis'}
                           or (nb.get('mode')=='NEXT_IK_BRANCH' and not str(nb.get('basis','')).strip())):
        errors.append('contact_failure_next_branch：mode 为 DISABLED 或 NEXT_IK_BRANCH，后者需非空 basis')
    if isinstance(nb,dict) and nb.get('mode')=='NEXT_IK_BRANCH' and c.get('planning_module')=='NATIVE':
        errors.append('contact_failure_next_branch 仅 PYTHON 规划流程支持')
    fb=c.get('front_branch_first')
    if fb is not None and (not isinstance(fb,dict) or fb.get('mode') not in ('DISABLED','PLAN_BLOCKED_FRONT_BRANCH_FIRST') or set(fb)-{'mode','basis'}
                           or (fb.get('mode')=='PLAN_BLOCKED_FRONT_BRANCH_FIRST' and not str(fb.get('basis','')).strip())):
        errors.append('front_branch_first：mode 为 DISABLED 或 PLAN_BLOCKED_FRONT_BRANCH_FIRST，后者需非空 basis')
    if isinstance(fb,dict) and fb.get('mode')=='PLAN_BLOCKED_FRONT_BRANCH_FIRST' and c.get('planning_module')=='NATIVE':
        errors.append('front_branch_first 仅 PYTHON 规划流程支持')
    iw=c.get('ik_winding')
    if iw is not None and (not isinstance(iw,dict) or iw.get('mode') not in ('RAW','NEAREST_TO_REFERENCE') or set(iw)-{'mode','basis'}
                           or (iw.get('mode')=='NEAREST_TO_REFERENCE' and not str(iw.get('basis','')).strip())):
        errors.append('ik_winding：mode 为 RAW 或 NEAREST_TO_REFERENCE，后者需非空 basis')
    if isinstance(iw,dict) and iw.get('mode')=='NEAREST_TO_REFERENCE' and c.get('planning_module')=='NATIVE':
        errors.append('ik_winding 仅 PYTHON 规划流程支持')
    lr=c.get('loaded_return_retry')
    if lr is not None and (not isinstance(lr,dict) or lr.get('mode') not in ('DISABLED','VIA_THEN_OMPL_AFTER_PILZ_SENT_PATH_REJECTED','VIA_THEN_DIRECT_THEN_OMPL')
                           or set(lr)-{'mode','basis'} or (lr.get('mode')!='DISABLED' and not str(lr.get('basis','')).strip())):
        errors.append('loaded_return_retry：mode 为 DISABLED、VIA_THEN_OMPL_AFTER_PILZ_SENT_PATH_REJECTED 或 VIA_THEN_DIRECT_THEN_OMPL，后两者需非空 basis')
    if isinstance(lr,dict) and lr.get('mode') not in (None,'DISABLED') and c.get('planning_module')=='NATIVE':
        errors.append('loaded_return_retry 仅 PYTHON 规划流程支持')
    cv=c.get('loaded_return_centre_via')
    if cv is not None and (not isinstance(cv,dict) or cv.get('mode') not in ('DISABLED','FREE_LANE_CENTRE_THEN_TURN') or set(cv)-{'mode','basis'}
                           or (cv.get('mode')!='DISABLED' and not str(cv.get('basis','')).strip())):
        errors.append('loaded_return_centre_via：mode 为 DISABLED 或 FREE_LANE_CENTRE_THEN_TURN，后者需非空 basis')
    if isinstance(cv,dict) and cv.get('mode')=='FREE_LANE_CENTRE_THEN_TURN' and c.get('planning_module')=='NATIVE':
        errors.append('loaded_return_centre_via 仅 PYTHON 规划流程支持')
    ar=c.get('loaded_return_above_release')
    if ar is not None and (not isinstance(ar,dict) or ar.get('mode') not in ('DISABLED','ABOVE_RELEASE_THEN_DOWN') or set(ar)-{'mode','basis'}
                           or (ar.get('mode')!='DISABLED' and not str(ar.get('basis','')).strip())):
        errors.append('loaded_return_above_release：mode 为 DISABLED 或 ABOVE_RELEASE_THEN_DOWN，后者需非空 basis')
    if isinstance(ar,dict) and ar.get('mode')=='ABOVE_RELEASE_THEN_DOWN' and c.get('planning_module')=='NATIVE':
        errors.append('loaded_return_above_release 仅 PYTHON 规划流程支持')
    from ..coordinates import field_correction_issues
    errors.extend(field_correction_issues(c.get('camera_extrinsics_field_correction')))
    from .memory_guard import issues as memory_guard_issues
    errors.extend(memory_guard_issues(c.get('memory_guard')))
    from .planner import APPROACH_VIA_ATTITUDES,RETURN_VIA_ATTITUDES
    for key,modes in (('approach_via_attitude',APPROACH_VIA_ATTITUDES),('loaded_return_via_attitude',RETURN_VIA_ATTITUDES)):
        v=c.get(key)
        if v is not None and (not isinstance(v,dict) or v.get('mode') not in modes or set(v)-{'mode','basis'}):
            errors.append(f'{key}：mode 为 '+' / '.join(modes)+'（可选 basis）')
    from .via_blend import policy as via_blend_policy
    try:via_blend_policy(c)
    except ValueError as e:errors.append('via_blend: '+str(e))
    asl=c.get('actual_contact_seal')
    if asl is not None and (not isinstance(asl,dict) or asl.get('mode') not in ('REJECT','RECORD_ONLY')
            or (asl.get('mode')=='RECORD_ONLY' and not str(asl.get('basis','')).strip())):
        errors.append('actual_contact_seal：mode 为 REJECT 或 RECORD_ONLY，后者需非空 basis')
    al=c.get('actual_contact_lip_penetration')
    if al is not None and (not isinstance(al,dict) or al.get('mode') not in ('REJECT','RECORD_ONLY') or set(al)-{'mode','basis'}
                           or (al.get('mode')=='RECORD_ONLY' and not str(al.get('basis','')).strip())):
        errors.append('actual_contact_lip_penetration：mode 为 REJECT 或 RECORD_ONLY，后者需非空 basis')
    dn=c.get('detach_failure_next_branch')
    if dn is not None and (not isinstance(dn,dict) or dn.get('mode') not in ('DISABLED','NEXT_IK_BRANCH') or set(dn)-{'mode','basis'}
                           or (dn.get('mode')=='NEXT_IK_BRANCH' and not str(dn.get('basis','')).strip())):
        errors.append('detach_failure_next_branch：mode 为 DISABLED 或 NEXT_IK_BRANCH，后者需非空 basis')
    if isinstance(dn,dict) and dn.get('mode')=='NEXT_IK_BRANCH' and c.get('planning_module')=='NATIVE':
        errors.append('detach_failure_next_branch 仅 PYTHON 规划流程支持')
    rb=c.get('release_branch')
    if rb is not None and (not isinstance(rb,dict) or rb.get('mode') not in ('POSTURE_ORDER','NEAREST_GRASP_BRANCH') or set(rb)-{'mode','basis'}
                           or (rb.get('mode')=='NEAREST_GRASP_BRANCH' and not str(rb.get('basis','')).strip())):
        errors.append('release_branch：mode 为 POSTURE_ORDER 或 NEAREST_GRASP_BRANCH，后者需非空 basis')
    if isinstance(rb,dict) and rb.get('mode')=='NEAREST_GRASP_BRANCH' and c.get('planning_module')=='NATIVE':
        errors.append('release_branch 仅 PYTHON 规划流程支持')
    dp=c.get('detach_profile_policy')
    limit=dp.get('max_normal_from_horizontal_deg',45.) if isinstance(dp,dict) else None
    if dp is not None and (not isinstance(dp,dict) or dp.get('mode') not in ('ALL_PROFILES','FRONT_FACE_STRAIGHT_OUTWARD_ONLY')
                           or set(dp)-{'mode','basis','max_normal_from_horizontal_deg'}
                           or (dp.get('mode')!='ALL_PROFILES' and not str(dp.get('basis','')).strip())
                           or type(limit) not in (int,float) or not 5<=limit<=85):
        errors.append('detach_profile_policy：mode 为 ALL_PROFILES 或 FRONT_FACE_STRAIGHT_OUTWARD_ONLY（后者需非空 basis），'
                      'max_normal_from_horizontal_deg 在 5..85')
    if isinstance(dp,dict) and dp.get('mode')=='FRONT_FACE_STRAIGHT_OUTWARD_ONLY' and c.get('planning_module')=='NATIVE':
        errors.append('detach_profile_policy 仅 PYTHON 规划流程支持')
    av=c.get('approach_via_point')
    if av is not None and (not isinstance(av,dict) or av.get('mode') not in ('DISABLED','J1_AND_WRIST_FIRST') or set(av)-{'mode','basis','via_wrist'}
                           or av.get('via_wrist','AT_TARGET') not in ('AT_TARGET','AT_START_FIRST')
                           or (av.get('mode')=='J1_AND_WRIST_FIRST' and not str(av.get('basis','')).strip())):
        errors.append('approach_via_point：mode 为 DISABLED 或 J1_AND_WRIST_FIRST，后者需非空 basis；via_wrist 为 AT_TARGET 或 AT_START_FIRST')
    if isinstance(av,dict) and av.get('mode')=='J1_AND_WRIST_FIRST' and c.get('planning_module')=='NATIVE':
        errors.append('approach_via_point 仅 PYTHON 规划流程支持')
    tc=c.get('target_cup_approach_contact')
    # User decision 2026-11-25 ("吸盘是柔性的，所以只记录，不拒绝"): in the approach
    # stage the connected cups may touch the target envelope; recorded, not rejected.
    if tc is not None and (not isinstance(tc,dict) or set(tc)-{'mode','basis'}
                           or tc.get('mode') not in ('DISABLED','CUPS_MAY_TOUCH_TARGET_DURING_APPROACH_RECORD_ONLY')
                           or (tc.get('mode')!='DISABLED' and not str(tc.get('basis','')).strip())):
        errors.append('target_cup_approach_contact：mode 为 DISABLED 或 CUPS_MAY_TOUCH_TARGET_DURING_APPROACH_RECORD_ONLY，后者需非空 basis')
    if isinstance(tc,dict) and tc.get('mode')=='CUPS_MAY_TOUCH_TARGET_DURING_APPROACH_RECORD_ONLY' and c.get('planning_module')=='NATIVE':
        errors.append('target_cup_approach_contact 仅 PYTHON 规划流程支持')
    ps=c.get('payload_support_contact')
    # User decision 2026-12-07 ("与支撑体的碰撞，只记录，不否决", scope "只限被抓的箱子"): the
    # carried carton may touch its support bodies in loaded stages; recorded, not rejected.
    if ps is not None and (not isinstance(ps,dict) or set(ps)-{'mode','basis'}
                           or ps.get('mode') not in ('DISABLED','PAYLOAD_SUPPORT_CONTACT_RECORD_ONLY')
                           or (ps.get('mode')!='DISABLED' and not str(ps.get('basis','')).strip())):
        errors.append('payload_support_contact：mode 为 DISABLED 或 PAYLOAD_SUPPORT_CONTACT_RECORD_ONLY，后者需非空 basis')
    if isinstance(ps,dict) and ps.get('mode')=='PAYLOAD_SUPPORT_CONTACT_RECORD_ONLY' and c.get('planning_module')=='NATIVE':
        errors.append('payload_support_contact 仅 PYTHON 规划流程支持')
    # User decision 2026-12-10 ("脱垛段允许被抓箱与其临箱接触"): in the detach the carried carton may touch its
    # neighbouring cartons; recorded, not rejected (payload_neighbour.py).
    # detach_side_step (user decision 2026-12-10 "按这个做"): side step away from the wall, then the outward pull.
    ds=c.get('detach_side_step')
    if ds is not None:
        from .side_detach import issues as side_issues
        issue=side_issues(ds)
        if issue:errors.append('detach_side_step：'+issue)
        elif isinstance(ds,dict) and ds.get('mode')!='DISABLED':
            cs=c.get('cycle_structure') or {}
            if c.get('planning_module')=='NATIVE':errors.append('detach_side_step 仅 PYTHON 规划流程支持')
            if cs.get('mode')!='OBSERVATION_RELEASE_SEPARATE' or cs.get('loaded_motion')!='DETACH_TRANSFER_ONE_SEGMENT':
                errors.append('detach_side_step 需要 cycle_structure OBSERVATION_RELEASE_SEPARATE 与 loaded_motion DETACH_TRANSFER_ONE_SEGMENT')
    from .payload_neighbour import issues as payload_neighbour_issues,MODES as PAYLOAD_NEIGHBOUR_MODES
    pn=c.get('payload_neighbour_contact')
    errors.extend(payload_neighbour_issues(pn))
    if isinstance(pn,dict) and pn.get('mode') in PAYLOAD_NEIGHBOUR_MODES and c.get('planning_module')=='NATIVE':
        errors.append('payload_neighbour_contact 仅 PYTHON 规划流程支持')
    ob=c.get('own_support_binding')
    # User decision 2026-12-08 ("'任何物体只要顶面贴着箱底（0.4 mm 以内）就算支撑'，这个条件是不合理的"):
    # only bound supports and measured support surfaces near the target are its own supports.
    if ob is not None and (not isinstance(ob,dict) or set(ob)-{'mode','basis'}
                           or ob.get('mode') not in ('ANY_OBJECT_TOP_AT_BOTTOM','BOUND_SUPPORTS_ONLY')
                           or (ob.get('mode')=='BOUND_SUPPORTS_ONLY' and not str(ob.get('basis','')).strip())):
        errors.append('own_support_binding：mode 为 ANY_OBJECT_TOP_AT_BOTTOM 或 BOUND_SUPPORTS_ONLY，后者需非空 basis')
    if isinstance(ob,dict) and ob.get('mode')=='BOUND_SUPPORTS_ONLY' and c.get('planning_module')=='NATIVE':
        errors.append('own_support_binding 仅 PYTHON 规划流程支持')
    mc=c.get('mast_contact')
    # User decision 2026-11-25 ("所有与视觉桅杆的碰撞都只记录，不否决"; asked about a
    # depth bound, chose "全部只记录，不设上限"): every moving robot link, the tool
    # and the carried carton may touch the vision mast; recorded, not rejected.
    if mc is not None and (not isinstance(mc,dict) or set(mc)-{'mode','basis'}
                           or mc.get('mode') not in ('DISABLED','ROBOT_MAST_CONTACT_RECORD_ONLY')
                           or (mc.get('mode')!='DISABLED' and not str(mc.get('basis','')).strip())):
        errors.append('mast_contact：mode 为 DISABLED 或 ROBOT_MAST_CONTACT_RECORD_ONLY，后者需非空 basis')
    if isinstance(mc,dict) and mc.get('mode')=='ROBOT_MAST_CONTACT_RECORD_ONLY' and c.get('planning_module')=='NATIVE':
        errors.append('mast_contact 仅 PYTHON 规划流程支持')
    try:
        from .runtime import live_inference_paused,rejected_contact_after_plan_ready,rejected_contact_writer
        live_inference_paused(c)
        rejected_contact_after_plan_ready(c)
        rejected_contact_writer(c)
    except ValueError as e:errors.append('live_inference_during_cycle / rejected_contact_evidence: '+str(e))
    if 'reuse_encoded_frame' in (c.get('detector') or {}) and type(c['detector']['reuse_encoded_frame']) is not bool:
        errors.append('detector.reuse_encoded_frame: true|false')
    if 'single_round_trip' in (c.get('detector') or {}):
        if type(c['detector']['single_round_trip']) is not bool:
            errors.append('detector.single_round_trip: true|false')
        elif c['detector']['single_round_trip'] and c['detector'].get('backend') != 'remote_ssh':
            errors.append('detector.single_round_trip 只用于 backend=remote_ssh')
    try:
        from .planner import fast_planning
        if fast_planning(c) is not None and c.get('planning_module')=='NATIVE':errors.append('fast_planning 仅 PYTHON 规划流程支持')
    except ValueError as e:errors.append('fast_planning: '+str(e))
    # detach_pull_extent (task 2026-12-07 support_front_pull section 2, absent = the largest extent).
    try:
        from .planner import detach_pull_extent
        if detach_pull_extent(c)!='LARGEST_EXTENT' and c.get('planning_module')=='NATIVE':errors.append('detach_pull_extent 仅 PYTHON 规划流程支持')
    except ValueError as e:errors.append('detach_pull_extent: '+str(e))
    # detach_transfer_early_turn (user request 2026-12-13, offline what-if, absent = off).
    try:
        from .planner import detach_transfer_early_turn,detach_pull_extent as _pull_mode
        if detach_transfer_early_turn(c) is not None:
            if c.get('planning_module')=='NATIVE':errors.append('detach_transfer_early_turn 仅 PYTHON 规划流程支持')
            cs=c.get('cycle_structure') or {}
            if cs.get('mode')!='OBSERVATION_RELEASE_SEPARATE' or cs.get('loaded_motion')!='DETACH_TRANSFER_ONE_SEGMENT':
                errors.append('detach_transfer_early_turn 需要 cycle_structure OBSERVATION_RELEASE_SEPARATE + loaded_motion DETACH_TRANSFER_ONE_SEGMENT')
            if _pull_mode(c)!='ALONG_PULL_DIRECTION':errors.append('detach_transfer_early_turn 需要 detach_pull_extent ALONG_PULL_DIRECTION')
    except ValueError as e:errors.append('detach_transfer_early_turn: '+str(e))
    # grip_face_policy (user request 2026-12-13 "顶3、中2、下3这8箱", absent = the face box recovery bound).
    if c.get('grip_face_policy') is not None:
        try:
            from .top_grip import grip_face_settings
            grip_face_settings(c['grip_face_policy'])
            if not (c.get('contact_search') or {}).get('top_contact'):errors.append('grip_face_policy 需要 contact_search.top_contact')
            if c.get('planning_module')=='NATIVE':errors.append('grip_face_policy 仅 PYTHON 规划流程支持')
        except ValueError as e:errors.append('grip_face_policy: '+str(e))
    # detach_end_precheck (task 2026-12-03 step 5f, absent = off).
    try:
        from .planner import detach_end_precheck
        if detach_end_precheck(c) is not None and c.get('planning_module')=='NATIVE':errors.append('detach_end_precheck 仅 PYTHON 规划流程支持')
    except ValueError as e:errors.append('detach_end_precheck: '+str(e))
    # C++ planning kernels for the PYTHON flow (task 2026-12-03 step 5e, user decision 2026-12-05).
    from .native_kernels import validate as native_kernels_validate
    errors.extend(native_kernels_validate(c))
    from .native_kernels import SWITCHES as native_kernel_switches
    for k in native_kernel_switches:
        if c.get('planning_module')=='NATIVE' and c.get(k,'PYTHON')!='PYTHON':errors.append(f'{k} 仅 PYTHON 规划流程支持')
    # multi_target_planning (task 2026-12-03 step 5c, user decision 2026-12-05; absent = off).
    from .multi_target import validate as multi_target_validate
    errors.extend(multi_target_validate(c))
    # job_cache (task 2026-12-03 step 5d, user decision P; absent = off).
    try:
        from .job_cache import policy as job_cache_policy
        if job_cache_policy(c) is not None and c.get('planning_module')=='NATIVE':errors.append('job_cache 仅 PYTHON 规划流程支持')
    except ValueError as e:errors.append('job_cache: '+str(e))
    # preplan_pool_handback (round 2 2.4; absent = off).
    try:
        from .lifecycle import pool_handback_wait
        pool_handback_wait(c)
    except ValueError as e:errors.append('preplan_pool_handback: '+str(e))
    # box_recovery_processes (round 2 3.2; absent = serial).
    try:
        from .box_recovery_pool import settings as box_recovery_processes
        box_recovery_processes(c)
    except ValueError as e:errors.append('box_recovery_processes: '+str(e))
    # Offline-only switches (round 3 section 7, 2026-12-06): a field variant (any configuration with
    # field_variant_basis) always refuses them; an offline configuration says so explicitly with
    # offline_configuration {basis} (the earlier test for the word OFFLINE in field_variant_basis is gone).
    offline=c.get('offline_configuration')
    if offline is not None and (not isinstance(offline,dict) or set(offline)-{'basis'} or not str(offline.get('basis','')).strip()):
        errors.append('offline_configuration: {basis} with a non-empty basis')
    def offline_only(name,code):
        if c.get('field_variant_basis'):errors.append(f'{name}: {code}_NOT_FOR_A_FIELD_VARIANT')
        elif not isinstance(offline,dict):errors.append(f'{name}: {code}_NEEDS_OFFLINE_CONFIGURATION_MARK')
    # deterministic_search (round 2 3.4; test and equivalence runs only, never in a field variant).
    try:
        from .planner import deterministic_search
        if deterministic_search(c):offline_only('deterministic_search','TEST_ONLY')
    except ValueError as e:errors.append('deterministic_search: '+str(e))
    # detach_profile_switch (round 3 6.1; a report only, never in a field variant).
    try:
        from .planner import detach_profile_switch
        if detach_profile_switch(c) is not None:
            offline_only('detach_profile_switch','REPORT_ONLY')
            # 2026-12-07 (peer session on the 20261208 variant): the switch ends a profile and hands over to the next
            # straight one; with one configured clearance (e.g. [0.06]) there is none, so ending it fails the candidate.
            if c.get('detach_outward_clearance_m') is not None and len(detach_outward_clearances(c))==1:
                errors.append('detach_profile_switch: DETACH_PROFILE_SWITCH_NEEDS_A_FURTHER_STRAIGHT_PROFILE')
    except ValueError as e:errors.append('detach_profile_switch: '+str(e))
    # release_region_warm_start (round 2 3.5; a measurement only, never in a field variant).
    try:
        from .planner import release_region_warm_start
        if release_region_warm_start(c):offline_only('release_region_warm_start','MEASUREMENT_ONLY')
    except ValueError as e:errors.append('release_region_warm_start: '+str(e))
    # concurrent_native_checks (round 2 section 4 step 1, decision D8; absent = OFF).
    try:
        from .planner import concurrent_native_checks
        concurrent_native_checks(c)
    except ValueError as e:errors.append('concurrent_native_checks: '+str(e))
    # candidate_loop_implementation (round 2 section 4 step 1; absent = PYTHON).
    try:
        from .planner import candidate_loop_parts
        candidate_loop_parts(c)
    except ValueError as e:errors.append('candidate_loop_implementation: '+str(e))
    # release_region_screen_order (round 2 3.3; absent = ENDPOINT_FIRST).
    try:
        from .planner import release_region_screen_order
        release_region_screen_order(c)
    except ValueError as e:errors.append('release_region_screen_order: '+str(e))
    # transfer_line_coarse_check, target_time_share (2026-12-16 third layer; absent = off).
    try:
        from .planner import transfer_line_coarse_check,concurrent_native_checks,candidate_loop_parts as _parts
        if transfer_line_coarse_check(c) is not None:
            if c.get('planning_module')=='NATIVE':errors.append('transfer_line_coarse_check 仅 PYTHON 规划流程支持')
            if concurrent_native_checks(c)=='REGION_POINT_AND_DETACH_END' or 'REGION_POINT' in _parts(c):
                errors.append('transfer_line_coarse_check 不能与 concurrent_native_checks REGION_POINT_AND_DETACH_END 或 candidate_loop_implementation REGION_POINT 同时启用')
    except ValueError as e:errors.append('transfer_line_coarse_check: '+str(e))
    try:
        from .planner import target_time_share,fast_planning as _fast
        if target_time_share(c) is not None:
            if c.get('planning_module')=='NATIVE':errors.append('target_time_share 仅 PYTHON 规划流程支持')
            if c.get('planning_deadline_s') is None:errors.append('target_time_share 需要 planning_deadline_s')
            if _fast(c) is not None or c.get('multi_target_planning') is not None and (c['multi_target_planning'] or {}).get('mode')!='OFF':
                errors.append('target_time_share 不能与 fast_planning 或 multi_target_planning 同时启用')
    except ValueError as e:errors.append('target_time_share: '+str(e))
    # plan_digest_implementation (round 2 3.1; absent = REFERENCE).
    if c.get('plan_digest_implementation',None) not in (None,'REFERENCE','OPTIMIZED'):
        errors.append('plan_digest_implementation: PLAN_DIGEST_IMPLEMENTATION_INVALID: REFERENCE|OPTIMIZED')
    # detach_outward_rise (round 2 2.7, user decision D5 5.7; absent = WORLD_Z, unchanged).
    try:
        from .planner import detach_outward_rise
        detach_outward_rise(c)
    except ValueError as e:errors.append('detach_outward_rise: '+str(e))
    # Round 2 (2.6): a switched-on C++ library must load with the right interface version now.
    try:
        from .native_kernels import needed_libraries,startup_check
        if needed_libraries(c):startup_check(c)
    except (ValueError,RuntimeError) as e:errors.append(str(e))
    # batch_preplan_process (user decision 2026-12-05 "改成独立进程规划"; absent = in-process).
    try:
        from .plan_process import policy as plan_process_policy,sweep_policy
        plan_process_policy(c);sweep_policy(c)
    except ValueError as e:errors.append('batch_preplan_process / batch_recheck_sweep: '+str(e))
    # record_only_audits (user decision M 2026-12-03, absent = INLINE).
    try:
        from .planner import record_audits_after_plan_ready
        record_audits_after_plan_ready(c)
    except ValueError as e:errors.append('record_only_audits: '+str(e))
    # box_recovery_early_reject / box_recovery_implementation (round 3 5.2 / 5.3; absent = unchanged).
    try:
        from .box_recovery_options import options as box_options
        box_options(c)
        from .box_recovery_pool import transport as box_transport
        box_transport(c)
        from .box_recovery_options import native as box_native
        if box_native(c):
            # NATIVE_LIBRARY (round 4 task 2.2): the library of the configured prefix, loaded and self-tested now.
            from .perception_native import load as load_perception
            try:load_perception()
            except RuntimeError as error:raise ValueError(str(error)) from error
    except ValueError as e:errors.append('box_recovery: '+str(e))
    # scene_build_implementation (round 3 task 5.5; absent = PYTHON).
    try:
        from .site_scene import scene_build_implementation
        scene_build_implementation(c)
    except ValueError as e:errors.append('scene_build_implementation: '+str(e))
    # binding_track_reuse (round 4 task 3.3; absent = off).
    try:
        from .planner import binding_track_reuse
        binding_track_reuse(c)
    except ValueError as e:errors.append('binding_track_reuse: '+str(e))
    # candidate_generation_implementation (round 4 task 3.3; absent = PYTHON).
    try:
        from .geometry import candidate_generation_setting
        candidate_generation_setting(c)
    except ValueError as e:errors.append('candidate_generation_implementation: '+str(e))
    # cpu_affinity (round 3 task 4.2; absent = unchanged).
    try:
        from .cpu_roles import policy as cpu_policy
        cpu_policy(c)
    except ValueError as e:errors.append('cpu_affinity: '+str(e))
    # ui_gc (round 3 task 3.2; absent = unchanged).
    try:
        from .ui_gc import policy as ui_gc_policy
        ui_gc_policy(c)
    except ValueError as e:errors.append('ui_gc: '+str(e))
    from .upkeep import policy as upkeep_policy
    try:upkeep_policy(c)
    except ValueError as e:errors.append('resident_upkeep: '+str(e))
    from .passive_cups import policy as passive_cup_policy
    try:passive_cup_policy(c)
    except ValueError as e:errors.append('passive_cup_neighbour: '+str(e))
    from .cycle import dry_run_policy
    try:dry_run_policy(c)
    except ValueError as e:errors.append('dry_run_no_vacuum: '+str(e))
    from .payload_clearance import policy as payload_layout_policy
    try:payload_layout_policy(c)
    except ValueError as e:errors.append('loaded_payload_layout_clearance: '+str(e))
    from .cycle import grip_failure_policy
    try:grip_failure_policy(c)
    except ValueError as e:errors.append('grip_failure_policy: '+str(e))
    from .debug_obstacles import policy as debug_obstacles_policy
    try:debug_obstacles_policy(c)
    except ValueError as e:errors.append('debug_near_target_obstacles: '+str(e))
    from .measured_envelope import single_face_policy,continuation_policy,missing_boundary_policy,common_edge_policy,image_border_policy,side_cut_policy
    from .geometry import adjacent_face_edge_policy,clipped_side_consistency_policy,nonperpendicular_faces_policy
    from .non_interpenetration import policy as ni_policy
    from .stack_support import resting_policy,support_front_policy
    from .site_scene import own_mask_claim_policy
    from .adjacent_contact import policy as adjacent_policy
    from .edge_mixed_pixels import policy as mixed_policy
    from .far_edge_length import length_policy as far_edge_length_policy,seam_cut_policy as type_seam_policy,lone_top_policy
    for name,check in (('single_face_depth_policy',single_face_policy),('coplanar_continuation_policy',continuation_policy),
                       ('non_interpenetration_policy',ni_policy),('resting_contact_policy',resting_policy),
                       ('own_mask_claim_policy',own_mask_claim_policy),('adjacent_contact_policy',adjacent_policy),
                       ('edge_mixed_pixel_policy',mixed_policy),('missing_boundary_policy',missing_boundary_policy),('face_common_edge_policy',common_edge_policy),('adjacent_face_edge_policy',adjacent_face_edge_policy),('clipped_side_consistency',clipped_side_consistency_policy),('nonperpendicular_faces_policy',nonperpendicular_faces_policy),('image_border_policy',image_border_policy),('side_beyond_type_thickness_policy',side_cut_policy),
                       ('far_edge_length_policy',far_edge_length_policy),('type_height_from_seam_policy',type_seam_policy),('lone_top_type_height_policy',lone_top_policy),
                       ('support_front_policy',support_front_policy)):
        try:check(geometry)
        except ValueError as e:errors.append(f'geometry.{name}: '+str(e))
    # Task 2026-12-07 support_front_pull (user decisions 2026-12-07): support_front_policy,
    # missing_boundary_policy.thickness_check and detach_pull_extent are PYTHON planning flow only.
    if c.get('planning_module')=='NATIVE':
        try:
            if support_front_policy(geometry) is not None:errors.append('geometry.support_front_policy 仅 PYTHON 规划流程支持')
        except ValueError:pass
        try:
            if (missing_boundary_policy(geometry) or {}).get('thickness_check') is not None:
                errors.append('geometry.missing_boundary_policy.thickness_check 仅 PYTHON 规划流程支持')
        except ValueError:pass
    from .size_policy import size_policy
    try:policy=size_policy(geometry)
    except ValueError as e:errors.append('geometry.size_policy：'+str(e));policy=None
    prior=geometry.get('prior_size_m')
    if policy=='CONFIGURED_SINGLE_TYPE' and (not isinstance(prior,list) or len(prior)!=3 or
            any(not isinstance(x,(int,float)) or not math.isfinite(x) or not .005<x<=2 for x in prior)):
        errors.append('geometry.prior_size_m：明确的现场箱型尺寸先验，单位 m')
    # The prior bounds hidden thickness in the collision envelope, so its
    # source must be recorded explicitly (tape measurement or RGB-D task id).
    basis=geometry.get('prior_measurement_basis')
    if policy=='CONFIGURED_SINGLE_TYPE' and (not isinstance(basis,str) or not basis.strip()):
        errors.append('geometry.prior_measurement_basis：填写箱型尺寸来源（卷尺实测或 RGB-D 实测任务编号）')
    tol=geometry.get('dimension_tolerance_m')
    if policy=='CONFIGURED_SINGLE_TYPE' and (not isinstance(tol,(int,float)) or not math.isfinite(tol) or not 0<=tol<=.03):
        errors.append('geometry.dimension_tolerance_m：尺寸先验误差界，0 至 0.03 m')
    detector=c.get('detector',{});backend=detector.get('backend','local')
    if backend=='remote_ssh':
        from .remote_detector import remote_config_issues
        errors += remote_config_issues(detector.get('remote'))
    elif backend!='local':errors.append('detector.backend：local 或 remote_ssh')
    if not c.get('camera_extrinsics'):errors.append('camera_extrinsics：现场 link_1 外参路径')
    elif 'training_extrinsics.example' in str(c['camera_extrinsics']):errors.append('训练外参示例不能用于实机任务')
    # camera.model (user 2026-12-14 Gemini 335L; absent = the D435i, no issue added).
    from .camera_model import issues as camera_model_issues
    errors.extend(camera_model_issues(c))
    mass=c.get('carton_mass_kg')
    if not isinstance(mass,(int,float)) or not math.isfinite(mass) or not 0<mass<=3.5:
        errors.append('carton_mass_kg：本次箱子质量，0 < kg ≤ 3.5')
    if not c.get('controller_loaded_payload_basis'):errors.append('controller_loaded_payload_basis：现场带载控制器设定依据')
    payload=c.get('controller_payload_kg')
    if (not isinstance(payload,(int,float)) or not math.isfinite(payload) or
            not isinstance(mass,(int,float)) or not math.isfinite(mass) or
            abs(payload-(1.5+mass))>1e-9 or payload>5):
        errors.append('controller_payload_kg：本轮带载设定须明确等于 1.5 kg 吸具 + 箱子质量，且不超过 5 kg')
    scale=c.get('time_scale')
    if not isinstance(scale,(int,float)) or not math.isfinite(scale) or not 1<=scale<=100:
        errors.append('time_scale：时间放大倍数，1 至 100；发送周期保持 5 ms')
    workers=c.get('native_check_workers',0)
    if type(workers)!=int or not 0<=workers<=12:
        errors.append('native_check_workers：并行检查发送路径的额外原生进程数，0 至 12（0 为不并行）')
    lanes=c.get('parallel_candidate_lanes',1)
    if type(lanes)!=int or not 1<=lanes<=13:
        errors.append('parallel_candidate_lanes：同时规划的候选数（每个占一个原生进程），1 至 13（1 为逐个规划）')
    solver=c.get('native_solver_budget_s',25.)
    if type(solver) not in (int,float) or not math.isfinite(solver) or not 0<solver<=100:
        errors.append('native_solver_budget_s：单次原生路径搜索预算（秒），0 < s ≤ 100；仍受统一规划截止时间约束')
    # Optional OMPL-only search budget (user decision 2026-11-21): the Pilz request
    # keeps native_solver_budget_s; only the OMPL fallback after a failed direct
    # plan uses this. A search setting, not a motion or monitor threshold.
    if 'native_ompl_budget_s' in c:
        ompl=c['native_ompl_budget_s']
        if type(ompl) not in (int,float) or not math.isfinite(ompl) or not 0<ompl<=100:
            errors.append('native_ompl_budget_s：OMPL 避让搜索预算（秒），0 < s ≤ 100；仍受统一规划截止时间约束')
        if not isinstance(c.get('native_ompl_budget_basis'),str) or not c['native_ompl_budget_basis'].strip():
            errors.append('native_ompl_budget_basis：设置 native_ompl_budget_s 时必须写明依据')
        if c.get('planning_module')=='NATIVE':
            errors.append('native_ompl_budget_s：仅 PYTHON 规划流程支持（planning_module=NATIVE 的复合请求未实现）')
    # planning_early_stop (offline option 2026-12-22; absent = unchanged).
    from . import planning_early_stop
    try:early=planning_early_stop.policy(c)
    except ValueError as e:errors.append('planning_early_stop: '+str(e))
    else:
        if early is not None and c.get('planning_module')=='NATIVE':errors.append('planning_early_stop：仅 PYTHON 规划流程支持')
    # Optional: absent keeps the per-request budgets; present sets one absolute
    # planning deadline from prepare_plan entry, and expiry is budget exhaustion.
    deadline=c.get('planning_deadline_s')
    if deadline is not None and (isinstance(deadline,bool) or not isinstance(deadline,(int,float))
                                 or not math.isfinite(deadline) or not 0<deadline<=3600):
        errors.append('planning_deadline_s：可选的统一规划截止时间（秒），0 < s ≤ 3600；不填则保持各请求原有预算')
    # Step-4 mechanism switches: optional booleans, absent or false keeps the current behaviour.
    for key in STEP4_SWITCHES:
        if key in c and type(c[key]) is not bool:
            errors.append(f'{key}：可选开关，true 或 false（缺省 false，保持现行为）')
    if c.get('collision_check_mode','EXACT') not in ('EXACT','TWO_LEVEL'):
        errors.append('collision_check_mode：EXACT（缺省）或 TWO_LEVEL（保守代理只证明通过，其余仍由精确检查决定）')
    if c.get('planning_module','PYTHON') not in ('PYTHON','NATIVE'):
        errors.append('planning_module：PYTHON（缺省）或 NATIVE（复合原生请求、worker 内 prepare、二进制帧；结论由原 Python 流程回放给出）')
    # 2026-11-22 latency options (PYTHON flow only; absent keeps the current behaviour).
    if c.get('sent_path_probe','SENT_GRID') not in ('SENT_GRID','GEOMETRIC'):
        errors.append('sent_path_probe：SENT_GRID（缺省，含每个 5 ms 发送点）或 GEOMETRIC（按节点区间解析速度上界取检查点，相邻检查状态任一物体对位移仍 ≤ 1 mm）')
    for key in ('parallel_screening','concurrent_audits','native_ik_batch','compact_requests','binary_transport'):
        if key in c and type(c[key]) is not bool:errors.append(f'{key}：可选开关，true 或 false（缺省 false）')
    if c.get('solution_path_check','PIPELINE') not in ('PIPELINE','CLEARANCE_PREDICATE'):
        errors.append('solution_path_check：PIPELINE（缺省，MoveIt 管线对规划器返回点做网格相交 + 间隙判据）或 CLEARANCE_PREDICATE（同一批点只做间隙判据；正间隙在包含网格的凸体上已蕴含不相交）')
    lane_clients=c.get('lane_clients',1)
    if type(lane_clients)!=int or not 1<=lane_clients<=3:
        errors.append('lane_clients：每条候选车道使用的原生进程数，1 至 3（缺省 1；>1 时同一候选内互不依赖的段并行规划）')
    if c.get('planning_module')=='NATIVE' and (c.get('sent_path_probe','SENT_GRID')!='SENT_GRID' or c.get('parallel_screening')
                                               or c.get('concurrent_audits') or lane_clients!=1
                                               or c.get('solution_path_check','PIPELINE')!='PIPELINE' or c.get('native_ik_batch')):
        errors.append('sent_path_probe / parallel_screening / concurrent_audits / lane_clients / solution_path_check：仅 PYTHON 规划流程支持（planning_module=NATIVE 未实现）')
    # 2-second planning step 1 (2026-11-22, scheduling only; absent keeps the current behaviour).
    for key in ('pipelined_audits','early_scene_upload','process_geometry_ref','native_lin_ladder','structured_plan_digest','binary_plan_record','early_holding_postcheck','workspace_pair_cache',
                'ordered_parallel_via_screen'):
        if key in c and type(c[key]) is not bool:errors.append(f'{key}：可选开关，true 或 false（缺省 false）')
    # 2026-11-30 latency fixes (identical decisions and records; absent keeps the previous behaviour).
    if 'rejected_contact_check_processes' in c and (type(c['rejected_contact_check_processes']) is not int
                                                    or not 0<=c['rejected_contact_check_processes']<=8):
        errors.append('rejected_contact_check_processes：可选，被拒检测面附带接触候选证据在常驻子进程中并行计算的进程数，0 至 8（0 或缺省：在观测线程内串行）')
    mode=c.get('pipelined_audit_mode','RESERVED_WORKERS')
    if mode not in ('RESERVED_WORKERS','IDLE_SPECULATIVE_WORKERS'):
        errors.append('pipelined_audit_mode：RESERVED_WORKERS（缺省，固定一部分进程只做审计）或 IDLE_SPECULATIVE_WORKERS'
                      '（不划出进程；审计块在非首位候选车道的进程上于请求间隙执行，推测性规划让路）')
    if 'pipelined_audit_mode' in c and not c.get('pipelined_audits'):
        errors.append('pipelined_audit_mode：需要 pipelined_audits')
    if c.get('pipelined_audits') and mode=='IDLE_SPECULATIVE_WORKERS':
        if 'pipelined_audit_workers' in c:
            errors.append('pipelined_audit_workers：IDLE_SPECULATIVE_WORKERS 不保留审计进程，不能同时设置')
        if c.get('planning_module')=='NATIVE':
            errors.append('pipelined_audits：仅 PYTHON 规划流程支持')
    elif c.get('pipelined_audits'):
        reserved=c.get('pipelined_audit_workers')
        if type(reserved)!=int or reserved<1:
            errors.append('pipelined_audit_workers：pipelined_audits 打开时为审计保留的原生进程数（≥ 1，须少于检查进程总数）')
        if c.get('planning_module')=='NATIVE' or int(c.get('parallel_candidate_lanes',1))<1:
            errors.append('pipelined_audits：仅 PYTHON 规划流程支持')
    if c.get('planning_module')=='NATIVE' and (c.get('process_geometry_ref') or c.get('native_lin_ladder') or c.get('workspace_pair_cache')):
        errors.append('process_geometry_ref / native_lin_ladder / workspace_pair_cache：仅 PYTHON 规划流程支持')
    if c.get('planning_module')=='NATIVE' and c.get('structured_plan_digest'):
        errors.append('structured_plan_digest：仅 PYTHON 规划流程支持（NATIVE 使用规范二进制摘要）')
    if c.get('adaptive_constraints','PER_GROUP') not in ('PER_GROUP','PER_BODY'):
        errors.append('adaptive_constraints：PER_GROUP（缺省，按刚体组的间隙下界与最大力臂）或 PER_BODY（近距离物体对 / 实体各用自己的下界与力臂，远处保留组约束）')
    if c.get('adaptive_constraints','PER_GROUP')=='PER_BODY' and (c.get('sent_path_audit') not in ('ADAPTIVE','ADAPTIVE_CONTACT') or c.get('planning_module')=='NATIVE'):
        errors.append('adaptive_constraints：PER_BODY 需要 sent_path_audit=ADAPTIVE 或 ADAPTIVE_CONTACT（PYTHON 规划流程）')
    # User decisions B and E (2026-11-23), PYTHON flow only; absent keeps the current behaviour.
    if 'defer_pilz_solution_check' in c and type(c['defer_pilz_solution_check']) is not bool:
        errors.append('defer_pilz_solution_check：可选开关，true 或 false（缺省 false）')
    if c.get('defer_pilz_solution_check') and c.get('planning_module')=='NATIVE':
        errors.append('defer_pilz_solution_check：仅 PYTHON 规划流程支持（Pilz 返回路点的间隙判据改由必做的发送路径审计检查）')
    if 'pilz_sent_path_ompl_fallback' in c:
        # User decision 2026-11-25 ("加 OMPL 回退"): a Pilz PTP approach whose
        # sent path the audit rejects goes to the unchanged OMPL fallback of
        # the same goal before the next IK branch.
        if type(c['pilz_sent_path_ompl_fallback']) is not bool:
            errors.append('pilz_sent_path_ompl_fallback：可选开关，true 或 false（缺省 false）')
        elif c['pilz_sent_path_ompl_fallback'] and not c.get('defer_pilz_solution_check'):
            errors.append('pilz_sent_path_ompl_fallback：需要 defer_pilz_solution_check=true（否则 Pilz 路点未通过时本来就转 OMPL）')
        if c['pilz_sent_path_ompl_fallback'] and c.get('planning_module')=='NATIVE':
            errors.append('pilz_sent_path_ompl_fallback：仅 PYTHON 规划流程支持')
    if c.get('deadline_ompl_fallback','CAPPED_BY_DEADLINE') not in ('CAPPED_BY_DEADLINE','NOT_STARTED_WHEN_SHORT'):
        errors.append('deadline_ompl_fallback：CAPPED_BY_DEADLINE（缺省，OMPL 回退的预算受统一截止时间截短）或 NOT_STARTED_WHEN_SHORT'
                      '（剩余时间不足 OMPL 预算时不启动回退，该候选记为未搜索，不算不可行）')
    if c.get('deadline_ompl_fallback','CAPPED_BY_DEADLINE')!='CAPPED_BY_DEADLINE' and c.get('planning_module')=='NATIVE':
        errors.append('deadline_ompl_fallback：仅 PYTHON 规划流程支持')
    lin=c.get('lin_time_parametrization')
    if lin is not None:
        # User decision D (2026-11-23): retime Pilz LIN paths along the line; limits are only read.
        if not isinstance(lin,dict) or lin.get('mode') not in ('PILZ_PROFILE','PATH_TOPP') or not str(lin.get('basis','')).strip():
            errors.append('lin_time_parametrization：{mode: PILZ_PROFILE（缺省行为）或 PATH_TOPP（沿直线时间最优参数化，关节与 Pilz 笛卡尔限值不变）, basis: 依据}')
        else:
            f=lin.get('joint_limit_fraction',.95)
            if type(f) not in (int,float) or not .5<=f<=1:
                errors.append('lin_time_parametrization.joint_limit_fraction：0.5 至 1（只能收紧执行关节限值，缺省 0.95）')
        if c.get('planning_module')=='NATIVE':
            errors.append('lin_time_parametrization：仅 PYTHON 规划流程支持')
    # Candidate strategy switches (user decisions 2026-11-25), PYTHON flow only; absent keeps the current behaviour.
    from .candidate_strategy import config_issues as strategy_issues
    errors+=strategy_issues(c)
    # release_side_cache (user decision 2026-12-16; absent = off).
    from .release_side import config_issues as release_side_issues
    errors+=release_side_issues(c)
    from .near_pairs import config_issues as near_pair_issues
    errors+=near_pair_issues(c)
    from .compact_context import config_issues as compact_context_issues
    errors+=compact_context_issues(c)
    twins=c.get('ik_winding_twins')
    if twins is not None:
        # User decision 2026-11-25 ("先去重分支"): IK solutions equal modulo 2*pi on every joint
        # (J6 +-360 deg windings) are one arm configuration; later windings move behind the distinct ones.
        if not isinstance(twins,dict) or twins.get('mode') not in ('KEEP_ORDER','AFTER_DISTINCT_CONFIGURATIONS') or not str(twins.get('basis','')).strip():
            errors.append('ik_winding_twins：{mode: KEEP_ORDER（缺省行为）或 AFTER_DISTINCT_CONFIGURATIONS（各关节模 2π 相同的绕圈孪生解排在全部不同构型之后，不删除）, basis: 依据}')
        if c.get('planning_module')=='NATIVE':
            errors.append('ik_winding_twins：仅 PYTHON 规划流程支持')
    if 'analytic_send_slowdown' in c and type(c['analytic_send_slowdown']) is not bool:
        errors.append('analytic_send_slowdown：可选开关，true 或 false（缺省 false）')
    if c.get('analytic_send_slowdown') and c.get('planning_module')=='NATIVE':
        errors.append('analytic_send_slowdown：仅 PYTHON 规划流程支持（同一放慢倍数搜索，跳过必然越限的倍数）')
    if 'digest_memo' in c and type(c['digest_memo']) is not bool:
        errors.append('digest_memo：可选开关，true 或 false（缺省 false）')
    if c.get('digest_memo') and (not c.get('structured_plan_digest') or c.get('planning_module')=='NATIVE'):
        errors.append('digest_memo：需要 structured_plan_digest（PYTHON 规划流程；只用于签发，检查一律重新读取全部内容）')
    if c.get('adaptive_rule_transforms','FULL_UPDATE') not in ('FULL_UPDATE','LINK_TRANSFORMS_ONLY'):
        errors.append('adaptive_rule_transforms：FULL_UPDATE（缺省）或 LINK_TRANSFORMS_ONLY（自适应审计被跳过的采样点只更新连杆变换再判单箱规则；规则只读连杆变换，结果相同）')
    if c.get('adaptive_rule_transforms','FULL_UPDATE')=='LINK_TRANSFORMS_ONLY' and (c.get('sent_path_audit') not in ('ADAPTIVE','ADAPTIVE_CONTACT') or c.get('planning_module')=='NATIVE'):
        errors.append('adaptive_rule_transforms：LINK_TRANSFORMS_ONLY 需要 sent_path_audit=ADAPTIVE 或 ADAPTIVE_CONTACT（PYTHON 规划流程）')
    if c.get('audit_chunking','SUBSETS') not in ('SUBSETS','WORK_QUEUE'):
        errors.append('audit_chunking：SUBSETS（缺省，每段分一组进程、每进程一块）或 WORK_QUEUE（各段切成更小的连续块排队，空闲进程取下一块；只改调度）')
    if c.get('audit_chunking','SUBSETS')=='WORK_QUEUE' and (not c.get('concurrent_audits') or c.get('planning_module')=='NATIVE'):
        errors.append('audit_chunking：WORK_QUEUE 需要 concurrent_audits（PYTHON 规划流程）')
    if c.get('prepare_implementation','PYTHON') not in ('PYTHON','NATIVE_LIBRARY'):
        errors.append('prepare_implementation：PYTHON（缺省）或 NATIVE_LIBRARY（Python 流程调用 worker 同一份 C++ prepare，libm710_prepare.so）')
    if c.get('prepare_implementation','PYTHON')=='NATIVE_LIBRARY' and (c.get('prepare_processes') or c.get('planning_module')=='NATIVE'):
        errors.append('prepare_implementation：NATIVE_LIBRARY 不与 prepare_processes 同时设置，且仅 PYTHON 规划流程支持')
    # motion_limits (user decision 2026-12-11): the C++ prepare (libm710_prepare, native_prepare.h) still guards every
    # command step at 0.002 rad (0.4 rad/s at 5 ms); faster limits need the Python prepare until a native build follows.
    if c.get('motion_limits') is not None:
        from .motion_limits import settings as _ml_settings, joint_limits_rad as _ml_rad
        try:
            _ml=_ml_settings(c['motion_limits'])
            if max(_ml_rad(_ml)[0])*.005>.002 and (c.get('prepare_implementation','PYTHON')=='NATIVE_LIBRARY' or c.get('planning_module')=='NATIVE'):
                errors.append('motion_limits：超过 0.4 rad/s 时需 prepare_implementation PYTHON、PYTHON 规划流程（C++ prepare 仍按 0.002 rad 步长）')
        except ValueError as e:errors.append('motion_limits：'+str(e))
    if 'prepare_processes' in c and (type(c['prepare_processes']) is not int or not 1<=c['prepare_processes']<=8 or c.get('planning_module')=='NATIVE'):
        errors.append('prepare_processes：可选，发送网格准备（prepare）在常驻子进程中执行的进程数，1 至 8（PYTHON 规划流程；缺省在规划线程内执行）')
    if 'python_switch_interval_s' in c:
        v=c['python_switch_interval_s']
        if type(v) not in (int,float) or not np.isfinite(v) or not 1e-4<=v<=5e-3:
            errors.append('python_switch_interval_s：可选，规划期间的解释器线程切换间隔（秒），1e-4 至 5e-3（缺省不设，保持解释器缺省 5e-3）')
    if c.get('early_scene_upload') and not c.get('scene_handles'):
        errors.append('early_scene_upload：需要 scene_handles')
    if c.get('sent_path_audit')=='ADAPTIVE_CONTACT' and c.get('planning_module')=='NATIVE':
        errors.append('sent_path_audit：ADAPTIVE_CONTACT 仅 PYTHON 规划流程支持（planning_module=NATIVE 未实现）')
    if c.get('sent_path_audit','SAMPLED') not in ('SAMPLED','ADAPTIVE','ADAPTIVE_CONTACT'):
        errors.append('sent_path_audit：SAMPLED（缺省）、ADAPTIVE（只跳过由逐对位移上界证明通过的采样点；接触段和带支撑段始终 SAMPLED）或 ADAPTIVE_CONTACT（接触段和带支撑段也跳过已证明的物体对距离，接触/支撑规则逐点精确计算）')
    topology=c.get('topology',{})
    if topology.get('mode')!='COMMON_GRIPPER_VALVE' or not topology.get('connected_cup_ids') or not topology.get('field_basis'):
        errors.append('topology：总阀下实际连通杯及物理封堵杯列表')
    vacuum=c.get('vacuum',{})
    for k in REQUIRED_VACUUM:
        if vacuum.get(k) is None or vacuum.get(k)=='' or vacuum.get(k)==[]:errors.append('vacuum.'+k)
    if not any(e.startswith('vacuum.') for e in errors):
        try:
            if not -100<vacuum['grip_below_kpa']<=vacuum['hold_below_kpa']<vacuum['release_above_kpa']<=10:raise ValueError()
            for k in ('grip_dwell_s','release_dwell_s','grip_timeout_s','release_timeout_s','max_age_s'):
                if not math.isfinite(vacuum[k]) or vacuum[k]<=0:raise ValueError()
            if vacuum['grip_dwell_s']>=vacuum['grip_timeout_s'] or vacuum['release_dwell_s']>=vacuum['release_timeout_s']:raise ValueError()
            for seq in ('establish_commands','release_commands'):
                if not all(type(x)==int and x in {0x12,0x13,0x51,0x52,0x53,0x54,0x55,0x56} for x in vacuum[seq]):raise ValueError()
        except (ValueError,TypeError):errors.append('真空压力、时间或阀门指令参数非法')
        else:
            # User-approved pressure gate: a file may only tighten these.
            try:
                looser=[k for k in ('grip_dwell_s','release_dwell_s') if vacuum[k]<VACUUM_MIN_DWELL_S]
                looser+=[k for k in ('grip_timeout_s','release_timeout_s') if vacuum[k]>VACUUM_MAX_TIMEOUT_S]
                looser+=['max_age_s'] if vacuum['max_age_s']>VACUUM_MAX_AGE_S else []
            except TypeError:looser=['vacuum']
            if looser:
                errors.append('vacuum：'+'、'.join(looser)+f' 比用户批准值宽松；停留须 ≥ {VACUUM_MIN_DWELL_S:g} s，'
                              f'抓取/释放超时须 ≤ {VACUUM_MAX_TIMEOUT_S:g} s，压力数据年龄须 ≤ {VACUUM_MAX_AGE_S:g} s（只能收紧）')
            # User decision 2026-12-14 "吸盘压力读快一点": the board pushes one heartbeat a second (0.979-1.020 s measured,
            # 48 % under 1.000 s, each then waiting for a third reading); our code cannot raise that rate (it only
            # listens). pressure_heartbeat_rule {mode: TWO_CONSECUTIVE_HEARTBEATS, min_span_s 0.8-0.99, basis}: the
            # pressure rule still needs two fresh qualifying readings, spanning >= min_span_s instead of the dwell.
            rule=vacuum.get('pressure_heartbeat_rule')
            if rule is not None and (not isinstance(rule,dict) or rule.get('mode')!=PRESSURE_HEARTBEAT_MODE or set(rule)-{'mode','min_span_s','basis'}
                                     or type(rule.get('min_span_s')) not in (int,float) or not .8<=rule['min_span_s']<1.
                                     or not str(rule.get('basis','')).strip()):
                errors.append(f'vacuum.pressure_heartbeat_rule：{{mode: {PRESSURE_HEARTBEAT_MODE}, min_span_s 0.8-0.99, basis}}')
            # User decision 2026-12-16: the valve dwell replaces the pressure gate, readings recorded only (vacuum.py).
            from .vacuum import pressure_record_only,debug_removal
            try:
                pressure_record_only(vacuum)
                debug_removal(vacuum)
            except ValueError as e:errors.append('vacuum.pressure_record_only：'+str(e))
    return errors


def load(path, code_defaults=True):
    path=Path(path).resolve();c=json.loads(path.read_text())
    if c.get('schema')!='eco65_physical_single_carton_v1':raise ValueError('EXPLICIT_SINGLE_CARTON_CONFIG_REQUIRED')
    if not c.get('site_scene'):raise ValueError('REAL_SITE_SCENE_REQUIRED_USE_CURRENT_SINGLE_CARTON_CONFIG')
    # User decision 2026-11-25: optimisation switches default ON in code; a
    # value written in the file still wins (optimization_defaults.apply).
    # code_defaults=False reproduces the pre-2026-11-25 defaults (tests that pin
    # the earlier behaviour with fake workers); the field always applies them.
    from .optimization_defaults import apply as apply_code_defaults
    if code_defaults:apply_code_defaults(c)
    else:c['code_defaults']=dict(applied=[],skipped='CODE_DEFAULTS_DISABLED_BY_CALLER')
    c['config_path']=str(path)
    for k in ('execution_config','camera_extrinsics','record_root','site_scene','device_config'):
        if c.get(k):c[k]=str((ROOT/c[k]).resolve())
    for k in ('dino_directory','sam_directory'):c['detector'][k]=str((ROOT/c['detector'][k]).resolve())
    c['execution']=load_execution(c['execution_config'])
    c['execution']['record_root']=c['record_root']
    # memory_guard.lock_execution_memory (user decision 2026-12-09): the execution process locks its memory.
    guard=c.get('memory_guard')
    if isinstance(guard,dict) and guard.get('mode')=='ENABLED' and guard.get('lock_execution_memory') is True:
        c['execution']['memory_lock']=dict(mode='MLOCKALL_ON_FAULT_AND_FILE_MAPPINGS',basis=guard.get('basis'))
    if c.get('device_config') and Path(c['device_config']).is_file():
        device=json.loads(Path(c['device_config']).read_text())
        c['execution']['host']=device.get('robot_host',c['execution']['host'])
        c['execution']['port']=device.get('robot_port',c['execution']['port'])
        c['serial_port']=device.get('serial_port',c['serial_port'])
        c['robot_network']=device.get('robot_network',c.get('robot_network',{}))
        cam=c.setdefault('camera',{})
        if cam.get('model')=='GEMINI_335L':
            # The Gemini serial is bound to its extrinsics (camera_model.issues, user 2026-12-14): the device file
            # (camera_serial '' in the field) only fills an empty one, never replaces the configured serial.
            cam['serial']=cam.get('serial') or device.get('camera_serial','')
        else:cam['serial']=device.get('camera_serial',cam.get('serial',''))
    # Remote GPU host/port/user/key live in a separate ignored local file, so
    # connection details never enter the repository or the robot device config.
    remote_file=c['detector'].get('remote_config')
    if remote_file:
        remote_file=c['detector']['remote_config']=str((ROOT/remote_file).resolve())
        if Path(remote_file).is_file():
            c['detector']['remote']=dict(c['detector'].get('remote') or {},**json.loads(Path(remote_file).read_text()))
    if c.get('site_scene'):
        from .site_scene import load_site
        c['site']=load_site(c['site_scene'])
    # Preserve separate measured tool mass and the user-requested controller setting.
    # A loaded task needs its own explicit basis; an empty-test basis does not qualify.
    # User decision 2026-12-11 "把机械臂运行速度提到正常速度的0.5": motion_limits (planning and send joint limits) and,
    # with it, tracking_lag_allowance for the execution process's tracking monitor (absent = unchanged).
    from .motion_limits import settings as motion_limits_settings
    motion_limits_settings(c.get('motion_limits'))
    from ..controlled.engine import tracking_lag_settings,send_timing_settings
    send_timing=send_timing_settings(c.get('send_timing'))
    if send_timing is not None:c['execution']['send_timing']=send_timing
    lag=tracking_lag_settings(c.get('tracking_lag_allowance'))
    if lag is not None:c['execution']['tracking_lag_allowance']=lag
    # User decision 2026-12-14 "到位规则'0.5°、持续 0.4 s'取消": arrival_rule for the execution process (absent = unchanged).
    from ..controlled.engine import arrival_rule_settings
    arrival=arrival_rule_settings(c.get('arrival_rule'))
    if arrival is not None:c['execution']['arrival_rule']=arrival;c['vacuum']['arrival_rule']=arrival
    # User decision 2026-12-14 (item 3): trajectory_package_record for the execution service (absent = unchanged).
    from ..controlled.service import package_record_settings
    package_record=package_record_settings(c.get('trajectory_package_record'))
    if package_record is not None:c['execution']['trajectory_package_record']=package_record
    # User decision 2026-12-14 (item 2): segment_chain for the cycle (absent = unchanged).
    from ..controlled.engine import segment_chain_settings
    chain=segment_chain_settings(c.get('segment_chain'))
    if chain is not None:c['vacuum']['segment_chain']=chain
    c['execution']['controller_payload_kg']=c.get('controller_payload_kg')
    c['execution']['controller_payload_basis']=c.get('controller_loaded_payload_basis')
    paths=[c['config_path'],c['execution_config'],c['site_scene'],c['camera_extrinsics'],
           c['execution']['installation'],c['execution']['mapping'],c.get('device_config')]
    c['loaded_file_sha256']={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in paths if p and Path(p).is_file()}
    from .pointcloud_artifacts import load_manifest
    artifacts=load_manifest(c['site'])
    if artifacts:c['loaded_file_sha256'][artifacts['path']]=artifacts['sha256']
    # The operator's lift calibration (lift_height, user 2026-12-16): a local file, bound like the others when present.
    from .lift_height import load_calibration
    calibration=load_calibration(c,ROOT)
    if calibration:c['loaded_file_sha256'][calibration]=hashlib.sha256(Path(calibration).read_bytes()).hexdigest()
    return c
