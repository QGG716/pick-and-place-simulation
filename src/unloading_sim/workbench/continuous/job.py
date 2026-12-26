"""Continuous multi-carton job (AGENTS November 16 section 6; user decisions 2026-11-26).

One operator click starts one job. Each round is the unchanged single-carton
cycle of ``single_carton.runtime.TaskManager`` (its own task record, frozen
observation, plan, final audits, pressure gates and stop semantics). The job
only decides when the next round may start, which targets it searches and in
which order, and when the job ends. Nothing is carried from one round to the
next: every round takes a new stationary frozen RGB-D after the previous
release and plans from it.

User decisions of 2026-11-26 (with the request "当前的流程要改造成多箱连续抓放"):
- ``receiver_clearing``: "落箱默认会被自动清空" -> USER_CONFIRMED_SELF_CLEARING;
  ``clearing_time_s`` is the implementer's value pending the user's figure.
- ``plan_validity_s``: "30 s" (frozen exposure receipt to motion start; the
  section 6 default of 5 s is superseded for this entry). User decision
  2026-11-30 "作业也放宽": observation plus planning took 26-39 s on site, so
  plans expired before the execute button; default and cap are now 120 s, the
  single-carton plan validity (2026-11-19), for job rounds and manual preview.
- ``target_order``: "先高后低，同一层里先中间后两边" -> TOP_LAYER_FIRST_CENTRE_OUT.

The job never moves anything by itself: motion starts only through
``TaskManager.execute`` with every check that the single-carton execute button
has. Tests run with fakes; physical acceptance stays NOT_RUN.
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
import uuid
from pathlib import Path

import numpy as np
from ..single_carton.vacuum import debug_removal


RECEIVER_MODES = ('USER_CONFIRMED_SELF_CLEARING', 'OPERATOR_CONFIRM_EACH', 'SENSOR_OBSERVED_CLEAR')
# User decision L 2026-12-03 ("清空等待挪到'下一轮转运段开始前'"), USER_CONFIRMED_SELF_CLEARING only:
# BEFORE_NEXT_ROUND (absent, unchanged) waits between rounds; BEFORE_TRANSFER lets the next
# round observe, plan, approach, contact and detach at once (planned with the previous drop
# envelope) and gates only the transfer at t_release + clearing_time_s (Cycle.transfer_gate).
WAIT_POSITIONS = ('BEFORE_NEXT_ROUND', 'BEFORE_TRANSFER')
ORDER_MODES = ('TOP_LAYER_FIRST_CENTRE_OUT', 'TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT')
MIDDLE_LEFT_RIGHT_BASIS = ('User decision B7 2026-12-03 "每一层的抓放顺序都是先中间，再左侧，最后右侧"; '
                           'B8 left/right "以面向箱堆时的左右手为准"')
DEFAULT_ORDER_BASIS = 'User decision 2026-11-26 "先高后低，同一层里先中间后两边"'
DEFAULT_VALIDITY_BASIS = ('User decision 2026-11-30 "作业也放宽" (was 2026-11-26 "30 s"): continuous job, '
                          'frozen exposure receipt to motion start, at most the single-carton 120 s')
MAX_PLAN_VALIDITY_S = 120.
# A carton is at least 100 mm high on this site (configured prior); half of
# it separates layers and decides "resting on top" (implementer's value).
DEFAULT_LAYER_TOLERANCE_M = 0.05
# Footprint overlap below this is treated as touching, not resting on (implementer's value).
FOOTPRINT_OVERLAP_MIN_M = 0.01
# Hidden extent behind an unresolved face, as the scene's neighbour extrusion (AGENTS 11-19: 0.40 m).
DEFAULT_HIDDEN_EXTENT_M = 0.40
# User 2026-12-18 (scheduled 2026-12-17 "开始改…2、3、5"): target_order.unresolved_top_face {mode, basis} (absent = unchanged).
# An unresolved carton seen by a face whose normal lies within 45 deg of vertical (its top) is counted with that face's own
# footprint: its hidden body is below the face, not beside it, and the horizontal part of a near-vertical normal is fit
# noise (job 75f00297 round 2: normal (0.021, 0.006, 0.9998) extruded the face 0.38 m along -X and 0.12 m along -Y).
# 45 deg (a face nearer horizontal than vertical) is the implementer's value.
UNRESOLVED_TOP_FACE_MODE = 'TOP_FACE_FOOTPRINT_NOT_EXTRUDED_HORIZONTALLY'
UNRESOLVED_TOP_FACE_MAX_FROM_VERTICAL_DEG = 45.0
# User decision 2026-12-07 "先右后左" (two cartons side by side straddle the layer middle and their
# distances to it differ by sub-millimetre noise, field job 11d94875): ``target_order.middle_tie``
# {prefer: RIGHT|LEFT, tolerance_m, basis}; every carton within tolerance_m of the nearest distance
# to the middle line is a tie and the preferred side's nearest one is the middle. Absent = unchanged
# (equal to 0.1 mm: the left one). 0.02 m is the implementer's value pending user review.
MIDDLE_TIE_SIDES = ('RIGHT', 'LEFT')
MIDDLE_TIE_MAX_TOLERANCE_M = 0.05
# User decision 2026-12-10 "若一层只有两箱，那就先左后右" (offline replays of the 12-09 field frames 102f3c75 / 96cc70b2:
# two cartons side by side, the middle tie took the right one first and its loaded transfer to the belt on the left had
# the untaken left carton in the way - with one grasp branch it swept into it, with the other J4 turned ~280 deg and
# lifted the carton into the top cover): ``target_order.two_carton_layer`` {order: LEFT_THEN_RIGHT, basis}. A layer with
# exactly two detected cartons (its height band, measured or not) is taken left first, then right; it supersedes, for
# such a layer, the middle rule and the 2026-12-07 middle tie "先右后左". Layers of one or of three and more cartons are
# unchanged. Absent = unchanged.
TWO_CARTON_LAYER_ORDERS = ('LEFT_THEN_RIGHT',)
# User decision 2026-12-07 "吸附失败的箱子下一轮就跳过，继续下一箱": ``grip_failed_target``
# {mode: SKIP_REST_OF_JOB, match_tolerance_m, basis}. A carton whose grip was not confirmed
# (grip_failure_policy) stays on the stack and is kept as an obstacle, but is not searched again in
# this job; inside a batch the next carton of the same frame is planned again with it in place.
# Absent = unchanged (the batch ends, the next observation may choose it again).
# User decision 2026-12-11 "'本次作业吸附失败过'，这条取消，失败箱子仍然要进下一轮的规划":
# SEARCHED_AGAIN_NEXT_OBSERVATION keeps the batch behaviour (the failed carton stays in place as an
# obstacle and the next carton of the same frame is planned again with it), but a later observation
# searches it again in the normal order. MAX_CONSECUTIVE_GRIP_FAILURES still ends the job.
GRIP_FAILED_TARGET_MODES = ('SKIP_REST_OF_JOB', 'SEARCHED_AGAIN_NEXT_OBSERVATION')
AFTER_GRIP_NEW_LOOK = 'NEW_OBSERVATION'
# A later frame's measured box is the failed carton when its centre lies within this distance of
# the failed carton's measured centre (cartons are >= 100 mm wide; implementer's value).
DEFAULT_GRIP_FAILED_MATCH_M = 0.05

END_REASONS = {
    'OPERATOR_STOP': '操作员停止',
    'CARTON_COUNT_REACHED': '已达到本次作业箱数',
    'NO_TARGET_DETECTED': '未检测到箱子（不代表现场已空）',
    'NO_PLANNABLE_TARGET': '检测到箱子，但没有可完整测量的待抓箱',
    'NO_ELIGIBLE_TARGET': '可测箱都被上方箱子压住，不能先抓',
    # 2026-12-17 (job 6c9672cc): the layer's first carton in the middle-left-right order could not be measured, so the
    # batch stopped before it; was reported as NO_ELIGIBLE_TARGET with an empty list (record and label only).
    'LAYER_STOPPED_AT_UNMEASURED_CARTON': '本层按顺序排第一的箱子测不出，不能跳过它先抓后面的箱子',
    'NO_COMPLETE_PLAN': '所有候选箱都没有完整计划',
    'PLAN_EXPIRED_REPEATEDLY': '计划多次在运动前过期',
    'CYCLE_NOT_COMPLETE': '本轮循环未完成',
    'RELEASE_NOT_CONFIRMED': '本轮释放未经压力确认',
    'LOAD_MAY_BE_HELD': '吸具可能仍持箱',
    'SESSION_CHANGED': '设备会话已变化',
    'DEVICE_DATA_INVALID': '设备数据无效',
    'START_MOVED': '本轮起点偏离上一轮结束位姿（首轮为作业起点）',
    'OBSERVATION_FAILED': '观测失败',
    'OBSERVATION_TIMEOUT': '等待新观测超时',
    'EXECUTION_REFUSED': '执行前检查拒绝',
    'RECORD_WRITE_FAILED': '作业记录写入失败',
    'DRY_RUN_NO_RELEASE': '空跑模式不吸箱，箱子仍在原处，不进行下一轮',
    'GRIP_FAILED_REPEATEDLY': '连续多轮吸附未成功',
    'ONLY_GRIP_FAILED_TARGETS_LEFT': '只剩本次作业吸附失败过的箱子（已跳过）',
    'JOB_ERROR': '作业线程异常',
    'ARM_AT_RELEASE_POSE': '本箱已在释放位结束，但下一箱未能开始：机械臂停在释放位（空载），请用“移到观测起点”后再开始作业',
}

# A job that ends at a round's observation, before that round has a task record of its own, writes the frame of
# that observation as a record for the 3D viewer (user 2026-12-11 "把作业停下的原因，做到三维查看器里"; job 4d2f25f8
# ended NO_ELIGIBLE_TARGET and its frame was only in memory). Record only: never a decision, never a plan.
STOP_FRAME_REASONS = ('NO_TARGET_DETECTED', 'NO_PLANNABLE_TARGET', 'NO_ELIGIBLE_TARGET', 'ONLY_GRIP_FAILED_TARGETS_LEFT',
                      'LAYER_STOPPED_AT_UNMEASURED_CARTON')
STOP_FRAME_BASIS = 'User request 2026-12-11 "把作业停下的原因，做到三维查看器里" - record only, for tools/view_field_failures_in_sim.py'
BATCH_END_REASONS = {
    'LAST_CARTON_OF_BATCH': '本批箱子已取完',
    'NEXT_NOT_PLANNED': '下一箱没有计划（规划失败或超时，留到下一次观测）',
    'RECHECK_FAILED': '箱间本地深度复核未通过',
    'FRAME_EXPIRED': '批首帧超过有效期',
    'CYCLE_GRIP_FAILED': '本箱吸附未确认',
    'START_REPLAN_FAILED': '起点偏差重规划失败',
    'PLAN_EXPIRED_REPLAN_FAILED': '计划过期后重规划失败',
    'PROMOTE_REFUSED': '批内计划提升被拒',
    'DROP_ENVELOPE_UNKNOWN': '上一箱落点包络未知，且无法等满清空时间后再规划',
    'TAKEN_CARTON_STILL_PRESENT': '已取的箱子仍在原处（复核帧里它的面没消失），不执行下一箱',
    'DIRECT_NEXT_NOT_TAKEN': '下一箱未能从释放位直接开始（已按原计划空载回观测起点）',
    'CYCLE_NOT_CONFIRMED': '上一轮未确认完成（状态或释放未确认），不执行下一箱',
    'START_OFFSET_HARD_CAP': '实测关节离下一箱起点超过硬上限',
    'START_OFFSET_APPROACH_HAS_VIA': '实测关节偏离下一箱起点，且其接近段带途经点，不能只重规划接近段',
    'START_NOT_SETTLED': '计划有效期内机械臂没有停稳，也没进入起点容差',
}


MAX_CONSECUTIVE_GRIP_FAILURES = 3
# User decision 2026-12-14 "目前都在没有开真空泵的条件下来测试运动规划，所以把'三轮吸附未确认而停止'的条件去掉"
# (field job f496bca5: pump off, three rounds GRIP_PRESSURE_TIMEOUT, the job ended before the bottom layer):
# ``grip_failed_streak`` mode below - consecutive grip-failed rounds no longer end the job; so that the job still
# ends at the operator's box count, every round that completed its flow counts toward max_cartons, grip confirmed
# or not (implementer's reading; the record's ``completed`` still counts only confirmed cartons). Absent = unchanged.
GRIP_FAILED_STREAK_MODE = 'NO_JOB_STOP_EVERY_COMPLETED_ROUND_COUNTS_TOWARD_THE_BOX_COUNT'
# Batch recheck item taken_gone: written for "第 1 箱没真被拿走，第 2 箱照样执行" (2026-12-07 00:xx); the user then
# decided 2026-12-07 15:2x "已取箱不再做复核" for the field, so it is an explicit switch, absent = OFF (user
# decision 2026-12-08: merge it, field tree without it).
TAKEN_PRESENCE_MODES = ('REQUIRE_GONE', 'OFF')
# User decision 2026-12-09 ("先解决问题一，前箱释放完，直接去下一箱", after field job 86949658, where every
# round went back to the observation start between cartons): ``batch.next_carton_start``
# {mode: RELEASE_POSE_DIRECT|OBSERVATION_START, basis}; absent = OBSERVATION_START (unchanged).
# With RELEASE_POSE_DIRECT the next carton of the batch is planned from this carton's planned
# release pose; after the release confirmation the arm waits empty at rest there until that plan
# is ready, the round completes at the release pose and the next approach starts from it. The 6d
# local depth recheck cannot run there (the camera is on link_1 and sees the stack only at the batch
# head's J1): it is not run for such a carton (recorded); the user chose the direct move knowing
# that ("代价：批内每箱之间不再有复核"). A grip-failed round, a missing / expired plan or a start
# offset that would need an approach with a via falls back to the planned empty return (then the
# unchanged S flow, or the batch ends there). The batch's last carton returns as before.
NEXT_START_MODES = ('RELEASE_POSE_DIRECT', 'OBSERVATION_START')
DIRECT_RECHECK = 'NOT_RUN_CAMERA_NOT_AT_BATCH_HEAD_VIEW_USER_DECISION_2026_12_09'
# User decision 2026-12-14 "取消箱间复核，我记得之前说过取消，但一直没取消掉" (field job 89ae9ad9: after the grip-failed
# second-layer left carton the batch went on, the 6d recheck frame waited 4 s for the arm to settle within 0.02 deg -
# the empty return had ended 0.17 deg off its goal, still converging - and the job ended OBSERVATION_TIMEOUT).
# ``batch.between_carton_recheck`` {mode: OFF_START_FROM_LIVE_JOINTS, basis}; absent = the 6d recheck unchanged.
# Under it a next carton of the batch that starts at the observation start (after a grip-failed round, or without
# RELEASE_POSE_DIRECT) takes no recheck frame and no depth items (target unchanged, free space, taken space,
# taken_gone). Kept: the cycle item (COMPLETE, release confirmed, a grip-failed carton kept in the plan), frame and
# plan validity (6e unchanged) and the start item from the live joints: the job waits (no new threshold) until the
# arm is within the start tolerance of the plan's start (start as planned) or at rest - the stationary rule (0.4 s
# window, 0.5 deg/s) with a range within the start tolerance 0.02 deg - within the hard cap and without an approach via (the approach is
# planned again from those joints, as 6d item 6); beyond the hard cap, an approach with a via, or not settled before
# the plan validity ends, the batch ends. Reading of "取消箱间复核" as the whole recheck frame is the implementer's.
RECHECK_OFF_MODE = 'OFF_START_FROM_LIVE_JOINTS'
NO_RECHECK = 'NOT_RUN_USER_DECISION_2026_12_14'


def start_pass_limit(policy, tolerance, hard_cap):
    """The offset (rad) up to which the job starts a plan as planned. start_joint_check DISABLED_BY_USER (user decision
    2026-12-17 "去掉“起点检查”", after job 8fc154b3: the arm still settling after the return drifted 0.015 -> >0.02 deg
    between the job's start check and the execution process's, which refused START_CHANGED_REPLAN_REQUIRED): the
    0.02 deg tolerance is not applied, a start within the hard cap (0.5 deg, kept: the cycle and the execution process
    keep it too) is taken as planned, without waiting or replanning. Else the tolerance, unchanged."""
    return hard_cap if (policy or {}).get('status') == 'START_JOINT_CHECK_DISABLED_BY_USER' else tolerance


def _not_carried(r):
    """A round whose carton did not leave: grip not confirmed, or (batch recheck item taken_gone,
    user decision 2026-12-07) the carton was seen still in place afterwards."""
    return bool(r.get('grip_failed') or r.get('carton_still_present'))


def _carried(rounds):
    """Rounds whose carton left as far as the records say: with vacuum.pressure_record_only (2026-12-16) only those whose
    recorded readings show the hold (pressure_evidence.held), although every round counts for the flow."""
    return sum(1 for r in rounds if r.get('cycle_state') == 'COMPLETE' and not _not_carried(r)
               and (r.get('pressure_evidence') is None or r['pressure_evidence'].get('held') is True))


def _flow_completed(rounds):
    return sum(1 for r in rounds if r.get('cycle_state') == 'COMPLETE')


def settings(config):
    """Validated ``continuous_job`` block, or a ValueError naming what is missing."""
    value = (config or {}).get('continuous_job')
    if not isinstance(value, dict):
        raise ValueError('CONTINUOUS_JOB_REQUIRED: 配置缺少 continuous_job（receiver_clearing 及依据为必填）')
    unknown = set(value) - {'max_cartons', 'receiver_clearing', 'plan_validity_s', 'plan_validity_basis', 'batch',
                            'target_order', 'max_plan_expiries', 'observation_timeout_s', 'grip_failed_target',
                            'grip_failed_streak', 'unmeasurable_frame_retry'}
    if unknown:
        raise ValueError('CONTINUOUS_JOB_UNKNOWN_KEYS:' + ','.join(sorted(unknown)))
    count = value.get('max_cartons', 1)
    if type(count) is not int or not 1 <= count <= 200:
        raise ValueError('CONTINUOUS_JOB_MAX_CARTONS_INVALID: 1-200')
    receiver = value.get('receiver_clearing')
    if not isinstance(receiver, dict) or receiver.get('mode') not in RECEIVER_MODES or not str(receiver.get('basis', '')).strip():
        raise ValueError('RECEIVER_CLEARING_POLICY_REQUIRED: receiver_clearing={mode: ' + '|'.join(RECEIVER_MODES) + ', basis}')
    if receiver['mode'] == 'SENSOR_OBSERVED_CLEAR':
        # Needs a measured receiver whose region is in view; none is configured on this site.
        raise ValueError('SENSOR_OBSERVED_CLEAR_UNAVAILABLE: 现场没有在视野内的实测承接区')
    clearing = receiver.get('clearing_time_s')
    if receiver['mode'] == 'USER_CONFIRMED_SELF_CLEARING':
        if type(clearing) not in (int, float) or not math.isfinite(clearing) or not 0 <= clearing <= 120:
            raise ValueError('RECEIVER_CLEARING_TIME_INVALID: 0-120 s')
    position = receiver.get('wait_position', 'BEFORE_NEXT_ROUND')
    if position not in WAIT_POSITIONS:
        raise ValueError('RECEIVER_WAIT_POSITION_INVALID: ' + '|'.join(WAIT_POSITIONS))
    if position != 'BEFORE_NEXT_ROUND':
        if receiver['mode'] != 'USER_CONFIRMED_SELF_CLEARING':
            raise ValueError('RECEIVER_WAIT_POSITION_ONLY_FOR_USER_CONFIRMED_SELF_CLEARING')
        if not str(receiver.get('wait_position_basis', '')).strip():
            raise ValueError('RECEIVER_WAIT_POSITION_BASIS_REQUIRED')
    validity = value.get('plan_validity_s', MAX_PLAN_VALIDITY_S)
    validity_basis = value.get('plan_validity_basis', DEFAULT_VALIDITY_BASIS)
    if type(validity) not in (int, float) or not math.isfinite(validity) or not 0 < validity <= MAX_PLAN_VALIDITY_S:
        raise ValueError('CONTINUOUS_PLAN_VALIDITY_INVALID: 0-120 s (user decision 2026-11-30)')
    if not str(validity_basis).strip():
        raise ValueError('CONTINUOUS_PLAN_VALIDITY_BASIS_REQUIRED')
    order = value.get('target_order') or dict(mode='TOP_LAYER_FIRST_CENTRE_OUT')
    if not isinstance(order, dict) or order.get('mode') not in ORDER_MODES:
        raise ValueError('TARGET_ORDER_INVALID: ' + '|'.join(ORDER_MODES))
    tolerance = order.get('layer_tolerance_m', DEFAULT_LAYER_TOLERANCE_M)
    if type(tolerance) not in (int, float) or not 0.01 <= tolerance <= 0.1:
        raise ValueError('TARGET_ORDER_LAYER_TOLERANCE_INVALID: 0.01-0.1 m')
    channel = order.get('channel_lateral_bounds_m')
    if channel is not None:
        # Lateral (left-positive) bounds of the stack channel between the STEP side panels,
        # in metres along the layer's left axis through the base; an explicit site value.
        if (not isinstance(channel, (list, tuple)) or len(channel) != 2 or not all(type(x) in (int, float) for x in channel)
                or not channel[0] < channel[1] or not str(order.get('channel_basis', '')).strip()):
            raise ValueError('TARGET_ORDER_CHANNEL_INVALID: channel_lateral_bounds_m=[right, left] (right < left) with channel_basis')
    facing = order.get('facing_base_xy')
    if facing is not None and (not isinstance(facing, (list, tuple)) or len(facing) != 2 or not all(type(x) in (int, float) for x in facing)
                               or abs(math.hypot(*facing) - 1) > 1e-3 or not str(order.get('facing_basis', '')).strip()):
        raise ValueError('TARGET_ORDER_FACING_INVALID: facing_base_xy unit [x, y] (base -> stack) with facing_basis')
    tie = order.get('middle_tie')
    if tie is not None:
        tie_tolerance = tie.get('tolerance_m') if isinstance(tie, dict) else None
        if (not isinstance(tie, dict) or order['mode'] != 'TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT' or tie.get('prefer') not in MIDDLE_TIE_SIDES
                or type(tie_tolerance) not in (int, float) or not 0 <= tie_tolerance <= MIDDLE_TIE_MAX_TOLERANCE_M
                or not str(tie.get('basis', '')).strip()):
            raise ValueError('TARGET_ORDER_MIDDLE_TIE_INVALID: middle_tie={prefer: RIGHT|LEFT, tolerance_m 0-0.05, basis}'
                             ' (TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT only)')
    two = order.get('two_carton_layer')
    if two is not None and (not isinstance(two, dict) or order['mode'] != 'TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT' or set(two) - {'order', 'basis'}
                            or two.get('order') not in TWO_CARTON_LAYER_ORDERS or not str(two.get('basis', '')).strip()):
        raise ValueError('TARGET_ORDER_TWO_CARTON_LAYER_INVALID: two_carton_layer={order: LEFT_THEN_RIGHT, basis}'
                         ' (TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT only)')
    top_face = order.get('unresolved_top_face')
    if top_face is not None:
        if (not isinstance(top_face, dict) or set(top_face) - {'mode', 'basis'} or top_face.get('mode') != UNRESOLVED_TOP_FACE_MODE
                or not str(top_face.get('basis', '')).strip()):
            raise ValueError(f'TARGET_ORDER_UNRESOLVED_TOP_FACE_INVALID: unresolved_top_face={{mode: {UNRESOLVED_TOP_FACE_MODE}, basis}}')
        top_face = dict(mode=UNRESOLVED_TOP_FACE_MODE, basis=str(top_face['basis']),
                        max_from_vertical_deg=UNRESOLVED_TOP_FACE_MAX_FROM_VERTICAL_DEG)
    outside = order.get('unresolved_outside_channel')
    if outside is not None:
        if (not isinstance(outside, dict) or set(outside) != {'mode', 'basis'} or outside['mode'] != UNRESOLVED_OUTSIDE_CHANNEL_MODE
                or not str(outside['basis']).strip() or channel is None):
            raise ValueError(f'TARGET_ORDER_UNRESOLVED_OUTSIDE_CHANNEL_INVALID: {{mode: {UNRESOLVED_OUTSIDE_CHANNEL_MODE}, basis}} '
                             'with channel_lateral_bounds_m')
        outside = dict(outside)
    retry = value.get('unmeasurable_frame_retry')
    if retry is not None:
        if (not isinstance(retry, dict) or set(retry) != {'mode', 'attempts', 'wait_s', 'basis'}
                or retry['mode'] != UNMEASURABLE_FRAME_RETRY_MODE or type(retry['attempts']) is not int or not 1 <= retry['attempts'] <= 5
                or type(retry['wait_s']) not in (int, float) or not 1. <= retry['wait_s'] <= 30. or not str(retry['basis']).strip()):
            raise ValueError(f'CONTINUOUS_UNMEASURABLE_FRAME_RETRY_INVALID: {{mode: {UNMEASURABLE_FRAME_RETRY_MODE}, attempts 1-5, '
                             'wait_s 1-30, basis}')
        retry = dict(retry, wait_s=float(retry['wait_s']))
    failed_target = value.get('grip_failed_target')
    if failed_target is not None:
        match = failed_target.get('match_tolerance_m', DEFAULT_GRIP_FAILED_MATCH_M) if isinstance(failed_target, dict) else None
        if (not isinstance(failed_target, dict) or failed_target.get('mode') not in GRIP_FAILED_TARGET_MODES
                or type(match) not in (int, float) or not 0.01 <= match <= 0.1 or not str(failed_target.get('basis', '')).strip()):
            raise ValueError('CONTINUOUS_GRIP_FAILED_TARGET_INVALID: grip_failed_target={mode: SKIP_REST_OF_JOB|'
                             'SEARCHED_AGAIN_NEXT_OBSERVATION, match_tolerance_m 0.01-0.1, basis}')
        failed_target = dict(mode=failed_target['mode'], match_tolerance_m=float(match), basis=str(failed_target['basis']))
    streak = value.get('grip_failed_streak')
    if streak is not None:
        if (not isinstance(streak, dict) or set(streak) - {'mode', 'basis'} or streak.get('mode') != GRIP_FAILED_STREAK_MODE
                or not str(streak.get('basis', '')).strip()):
            raise ValueError(f'CONTINUOUS_GRIP_FAILED_STREAK_INVALID: grip_failed_streak={{mode: {GRIP_FAILED_STREAK_MODE}, basis}}')
        streak = dict(mode=GRIP_FAILED_STREAK_MODE, basis=str(streak['basis']))
    # geometry.resting_lower_policy (user decision 2026-12-09): also the order's "carton resting on top" test (footprint).
    from ..single_carton.stack_support import resting_lower_policy
    footprint = resting_lower_policy((config or {}).get('geometry'))
    expiries = value.get('max_plan_expiries', 2)
    if type(expiries) is not int or not 0 <= expiries <= 5:
        raise ValueError('CONTINUOUS_MAX_PLAN_EXPIRIES_INVALID: 0-5')
    batch = value.get('batch')
    if batch is not None:
        # Batch pick from one observation (user decisions B1-B8 2026-12-03); absent = one observation per carton.
        if (not isinstance(batch, dict) or batch.get('mode') not in ('OFF', 'SINGLE_VIEW_BATCH')
                or (batch['mode'] != 'OFF' and not str(batch.get('basis', '')).strip())):
            raise ValueError('CONTINUOUS_BATCH_INVALID: batch={mode: SINGLE_VIEW_BATCH, basis, frame_validity_s<=300}')
        limit = batch.get('frame_validity_s', 300.)
        if type(limit) not in (int, float) or not 0 < limit <= 300:
            raise ValueError('CONTINUOUS_BATCH_FRAME_VALIDITY_INVALID: 0-300 s (B3)')
        # Round 2 (task 2026-12-05, user decision D5 5.5): with the fast tier off an in-batch preplan runs
        # the full chain under one absolute deadline, the plan validity from its start (absent = NONE).
        deadline = batch.get('preplan_deadline', 'NONE')
        if deadline not in ('NONE', 'PLAN_VALIDITY'):
            raise ValueError('CONTINUOUS_BATCH_PREPLAN_DEADLINE_INVALID: NONE|PLAN_VALIDITY')
        # User decision 2026-12-14 "一是1-5都改" (item 1): after_grip_failure {mode: NEW_OBSERVATION, basis} - a
        # grip-failed round ends the batch (no same-frame preplan from the observation start, no recheck frame);
        # the job goes on with a new look. preplan_budget {max_s, basis}: every in-batch preplan's absolute
        # deadline is its start + min(max_s, plan validity). Absent = unchanged.
        after_grip = batch.get('after_grip_failure')
        if after_grip is not None:
            if (not isinstance(after_grip, dict) or set(after_grip) - {'mode', 'basis'} or after_grip.get('mode') != AFTER_GRIP_NEW_LOOK
                    or not str(after_grip.get('basis', '')).strip()):
                raise ValueError(f'CONTINUOUS_BATCH_AFTER_GRIP_FAILURE_INVALID: {{mode: {AFTER_GRIP_NEW_LOOK}, basis}}')
            after_grip = dict(mode=AFTER_GRIP_NEW_LOOK, basis=str(after_grip['basis']))
        budget = batch.get('preplan_budget')
        if budget is not None:
            if (not isinstance(budget, dict) or set(budget) - {'max_s', 'basis'} or type(budget.get('max_s')) not in (int, float)
                    or not 1 <= budget['max_s'] <= MAX_PLAN_VALIDITY_S or not str(budget.get('basis', '')).strip()):
                raise ValueError('CONTINUOUS_BATCH_PREPLAN_BUDGET_INVALID: {max_s 1-120, basis}')
            budget = dict(max_s=float(budget['max_s']), basis=str(budget['basis']))
        # 6d item 7 taken_gone: with REQUIRE_GONE every taken carton must be gone from the recheck frame before
        # the next carton runs. Explicit switch {mode: REQUIRE_GONE|OFF, basis}; absent = OFF, settings and
        # recheck unchanged (user decision 2026-12-07 15:2x "已取箱不再做复核").
        presence = batch.get('taken_presence')
        if presence is not None:
            if (not isinstance(presence, dict) or presence.get('mode') not in TAKEN_PRESENCE_MODES
                    or not str(presence.get('basis', '')).strip()):
                raise ValueError('CONTINUOUS_BATCH_TAKEN_PRESENCE_INVALID: {mode: REQUIRE_GONE|OFF, basis}')
            presence = dict(mode=presence['mode'], basis=str(presence['basis']))
        # User decision 2026-12-06: the unseen space behind a taken carton is not added (absent = OBSTACLE, unchanged).
        from ..single_carton.batch import hidden_behind_settings, taken_pieces_settings, recheck_tolerance_settings
        behind = None if batch.get('hidden_behind_taken') is None else hidden_behind_settings(batch['hidden_behind_taken'])
        # User question 2026-12-11 "'箱间深度复核'是不是太严格了": recheck_tolerance {mode: MASK_EDGE_BAND_AND_SPECKLE,
        # target_edge_band_px, coherent_pixels, basis} (absent = unchanged).
        recheck_tol = recheck_tolerance_settings(batch.get('recheck_tolerance'))
        # User decision 2026-12-10 "删掉已取箱的残块": taken_carton_pieces {mode: REMOVED_WITH_TAKEN_CARTON|KEPT, max_distance_m,
        # basis} (absent / KEPT = unchanged).
        pieces = taken_pieces_settings(batch.get('taken_carton_pieces'))
        # User decision 2026-12-09 "前箱释放完，直接去下一箱": next_carton_start {mode: RELEASE_POSE_DIRECT|OBSERVATION_START, basis}
        # (absent = OBSERVATION_START, unchanged).
        start = batch.get('next_carton_start')
        if start is not None:
            if (not isinstance(start, dict) or start.get('mode') not in NEXT_START_MODES or not str(start.get('basis', '')).strip()):
                raise ValueError('CONTINUOUS_BATCH_NEXT_CARTON_START_INVALID: {mode: ' + '|'.join(NEXT_START_MODES) + ', basis}')
            start = None if start['mode'] == 'OBSERVATION_START' else dict(mode=start['mode'], basis=str(start['basis']))
        # User decision 2026-12-14 "取消箱间复核": between_carton_recheck {mode: OFF_START_FROM_LIVE_JOINTS, basis}
        # (absent = the 6d recheck unchanged).
        no_recheck = batch.get('between_carton_recheck')
        if no_recheck is not None:
            if (not isinstance(no_recheck, dict) or set(no_recheck) - {'mode', 'basis'} or no_recheck.get('mode') != RECHECK_OFF_MODE
                    or not str(no_recheck.get('basis', '')).strip()):
                raise ValueError(f'CONTINUOUS_BATCH_BETWEEN_CARTON_RECHECK_INVALID: {{mode: {RECHECK_OFF_MODE}, basis}}')
            if presence is not None and presence['mode'] == 'REQUIRE_GONE':
                raise ValueError('CONTINUOUS_BATCH_BETWEEN_CARTON_RECHECK_INVALID: taken_presence REQUIRE_GONE needs the recheck frame')
            no_recheck = dict(mode=RECHECK_OFF_MODE, basis=str(no_recheck['basis']))
        batch = None if batch['mode'] == 'OFF' else dict(mode=batch['mode'], basis=str(batch['basis']), frame_validity_s=float(limit),
                                                        **({} if no_recheck is None else dict(between_carton_recheck=no_recheck)),
                                                        **({} if start is None else dict(next_carton_start=start)),
                                                        **({} if presence is None else dict(taken_presence=presence)),
                                                        **({} if deadline == 'NONE' else dict(preplan_deadline=deadline)),
                                                        **({} if after_grip is None else dict(after_grip_failure=after_grip)),
                                                        **({} if budget is None else dict(preplan_budget=budget)),
                                                        **({} if behind is None else dict(hidden_behind_taken=behind)),
                                                        **({} if pieces is None else dict(taken_carton_pieces=pieces)),
                                                        **({} if recheck_tol is None else dict(recheck_tolerance=recheck_tol)))
    timeout = value.get('observation_timeout_s', 90.)
    if type(timeout) not in (int, float) or not 10 <= timeout <= 600:
        raise ValueError('CONTINUOUS_OBSERVATION_TIMEOUT_INVALID: 10-600 s')
    return dict(max_cartons=count,
                receiver_clearing=dict(mode=receiver['mode'], basis=str(receiver['basis']),
                                       clearing_time_s=None if clearing is None else float(clearing),
                                       **({} if position == 'BEFORE_NEXT_ROUND' else dict(
                                           wait_position=position, wait_position_basis=str(receiver['wait_position_basis'])))),
                plan_validity_s=float(validity), plan_validity_basis=str(validity_basis),
                target_order=dict(mode=order['mode'], layer_tolerance_m=float(tolerance),
                                  basis=str(order.get('basis') or (MIDDLE_LEFT_RIGHT_BASIS if order['mode'] == 'TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT'
                                                                   else DEFAULT_ORDER_BASIS)),
                                  **({} if channel is None else dict(channel_lateral_bounds_m=[float(x) for x in channel],
                                                                     channel_basis=str(order['channel_basis']))),
                                  **({} if facing is None else dict(facing_base_xy=[float(x) for x in facing],
                                                                    facing_basis=str(order['facing_basis']))),
                                  **({} if tie is None else dict(middle_tie=dict(prefer=tie['prefer'], tolerance_m=float(tie['tolerance_m']),
                                                                                 basis=str(tie['basis'])))),
                                  **({} if two is None else dict(two_carton_layer=dict(order=two['order'], basis=str(two['basis'])))),
                                  **({} if footprint is None else dict(lone_face_footprint=footprint)),
                                  **({} if top_face is None else dict(unresolved_top_face=top_face)),
                                  **({} if outside is None else dict(unresolved_outside_channel=outside))),
                max_plan_expiries=expiries, observation_timeout_s=float(timeout), **({} if batch is None else dict(batch=batch)),
                **({} if failed_target is None else dict(grip_failed_target=failed_target)),
                **({} if streak is None else dict(grip_failed_streak=streak)),
                **({} if retry is None else dict(unmeasurable_frame_retry=retry)))


def apply_to_config(config):
    """Bind the job's plan validity into the entry configuration (tighten only)."""
    job = settings(config)
    current = config.get('plan_validity_s', 120.)
    if job['plan_validity_s'] < current:
        config['plan_validity_s'] = job['plan_validity_s']
        config['plan_validity_basis'] = job['plan_validity_basis']
    return job


def config_issues(config):
    """Every reason the continuous job cannot be started with this configuration."""
    errors = []
    job = None
    try:
        job = settings(config)
    except ValueError as e:
        errors.append(str(e))
    if job is not None and ((job.get('batch') or {}).get('next_carton_start') or {}).get('mode') == 'RELEASE_POSE_DIRECT':
        errors += direct_next_issues(config)
    from ..single_carton.config import start_joint_check
    if (config or {}).get('start_joint_check') == 'DISABLED_BY_USER' and not str((config or {}).get('start_joint_check_basis') or '').strip():
        # User decision 2026-12-17 "去掉“起点检查”" supersedes AGENTS 11-16 section 6 ("a continuous job requires the
        # start-joint check ENABLED") only with a recorded basis; the 0.5 deg hard cap stays (start_pass_limit).
        errors.append('START_JOINT_CHECK_MUST_BE_ENABLED: 连续作业要求起点关节核对 ENABLED（AGENTS 11-16 第 6 节），'
                      '或 DISABLED_BY_USER 并记录用户要求的依据 start_joint_check_basis')
    else:
        try:
            start_joint_check(config)
        except ValueError as e:
            errors.append('start_joint_check：' + str(e))
    return errors


def direct_next_issues(config):
    """Why batch.next_carton_start RELEASE_POSE_DIRECT cannot run with this configuration."""
    from ..single_carton import cycle_structure as cs
    from ..single_carton.config import pre_execute_visual_recheck
    errors = []
    try:
        policy = cs.settings(config or {})
    except ValueError as e:
        policy = None; errors.append(str(e))
    if not (cs.release_from_pose(policy) and cs.returns_to_observation(policy) and not cs.withdraws(policy)):
        errors.append('DIRECT_NEXT_NEEDS_OBSERVATION_RELEASE_SEPARATE_RETURN_TO_OBSERVATION_START_AND_NO_WITHDRAW: '
                      '下一箱从释放位直接开始，要求释放位与观测位分开、回观测起点、释放后不退离')
    try:
        if pre_execute_visual_recheck(config or {})['enabled']:
            errors.append('DIRECT_NEXT_NEEDS_PRE_EXECUTE_VISUAL_RECHECK_DISABLED: 释放位看不到箱堆，执行前画面复核无法进行')
    except (ValueError, KeyError) as e:
        errors.append(str(e))
    return errors


# -- target order ---------------------------------------------------------------

def _item_from_box(box, lone_face_footprint=None):
    measured = box.get('measured_box') if isinstance(box.get('measured_box'), dict) else None
    corners = np.asarray((measured or {}).get('corners_m') or box['corners_m'], float).reshape(-1, 3)
    xy = corners[:, :2]
    if lone_face_footprint is not None and (box.get('quality') or {}).get('depth_measured') is False:
        # geometry.resting_lower_policy (user decision 2026-12-09): a lone face's measured box is 1 mm deep;
        # whether another carton rests on it is judged on its collision envelope footprint (the type's depth).
        xy = np.asarray((box.get('collision_envelope') or box)['corners_m'], float).reshape(-1, 3)[:, :2]
    return dict(detection_index=int(box['detection_index']), resolved=True, top=float(corners[:, 2].max()),
                bottom=float(corners[:, 2].min()), xy=xy, centre=corners[:, :2].mean(axis=0))


def _item_from_rejected(item, camera, hidden_extent, top_face=None):
    evidence = item.get('evidence') or {}
    face = evidence.get('observed_face')
    if not face or item.get('reason') == 'OUTSIDE_WORKSPACE_IGNORED':
        return None
    c = np.asarray(face['center_m'], float)
    u = np.asarray(face['u'], float) * float(face['size_m'][0]) / 2
    v = np.asarray(face['v'], float) * float(face['size_m'][1]) / 2
    corners = np.array([c + su * u + sv * v for su in (-1, 1) for sv in (-1, 1)])
    normal = np.asarray(face['normal'], float)
    away = -normal if camera is not None and np.dot(normal, np.asarray(camera) - c) > 0 else normal
    if camera is None:
        away = np.zeros(3)  # without a camera position no extrusion direction: face footprint only
    horizontal = np.array([away[0], away[1], 0.])
    from_vertical = float(np.degrees(np.arccos(min(1., abs(float(normal[2])) / max(np.linalg.norm(normal), 1e-12)))))
    extruded = 0.
    if top_face is not None and from_vertical <= top_face['max_from_vertical_deg']:
        horizontal = np.zeros(3)  # target_order.unresolved_top_face: a top face keeps its own footprint
    if np.linalg.norm(horizontal) > 1e-6:
        horizontal = horizontal / np.linalg.norm(horizontal) * hidden_extent
        corners = np.vstack([corners, corners + horizontal])
        extruded = float(hidden_extent)
    return dict(detection_index=int(item['detection_index']), resolved=False, top=float(corners[:, 2].max()),
                bottom=float(corners[:, 2].min()), xy=corners[:, :2], centre=corners[:4, :2].mean(axis=0),
                face_from_vertical_deg=from_vertical, extruded_m=extruded,
                extrusion_xy=[float(x) for x in horizontal[:2]])


def _overlap(a, b):
    lo = np.maximum(a.min(axis=0), b.min(axis=0))
    hi = np.minimum(a.max(axis=0), b.max(axis=0))
    return bool(np.all(hi - lo > FOOTPRINT_OVERLAP_MIN_M))


def target_order(boxes, rejected, order_settings, camera_position=None, hidden_extent_m=DEFAULT_HIDDEN_EXTENT_M, layers_state=None):
    """Deterministic search order of the measured boxes, and the ones not searched.

    TOP_LAYER_FIRST_CENTRE_OUT: boxes are grouped into layers by their top
    height (a new layer starts more than ``layer_tolerance_m`` below the
    first top of the current one), highest layer first; inside a layer the box
    nearest the row's lateral middle comes first, then outwards (lateral =
    horizontal, perpendicular to the base -> layer direction; the middle is
    the midpoint of every detected carton in that height band, measured or
    not). Ties go to the lower detection index.

    A measured box with another detected carton resting on it (that carton's
    bottom at or above this box's top minus the tolerance, footprints
    overlapping) is not searched: picking it first could drop the upper one.
    Unresolved cartons count with their visible face plus the hidden extent
    behind it (away from the camera). Nothing here changes any obstacle.
    """
    tolerance = order_settings['layer_tolerance_m']
    from ..single_carton.stack_support import side_by_side_tops
    footprint = order_settings.get('lone_face_footprint')
    items = [_item_from_box(b, footprint) for b in boxes]
    top_face = order_settings.get('unresolved_top_face')
    others = [x for x in (_item_from_rejected(r, camera_position, hidden_extent_m, top_face) for r in rejected or ()) if x]
    every = items + others
    skipped = []
    eligible = []
    for item in items:
        # An unmeasured carton whose top lies within the layer tolerance of this box's top is beside it in the same
        # layer, not on it (2026-12-17 job 7d6819a1: the right carton, seen by its top face only, made the middle one
        # "resting on top"; user "第 1 项（修排序）直接做"). Its bottom is unknown: only its visible face was taken.
        above = [o['detection_index'] for o in every if o is not item and o['bottom'] >= item['top'] - tolerance
                 and _overlap(item['xy'], o['xy']) and (o['resolved'] or o['top'] > item['top'] + tolerance)
                 # resting_lower_policy.side_by_side_top_difference_m (user 2026-12-18): equal tops are one layer.
                 and not (o['resolved'] and side_by_side_tops(footprint, o['top'], item['top']))]
        if above:
            skipped.append(dict(detection_index=item['detection_index'], reason='CARTON_RESTING_ON_TOP', above=sorted(above)))
        else:
            eligible.append(item)
    eligible.sort(key=lambda x: (-x['top'], x['detection_index']))
    layers = []
    for item in eligible:
        if layers and item['top'] >= layers[-1]['top'] - tolerance:
            layers[-1]['items'].append(item)
        else:
            layers.append(dict(top=item['top'], items=[item]))
    order = []
    layer_records = []
    middle_left_right = order_settings['mode'] == 'TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT'
    for layer in layers:
        band = [o for o in every if o['top'] >= layer['top'] - tolerance and o['top'] <= layer['top'] + tolerance]
        if middle_left_right:
            line = layer_line(layer['top'], band, order_settings, layers_state)
            lateral_axis = np.asarray(line['left_axis_base_xy'], float); middle = line['middle_m']
            offset = lambda x: float(np.dot(x['centre'], lateral_axis)) - middle
            rule = {}
            ranked = middle_left_right_order(layer['items'], offset, order_settings.get('middle_tie'), record=rule,
                                             two=order_settings.get('two_carton_layer'), layer_count=len(band))
            layer_records.append(dict(top_m=round(layer['top'], 4), lateral_middle_m=round(middle, 4), line=line, middle_rule=rule,
                                      band_detections=sorted(o['detection_index'] for o in band),
                                      order=[x['detection_index'] for x in ranked],
                                      side={x['detection_index']: (('LEFT', 'RIGHT')[i] if rule.get('rule') == TWO_CARTON_RULE else
                                                                   'MIDDLE' if i == 0 else 'LEFT' if offset(x) >= 0 else 'RIGHT')
                                            for i, x in enumerate(ranked)},
                                      lateral_offset_m={x['detection_index']: round(offset(x), 4) for x in ranked}))
            order += [x['detection_index'] for x in ranked]
            continue
        centre = np.mean([o['centre'] for o in band], axis=0)
        radial = centre / np.linalg.norm(centre) if np.linalg.norm(centre) > 1e-6 else np.array([1., 0.])
        lateral_axis = np.array([-radial[1], radial[0]])
        lateral = [float(np.dot(o['centre'], lateral_axis)) for o in band]
        middle = (min(lateral) + max(lateral)) / 2
        ranked = sorted(layer['items'], key=lambda x: (round(abs(float(np.dot(x['centre'], lateral_axis)) - middle), 4),
                                                       x['detection_index']))
        order += [x['detection_index'] for x in ranked]
        layer_records.append(dict(top_m=round(layer['top'], 4), lateral_middle_m=round(middle, 4),
                                  band_detections=sorted(o['detection_index'] for o in band),
                                  order=[x['detection_index'] for x in ranked],
                                  lateral_offset_m={x['detection_index']: round(float(np.dot(x['centre'], lateral_axis)) - middle, 4)
                                                    for x in ranked}))
    return dict(mode=order_settings['mode'], basis=order_settings['basis'], layer_tolerance_m=tolerance,
                order=order, skipped=skipped, layers=layer_records,
                unresolved_counted=sorted(o['detection_index'] for o in others),
                **({} if top_face is None else dict(unresolved_footprint=dict(
                    rule=top_face['mode'], max_from_vertical_deg=top_face['max_from_vertical_deg'],
                    faces={o['detection_index']: dict(face_from_vertical_deg=round(o['face_from_vertical_deg'], 2),
                                                      extruded_m=o['extruded_m'],
                                                      extrusion_xy_m=[round(v, 4) for v in o['extrusion_xy']])
                           for o in others}))))


def layer_line(top, band, order_settings, layers_state=None):
    """The layer's middle line (TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT, decision B7/B8).

    Facing the stack means looking along the horizontal direction from the base
    to the layer's detections; the left hand is z x that direction (for a stack
    at base -X: left = base -Y). The middle is the midpoint of the lateral span
    of every detection of this layer in this frame (cut-off and unresolved
    faces included), clipped to the configured stack channel between the side
    panels when one is configured. It is fixed for the layer at its first frame:
    ``layers_state`` (a list kept by the job) returns the stored line for a
    layer top within the tolerance.
    """
    tolerance = order_settings['layer_tolerance_m']
    if layers_state is not None:
        for line in layers_state:
            if abs(line['top_m'] - top) <= tolerance:
                return dict(line, reused=True)
    centre = np.mean([o['centre'] for o in band], axis=0)
    detected = centre / np.linalg.norm(centre) if np.linalg.norm(centre) > 1e-6 else np.array([1., 0.])
    deviation = None
    if order_settings.get('facing_base_xy') is not None:
        facing = np.asarray(order_settings['facing_base_xy'], float); facing_source = 'CONFIGURED'
        # Round 2, user decision D3 2026-12-05 "面朝 −X（不需正对）": the configured facing is used as
        # it is; the angle to the base -> detections direction is recorded only (never a rejection,
        # never a switch to the detected direction).
        deviation = float(np.rad2deg(np.arctan2(facing[0] * detected[1] - facing[1] * detected[0], float(np.dot(facing, detected)))))
    else:
        facing = detected
        facing_source = 'BASE_TO_FIRST_FRAME_LAYER_DETECTIONS'
    left = np.array([-facing[1], facing[0]])
    spans = [float(np.dot(c, left)) for o in band for c in np.asarray(o['xy'], float)]
    lo, hi = min(spans), max(spans)
    channel = order_settings.get('channel_lateral_bounds_m')
    if channel is not None:
        lo, hi = max(lo, channel[0]), min(hi, channel[1])
        if lo >= hi:
            lo, hi = channel
    line = dict(top_m=round(float(top), 4), facing_base_xy=facing.round(6).tolist(), facing_source=facing_source,
                left_axis_base_xy=left.round(6).tolist(),
                left_label='面向箱堆时的左手（B8）', right_axis_base_xy=(-left).round(6).tolist(),
                middle_m=round((lo + hi) / 2, 4), span_m=[round(lo, 4), round(hi, 4)],
                channel=None if channel is None else dict(bounds_m=channel, basis=order_settings.get('channel_basis')),
                detections=sorted(o['detection_index'] for o in band), reused=False)
    if deviation is not None:
        line.update(detected_facing_base_xy=detected.round(6).tolist(), facing_deviation_deg=round(deviation, 3),
                    facing_deviation_sign='POSITIVE_COUNTERCLOCKWISE_FROM_CONFIGURED_TO_DETECTED_SEEN_FROM_PLUS_Z',
                    facing_rule='CONFIGURED_FACING_USED_DEVIATION_RECORDED_ONLY_D3_2026_12_05')
    if layers_state is not None:
        layers_state.append({k: v for k, v in line.items() if k != 'reused'})
    return line


TWO_CARTON_RULE = 'TWO_CARTON_LAYER_LEFT_THEN_RIGHT'


def middle_left_right_order(items, offset, tie=None, record=None, two=None, layer_count=None):
    """Middle (nearest the line; equal distances: the left one) first, then the
    left side near to far, then the right side near to far (implementer's
    reading of B7, user may change). Ties go to the lower detection index.

    ``tie`` (``target_order.middle_tie``, user decision 2026-12-07 "先右后左"):
    every item within ``tolerance_m`` of the nearest distance is a tie for the
    middle, and the nearest tied item on the ``prefer`` side is the middle (none
    there: the nearest tied item). The order after the middle is unchanged.
    ``record`` (a dict) receives the rule applied.

    ``two`` (``target_order.two_carton_layer``, user decision 2026-12-10 "若一层只有两箱，那就先左后右"): when the
    layer has exactly two cartons (``layer_count``, every detection of its height band; default ``len(items)``), the
    left one (larger left offset) is first, then the right one; the middle rule and ``tie`` do not apply."""
    if not items:
        return []
    if two is not None and (len(items) if layer_count is None else layer_count) == 2:
        ranked = sorted(items, key=lambda x: (-round(offset(x), 4), x['detection_index']))
        if record is not None:
            record.update(rule=TWO_CARTON_RULE, layer_count=2, basis=two['basis'], middle=None,
                          left_first=ranked[0]['detection_index'])
        return ranked
    if tie is None:
        key = lambda x: (round(abs(offset(x)), 4), 0 if offset(x) >= 0 else 1, x['detection_index'])
        middle = min(items, key=key)
        rule = dict(rule='NEAREST_EQUAL_DISTANCE_LEFT')
    else:
        distance = lambda x: round(abs(offset(x)), 4)
        nearest = min(distance(x) for x in items)
        tied = [x for x in items if distance(x) <= nearest + tie['tolerance_m'] + 1e-9]
        on_side = (lambda x: offset(x) < 0) if tie['prefer'] == 'RIGHT' else (lambda x: offset(x) >= 0)
        pool = [x for x in tied if on_side(x)] or tied
        middle = min(pool, key=lambda x: (distance(x), x['detection_index']))
        rule = dict(rule='MIDDLE_TIE_PREFER_' + tie['prefer'], tolerance_m=tie['tolerance_m'], nearest_m=nearest,
                    tied=sorted(x['detection_index'] for x in tied), nearest_detection=min(items, key=lambda x: (distance(x), x['detection_index']))['detection_index'])
    if record is not None:
        record.update(rule, middle=middle['detection_index'])
    rest = [x for x in items if x is not middle]
    left = sorted([x for x in rest if offset(x) >= 0], key=lambda x: (round(offset(x), 4), x['detection_index']))
    right = sorted([x for x in rest if offset(x) < 0], key=lambda x: (round(-offset(x), 4), x['detection_index']))
    return [middle] + left + right


def box_centre_m(box):
    """Centre of a measured box in base_link (mean of its measured corners)."""
    measured = box.get('measured_box') if isinstance(box.get('measured_box'), dict) else None
    corners = (measured or {}).get('corners_m') or box.get('corners_m')
    if corners:
        return np.asarray(corners, float).reshape(-1, 3).mean(axis=0)
    return np.asarray(box['pose'], float)[:3, 3]


def skip_grip_failed(order, boxes, failed, tolerance_m):
    """``order`` without the cartons whose grip failed earlier in this job (grip_failed_target).

    Each failed carton is matched to the measured box of this frame whose centre
    is nearest to its measured centre, within ``tolerance_m``. A matched box
    stays in the scene (an obstacle, a support, a neighbour, "resting on top"
    as before); it only leaves the search order. A layer left without a
    searchable box is dropped from ``layers``. Returns (order, skipped records).
    """
    if not failed:
        return order, []
    centres = {int(b['detection_index']): box_centre_m(b) for b in boxes}
    matched = {}
    for f in failed:
        best = None
        for index, c in centres.items():
            d = float(np.linalg.norm(c - np.asarray(f['centre_m'], float)))
            if d <= tolerance_m and (best is None or d < best[1]):
                best = (index, d)
        if best is not None and best[0] not in matched:
            matched[best[0]] = dict(detection_index=best[0], reason='GRIP_FAILED_EARLIER_IN_JOB', distance_m=round(best[1], 4),
                                    failed_round=f['round'], failed_task_id=f['task_id'], failed_target_id=f['target_id'])
    searched = set(order['order'])
    skipped = [r for i, r in sorted(matched.items()) if i in searched]
    ids = {r['detection_index'] for r in skipped}
    layers = []
    for layer in order['layers']:
        kept = [i for i in layer['order'] if i not in ids]
        if kept:
            layers.append(dict(layer, order=kept, **({} if kept == layer['order'] else
                                                     dict(grip_failed_skipped=[i for i in layer['order'] if i in ids]))))
    return dict(order, order=[i for i in order['order'] if i not in ids], skipped=list(order['skipped']) + skipped, layers=layers,
                grip_failed_skipped=skipped), skipped


# -- the job --------------------------------------------------------------------

# unmeasurable_frame_retry (job 0354be46 round 2, 2026-12-23: a person stood in front of the camera, nothing could be measured
# and the job ended): the same round waits and takes another frame. Nothing moves meanwhile; people are not detected.
UNMEASURABLE_FRAME_RETRY_MODE = 'WAIT_AND_CAPTURE_AGAIN'
# target_order.unresolved_outside_channel (job b1745f8f: a table corner beyond the side panel cut the batch short): an
# unmeasured face lying wholly outside the stack channel is no carton of the layer. It stays a scene obstacle.
UNRESOLVED_OUTSIDE_CHANNEL_MODE = 'WHOLLY_OUTSIDE_THE_CHANNEL_IS_NOT_OF_THE_LAYER'


class JobEnded(Exception):
    def __init__(self, reason, detail=''):
        super().__init__(f'{reason}: {detail}' if detail else reason)
        self.reason = reason
        self.detail = detail


class ContinuousJob:
    """Background driver of consecutive single-carton cycles on one TaskManager.

    ``manager`` is the entry's TaskManager (or a fake with the same members).
    ``notify(kind, value)`` reports to the UI: 'job' with the job status after
    every change. The job thread never touches Tk.
    """
    POLL_S = 0.05

    def __init__(self, manager, config, notify=lambda *_: None, clock=time.monotonic, record_root=None,
                 execute_gate=lambda: []):
        self.manager = manager
        # The UI's execute-button device blockers (enabled, alarm, data valid,
        # controller payload, execution lock), minus the manual-only ones.
        self.execute_gate = execute_gate
        self.config = config
        self.notify = notify
        self.clock = clock
        self.settings = settings(config)
        self.job_id = uuid.uuid4().hex
        root = Path(record_root or config['record_root'])
        self.folder = root / 'jobs' / self.job_id
        self.stop_requested = threading.Event()
        self.operator_clear = threading.Event()
        self.arm_at_release = False   # a round ended at its release pose (batch.next_carton_start RELEASE_POSE_DIRECT)
        self.state = 'IDLE'
        self.detail = ''
        self.rounds = []
        self.end = None
        self.thread = None
        self.first_q_start = None
        self.expected_start = None
        self.generation = None
        self.release_s = None
        # TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT: each layer's middle line, fixed at its first frame (B7).
        self.layers_state = []
        # grip_failed_target SKIP_REST_OF_JOB: the cartons whose grip failed in this job (measured centres).
        self.grip_failed_targets = []
        self.lock = threading.Lock()

    # -- public -------------------------------------------------------------
    @property
    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self):
        m = self.manager
        problems = config_issues(self.config)
        if problems:
            raise ValueError('连续作业配置不完整：\n' + '\n'.join(problems))
        if m.active:
            raise ValueError('已有活动任务或操作，不能开始连续作业')
        if m.vacuum.holding:
            raise ValueError('吸具可能仍持箱：不能开始连续作业，请现场处置')
        if m.cycle is not None and m.cycle.state == 'STOP_UNCONFIRMED':
            raise ValueError('停止未确认：不能开始连续作业')
        # The operator's click starts a new job: an earlier stop must not cancel its planning (2026-12-16).
        clear = getattr(m, 'clear_stop_request', None)
        earlier_stop = bool(clear()) if clear is not None else False
        self.folder.mkdir(parents=True, exist_ok=False)
        self.generation = m.backend.observation_generation
        self.started_utc_ns = time.time_ns()
        self._event(kind='job_started', settings=self.settings, generation=self.generation,
                    physical_result='NOT_RUN', **(dict(earlier_stop_cleared=True) if earlier_stop else {}))
        self._set('STARTING', '连续作业已开始')
        # 5d (user decision P): pure-function native replies reused inside this job only.
        planner = getattr(m, 'planner', None)
        if planner is not None and hasattr(planner, 'job_cache_begin'):
            cache = planner.job_cache_begin(self.folder.name)
            if cache is not None:
                self._event(kind='job_cache_started', **cache)
        self.thread = threading.Thread(target=self._run, daemon=True, name='continuous-job')
        self.thread.start()

    def stop(self, reason='OPERATOR_STOP'):
        """Operator stop: stops the current cycle too (never releases a held load)."""
        self.stop_requested.set()
        self.stop_reason = reason
        self.operator_clear.set()
        self.manager.stop()
        self._wake()

    def _wake(self):
        changed = getattr(self.manager, 'changed', None)
        if changed is not None:
            with changed:
                changed.notify_all()

    def _sleep(self):
        """One wait step: the manager's change notification (3c, 2026-12-03) when it
        has one, with a 0.5 s safety timeout; else the fixed poll (unchanged)."""
        changed = getattr(self.manager, 'changed', None)
        if changed is None:
            time.sleep(self.POLL_S)
            return
        with changed:
            changed.wait(0.5)

    def confirm_receiver_clear(self):
        """OPERATOR_CONFIRM_EACH: the operator confirms the release region is clear."""
        self._event(kind='operator_confirmed_receiver_clear')
        self.operator_clear.set()

    def status(self):
        with self.lock:
            return dict(job_id=self.job_id, state=self.state, detail=self.detail, batch=getattr(self, 'batch_no', None),
                        batch_position=(self.rounds[-1].get('batch_position') if self.rounds else None),
                        completed=_carried(self.rounds),
                        **({} if not self._pressure_record_only() else dict(flow_completed=_flow_completed(self.rounds), pressure_record_only=True)),
                        grip_failed_rounds=sum(1 for r in self.rounds if r.get('grip_failed')),
                        carton_still_present_rounds=sum(1 for r in self.rounds if r.get('carton_still_present')),
                        **({} if 'grip_failed_target' not in self.settings else
                           dict(grip_failed_targets=[dict(f) for f in self.grip_failed_targets])),
                        max_cartons=self.settings['max_cartons'], rounds=[dict(r) for r in self.rounds],
                        end=None if self.end is None else dict(self.end), folder=str(self.folder))

    # -- records --------------------------------------------------------------
    def _event(self, **event):
        event = dict(job_id=self.job_id, host_monotonic_s=self.clock(), host_utc_ns=time.time_ns(), **event)
        try:
            with open(self.folder / 'events.jsonl', 'a', encoding='utf-8') as f:
                f.write(json.dumps(event, ensure_ascii=False, default=_json_default) + '\n')
                f.flush()
        except OSError as e:
            raise JobEnded('RECORD_WRITE_FAILED', str(e)) from e

    def _write_job(self):
        status = self.status()
        cycles = [r.get('physical_result') for r in status['rounds'] if r.get('cycle_state')]
        if cycles and status['end'] is not None and all(p == 'PHYSICAL_CYCLE_COMPLETE' for p in cycles):
            physical_result = 'PHYSICAL_JOB_COMPLETE'
        elif any(p == 'PHYSICAL_CYCLE_COMPLETE' for p in cycles):
            physical_result = 'NOT_COMPLETE'
        else:
            physical_result = 'NOT_RUN'
        record = dict(status, schema='eco65_continuous_job_v1', layer_lines=list(self.layers_state), task_ids=[r['task_id'] for r in status['rounds'] if r.get('task_id')],
                      settings=self.settings, config_path=self.config.get('config_path'), physical_result=physical_result)
        try:
            path = self.folder / 'job.json'
            path.with_suffix('.tmp').write_text(json.dumps(record, ensure_ascii=False, indent=2, default=_json_default))
            path.with_suffix('.tmp').replace(path)
        except OSError as e:
            raise JobEnded('RECORD_WRITE_FAILED', str(e)) from e

    def _set(self, state, detail=''):
        with self.lock:
            self.state = state
            self.detail = detail
        try:
            self.notify('job', self.status())
        except Exception:
            pass

    # -- the loop -------------------------------------------------------------
    def _run(self):
        if self.settings.get('batch'):
            return self._run_batches()
        try:
            self._write_job()
            expiries = 0
            while True:
                self._check_stop()
                # A round whose grip was not confirmed (grip_failure_policy,
                # user decision 2026-12-01) completes its flow but carries
                # nothing: it is not a carton. Consecutive such rounds end the
                # job (MAX_CONSECUTIVE_GRIP_FAILURES, implementer's value).
                done = self._count_toward_limit()
                if done >= self.settings['max_cartons']:
                    raise JobEnded('CARTON_COUNT_REACHED', self._count_text(done))
                streak = self._grip_failed_streak()
                if streak >= MAX_CONSECUTIVE_GRIP_FAILURES and 'grip_failed_streak' not in self.settings:
                    raise JobEnded('GRIP_FAILED_REPEATEDLY', f'连续 {streak} 轮')
                if self.rounds:
                    self._between_rounds()
                round_record = dict(round=len(self.rounds) + 1)
                with self.lock:
                    self.rounds.append(round_record)
                outcome = self._round(round_record)
                self._write_job()
                if outcome == 'PLAN_EXPIRED':
                    expiries += 1
                    with self.lock:
                        self.rounds.remove(round_record)
                    self._event(kind='plan_expired_reobserve', count=expiries, task_id=round_record.get('task_id'))
                    if expiries > self.settings['max_plan_expiries']:
                        raise JobEnded('PLAN_EXPIRED_REPEATEDLY', f'{expiries} 次')
                    continue
                expiries = 0
        except JobEnded as e:
            self._finish(e.reason, e.detail)
        except Exception as e:  # never leave the job silently running
            self._finish('JOB_ERROR', f'{type(e).__name__}: {e}')

    def _finish(self, reason, detail):
        if self.stop_requested.is_set() and reason not in ('OPERATOR_STOP',):
            detail = f'{reason} {detail}'.strip()
            reason = 'OPERATOR_STOP'
        label = END_REASONS.get(reason, reason) + (f'：{detail}' if detail else '')
        with self.lock:
            self.end = dict(reason=reason, label=END_REASONS.get(reason, reason), detail=detail, utc_ns=time.time_ns())
            # The final job.json records the ended state (it used to keep the last running state, e.g. PLANNING).
            self.state = 'ENDED'; self.detail = label
        planner = getattr(self.manager, 'planner', None)
        cache = planner.job_cache_end(reason) if planner is not None and hasattr(planner, 'job_cache_end') else None
        recorder = getattr(self.manager, 'gc_recorder', None)
        unfrozen = recorder.job_end() if recorder is not None else None
        try:
            if cache is not None:
                self._event(kind='job_cache_ended', **cache)
            if unfrozen is not None:
                self._event(kind='ui_gc_job_end', **unfrozen)
            stop_frame = self._record_stop_frame(reason)
            if stop_frame is not None:
                self._event(kind='stop_frame_recorded', **stop_frame)
            self._event(kind='job_ended', reason=reason, detail=detail, physical_result='NOT_RUN')
            self._write_job()
        except JobEnded as e:
            with self.lock:
                self.end['record_error'] = e.detail
        self._set('ENDED', label)

    def _record_stop_frame(self, reason):
        """The frame of the round that ended the job at its observation (STOP_FRAME_REASONS, no task record of its
        own yet) as a record: a standing observation is written like a standing diagnostic (observation, detections,
        segmentation, geometry and scene), an operator observation already has its task record. Stored in the round
        record (``stop_frame``). Record only; a failure here is recorded and never changes the end of the job."""
        if reason not in STOP_FRAME_REASONS:
            return None
        with self.lock:
            last = self.rounds[-1] if self.rounds else None
            if last is None or last.get('task_id') or not last.get('observation_id'):
                return None
            oid = last['observation_id']; round_no = last.get('round')
        m = self.manager
        try:
            standing = getattr(m, 'standing', None)
            observation = getattr(m, 'observation', None)
            if (standing is not None and standing.observation.frame.observation_id == oid
                    and hasattr(m, 'write_standing_diagnostic')):
                task = m.write_standing_diagnostic(standing, f'JOB_ENDED_{reason}', state='JOB_STOP_FRAME')
                entry = dict(status='WRITTEN', task_id=task, source='STANDING_OBSERVATION_WRITTEN_AT_JOB_END')
            elif (observation is not None and observation.frame.observation_id == oid and getattr(m, 'task_id', None)
                  and (Path(m.config['record_root'])/m.task_id).is_dir()):
                entry = dict(status='WRITTEN', task_id=m.task_id, source='OBSERVATION_TASK_RECORD')
            else:
                entry = dict(status='NOT_WRITTEN', why='OBSERVATION_NO_LONGER_HELD')
        except Exception as e:      # record only
            entry = dict(status='NOT_WRITTEN', why=f'{type(e).__name__}: {e}'[:300])
        entry = dict(entry, round=round_no, observation_id=oid, reason=reason, basis=STOP_FRAME_BASIS)
        with self.lock:
            last['stop_frame'] = entry
        return entry

    def _check_stop(self):
        if self.stop_requested.is_set():
            raise JobEnded('OPERATOR_STOP')

    def _wait(self, condition, timeout_s, label):
        deadline = self.clock() + timeout_s
        while not condition():
            self._check_stop()
            if self.clock() > deadline:
                raise JobEnded('OBSERVATION_TIMEOUT', label)
            self._sleep()

    def _check_session(self):
        m = self.manager
        if m.backend.observation_generation != self.generation:
            raise JobEnded('SESSION_CHANGED', f'generation {self.generation} -> {m.backend.observation_generation}')
        states = {k: m.backend.device_state(k) for k in ('camera', 'robot', 'vacuum')}
        from ..single_carton.cycle import dry_run_policy
        # In commissioning the vacuum device status describes the pressure
        # heartbeat only. The shared lift link is still checked independently.
        debug = debug_removal(self.config.get('vacuum'))
        if debug:
            m.vacuum.check_shared_board()
        needed = ('camera', 'robot') if debug or dry_run_policy(self.config) is not None else ('camera', 'robot', 'vacuum')
        bad = {k: states[k] for k in needed if states[k] != '数据有效'}
        if bad:
            raise JobEnded('DEVICE_DATA_INVALID', json.dumps(bad, ensure_ascii=False))

    def _between_rounds(self):
        """Preconditions of AGENTS 11-16 section 6 before the next round starts."""
        m = self.manager
        c = m.cycle
        if c is None or c.state != 'COMPLETE':
            raise JobEnded('CYCLE_NOT_COMPLETE', getattr(c, 'state', None) or 'NO_CYCLE')
        if getattr(c, 'dry_run', None):
            raise JobEnded('DRY_RUN_NO_RELEASE')
        # Both cycle structures reach COMPLETE only after the release pressure
        # rule held (four-segment: at q_start; separated: at q_release, which
        # also sets release_confirmed before the empty return).
        status=c.status()
        attempted_debug_release=(debug_removal(self.config.get('vacuum')) and status.get('debug_external_removal')
                                 and status.get('cycle_release_command_attempted') and status.get('release_confirmed'))
        if not status.get('cycle_release_command_sent') and not attempted_debug_release:
            raise JobEnded('RELEASE_NOT_CONFIRMED')
        if m.vacuum.holding:
            raise JobEnded('LOAD_MAY_BE_HELD')
        # The next round starts where this one ended: q_start, or the
        # tool-down release pose (release_pose, user decision 2026-11-26).
        # The next round starts where this one ended (Cycle.end_q): q_start, the
        # four-segment tool-down release, or the observation arm (return_to).
        end_q = getattr(c, 'end_q', None)
        if end_q is not None:
            self.expected_start = np.asarray(end_q(), float)
        else:   # stand-ins without end_q
            release_q = getattr(c, 'release_q', None)
            separated = getattr(c, 'q_release', None) is not None
            self.expected_start = None if release_q is None or separated else np.asarray(release_q(), float)
        self._check_session()
        receiver = self.settings['receiver_clearing']
        release = getattr(c, 'release_s', None)
        if receiver.get('wait_position') == 'BEFORE_TRANSFER':
            # The wait moves to the next carton's transfer (Cycle.transfer_gate).
            self._event(kind='receiver_clearing', mode=receiver['mode'], clearing_time_s=receiver['clearing_time_s'],
                        basis=receiver['basis'], wait_position='BEFORE_TRANSFER', wait_position_basis=receiver['wait_position_basis'],
                        t_release_monotonic_s=release, gate='MOVED_BEFORE_THE_NEXT_TRANSFER',
                        evidence='USER_FIELD_CONFIRMATION_NOT_SENSOR_EVIDENCE')
            # The next frame is received after this release confirmation.
            self.clear_s = release if release is not None else self.clock()
            return
        if receiver['mode'] == 'USER_CONFIRMED_SELF_CLEARING':
            wait = receiver['clearing_time_s']
            self._set('RECEIVER_CLEARING', f'等待落箱自动清空 {wait:.1f} s（用户确认，非传感器证据）')
            end = self.release_s + wait
            while self.clock() < end:
                self._check_stop()
                time.sleep(min(self.POLL_S, max(0., end - self.clock())))
            self._event(kind='receiver_clearing', mode=receiver['mode'], clearing_time_s=wait, basis=receiver['basis'],
                        evidence='USER_FIELD_CONFIRMATION_NOT_SENSOR_EVIDENCE')
        elif receiver['mode'] == 'OPERATOR_CONFIRM_EACH':
            self.operator_clear.clear()
            self._set('WAIT_OPERATOR_CLEAR', '请确认落箱位已清空，然后点“落箱位已清空”')
            while not self.operator_clear.is_set():
                self._check_stop()
                time.sleep(self.POLL_S)
            self._check_stop()
        self.clear_s = self.clock()

    def _observe(self, round_record):
        retry = self.settings.get('unmeasurable_frame_retry')
        after = None
        for attempt in range(1, (retry['attempts'] if retry else 0) + 2):
            try:
                return self._observe_once(round_record, after)
            except JobEnded as e:
                if e.reason != 'NO_PLANNABLE_TARGET' or retry is None or attempt > retry['attempts']:
                    raise
                self._event(kind='unmeasurable_frame_retry', round=round_record['round'], attempt=attempt, attempts=retry['attempts'],
                            wait_s=retry['wait_s'], observation_id=round_record.get('observation_id'), basis=retry['basis'])
                self._set('OBSERVING', f'本帧量不出任何箱子，{retry["wait_s"]:.0f} s 后重新取景（{attempt}/{retry["attempts"]}）；请离开画面')
                end = self.clock() + retry['wait_s']
                while self.clock() < end:
                    self._check_stop()
                    time.sleep(min(self.POLL_S, max(0., end - self.clock())))
                self._check_stop(); self._check_session()
                after = self.clock()   # only a frame exposed after the wait

    def _observe_once(self, round_record, after=None):
        m = self.manager
        not_before = after if after is not None else self.clear_s if self.rounds[:-1] else None
        self._set('OBSERVING', f'第 {round_record["round"]} 轮：停稳取景，检测 / 分割 / 测量')
        from ..single_carton.config import observation_mode
        settings = observation_mode(self.config)
        if settings['mode'] == 'CONTINUOUS_STANDING':
            requested = self.clock()
            # after_cycle (decision Q): the capture already started at COMPLETE;
            # wait for it instead of asking for another one.
            immediate = ((settings.get('after_cycle') or {}).get('mode') == 'RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE'
                         and not_before is not None and after is None)
            if not immediate:
                m.request_standing_refresh()
            def ready():
                s = m.standing
                if s is None or m.observation is not s.observation:
                    return False
                return s.observation.frame.stamp.received_monotonic_ns / 1e9 >= (not_before or requested)
            self._wait(ready, self.settings['observation_timeout_s'], '常驻观测刷新')
        else:
            try:
                m.observe()
            except Exception as e:
                raise JobEnded('OBSERVATION_FAILED', str(e)) from e
        observation = m.observation
        if observation is None:
            raise JobEnded('OBSERVATION_FAILED', m.reason)
        exposure_s = observation.frame.stamp.received_monotonic_ns / 1e9
        if not_before is not None and exposure_s < not_before:
            raise JobEnded('OBSERVATION_FAILED', 'FRAME_NOT_AFTER_RELEASE')
        q = np.asarray(observation.q_start, float)
        if self.first_q_start is None:
            self.first_q_start = q
        else:
            from ..single_carton.cycle import AT_START_RAD
            expected = getattr(self, 'expected_start', None)
            expected = self.first_q_start if expected is None else expected
            offset = float(np.max(np.abs(q - expected)))
            if offset > AT_START_RAD:
                raise JobEnded('START_MOVED', f'{np.rad2deg(offset):.3f}° > {np.rad2deg(AT_START_RAD):.3f}°')
        detections = len(getattr(m.result, 'detections', None) or ())
        round_record.update(observation_id=observation.frame.observation_id, detections=detections,
                            measured_boxes=[b['detection_index'] for b in m.boxes],
                            unresolved=[dict(detection_index=r.get('detection_index'), reason=r.get('reason')) for r in m.rejected])
        if detections == 0:
            raise JobEnded('NO_TARGET_DETECTED', '本帧无检测')
        if m.phase != 'TARGET_READY' or not m.boxes:
            raise JobEnded('NO_PLANNABLE_TARGET', (m.reason or '')[:300])
        return observation

    # -- grip_failed_target (user decision 2026-12-07) ------------------------------
    def _done(self):
        return _carried(self.rounds)

    def _count_toward_limit(self):
        """Rounds counted against max_cartons: the confirmed cartons, or under grip_failed_streak (user decision
        2026-12-14) every round that completed its flow."""
        if 'grip_failed_streak' in self.settings or self._pressure_record_only():
            return _flow_completed(self.rounds)
        return _carried(self.rounds)

    def _pressure_record_only(self):
        """vacuum.pressure_record_only (user decision 2026-12-16): no round's suction result changes the job's flow."""
        from ..single_carton.vacuum import pressure_record_only
        return pressure_record_only((self.config or {}).get('vacuum')) is not None

    def _count_text(self, done):
        if self._pressure_record_only():
            return f'{done} 轮（压力显示吸住 {_carried(self.rounds)} 箱；压力只记录，不影响流程）'
        return f'{done} 箱' if 'grip_failed_streak' not in self.settings else f'{done} 轮（吸附确认 {_carried(self.rounds)} 箱）'

    def _grip_failed_streak(self):
        # A carton seen still in place (taken_gone, only with taken_presence REQUIRE_GONE) counts like a failed grip.
        streak = 0
        for r in reversed(self.rounds):
            if not _not_carried(r):
                break
            streak += 1
        return streak

    def _remember_grip_failed(self, record, target, boxes=()):
        """The carton of this grip-failed round is still on the stack: kept as an obstacle for the rest of this
        batch; SKIP_REST_OF_JOB never searches it again in this job, SEARCHED_AGAIN_NEXT_OBSERVATION searches it
        again from the next observation on (user decision 2026-12-11)."""
        box = target
        if not ((target.get('measured_box') or {}).get('corners_m') or target.get('corners_m')):
            box = next((b for b in boxes if b['detection_index'] == target['detection_index']), target)
        entry = dict(round=record['round'], task_id=record.get('task_id'), target_id=target.get('id'),
                     detection_index=int(target['detection_index']), observation_id=record.get('observation_id'),
                     centre_m=[round(float(x), 6) for x in box_centre_m(box)])
        mode = self.settings['grip_failed_target']['mode']
        with self.lock:
            self.grip_failed_targets.append(entry)
            record['grip_failed_target'] = dict(mode=mode, kept_on_stack_as_obstacle=True,
                                                searched_again='NEXT_OBSERVATION' if mode == 'SEARCHED_AGAIN_NEXT_OBSERVATION' else False)
        self._event(kind='grip_failed_target_kept_for_this_batch' if mode == 'SEARCHED_AGAIN_NEXT_OBSERVATION'
                    else 'grip_failed_target_skipped_for_job', **entry, policy=self.settings['grip_failed_target'])
        return entry

    def _skip_grip_failed(self, order, boxes):
        policy = self.settings.get('grip_failed_target')
        if policy is None or not self.grip_failed_targets or policy['mode'] == 'SEARCHED_AGAIN_NEXT_OBSERVATION':
            return order
        return skip_grip_failed(order, boxes, list(self.grip_failed_targets), policy['match_tolerance_m'])[0]

    @staticmethod
    def _no_target(order):
        if order.get('grip_failed_skipped') and not order['order']:
            return JobEnded('ONLY_GRIP_FAILED_TARGETS_LEFT', json.dumps(order['grip_failed_skipped'], ensure_ascii=False))
        return JobEnded('NO_ELIGIBLE_TARGET', json.dumps(order['skipped'], ensure_ascii=False))

    def _round(self, round_record):
        m = self.manager
        observation = self._observe(round_record)
        camera = np.asarray(observation.world_camera, float)[:3, 3]
        order = target_order(m.boxes, m.rejected, self.settings['target_order'], camera, layers_state=self.layers_state)
        order = self._skip_grip_failed(order, m.boxes)
        round_record['target_order'] = order
        self._event(kind='round_observed', round=round_record['round'], observation_id=round_record['observation_id'],
                    detections=round_record['detections'], target_order=order)
        if not order['order']:
            raise self._no_target(order)
        self._check_stop()
        self._set('PLANNING', f'第 {round_record["round"]} 轮：按顺序 {order["order"]} 规划')
        gate = self._receiver_gate(round_record)
        try:
            m.prepare_plan(list(order['order']))
        except Exception as e:
            round_record.update(task_id=m.task_id, planning='FAILED', reason=str(e)[:500])
            self._event(kind='round_planning_failed', round=round_record['round'], task_id=m.task_id, reason=str(e)[:2000],
                        evidence=getattr(e, 'evidence', None))
            if self.stop_requested.is_set():
                raise JobEnded('OPERATOR_STOP')
            raise JobEnded('NO_COMPLETE_PLAN', str(e)[:300]) from e
        finally:
            # Consumed at the planner's task start; never left for a later (manual) plan.
            if getattr(m, 'planner', None) is not None:
                m.planner.next_drop_obstacle = None
        plan = m.plan
        round_record.update(task_id=m.task_id, planning='PLAN_READY', target=plan['target']['id'],
                            target_detection_index=plan['target']['detection_index'])
        self._event(kind='round_plan_ready', round=round_record['round'], task_id=m.task_id, target=plan['target']['id'],
                    target_detection_index=plan['target']['detection_index'], plan_remaining_s=m.plan_remaining_s())
        self._check_stop()
        self._check_session()
        blockers = list(self.execute_gate() or ())
        if blockers:
            round_record.update(execution='REFUSED', reason='、'.join(blockers))
            self._event(kind='round_execution_refused', round=round_record['round'], task_id=m.task_id, blockers=blockers)
            raise JobEnded('EXECUTION_REFUSED', '、'.join(blockers))
        self._set('EXECUTING', f'第 {round_record["round"]} 轮：执行 {plan["target"]["id"]}')
        if gate is not None:
            m.cycle.transfer_gate = gate
        try:
            m.execute()
        except Exception as e:
            text = str(e)
            round_record.update(execution='REFUSED', reason=text[:500])
            self._event(kind='round_execution_refused', round=round_record['round'], task_id=m.task_id, reason=text[:2000])
            if 'PLAN_EXPIRED_REPLAN' in text and not self.stop_requested.is_set():
                return 'PLAN_EXPIRED'
            raise JobEnded('EXECUTION_REFUSED', text[:300]) from e
        self._wait_cycle(round_record)
        if round_record.get('grip_failed') and self.settings.get('grip_failed_target') is not None:
            self._remember_grip_failed(round_record, plan['target'], m.boxes)
        return 'COMPLETE'

    def _receiver_gate(self, round_record):
        """BEFORE_TRANSFER (decision L): the gate for this round's transfer, and the
        previous drop envelope for its approach/contact/detach planning; None otherwise.

        The gate counts from the latest release pressure confirmation of this
        process (also across a stop and a new job). Without such a release there
        is no gate (first carton). A release whose drop envelope is unknown is
        waited for here in full before planning, as before.
        """
        receiver = self.settings['receiver_clearing']
        planner = getattr(self.manager, 'planner', None)
        if planner is not None:
            planner.next_drop_obstacle = None
        if receiver.get('wait_position') != 'BEFORE_TRANSFER':
            return None
        last = getattr(self.manager, 'last_release', None)
        if not last:
            round_record['receiver_gate'] = dict(status='NO_PREVIOUS_RELEASE_NO_GATE')
            return None
        clearing = receiver['clearing_time_s']
        opens = last['monotonic_s'] + clearing
        evidence = dict(t_release_monotonic_s=last['monotonic_s'], clearing_time_s=clearing, opens_monotonic_s=opens,
                        source_task_id=last['task_id'], basis=receiver['wait_position_basis'])
        if self.clock() < opens and last.get('drop') is None:
            self._set('RECEIVER_CLEARING', f'上一箱落点包络未知：规划前等满 {clearing:.1f} s')
            while self.clock() < opens:
                self._check_stop()
                time.sleep(min(self.POLL_S, max(0., opens - self.clock())))
            evidence['waited_before_planning'] = 'DROP_ENVELOPE_UNKNOWN'
        elif self.clock() < opens and planner is not None:
            planner.next_drop_obstacle = last['drop']
            evidence['previous_drop_planned_as_obstacle'] = last['drop']['object']['id']
        round_record['receiver_gate'] = {k: v for k, v in evidence.items() if k != 'basis'}
        self._event(kind='receiver_gate', round=round_record['round'], **evidence)
        return dict(remaining_s=lambda: opens - self.clock(), evidence=evidence)

    def _wait_cycle(self, round_record):
        from ..single_carton.cycle import TERMINAL
        m = self.manager
        c = m.cycle
        last = None
        while c.state not in TERMINAL:
            if c.state != last:
                last = c.state
                self._set('EXECUTING', f'第 {round_record["round"]} 轮：{c.state}')
            self._sleep()
        status = c.status()
        round_record.update(cycle_state=c.state, cycle_reason=c.reason, physical_result=status.get('physical_result'),
                            release_confirmed=status.get('release_confirmed'), grip_failed=bool(status.get('grip_failed')),
                            **({} if status.get('pressure_evidence') is None else dict(pressure_evidence=status['pressure_evidence'])))
        self.release_s = self.clock()
        self._event(kind='round_cycle_terminal', round=round_record['round'], task_id=m.task_id, cycle=status)
        # ui_gc (round 3 task 3.2): this process's collections since the previous round, into the job record.
        recorder = getattr(m, 'gc_recorder', None)
        if recorder is not None:
            collections, dropped = recorder.drain()
            self._event(kind='ui_gc', round=round_record['round'], task_id=m.task_id, collections=collections, dropped=dropped,
                        during_cycle_over_20ms=[c for c in collections if c['duration_s'] > .02 and c.get('cycle_state') not in
                                                (None, 'IDLE', 'PLAN_READY', 'COMPLETE', 'FAILED', 'CANCELLED', 'STOP_UNCONFIRMED')])
        if c.state != 'COMPLETE':
            raise JobEnded('CYCLE_NOT_COMPLETE', f'{c.state} {c.reason}')

    # -- batch pick from one observation (task 2026-12-03 step 6, decisions B1-B8) ------
    def _run_batches(self):
        """Batch mode: one observation (the batch head) plans the first carton; each
        later carton of the same frame is planned while the previous one executes,
        checked by the local depth recheck and promoted at its COMPLETE (6c-6e)."""
        try:
            self._write_job()
            self.batch_no = 0
            while True:
                self._check_stop()
                done = self._count_toward_limit()
                if done >= self.settings['max_cartons']:
                    raise JobEnded('CARTON_COUNT_REACHED', self._count_text(done))
                streak = self._grip_failed_streak()
                if streak >= MAX_CONSECUTIVE_GRIP_FAILURES and 'grip_failed_streak' not in self.settings:
                    raise JobEnded('GRIP_FAILED_REPEATEDLY', f'连续 {streak} 轮')
                if self.rounds:
                    self._between_rounds()
                self.batch_no += 1
                self._batch()
                self._write_job()
        except JobEnded as e:
            self._finish(e.reason, e.detail)
        except Exception as e:
            self._finish('JOB_ERROR', f'{type(e).__name__}: {e}')

    def _new_round(self, **fields):
        record = dict(round=len(self.rounds) + 1, **fields)
        with self.lock:
            self.rounds.append(record)
        return record

    def _batch_queue(self, order, boxes, rejected, camera):
        """The batch: measured boxes of the first layer in order, up to the first carton of that
        layer this frame cannot measure (it belongs to another view, 6c)."""
        if not order['order']:
            return [], dict(reason='NO_ELIGIBLE_TARGET')
        layer = order['layers'][0]
        members = list(layer['order'])
        unresolved = [o for o in (_item_from_rejected(r, camera, DEFAULT_HIDDEN_EXTENT_M,
                                                      self.settings['target_order'].get('unresolved_top_face'))
                                  for r in rejected or ()) if o]
        band = [o for o in unresolved if abs(o['top'] - layer['top_m']) <= order['layer_tolerance_m']]
        stop = None; ignored = {}
        if band and layer.get('line'):
            axis = np.asarray(layer['line']['left_axis_base_xy'], float); middle = layer['line']['middle_m']
            if self.settings['target_order'].get('unresolved_outside_channel') is not None:
                low, high = self.settings['target_order']['channel_lateral_bounds_m']
                out = {o['detection_index'] for o in band
                       if float((o['xy'] @ axis).min()) > high or float((o['xy'] @ axis).max()) < low}
                if out:
                    ignored = dict(unresolved_outside_channel=sorted(out)); band = [o for o in band if o['detection_index'] not in out]
            items = [_item_from_box(b) for b in boxes if b['detection_index'] in members] + band
            offset = lambda x: float(np.dot(x['centre'], axis)) - middle
            ranked = middle_left_right_order(items, offset, self.settings['target_order'].get('middle_tie'),
                                             two=self.settings['target_order'].get('two_carton_layer'), layer_count=len(items))
            queue = []
            for x in ranked:
                if not x['resolved']:
                    stop = x['detection_index']; break
                queue.append(x['detection_index'])
            return queue, dict(stopped_at_unresolved=stop, layer_top_m=layer['top_m'], **ignored)
        return members, dict(stopped_at_unresolved=None, layer_top_m=layer['top_m'])

    def _gate_only(self, record):
        """The receiver gate of an already planned in-batch carton (decision L)."""
        receiver = self.settings['receiver_clearing']
        last = getattr(self.manager, 'last_release', None)
        if receiver.get('wait_position') != 'BEFORE_TRANSFER' or not last:
            return None
        opens = last['monotonic_s'] + receiver['clearing_time_s']
        evidence = dict(t_release_monotonic_s=last['monotonic_s'], clearing_time_s=receiver['clearing_time_s'], opens_monotonic_s=opens,
                        source_task_id=last['task_id'], basis=receiver['wait_position_basis'])
        record['receiver_gate'] = {k: v for k, v in evidence.items() if k != 'basis'}
        return dict(remaining_s=lambda: opens - self.clock(), evidence=evidence)

    def _execute(self, record, gate, *, field_decision=None):
        m = self.manager
        self._check_stop(); self._check_session()
        if ((m.plan.get('receiver_drop_assumption') or {}).get('conditional_detach') and
                gate is not None):
            # Empty and stopped. Do not grip for a conditional detach before the previous gate opens.
            while gate['remaining_s']()>0:
                self._check_stop()
                self._check_session()
                time.sleep(self.POLL_S)
        blockers = list(self.execute_gate() or ())
        if blockers:
            record.update(execution='REFUSED', reason='、'.join(blockers))
            self._event(kind='round_execution_refused', round=record['round'], task_id=m.task_id, blockers=blockers)
            raise JobEnded('EXECUTION_REFUSED', '、'.join(blockers))
        from ..single_carton.perception import stationary_rule
        if stationary_rule(self.config) is not None:
            # stationary_rule (user decision 2026-12-14): with the relaxed stationary range a frame may be bound while
            # the arm still converges; a start between the tolerance and the hard cap is replanned from the live
            # joints (as 6d item 6) before the unchanged start check of the cycle.
            remaining = m.plan_remaining_s() if hasattr(m, 'plan_remaining_s') else self.settings['plan_validity_s']
            start = self._live_start(m.plan, self.clock() + max(0., float(remaining or 0.)))
            self._event(kind='start_before_execute', round=record['round'], task_id=m.task_id,
                        basis=stationary_rule(self.config)['basis'], **{k: v for k, v in start.items() if k != 'stationary'},
                        stationary={k: start['stationary'].get(k) for k in ('stationary', 'range_deg', 'range_limit_deg', 'speed_deg_s', 'window_s')})
            if start['action'] == 'REPLAN_FROM_ACTUAL_JOINTS':
                started = self.clock()
                try:
                    m.replan_approach(start['q_actual'])
                except Exception as e:
                    self._event(kind='start_offset_replan_failed', round=record['round'], reason=str(e)[:500])
                    raise JobEnded('START_REPLAN_FAILED', str(e)[:300]) from e
                self._event(kind='start_offset_replanned', round=record['round'], target=m.plan['target']['id'],
                            approach_replan_s=self.clock() - started, rule='BEFORE_EXECUTE_STATIONARY_RULE')
        self._set('EXECUTING', f'第 {self.batch_no} 批第 {record["batch_position"]} 箱：执行 {m.plan["target"]["id"]}')
        if field_decision is not None:
            m.cycle.field_rolling = m.cycle.guarded_layer_link = True
            if m.plan['segments'][-2]['stage']=='withdraw':
                m.cycle.after_withdraw=field_decision
            else:
                m.cycle.after_release=field_decision
        if gate is not None:
            m.cycle.transfer_gate = gate
        try:
            m.execute()
        except Exception as e:
            record.update(execution='REFUSED', reason=str(e)[:500])
            self._event(kind='round_execution_refused', round=record['round'], task_id=m.task_id, reason=str(e)[:2000])
            raise JobEnded('EXECUTION_REFUSED', str(e)[:300]) from e

    def _start_preplan(self, queue, head, taken, current_plan, current_task, q_start=None, direct=False):
        """Plan the next carton(s) of ``queue`` (in order; the first that plans is taken) in a
        background thread, on the predicted scene, from the current carton's end pose (with
        ``direct``, batch.next_carton_start RELEASE_POSE_DIRECT: its planned release pose, the
        empty return keeping the current plan's return J1, the batch head's)."""
        from ..single_carton import batch as B
        from ..single_carton.runtime import released_drop_object
        from ..single_carton import field_layered
        rolling = direct and field_layered.is_rolling(self.config)
        m = self.manager
        camera = np.asarray(head['observation'].world_camera, float)[:3, 3]
        scene, boxes, prediction = B.predicted_scene(head['scene'], head['boxes'], [b['id'] for b in taken], camera,
                                                     hidden_behind=self.settings['batch'].get('hidden_behind_taken'),
                                                     taken_pieces=self.settings['batch'].get('taken_carton_pieces'))
        return_j1 = None
        if direct:
            q_start = field_layered.successor_start(current_plan) if rolling else current_plan['q_release']
            return_j1 = float(current_plan['q_return'][0])
        if q_start is None:
            q_start = current_plan.get('q_return') or current_plan['q_start']
        drop = released_drop_object(current_plan, current_task)
        start_rule = 'PREVIOUS_CARTON_Q_RELEASE_DIRECT'
        if rolling:
            drop = field_layered.landing_obstacle(current_plan, drop)
            if current_plan['segments'][-2]['stage'] == 'withdraw':
                start_rule = 'PREVIOUS_CARTON_WITHDRAW_END'
        receiver = self.settings['receiver_clearing']
        before_transfer = receiver.get('wait_position') == 'BEFORE_TRANSFER'
        state = dict(cancel=threading.Event(), handle=None, error=None, started=self.clock(), queue=list(queue),
                     prediction=prediction, q_start=list(q_start), direct=bool(direct),
                     rolling=rolling, start_rule=start_rule, previous_task=current_task)
        if before_transfer and drop is None:
            # Round 2 (task 2026-12-05 section 2.3): without the current carton's drop envelope the
            # approach/contact/detach cannot be planned with it as an obstacle. As on the batch-head
            # path (_receiver_gate), planning waits until this carton's release confirmation plus
            # clearing_time_s; a cycle that ends without that release ends the batch.
            state['drop'] = 'UNKNOWN_PLANNING_WAITS_FOR_RELEASE_PLUS_CLEARING_TIME'
        def wait_receiver():
            clearing = receiver['clearing_time_s']
            while True:
                if state['cancel'].is_set() or self.stop_requested.is_set():
                    raise RuntimeError('CANCELLED')
                last = getattr(m, 'last_release', None)
                if last and last.get('task_id') == current_task:
                    opens = last['monotonic_s'] + clearing
                    if self.clock() >= opens:
                        state['waited_for_receiver'] = dict(t_release_monotonic_s=last['monotonic_s'], clearing_time_s=clearing,
                                                            planning_started_s=self.clock(), rule='DROP_ENVELOPE_UNKNOWN_WAITED_RELEASE_PLUS_CLEARING')
                        return
                elif m.cycle is not None and m.cycle.state in ('COMPLETE', 'FAILED', 'CANCELLED', 'STOP_UNCONFIRMED'):
                    state['drop_unknown_error'] = 'NO_RELEASE_RECORD_FOR_' + str(current_task)
                    raise RuntimeError('DROP_ENVELOPE_UNKNOWN: ' + state['drop_unknown_error'])
                time.sleep(self.POLL_S)
        def run():
            try:
                planner = getattr(m, 'planner', None)
                if rolling and drop is None:
                    raise ValueError('NO_LANDING_ENVELOPE')
                if before_transfer and drop is None:
                    wait_receiver()
                if planner is not None and before_transfer:
                    planner.next_drop_obstacle = drop
                extra = {}
                budget = self.settings['batch'].get('preplan_budget')
                if self.settings['batch'].get('preplan_deadline') == 'PLAN_VALIDITY' or budget is not None:
                    # D5 5.5: one absolute deadline, the plan validity from the planning start; preplan_budget
                    # (user decision 2026-12-14) caps it at max_s.
                    limit = self.settings['plan_validity_s'] if budget is None else min(budget['max_s'], self.settings['plan_validity_s'])
                    extra['deadline'] = time.monotonic() + limit
                    state['deadline_s'] = limit
                if return_j1 is not None:
                    extra['return_j1_rad'] = return_j1
                state['handle'] = m.preplan(list(queue), q_start=q_start, boxes=boxes, scene=scene, head=head,
                                            batch=dict(batch=self.batch_no, head_task_id=head['task_id'], taken=[b['id'] for b in taken],
                                                       **(dict(remaining=list(queue),start_rule=start_rule) if rolling else {})),
                                            cancelled=state['cancel'].is_set, **extra)
            except Exception as e:
                state['error'] = f'{type(e).__name__}: {e}'
            finally:
                if rolling and planner is not None and getattr(planner,'next_drop_obstacle',None) is drop:
                    planner.next_drop_obstacle = None
                state['finished'] = self.clock()
                self._wake()
        state['thread'] = threading.Thread(target=run, daemon=True, name='batch-preplan')
        state['thread'].start()
        self._event(kind='batch_preplan_started', batch=self.batch_no, queue=list(queue), taken=[b['id'] for b in taken],
                    q_start=list(map(float, q_start)), predicted_scene=prediction,
                    **({} if not direct else dict(q_start_rule=start_rule, return_j1_rad=return_j1)),
                    previous_drop=None if drop is None else drop['object']['id'], drop_envelope=state.get('drop', 'KNOWN' if drop else None))
        return state

    def _next_start_decision(self, holder, head, cycle, q):
        """batch.next_carton_start RELEASE_POSE_DIRECT (user decision 2026-12-09): called by the cycle's
        supervisor tick while the arm waits empty at the release pose. Cheap and never blocking:
        DIRECT only when the next carton's plan (made from this release pose) exists, the batch frame
        and the plan are valid and the measured joints are within the start hard cap of its start."""
        from ..controlled.start_policy import start_limits
        from ..single_carton.config import start_joint_check
        from ..single_carton import field_layered
        rolling = field_layered.is_rolling(self.config)
        if rolling:
            if self.manager.lift_height_changed(head['observation']) or (
                    head['observation'].generation != self.manager.backend.observation_generation):
                raise ValueError('FIELD_HANDOVER_INVALIDATED')
            if not holder.get('set'):
                return dict(action='RETURN', reason='JOB_NOT_READY')
        if not holder.get('set'):
            return dict(action='WAIT', reason='JOB_NOT_READY')
        pre = holder.get('pre')
        if getattr(cycle, 'grip_failed', False):
            return dict(action='RETURN', reason='GRIP_FAILED_BACK_TO_OBSERVATION_START')
        if pre is None or not pre.get('direct'):
            return dict(action='RETURN', reason='NO_NEXT_CARTON_IN_THIS_BATCH')
        if self.stop_requested.is_set():
            return dict(action='WAIT', reason='STOP_REQUESTED')
        waited = cycle.clock() - cycle.entered
        # layered_pick.wait_for_late_plan (field job 8cca53b0, 2026-12-23: the next plan was ready 0.5 s after the release, the
        # arm had already started back, the plan was dropped and the carton planned again from a new frame): wait at rest at the
        # release pose, as the user decided for a direct next start on 2026-12-09, until the plan's own fixed deadline at the latest.
        late = (rolling and pre['thread'].is_alive() and self.config['layered_pick'].get('wait_for_late_plan') is True
                and pre.get('deadline_s') is not None and self.clock() < pre['started'] + pre['deadline_s'])
        if rolling:
            from ..single_carton.layered_link import confirmed
            if debug_removal(self.config.get('vacuum')):
                # Only the declared external-removal procedure can stand in for
                # pressure evidence. Never turn it into a measured success.
                if (not getattr(cycle,'debug_removal',False) or cycle.record_only is None
                        or not cycle.release_attempted or not cycle.release_confirmed
                        or cycle.release_s is None or cycle.vacuum.holding):
                    raise ValueError('DEBUG_RELEASE_PHASE_NOT_COMPLETE')
                cycle.vacuum.check_shared_board()
                if not late: cycle.record(kind='debug_handover_after_external_removal',pressure=cycle.pressure_evidence(),
                             valve_write_ok=cycle.release_sent,pressure_required=False)
            elif cycle.record_only is not None and not confirmed(cycle):
                pre['cancel'].set()
                return dict(action='RETURN', reason='PRESSURE_UNCONFIRMED_REOBSERVE')
        if pre['thread'].is_alive():
            if late:
                return dict(action='WAIT', reason='NEXT_CARTON_STILL_PLANNING')
            if rolling:
                return dict(action='RETURN', reason='NO_BOUNDED_READY_COST')
            if waited > self.settings['plan_validity_s']:
                return dict(action='RETURN', reason='NEXT_CARTON_PLANNING_NOT_FINISHED', waited_s=waited)
            return dict(action='WAIT', reason='NEXT_CARTON_STILL_PLANNING')
        handle = pre.get('handle')
        if handle is None:
            return dict(action='RETURN', reason='NEXT_NOT_PLANNED', error=pre.get('error'))
        now = self.clock()
        frame_age = now - head['frame_s']
        if frame_age > self.settings['batch']['frame_validity_s']:
            return dict(action='RETURN', reason='FRAME_EXPIRED', frame_age_s=frame_age)
        plan_age = now - handle['plan_ready_s']
        if plan_age > self.settings['plan_validity_s']:
            return dict(action='RETURN', reason='PLAN_EXPIRED', plan_age_s=plan_age)
        plan = (field_layered.check_handover(self.manager,head,handle,pre['previous_task'],preview=True)
                if rolling else handle['preplan'].plan)
        policy = start_joint_check(self.config)
        tolerance, hard_cap = start_limits(policy)
        tolerance = start_pass_limit(policy, tolerance, hard_cap)
        offset = float(np.max(np.abs(np.asarray(q, float) - np.asarray(plan['q_start'], float))))
        out = dict(next_target=plan['target']['id'], preplan_task_id=handle['task_id'], frame_age_s=frame_age, plan_age_s=plan_age,
                   start_offset_deg=float(np.rad2deg(offset)), start_limit_deg=float(np.rad2deg(tolerance)),
                   start_hard_cap_deg=float(np.rad2deg(hard_cap)))
        if rolling:
            clear = max(0.,cycle.release_s+self.settings['receiver_clearing']['clearing_time_s']-now)
            cost = field_layered.compare_routes(cycle.plan,plan,self.manager.planner,clear)
            out['comparison'] = cost
            if cost['route'] != 'DIRECT':
                return dict(out, action='RETURN', reason=cost['reason'])
        if offset <= tolerance:
            return dict(out, action='DIRECT', reason='NEXT_PLAN_READY', start_action='NONE')
        via = (((plan['segments'][0].get('package') or {}).get('evidence') or {}).get('planner') or {}).get('approach_via')
        if offset <= hard_cap and not via:
            return dict(out, action='DIRECT', reason='NEXT_PLAN_READY', start_action='REPLAN_FROM_ACTUAL_JOINTS')
        return dict(out, action='RETURN', reason='START_OFFSET_HARD_CAP' if offset > hard_cap else 'START_OFFSET_APPROACH_HAS_VIA')

    def _drop_preplan(self, state, reason):
        if state is None:
            return
        state['cancel'].set()
        state['thread'].join(120)
        if state.get('handle') is not None:
            self.manager.discard_preplan(state['handle'], reason)
            state['handle'] = None

    def _capture_rest_frame(self, not_before_s, timeout_s=4.):
        """A stationary RGB-D frame after the release (FreezeGate, unchanged criteria; seeded with
        the cycle's post-release samples when it kept them)."""
        from ..single_carton.perception import FreezeGate
        m = self.manager
        gate = FreezeGate(m.backend, m.service, m.model, m.calibration, not_before_ns=int(not_before_s * 1e9))
        samples = getattr(m.cycle, 'rest_samples', None)
        if samples:
            gate.seed(list(samples))
        deadline = self.clock() + timeout_s
        while True:
            self._check_stop()
            observation = gate.poll()
            if observation is not None:
                return observation
            if self.clock() > deadline:
                raise JobEnded('OBSERVATION_TIMEOUT', '箱间复核取帧：' + str(gate.diagnostic.get('waiting')))
            time.sleep(.01)

    def _recheck(self, head, current, plan, taken, cycle_status, sweep=None):
        from ..single_carton import batch as B
        from ..single_carton.config import start_joint_check
        from ..controlled.start_policy import start_limits
        m = self.manager
        masks = getattr(head['result'], 'masks', None) or ()
        index = plan['target']['detection_index']
        mask = np.asarray(masks[index], bool) if index < len(masks) else np.zeros(current.frame.depth.shape, bool)
        presence = ((self.settings.get('batch') or {}).get('taken_presence') or {}).get('mode', 'OFF')
        if presence == 'REQUIRE_GONE':
            # One mask per taken carton, in order (an all-False mask when the head has none: taken_gone cannot verify it).
            taken_masks = [np.asarray(masks[b['detection_index']], bool) if b['detection_index'] < len(masks)
                           else np.zeros(current.frame.depth.shape, bool) for b in taken]
        else:
            taken_masks = [np.asarray(masks[b['detection_index']], bool) for b in taken if b['detection_index'] < len(masks)]
        f = getattr(m, 'self_filter', None)
        if f is None:
            sweep = None
        elif sweep is None:
            sweep = B.plan_sweep(plan, f, m.model)
        elif os.environ.get('ECO65_VERIFY_RECHECK_SWEEP') == '1':
            # batch_recheck_sweep PLAN_PROCESS (measurement only): the job's own sweep must equal the planning process's.
            mine = B.plan_sweep(plan, f, m.model)
            if not (np.array_equal(mine[0], sweep[0]) and mine[1] == sweep[1] and mine[2].shape == sweep[2].shape
                    and np.array_equal(mine[2], sweep[2])):
                raise JobEnded('RECHECK_SWEEP_MISMATCH', 'the planning process sweep differs from the job sweep')
        world = list(plan.get('binding', {}).get('physical_cycle', {}).get('site_scene', {}).get('world') or head['scene']['world'])
        removed = [b for b in head['boxes'] if b['id'] in {t['id'] for t in taken}]
        remaining = [b for b in head['boxes'] if b['id'] not in {r['id'] for r in removed}]
        world += [dict(id=b['id'], pose=b['pose'], size=b['size_m']) for b in remaining]
        policy = start_joint_check(self.config)
        tolerance, hard_cap = start_limits(policy)
        tolerance = start_pass_limit(policy, tolerance, hard_cap)
        # grip_failed_target (user decision 2026-12-07): a grip-failed round passes only when the job kept its
        # carton in the next plan's scene (not taken); the round must still be COMPLETE with the release confirmed.
        kept = cycle_status.get('grip_failed_target_kept')
        cycle_ok = dict(ok=cycle_status.get('state') == 'COMPLETE' and bool(cycle_status.get('release_confirmed'))
                        and (not cycle_status.get('grip_failed') or kept is not None),
                        state=cycle_status.get('state'), release_confirmed=cycle_status.get('release_confirmed'), grip_failed=cycle_status.get('grip_failed'),
                        **({} if kept is None else dict(grip_failed_target_kept=kept)))
        if sweep is None:
            return dict(result='FAIL', failed=['free_space'], items=dict(free_space=dict(status='FAIL', reason='SELF_FILTER_UNAVAILABLE'))), {}
        return B.recheck(head['observation'], current, T_head=head['observation'].world_camera, T_current=current.world_camera,
                         cycle_ok=cycle_ok, mask_next=mask, taken_masks=taken_masks, sweep=sweep, predicted_world=world,
                         removed=removed, q_plan_start=plan['q_start'], q_current=current.q_start,
                         start_tolerance_rad=tolerance, start_hard_cap_rad=hard_cap, self_filter=f, remaining=remaining,
                         taken_ids=[b['id'] for b in taken], taken_presence=presence,
                         tolerance=(self.settings.get('batch') or {}).get('recheck_tolerance'))

    def _recheck_recorded(self, head, current, handle, taken, status, captured, after=None):
        """The 6d recheck of ``handle``'s plan on the recheck frame ``current``, recorded (event, failure images)."""
        plan = handle['preplan'].plan
        # batch_recheck_sweep PLAN_PROCESS (round 3): the planning process's sweep of this very plan, when it made one.
        from ..single_carton.plan_process import sweep_policy
        sweep = getattr(handle['preplan'], 'sweep', None) if sweep_policy(self.config) is not None else None
        rec, images = self._recheck(head, current, plan, taken, status, sweep=sweep)
        rec['sweep_source'] = 'PLAN_PROCESS' if sweep is not None else 'JOB'
        rec.update(batch=self.batch_no, next_target=plan['target']['id'], preplan_task_id=handle['task_id'],
                   capture_after_terminal_s=captured - (self.release_s or captured))
        if after is not None:
            rec['plan_source'] = after
        if images:
            try:
                np.savez_compressed(handle['folder'] / 'batch-recheck-failure.npz', **{k: np.asarray(v) for k, v in images.items()},
                                    depth=current.frame.depth)
            except Exception as e:
                rec['image_write_error'] = str(e)
        self._event(kind='box_recheck', **rec)
        return rec

    def _recheck_failed(self, rec):
        """Batch end reason of a failed recheck. A taken carton seen still in place (item taken_gone,
        user decision 2026-12-07) marks the round that took it: not a carton, counted like a failed grip."""
        gone = (rec.get('items') or {}).get('taken_gone') or {}
        still = set(gone.get('still_present') or ())
        if not still:
            return 'RECHECK_FAILED'
        with self.lock:
            for r in self.rounds:
                if r.get('batch') == self.batch_no and r.get('target') in still:
                    r['carton_still_present'] = True
        self._event(kind='taken_carton_still_present', batch=self.batch_no, cartons=sorted(still),
                    rounds=[r['round'] for r in self.rounds if r.get('carton_still_present') and r.get('batch') == self.batch_no])
        return 'TAKEN_CARTON_STILL_PRESENT'

    def _live_start(self, plan, deadline):
        """The start item from the live joints (batch.between_carton_recheck, stationary_rule): waits (stop honoured)
        until the joints are within the start tolerance of ``plan``'s start (action NONE), or at rest within the hard
        cap and without an approach via (REPLAN_FROM_ACTUAL_JOINTS); else END with START_OFFSET_HARD_CAP /
        START_OFFSET_APPROACH_HAS_VIA, or START_NOT_SETTLED at ``deadline`` (monotonic). "At rest" for a replan is the
        stationary rule with the position range at most the start tolerance (0.02 deg, unchanged by stationary_rule):
        the cycle's start check compares the live joints with the replanned start at that tolerance."""
        from ..single_carton.config import start_joint_check
        from ..controlled.start_policy import start_limits
        from ..single_carton.perception import validate_robot, stationary_checks
        m = self.manager
        policy = start_joint_check(self.config)
        tolerance, hard_cap = start_limits(policy)
        tolerance = start_pass_limit(policy, tolerance, hard_cap)
        q_start = np.asarray(plan['q_start'], float)
        via = (((plan['segments'][0].get('package') or {}).get('evidence') or {}).get('planner') or {}).get('approach_via')
        started = self.clock()
        history, last = [], None
        while True:
            self._check_stop()
            sample = m.service.snapshot()
            q = validate_robot(sample, time.monotonic())
            offset = float(np.max(np.abs(q - q_start)))
            if sample.get('sequence') != last:
                history.append(dict(sample)); last = sample.get('sequence')
            history = [h for h in history if sample['received_s'] - h['received_s'] <= .55]
            rest = stationary_checks(history)
            start = dict(q_actual=q.tolist(), q_plan_start=q_start.tolist(), offset_deg=float(np.rad2deg(offset)),
                         tolerance_deg=float(np.rad2deg(tolerance)), hard_cap_deg=float(np.rad2deg(hard_cap)),
                         stationary=rest, waited_s=self.clock() - started)
            if offset <= tolerance:
                start.update(action='NONE', status='PASS'); return start
            settled = rest['stationary'] and rest['range_deg'] <= float(np.rad2deg(tolerance)) + 1e-9
            if settled:
                if offset <= hard_cap and not via:
                    start.update(action='REPLAN_FROM_ACTUAL_JOINTS', status='PASS')
                else:
                    start.update(action='END', status='FAIL', reason='START_OFFSET_HARD_CAP' if offset > hard_cap else 'START_OFFSET_APPROACH_HAS_VIA')
                return start
            if self.clock() > deadline:
                start.update(action='END', status='FAIL', reason='START_NOT_SETTLED'); return start
            time.sleep(.01)

    def _start_without_recheck(self, handle, cycle_status, captured, after=None):
        """batch.between_carton_recheck OFF_START_FROM_LIVE_JOINTS (user decision 2026-12-14 "取消箱间复核"):
        the cycle item and the start item of the 6d recheck, without its frame. Waits (stop honoured) until the
        live joints are within the start tolerance of the plan's start, or at rest by the stationary rule
        (_live_start); bounded by the plan validity. Recorded as event ``box_start_without_recheck``."""
        plan = handle['preplan'].plan
        kept = cycle_status.get('grip_failed_target_kept')
        cycle = dict(ok=cycle_status.get('state') == 'COMPLETE' and bool(cycle_status.get('release_confirmed'))
                     and (not cycle_status.get('grip_failed') or kept is not None),
                     state=cycle_status.get('state'), release_confirmed=cycle_status.get('release_confirmed'),
                     grip_failed=cycle_status.get('grip_failed'), **({} if kept is None else dict(grip_failed_target_kept=kept)))
        rec = dict(mode=RECHECK_OFF_MODE, recheck=NO_RECHECK, basis=self.settings['batch']['between_carton_recheck']['basis'],
                   batch=self.batch_no, next_target=plan['target']['id'], preplan_task_id=handle['task_id'],
                   items=dict(cycle=cycle), waited_from_s=captured - (self.release_s or captured))
        if after is not None:
            rec['plan_source'] = after
        if not cycle['ok']:
            rec.update(result='FAIL', failed=['cycle'], end='CYCLE_NOT_CONFIRMED')
            self._event(kind='box_start_without_recheck', **rec)
            return rec
        start = self._live_start(plan, handle['plan_ready_s'] + self.settings['plan_validity_s'])
        rec['items']['start'] = start
        if start['status'] == 'PASS':
            rec.update(result='PASS', failed=[])
        else:
            rec.update(result='FAIL', failed=['start'], end=start['reason'])
        self._event(kind='box_start_without_recheck', **rec)
        return rec

    def _batch(self):
        m = self.manager
        batch = self.settings['batch']
        record = self._new_round(batch=self.batch_no, batch_position=1, plan_source='BATCH_HEAD')
        observation = self._observe(record)
        camera = np.asarray(observation.world_camera, float)[:3, 3]
        order = target_order(m.boxes, m.rejected, self.settings['target_order'], camera, layers_state=self.layers_state)
        order = self._skip_grip_failed(order, m.boxes)
        queue, membership = self._batch_queue(order, m.boxes, m.rejected, camera)
        record.update(target_order=order, batch_queue=queue, batch_membership=membership)
        self._event(kind='round_observed', round=record['round'], observation_id=record['observation_id'], detections=record['detections'],
                    target_order=order, batch=self.batch_no, batch_position=1, batch_queue=queue, batch_membership=membership)
        if not queue:
            stop = membership.get('stopped_at_unresolved')
            if stop is not None:
                why = next((r.get('reason') for r in m.rejected or () if r.get('detection_index') == stop), None)
                raise JobEnded('LAYER_STOPPED_AT_UNMEASURED_CARTON', json.dumps(dict(
                    detection_index=stop, reason=why, layer_top_m=membership.get('layer_top_m')), ensure_ascii=False))
            raise self._no_target(order)
        self._set('PLANNING', f'第 {self.batch_no} 批：批首规划，顺序 {queue}')
        gate = self._receiver_gate(record)
        try:
            m.prepare_plan(list(queue))
        except Exception as e:
            record.update(task_id=m.task_id, planning='FAILED', reason=str(e)[:500])
            self._event(kind='round_planning_failed', round=record['round'], task_id=m.task_id, reason=str(e)[:2000],
                        evidence=getattr(e, 'evidence', None))
            if self.stop_requested.is_set():
                raise JobEnded('OPERATOR_STOP')
            raise JobEnded('NO_COMPLETE_PLAN', str(e)[:300]) from e
        finally:
            if getattr(m, 'planner', None) is not None:
                m.planner.next_drop_obstacle = None
        head = dict(observation=m.observation, task_id=m.task_id, result=m.result, boxes=list(m.boxes), scene=m.scene,
                    frame_s=m.observation.frame.stamp.received_monotonic_ns / 1e9)
        plan = m.plan
        record.update(task_id=m.task_id, planning='PLAN_READY', target=plan['target']['id'], target_detection_index=plan['target']['detection_index'])
        self._event(kind='round_plan_ready', round=record['round'], task_id=m.task_id, target=plan['target']['id'],
                    target_detection_index=plan['target']['detection_index'], plan_remaining_s=m.plan_remaining_s(),
                    batch=self.batch_no, batch_position=1, plan_source='BATCH_HEAD')
        taken, pre, end = [], None, None
        direct = (batch.get('next_carton_start') or {}).get('mode') == 'RELEASE_POSE_DIRECT'
        from ..single_carton.cycle import DIRECT_END, WITHDRAW_END
        from ..single_carton import field_layered
        rolling = field_layered.is_rolling(self.config)
        m.batch_begin(batch['frame_validity_s'])
        try:
            while True:
                current_box = plan['target']
                taken_ids = {b['detection_index'] for b in taken} | {current_box['detection_index']}
                after = queue[queue.index(current_box['detection_index']) + 1:] if current_box['detection_index'] in queue else []
                remaining = [i for i in after if i not in taken_ids]
                holder = dict(set=False, pre=None)
                if direct:
                    # 2026-12-09: after its release the arm waits there until this decides (direct or the return).
                    decide = lambda c, q, h=holder: self._next_start_decision(h, head, c, q)
                    if not rolling:
                        m.cycle.after_release = decide
                self._execute(record, gate, **(dict(field_decision=decide) if rolling and direct else {}))
                self.arm_at_release = False
                taken.append(current_box)
                done = self._count_toward_limit() + 1
                pre = None
                if remaining and done < self.settings['max_cartons']:
                    pre = self._start_preplan(remaining, head, taken, plan, m.task_id, **({'direct': True} if direct else {}))
                holder.update(pre=pre, set=True)
                self._wait_cycle(record)            # raises JobEnded on anything but COMPLETE (preplan dropped in finally)
                status = m.cycle.status()
                if status.get('ended_at') in (DIRECT_END, WITHDRAW_END):
                    self.arm_at_release = True
                source = 'BATCH_PREPLAN'
                if status.get('grip_failed') and self.settings.get('grip_failed_target') is not None:
                    # User decision 2026-12-07 "吸附失败的箱子下一轮就跳过，继续下一箱" with "看一次，把视场中能看全的
                    # 箱子都规划出来": the carton is still on the stack. The preplan assumed it gone, so it is
                    # dropped; the next carton of this frame is planned again with the failed one in place
                    # (not taken: an obstacle as observed) and checked by the same recheck. The failed carton
                    # is not searched again in this job.
                    taken.remove(current_box)
                    self._remember_grip_failed(record, current_box, head['boxes'])
                    if pre is not None:
                        self._drop_preplan(pre, 'GRIP_FAILED_TARGET_STILL_ON_STACK'); pre = None
                    go_on = (bool(remaining) and self._count_toward_limit() < self.settings['max_cartons']
                             and ('grip_failed_streak' in self.settings
                                  or self._grip_failed_streak() < MAX_CONSECUTIVE_GRIP_FAILURES))
                    if go_on and batch.get('after_grip_failure') is not None:
                        # after_grip_failure NEW_OBSERVATION (user decision 2026-12-14): back to a new look at once.
                        go_on = False
                        self._event(kind='batch_ends_after_grip_failure', batch=self.batch_no, failed_target=current_box['id'],
                                    queue=list(remaining), rule=AFTER_GRIP_NEW_LOOK, policy=batch['after_grip_failure'])
                    if go_on:
                        pre = self._start_preplan(remaining, head, taken, plan, m.task_id)
                    self._event(kind='batch_after_grip_failure', batch=self.batch_no, failed_target=current_box['id'],
                                continues=go_on, queue=list(remaining), taken=[b['id'] for b in taken])
                    if pre is None:
                        end = 'CYCLE_GRIP_FAILED'; break
                    status = dict(status, grip_failed_target_kept=current_box['id'])
                    source = 'BATCH_PREPLAN_AFTER_GRIP_FAILURE'
                elif pre is None:
                    end = 'LAST_CARTON_OF_BATCH'; break
                elif status.get('grip_failed'):
                    end = 'CYCLE_GRIP_FAILED'; break
                elif pre.get('direct'):
                    # batch.next_carton_start RELEASE_POSE_DIRECT (user decision 2026-12-09).
                    outcome = self._direct_next(head, pre, status, record)
                    if isinstance(outcome, str):
                        end = outcome; break
                    plan, record, gate = outcome
                    continue
                # 6d: local recheck frame, then the next plan
                no_recheck = batch.get('between_carton_recheck') is not None
                if no_recheck:
                    # User decision 2026-12-14 "取消箱间复核": no recheck frame (start from the live joints below).
                    self._set('WAIT_NEXT_PLAN', f'第 {self.batch_no} 批：等下一箱计划（箱间复核已取消）')
                    current = None
                else:
                    self._set('RECHECK', f'第 {self.batch_no} 批：箱间本地深度复核')
                    current = self._capture_rest_frame(m.cycle.release_s or self.clock())
                captured = self.clock()
                while pre['thread'].is_alive():
                    self._check_stop()
                    self._sleep()
                handle = pre['handle']
                self._event(kind='batch_preplan_finished', batch=self.batch_no, queue=pre['queue'], planned=handle is not None,
                            preplan_s=(pre.get('finished') or self.clock()) - pre['started'],
                            waited_for_receiver=pre.get('waited_for_receiver'), drop_envelope=pre.get('drop', 'KNOWN'),
                            deadline_s=pre.get('deadline_s'), error=pre.get('error'))
                if handle is None:
                    self._event(kind='batch_next_not_planned', batch=self.batch_no, queue=pre['queue'], error=pre['error'])
                    end = 'DROP_ENVELOPE_UNKNOWN' if pre.get('drop_unknown_error') else 'NEXT_NOT_PLANNED'; break
                next_plan = handle['preplan'].plan
                if no_recheck:
                    rec = self._start_without_recheck(handle, status, captured)
                else:
                    rec = self._recheck_recorded(head, current, handle, taken, status, captured)
                if rec['result'] != 'PASS':
                    self.manager.discard_preplan(handle, 'RECHECK_FAILED'); pre['handle'] = None
                    end = rec['end'] if no_recheck else self._recheck_failed(rec); break
                frame_age = self.clock() - head['frame_s']
                if frame_age > batch['frame_validity_s']:
                    self.manager.discard_preplan(handle, 'FRAME_EXPIRED'); pre['handle'] = None
                    end = 'FRAME_EXPIRED'; break
                if self.clock() - handle['plan_ready_s'] > self.settings['plan_validity_s']:
                    # 6e: the plan expired before use: plan this carton again on the batch frame.
                    source = 'PLAN_EXPIRED_REPLANNED'
                    self.manager.discard_preplan(handle, source); pre['handle'] = None
                    again = self._start_preplan([next_plan['target']['detection_index']], head, taken, plan, m.task_id, q_start=pre['q_start'])
                    again['thread'].join()
                    if again.get('handle') is None:
                        end = 'PLAN_EXPIRED_REPLAN_FAILED'; break
                    self._event(kind='plan_expired_replanned', batch=self.batch_no, target=next_plan['target']['id'])
                    handle = again['handle']; pre = again
                    # Round 2 (task 2026-12-05 section 2.2): the re-made plan has its own sweep;
                    # the same recheck frame checks it before it may be promoted.
                    if no_recheck:
                        rec = self._start_without_recheck(handle, status, captured, after=source)
                    else:
                        rec = self._recheck_recorded(head, current, handle, taken, status, captured, after=source)
                    if rec['result'] != 'PASS':
                        self.manager.discard_preplan(handle, 'RECHECK_FAILED'); pre['handle'] = None
                        end = rec['end'] if no_recheck else self._recheck_failed(rec); break
                try:
                    plan = m.promote_preplan(handle); pre['handle'] = None
                except Exception as e:
                    self._event(kind='batch_promote_refused', batch=self.batch_no, reason=str(e)[:500])
                    end = 'PROMOTE_REFUSED'; break
                if rec['items']['start']['action'] == 'REPLAN_FROM_ACTUAL_JOINTS':
                    # 6d item 6: only the approach again, from the actual joints (goal, planner, scene unchanged).
                    started_replan = self.clock()
                    try:
                        plan = m.replan_approach(rec['items']['start']['q_actual'] if no_recheck else current.q_start)
                    except Exception as e:
                        self._event(kind='start_offset_replan_failed', batch=self.batch_no, reason=str(e)[:500])
                        end = 'START_REPLAN_FAILED'; break
                    source = 'START_OFFSET_APPROACH_REPLANNED'
                    self._event(kind='start_offset_replanned', batch=self.batch_no, target=plan['target']['id'],
                                approach_replan_s=self.clock() - started_replan)
                position = record['batch_position'] + 1
                observation_id = head['observation'].frame.observation_id if no_recheck else current.frame.observation_id
                record = self._new_round(batch=self.batch_no, batch_position=position, plan_source=source,
                                         observation_id=observation_id, task_id=m.task_id,
                                         planning='PLAN_READY', target=plan['target']['id'], target_detection_index=plan['target']['detection_index'],
                                         **(dict(recheck=NO_RECHECK) if no_recheck else {}))
                self._event(kind='round_observed', round=record['round'], observation_id=observation_id,
                            batch=self.batch_no, batch_position=position, recheck=NO_RECHECK if no_recheck else 'PASS')
                self._event(kind='round_plan_ready', round=record['round'], task_id=m.task_id, target=plan['target']['id'],
                            target_detection_index=plan['target']['detection_index'], plan_remaining_s=m.plan_remaining_s(),
                            batch=self.batch_no, batch_position=position, plan_source=source)
                gate = self._gate_only(record)
        finally:
            self._drop_preplan(pre, 'BATCH_ENDED')
            m.batch_end()
        self._event(kind='batch_ended', batch=self.batch_no, reason=end, label=BATCH_END_REASONS.get(end, end),
                    cartons=len(taken), taken=[b['id'] for b in taken])
        if getattr(self, 'arm_at_release', False):
            # The round ended at the release pose and the next carton did not start: the next observation
            # needs the arm at the observation start, which the job does not move to by itself.
            raise JobEnded('ARM_AT_RELEASE_POSE', BATCH_END_REASONS.get(end, end))

    def _direct_next(self, head, pre, status, record):
        """After a round of batch.next_carton_start RELEASE_POSE_DIRECT: the next round (plan, record, gate)
        when the cycle completed at the release pose and its plan was promoted, else the batch end reason."""
        from ..single_carton.cycle import DIRECT_END, WITHDRAW_END
        from ..single_carton import field_layered
        m = self.manager
        decision = status.get('next_carton') or {}
        returned = status.get('ended_at') not in (DIRECT_END, WITHDRAW_END)
        fallback = returned and pre.get('rolling') and decision.get('reason') in (
            'NO_BOUNDED_READY_COST', 'NO_NET_GAIN')
        if pre.get('rolling') and returned and not fallback:
            pre['cancel'].set()
        while pre.get('rolling') and pre['thread'].is_alive():
            self._check_stop()
            self._check_session()
            pre['thread'].join(.05)
        pre['thread'].join()
        handle = pre.get('handle')
        self._event(kind='batch_preplan_finished', batch=self.batch_no, queue=pre['queue'], planned=handle is not None,
                    preplan_s=(pre.get('finished') or self.clock()) - pre['started'], waited_for_receiver=pre.get('waited_for_receiver'),
                    drop_envelope=pre.get('drop', 'KNOWN'), deadline_s=pre.get('deadline_s'), error=pre.get('error'),
                    q_start_rule=pre.get('start_rule','PREVIOUS_CARTON_Q_RELEASE_DIRECT'))
        if returned and not (fallback and handle is not None):
            # The decider sent the arm back on the planned empty return: the plan made from the release pose is not used.
            self._event(kind='direct_next_not_taken', batch=self.batch_no, decision=decision)
            if handle is None:
                self._event(kind='batch_next_not_planned', batch=self.batch_no, queue=pre['queue'], error=pre.get('error'))
                return 'DROP_ENVELOPE_UNKNOWN' if pre.get('drop_unknown_error') else 'NEXT_NOT_PLANNED'
            m.discard_preplan(handle, 'DIRECT_NEXT_NOT_TAKEN:' + str(decision.get('reason'))); pre['handle'] = None
            return 'DIRECT_NEXT_NOT_TAKEN'
        if handle is None:      # never with a DIRECT decision (it needs the plan); kept fail-closed
            return 'NEXT_NOT_PLANNED'
        if pre.get('rolling'):
            self._check_session()
            self._check_stop()
            if (self.clock()-head['frame_s'] > self.settings['batch']['frame_validity_s'] or
                    self.clock()-handle['plan_ready_s'] > self.settings['plan_validity_s']):
                return 'NEXT_NOT_PLANNED'
            field_layered.check_handover(m,head,handle,pre['previous_task'])
            previous_plan = m.plan
            if fallback:
                # The existing approach correction cannot change an approach via.
                if handle['preplan'].preview['segments'][0]['package']['evidence']['planner']['approach_via']:
                    return 'NEXT_NOT_PLANNED'
                start = self._live_start(dict(q_start=m.plan['q_return'],segments=[{}]),
                                         min(handle['deadline'],self.clock()+self.settings['plan_validity_s']))
                if start['status']!='PASS' or self.clock()>=handle['deadline']:
                    return 'NEXT_NOT_PLANNED'
                decision = dict(decision,start_action='REPLAN_FROM_ACTUAL_JOINTS',q_actual=start['q_actual'])
        next_plan = handle['preplan'].plan
        check = dict(result='PASS', rule='REAUDIT_FROM_RETURN' if fallback else 'RELEASE_POSE_DIRECT', recheck=DIRECT_RECHECK, basis=self.settings['batch']['next_carton_start']['basis'],
                     batch=self.batch_no, next_target=next_plan['target']['id'], preplan_task_id=handle['task_id'],
                     cycle=dict(state=status.get('state'), release_confirmed=status.get('release_confirmed'), grip_failed=status.get('grip_failed'),
                                ended_at=status.get('ended_at')),
                     decision=decision)
        self._event(kind='next_carton_after_return' if fallback else 'next_carton_direct', **check)
        try:
            plan = m.promote_preplan(handle); pre['handle'] = None
        except Exception as e:
            self._event(kind='batch_promote_refused', batch=self.batch_no, reason=str(e)[:500])
            return 'PROMOTE_REFUSED'
        source = 'BATCH_PREPLAN_DIRECT_FROM_RELEASE'
        if decision.get('start_action') == 'REPLAN_FROM_ACTUAL_JOINTS':
            # As 6d item 6: only the approach again, from the measured joints at the release pose.
            started = self.clock()
            try:
                plan = m.replan_approach(decision['q_actual'])
                if pre.get('rolling') and not fallback:
                    if field_layered.compare_routes(previous_plan,plan,m.planner,0.)['route']!='DIRECT':
                        raise ValueError('CORRECTED_ROUTE_NOT_FASTER')
            except Exception as e:
                if pre.get('rolling'):
                    m.reject(e)
                self._event(kind='start_offset_replan_failed', batch=self.batch_no, reason=str(e)[:500])
                return 'START_REPLAN_FAILED'
            source = ('BATCH_PREPLAN_REAUDITED_FROM_RETURN' if fallback else
                      'BATCH_PREPLAN_DIRECT_FROM_RELEASE_APPROACH_REPLANNED')
            self._event(kind='start_offset_replanned', batch=self.batch_no, target=plan['target']['id'], approach_replan_s=self.clock() - started)
        position = record['batch_position'] + 1
        observation_id = head['observation'].frame.observation_id
        record = self._new_round(batch=self.batch_no, batch_position=position, plan_source=source, observation_id=observation_id,
                                 task_id=m.task_id, planning='PLAN_READY', target=plan['target']['id'],
                                 target_detection_index=plan['target']['detection_index'], recheck=DIRECT_RECHECK)
        self._event(kind='round_observed', round=record['round'], observation_id=observation_id, batch=self.batch_no,
                    batch_position=position, recheck=DIRECT_RECHECK)
        self._event(kind='round_plan_ready', round=record['round'], task_id=m.task_id, target=plan['target']['id'],
                    target_detection_index=plan['target']['detection_index'], plan_remaining_s=m.plan_remaining_s(),
                    batch=self.batch_no, batch_position=position, plan_source=source)
        return plan, record, self._gate_only(record)


def _json_default(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    return str(value)
