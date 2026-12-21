"""Operator-only unloaded move to the measured Gemini start, independent of picking."""
from copy import deepcopy
import json
from pathlib import Path
import time

import numpy as np

from .. import timing
from ..contracts import HOST_SESSION, Source
from ..controlled.trajectory import digest
from . import field_layered
from .config import execution_lock, observation_start, start_joint_check
from .perception import validate_robot
from .size_policy import unmodeled_cartons
from .vacuum import INVALID_GAUGE_KPA, pressure_record_only, debug_removal

KIND = 'MOVE_TO_GEMINI_START'
GOAL_DEG = (89.914, 54.500, -122.007, 67.461, 92.754, -91.700)
BASIS = '2026-12-21 Gemini 换装后 16:50:16–16:50:17 只读实测五次中位数，用户指定当前 J1–J6（度）'


def goal():
    # Use the same official joint bounds as observation_start. Never change the cycle return.
    return observation_start(dict(observation_start=dict(q_deg=list(GOAL_DEG), basis=BASIS)))


def empty_context(planner, q, world):
    # The native single-carton protocol requires a cuboid face even for an empty move.
    # Reference an existing workspace wall. Its geometry stays in the collision world.
    wall = next((o for o in world if o.get('category') == 'workspace_boundary'), None)
    if wall is None:
        raise ValueError('FROZEN_WORKSPACE_BOUNDARY_REQUIRED')
    T = np.asarray(wall['pose'], float)
    size = wall['size']
    face = dict(center_m=(T[:3, 3] + T[:3, 2]*size[2]/2).tolist(), normal=T[:3, 2].tolist(),
                u=T[:3, 0].tolist(), v=T[:3, 1].tolist(), size_m=size[:2])
    box = dict(id=wall['id'], pose=wall['pose'], size_m=size)
    cups = planner.site['topology']['connected_cup_ids']
    candidate = dict(face=face, active_ids=cups, target_lip_contact_ids=cups)
    ctx = planner.context(q, world, box, candidate, 'return_empty')
    spec = ctx['single_carton_contact']
    for key in ('neighbor_lip_contact', 'layout_lip_contact', 'target_cup_approach_contact'):
        spec.pop(key, None)
    if 'allowed_pairs' in ctx:
        ctx['allowed_pairs'] = [['base_link', 'robot_mount_plate']]
    if spec['allow_contact'] or ctx['attachment'] is not None or spec['supports']:
        raise ValueError('EMPTY_MOVE_CONTACT_OR_ATTACHMENT')
    return ctx


def plan_empty(planner, observation, boxes, folder, progress, selected, cancelled, scene, deadline):
    """Called on the lifecycle's isolated task copy. Only a fully audited path gets a permit."""
    stamp = observation.frame.stamp
    if (stamp.source != Source.LIVE or stamp.host_session != HOST_SESSION or
            observation.robot_sample.get('source') != 'LIVE' or getattr(observation, 'simulated_preparation', False)):
        raise ValueError('PHYSICAL_PLANNER_REQUIRES_CURRENT_SESSION_LIVE_CAPTURE')
    if execution_lock(planner.site):
        raise ValueError('EXECUTION_LOCKED_BY_USER')
    if not scene or not scene.get('layout_registration') or scene.get('unmodeled_carton_indices') or unmodeled_cartons(scene):
        raise ValueError('回起始位需要完整的现场障碍物和设备布局，请重新观测')
    if field_layered.enabled(planner.site):
        field_layered.verified_height(planner.site, observation)
    planner.task_cancelled = cancelled
    planner.deadline, planner.deadline_reference = deadline, time.monotonic()
    planner.layered_active = planner.conditional_layer_detach = False
    planner.layered_checks = None
    planner.wait_previous_audits(deadline)
    planner.drop_obstacle = planner.next_drop_obstacle = None
    planner.cycle_binding = None
    planner.build()
    world = deepcopy(scene['world'])
    planner.check_world_registration(observation, scene, world)
    world.extend(dict(id=b['id'], pose=b['pose'], size=b['size_m'], category='carton') for b in boxes)
    q = np.asarray(observation.q_start, float)
    target = np.deg2rad(goal()['q_deg'])
    planner.wrist_reference = q.tolist()
    planner.cycle_binding = dict(kind=KIND, task_id=folder.name, observation=observation.metadata(),
                                 world=digest(world), q_now=q.tolist(), goal=goal())
    planner.start_task_services(world, folder)
    planner.start_main_worker(folder)
    try:
        planner.acquire_workers(folder, boxes)
        ctx = empty_context(planner, q, world)
        result = planner.native_call(dict(ctx, op='validate'), folder, 'manual-start-current', 120, cancelled)
        if not result.get('native_valid') or not result.get('legacy_intersection_valid'):
            raise ValueError('起点碰撞或间距检查未通过 ' + str(result.get('failure')))
        segment = planner.checked_segment(ctx, target.tolist(), 'return_empty', planner.site['time_scale'],
                                          folder, progress, False, cancelled, 'manual-start')
        policy = start_joint_check(dict(planner.site, start_joint_check='ENABLED'))
        binding, segments, duration = planner.register_empty_move(segment, q, target, policy)
    finally:
        planner.release_workers(folder)
    if planner.evidence is not None:
        planner.evidence.flush(timeout=max(0., deadline-time.monotonic()), cancelled=cancelled)
    record = dict(kind=KIND, q_now=q.tolist(), q_start=target.tolist(), duration_s=duration,
                  goal=goal(), observation_id=observation.frame.observation_id, world=digest(world),
                  sent_path_collision=segment['evidence']['sent_path_collision'], hardware_execution='NOT_RUN')
    timing.write_json(planner.complete_plan_path, record, 'manual-start-plan.json', ensure_ascii=False)
    return dict(record, binding=binding, segments=segments, stages=['return_empty'])


def plan(planner, observation, boxes, folder, progress, cancelled, scene):
    from .lifecycle import run_task
    deadline = time.monotonic() + float(planner.site.get('planning_deadline_s') or 90.)
    return run_task(planner, observation, boxes, folder, progress, None, cancelled, scene,
                    deadline, None, manual_start=True)


def check_idle(m):
    if m.stop_event.is_set() or m.closing.is_set():
        raise ValueError('已停止回起始位')
    if execution_lock(m.config) or m.vacuum.holding or m.vacuum.task_id is not None:
        raise ValueError('执行已锁定或吸具可能持箱')
    status = m.service.feedback()
    if status.get('state') not in {'READY', 'SUCCEEDED', 'CANCELLED', 'FAILED'}:
        raise ValueError('机械臂未空闲或停止未确认 ' + str(status.get('state')))
    caps = status.get('capabilities', {})
    if not caps.get('payload_check', {}).get('matches', caps.get('payload_agrees', False)):
        raise ValueError('控制器负载未核对一致')
    if debug_removal(m.config['vacuum']):
        m.vacuum.check_shared_board()
        manual = True
    else:
        pressure = m.vacuum.pressure()['kpa']
        manual = pressure == INVALID_GAUGE_KPA and pressure_record_only(m.config['vacuum']) is not None
        if not manual and (not np.isfinite(pressure) or pressure < m.config['vacuum']['release_above_kpa']):
            raise ValueError(f'当前吸具压力 {pressure:g} kPa，未达到空载释放门限，请现场检查')
    sample = m.service.snapshot()
    q = validate_robot(sample, time.monotonic())
    if not stationary(sample):
        raise ValueError('机械臂未停稳')
    return q, manual


def stationary(sample):
    v = np.asarray(sample.get('velocity'), float)
    return v.shape == (6,) and np.max(abs(v)) <= np.deg2rad(.5)


def guard(m):
    if m.stop_event.is_set() or m.closing.is_set():
        raise ValueError('已停止回起始位')
    if m.observation is None or m.observation.generation != m.backend.observation_generation:
        raise ValueError('观测会话变化，请重新规划')
    if m.vacuum.holding or m.lift_height_changed(m.observation):
        raise ValueError('吸具可能持箱或升降状态变化')
    if m.journal.error or not m.journal.thread.is_alive():
        raise ValueError('回位记录写入异常')


def recheck(m):
    guard(m)
    if field_layered.enabled(m.config):
        field_layered.require_live_height(m)
    else:
        m._lift_gate()
    q, manual = check_idle(m)
    if m.plan_remaining_s() <= 0:
        raise ValueError('回位场景已过期，请重新规划')
    if np.max(abs(q - m.observation.q_start)) > np.deg2rad(start_joint_check(m.config)['tolerance_deg']):
        raise ValueError('机械臂已离开规划起点，请重新规划')
    guard(m)
    return manual


def prepare(m):
    # The initial idle/pressure check precedes creation of the task journal.
    path = Path(m.config['record_root']) / 'manual-start-events.jsonl'
    def record(event, **detail):
        with path.open('a', encoding='utf-8') as f:
            print(json.dumps(dict(utc_ns=time.time_ns(), event=event, **detail), ensure_ascii=False), file=f)
    record('REQUESTED')
    try:
        result = _prepare(m)
        record('ALREADY_AT_START' if result.get('already_there') else 'READY', **result)
        return result
    except Exception as exc:
        if m.reset and m.reset.get('kind') == KIND:
            discard(m, str(exc))
        record('REFUSED', reason=str(exc))
        raise


def _prepare(m):
    """Fetch a new stationary frame even if there is no pickable carton."""
    q, manual = check_idle(m)
    if np.max(abs(q - np.deg2rad(GOAL_DEG))) <= np.deg2rad(.01):
        return dict(already_there=True)
    if m.standing_observer is None or m.active or m.reset is not None or m.batch_active:
        raise ValueError('需要常驻观测就绪且没有其他操作')
    m.progress('回起始位 · 正在重新观测现场，确认前不会运动')
    requested = time.monotonic_ns()
    limit = time.monotonic() + m.config['continuous_job'].get('observation_timeout_s', 90.)
    m.request_standing_refresh()
    while True:
        if m.stop_event.is_set() or m.closing.is_set():
            raise ValueError('已取消回起始位')
        s = m.standing
        if s is not None and s.observation.frame.stamp.received_monotonic_ns >= requested:
            break
        if m.standing_observer.failure or time.monotonic() >= limit:
            raise ValueError('回位观测失败 ' + str(m.standing_observer.failure or m.standing_status()))
        m.stop_event.wait(.025)
    m._enter()
    try:
        m.plan_validity_origin_s = None
        if m.standing is not s or m.cycle is not None:
            raise ValueError('观测已变化，请重新规划')
        m._bind_standing()
        manual = recheck(m) or manual
        m.phase = 'PLANNING'
        m.progress('空载回起始位 · 正在规划并检查整条发送轨迹')
        result = plan(m.planner, m.observation, m.boxes, m.folder, m.progress,
                      lambda: m.stop_event.is_set() or m.closing.is_set(), m.scene)
        m.evidence_flush()
        manual = recheck(m) or manual
        result['requires_empty_confirmation'] = manual
        m.reset = result
        m.phase = '等待确认回起始位'
        debug = debug_removal(m.config['vacuum'])
        m.journal(kind='manual_start_ready', debug_external_removal=debug, goal=goal(), duration_s=result['duration_s'],
                  requires_empty_confirmation=manual, invalid_pressure_kpa=INVALID_GAUGE_KPA if manual and not debug else None)
        return dict(q_now_deg=np.rad2deg(result['q_now']).tolist(), goal_deg=list(GOAL_DEG),
                    duration_s=result['duration_s'], empty_check_task=m.task_id if manual else None,debug_external_removal=debug)
    except Exception as exc:
        discard(m, str(exc))
        raise
    finally:
        m.busy = False


def discard(m, reason):
    m.planner.authority.invalidate()
    m.reset = None
    m.phase, m.reason = 'IDLE', reason
    m._reset_record(kind='manual_start_discarded', reason=reason)


def wait_for_arrival(m, task, duration):
    limit = time.monotonic() + duration + 5.
    while time.monotonic() < limit:
        guard(m)
        status = m.service.feedback()
        if status.get('task_id') != task:
            raise ValueError('回位执行任务已变化')
        if status.get('state') in {'FAILED', 'CANCELLED', 'STOP_UNCONFIRMED'}:
            raise ValueError(f"回位中止 {status['state']} {status.get('reason')}")
        if status.get('state') == 'SUCCEEDED' and status.get('arrival_confirmed'):
            sample = m.service.snapshot()
            q = validate_robot(sample, time.monotonic())
            error = float(np.max(abs(np.rad2deg(q) - GOAL_DEG)))
            if stationary(sample) and error <= .5:
                guard(m)
                return dict(max_error_deg=error, q_actual=q.tolist())
        m.stop_event.wait(.02)
    raise ValueError('未确认机械臂停稳到达起始位，请现场检查')


def execute(m, *, confirmed_empty_task=None):
    """The only submission point, after explicit local confirmation. No valve or lift commands."""
    moving = entered = False
    try:
        m._enter()
        entered = True
        ticket = m.service.submission_ticket()
        reset, m.reset = m.reset, None
        if not reset or reset['kind'] != KIND or reset['goal'] != goal():
            raise ValueError('回起始位计划已失效')
        package = reset['segments'][0]['package']
        m.planner.authority.verify(package, m.planner.binding())
        manual = recheck(m)
        if manual or reset.get('requires_empty_confirmation'):
            if (not confirmed_empty_task or confirmed_empty_task != m.task_id
                    or not reset.get('requires_empty_confirmation')
                    or pressure_record_only(m.config['vacuum']) is None):
                raise ValueError('压力反馈异常，必须重新规划并单独确认吸具空载')
            m.journal(kind='manual_start_empty_confirmed', source='OPERATOR_VISUAL_CONFIRMATION',
                      invalid_pressure_kpa=None if debug_removal(m.config['vacuum']) else INVALID_GAUGE_KPA)
        guard(m)
        m.phase = 'RESETTING'
        moving = True
        task = m.service.submit(package, cancel_ticket=ticket)
        m.journal(kind='manual_start_motion', motion_task_id=task, goal=goal())
        m.progress('机械臂正在空载回起始位 · Esc 停止')
        result = wait_for_arrival(m, task, reset['duration_s'])
        moving = False
        m.journal(kind='manual_start_complete', **result)
        m.phase, m.reason = '已到起始位', ''
        return result
    except Exception as exc:
        if moving:
            m.service.request_stop()
        m.phase, m.reason = 'FAILED', '回起始位失败 ' + str(exc)
        m._reset_record(kind='manual_start_failed', reason=m.reason)
        raise
    finally:
        m.reset = None
        m.planner.authority.invalidate()
        if entered:
            m.busy = False
