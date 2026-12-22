"""planning_early_stop (offline option, absent = unchanged): work that cannot end in a plan is not started.

User request 2026-12-22 ("离线实现第1、2项"). Two independent parts, each absent = off:

``unreachable_goal {mode: REJECT_GOAL_BEYOND_ARM_EXTENSION, margin_m}``
    A pose goal (approach pose goal, contact / detach / withdraw line end) beyond the exact extension bound of
    arm_reach.ArmReach has no joint solution on any elbow or wrist branch, so its native plan (five LIN speed scales,
    or a path search) is not dispatched. A geometric proof, not a judgement on similar failures; every goal within
    the bound, and every undecided one, is planned as before.
``approach_ompl {mode: NO_POSE_GOAL_SEARCH_WITHOUT_IK, joint_goal_budget_s (optional)}``
    When the endpoint screen found no approach IK, the direct Pilz plan of the pose goal still runs (its own IK
    may succeed); only the OMPL search after it is not started. The candidate counts as inconclusive, exactly as
    after an exhausted search, never as infeasible. joint_goal_budget_s replaces native_ompl_budget_s for an approach
    with a joint goal.

No collision check, clearance, audit or acceptance rule is touched: this only leaves out searches.
"""
import math

KEY = 'planning_early_stop'
UNREACHABLE = 'REJECT_GOAL_BEYOND_ARM_EXTENSION'
NO_IK_SEARCH = 'NO_POSE_GOAL_SEARCH_WITHOUT_IK'
GOAL_BEYOND_REACH = 'GOAL_BEYOND_ARM_EXTENSION'
OMPL_NOT_STARTED = 'OMPL_NOT_STARTED_NO_APPROACH_IK'
IK_NOT_FOUND = 'approach_IK_NOT_FOUND'


def _number(value, low, high):
    return type(value) in (int, float) and math.isfinite(value) and low <= value <= high


def policy(site):
    """The validated setting, or None when absent."""
    value = (site or {}).get(KEY)
    if value is None:
        return None
    def bad(what):
        return ValueError(f'PLANNING_EARLY_STOP_INVALID: {what}')
    if not isinstance(value, dict) or set(value) - {'unreachable_goal', 'approach_ompl', 'basis'}:
        raise bad('{unreachable_goal, approach_ompl, basis}')
    if not isinstance(value.get('basis'), str) or not value['basis'].strip():
        raise bad('basis')
    goal, ompl = value.get('unreachable_goal'), value.get('approach_ompl')
    if goal is None and ompl is None:
        raise bad('unreachable_goal or approach_ompl required')
    if goal is not None and (not isinstance(goal, dict) or set(goal) != {'mode', 'margin_m'} or goal['mode'] != UNREACHABLE
                             or not _number(goal['margin_m'], .0005, .05)):
        raise bad(f'unreachable_goal {{mode: {UNREACHABLE}, margin_m: 0.0005-0.05}}')
    if ompl is not None and (not isinstance(ompl, dict) or set(ompl) - {'mode', 'joint_goal_budget_s'} or ompl.get('mode') != NO_IK_SEARCH
                             or ('joint_goal_budget_s' in ompl and not _number(ompl['joint_goal_budget_s'], .1, 100.))):
        raise bad(f'approach_ompl {{mode: {NO_IK_SEARCH}, joint_goal_budget_s: 0.1-100}}')
    return value


def goal_excess(planner, goal_pose):
    """How far (m) a TCP goal lies beyond the arm's extension, when beyond the margin; else None (plan it)."""
    setting = (policy(planner.site) or {}).get('unreachable_goal')
    if setting is None:
        return None
    import numpy as np
    model = planner.coordinate_model
    cached = getattr(planner, '_arm_reach', None)
    if cached is None or cached[0] is not model:
        from .arm_reach import from_model
        cached = planner._arm_reach = (model, from_model(model))
    if cached[1] is None:
        return None
    flange = np.linalg.inv(model.world_from_base) @ np.asarray(goal_pose, float) @ np.linalg.inv(model.tool.matrix)
    excess = cached[1].excess_m(flange)
    return excess if excess is not None and excess > setting['margin_m'] else None


def no_pose_search(site, screen):
    """Whether the OMPL search of this candidate's pose-goal approach is left out."""
    return bool((policy(site) or {}).get('approach_ompl')) and (screen or {}).get('reason') == IK_NOT_FOUND


def ompl_budget(site, stage, joint_goal, default):
    """The OMPL budget (s) of one segment: joint_goal_budget_s for a joint-goal approach, else ``default``."""
    setting = (policy(site) or {}).get('approach_ompl') or {}
    if stage == 'approach' and joint_goal and 'joint_goal_budget_s' in setting:
        return min(float(setting['joint_goal_budget_s']), float(default))
    return float(default)
