"""planning_early_stop (user request 2026-12-22 "离线实现第1、2项"): searches that cannot end in a plan are not started."""
from copy import deepcopy
from types import SimpleNamespace
import numpy as np
import pytest
from test_single_carton_planner import case  # noqa: F401
from unloading_sim.workbench.coordinates import CoordinateModel
from unloading_sim.workbench.single_carton import budget, planning_early_stop as early
from unloading_sim.workbench.single_carton.arm_reach import ArmReach, from_model
from unloading_sim.workbench.single_carton.config import load, issues
from unloading_sim.workbench.single_carton.planner import SegmentRejected
from unloading_sim.workbench.ui import ROOT, URDF, URDF_SHA

GOAL = dict(mode=early.UNREACHABLE, margin_m=.001)
OMPL = dict(mode=early.NO_IK_SEARCH, joint_goal_budget_s=1.)
BASIS = 'TEST'


@pytest.fixture(scope='module')
def arm():
    robot = CoordinateModel(URDF, URDF_SHA, np.eye(4), SimpleNamespace(matrix=np.eye(4))).robot
    limits = np.array([[j.limit[0], j.limit[1]] if isinstance(j.limit, (tuple, list, np.ndarray)) else [j.limit.lower, j.limit.upper]
                       for j in robot.joints], float)
    def flange(q):
        t = np.asarray(robot.base_transform, float)
        for joint, angle in zip(robot.joints, q):
            c, s = np.cos(angle), np.sin(angle)
            t = t @ joint.origin @ np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]])
        return t
    return SimpleNamespace(robot=robot, limits=limits, flange=flange, reach=from_model(SimpleNamespace(robot=robot)))


def test_no_reachable_pose_is_ever_called_unreachable(arm):
    rng = np.random.default_rng(20261222)
    values = [arm.reach.excess_m(arm.flange(rng.uniform(arm.limits[:, 0], arm.limits[:, 1]))) for _ in range(4000)]
    assert max(v for v in values if v is not None) < 1e-4      # far below the smallest allowed margin (0.5 mm)
    assert sum(v is None for v in values) < 20


def test_the_bound_agrees_with_an_independent_numeric_ik(arm):
    """Without joint limits the bound is exact: a pose is solvable exactly when it is within the bound."""
    from scipy.optimize import least_squares
    rng = np.random.default_rng(7); inside = outside = 0
    while inside < 6 or outside < 6:
        pose = arm.flange(rng.uniform(-1.5, 1.5, 6))
        pose[:3, 3] += rng.normal(size=3) * .12
        excess = arm.reach.excess_m(pose)
        if excess is None or abs(excess) < .002 or (inside >= 6 if excess < 0 else outside >= 6):
            continue
        def residual(q):
            t = arm.flange(q)
            return np.r_[t[:3, 3] - pose[:3, 3], .2 * (t[:3, :3] - pose[:3, :3]).ravel()]
        solved = False
        for _ in range(60 if excess < 0 else 25):
            if np.linalg.norm(least_squares(residual, rng.uniform(-np.pi, np.pi, 6), max_nfev=80).fun) < 1e-6:
                solved = True; break
        assert solved == (excess < 0), excess
        inside += excess < 0; outside += excess > 0


def test_another_arm_structure_proves_nothing(arm):
    frames = [np.eye(4) for _ in range(6)]
    with pytest.raises(ValueError, match='ARM_REACH_STRUCTURE'):
        ArmReach(frames, np.eye(4))
    assert from_model(SimpleNamespace(robot=SimpleNamespace(joints=arm.robot.joints[:5], base_transform=np.eye(4)))) is None


def segment(p, folder, goal, stage, replies, **k):
    seen = []
    class Native:
        def request(self, req, **kwargs):
            seen.append((req['pipeline_id'], req['allowed_planning_time_s']))
            return dict(status=replies.get(req['pipeline_id'], 'NATIVE_PLANNING_FAILED'))
    p.client = Native()
    with pytest.raises(SegmentRejected) as e:
        p.plan_segment({'q_start': [0.]*6}, goal, stage, 10., folder, lambda _: None, **k)
    return seen, str(e.value)


@pytest.fixture
def real(case, arm):
    p, folder = case[0], case[3]
    tool = p.coordinate_model.tool
    p.coordinate_model.robot = arm.robot
    p.site.update(native_solver_budget_s=25., native_ompl_budget_s=5.)
    near = arm.flange([.3, -.5, 1.2, .2, 1.4, .1]) @ tool.matrix
    far = near.copy(); far[:3, 3] = [3., 0., .5]
    return p, folder, near, far


def test_absent_option_plans_every_goal_as_before(real):
    p, folder, near, far = real
    for goal in (near, far):
        seen, reason = segment(p, folder, goal, 'approach', dict(ompl='NATIVE_SOLVER_BUDGET_EXHAUSTED'))
        assert seen == [('pilz_industrial_motion_planner', 25.), ('ompl', 5.)] and reason.endswith('NATIVE_SOLVER_BUDGET_EXHAUSTED')
    assert not list(folder.glob('*beyond-reach.json'))


@pytest.mark.parametrize('stage,linear', [('approach', False), ('detach', True)])
def test_goal_beyond_the_arm_is_not_dispatched_and_a_near_one_is(real, stage, linear):
    p, folder, near, far = real
    p.site[early.KEY] = dict(unreachable_goal=GOAL, basis=BASIS)
    seen, reason = segment(p, folder, far, stage, {}, linear=linear)
    assert seen == [] and reason == f'{stage}:NATIVE_REJECTED:{early.GOAL_BEYOND_REACH}'
    assert (folder/f'{stage}-beyond-reach.json').is_file()
    seen, reason = segment(p, folder, near, stage, {}, linear=linear)
    assert seen and early.GOAL_BEYOND_REACH not in reason


def test_unknown_structure_or_joint_goal_is_planned(real):
    p, folder, near, far = real
    p.site[early.KEY] = dict(unreachable_goal=GOAL, basis=BASIS)
    assert segment(p, folder, [.1]*6, 'approach', {})[0]
    p.coordinate_model = SimpleNamespace(robot=SimpleNamespace(joints=[], base_transform=np.eye(4)), tool=p.coordinate_model.tool,
                                         world_from_base=np.eye(4))
    assert segment(p, folder, far, 'approach', {})[0]


def test_pose_search_is_left_out_only_after_an_ik_miss_and_the_direct_plan_still_runs(real):
    p, folder, near, far = real
    site = {early.KEY: dict(approach_ompl=OMPL, basis=BASIS)}
    assert early.no_pose_search(site, dict(reason=early.IK_NOT_FOUND))
    assert not early.no_pose_search(site, dict(reason='approach_UPPER_ARM_GATE_REJECTED_ALL_BRANCHES'))
    assert not early.no_pose_search({}, dict(reason=early.IK_NOT_FOUND))
    seen, reason = segment(p, folder, near, 'approach', {}, pose_search=False)
    assert seen == [('pilz_industrial_motion_planner', 25.)] and reason == f'approach:NATIVE_REJECTED:{early.OMPL_NOT_STARTED}'


def test_joint_goal_budget_only_shortens_the_approach_search(real):
    p, folder, near, far = real
    p.site[early.KEY] = dict(approach_ompl=OMPL, basis=BASIS)
    assert segment(p, folder, [.1]*6, 'approach', {})[0][-1] == ('ompl', 1.)
    assert segment(p, folder, [.1]*6, 'return', {})[0][-1] == ('ompl', 5.)
    assert segment(p, folder, near, 'approach', {})[0][-1] == ('ompl', 5.)
    assert early.ompl_budget({early.KEY: dict(approach_ompl=dict(OMPL, joint_goal_budget_s=9.), basis=BASIS)}, 'approach', True, 5.) == 5.


def test_a_search_left_out_is_inconclusive_and_a_goal_beyond_reach_is_infeasible():
    def status(reason):
        planner = SimpleNamespace(search_counts={'b': dict(considered=[0], candidates=1, screened=1, phase='DONE')}, deadline=0., site={})
        return budget.snapshot(planner, [dict(id='b', detection_index=0)], [dict(target='b', candidate=0, reason=reason)], None, None)['targets'][0]
    left_out, searched = status(f'approach:NATIVE_REJECTED:{early.OMPL_NOT_STARTED}'), status('approach:NATIVE_REJECTED:NATIVE_SOLVER_BUDGET_EXHAUSTED')
    assert left_out == searched and left_out['infeasible_candidates'] == 0
    assert status(f'approach:NATIVE_REJECTED:{early.GOAL_BEYOND_REACH}')['infeasible_candidates'] == 1


def test_configuration():
    c = load(ROOT/'configs/workbench/single_carton.example.json', code_defaults=False)
    assert early.KEY not in load(ROOT/'configs/workbench/single_carton.example.json') and early.policy(c) is None
    good = dict(unreachable_goal=GOAL, approach_ompl=OMPL, basis=BASIS)
    mine = lambda value, **k: [e for e in issues(dict(deepcopy(c), **{early.KEY: value}, **k)) if early.KEY in e]
    assert not mine(good) and not mine(dict(approach_ompl=dict(mode=early.NO_IK_SEARCH), basis=BASIS))
    for bad in ({}, True, dict(basis=BASIS), dict(good, basis=' '), dict(good, extra=1), dict(good, unreachable_goal=dict(GOAL, margin_m=0.)),
                dict(good, unreachable_goal=dict(GOAL, mode='X')), dict(good, approach_ompl=dict(OMPL, joint_goal_budget_s=True))):
        assert mine(bad), bad
    assert mine(good, planning_module='NATIVE')
