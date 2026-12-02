"""Task P2-9 (2026-12-02): when the configured release point has no tool-down
IK, the release region's points are tried in their order. IK stand-in only."""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from unloading_sim.workbench.single_carton import release_pose as rp
from unloading_sim.workbench.single_carton.planner import SinglePlanner

POLICY = dict(mode='TOOL_DOWN_SAME_POSITION', position_xy_m=[-.10, -.30], start_height_m=.20, basis='t',
              position_region=dict(x_m=[-.12, -.08], y_m=[-.30, -.30], step_m=.02, basis='t'))


def planner(solvable, written):
    goals = {}
    start = np.eye(4); start[:3, 3] = [.5, .2, .6]

    def endpoint_ik(goal, seeds, folder, tag, *a, **k):
        goal = np.asarray(goal, float)
        if tag.startswith('release-endpoint-ik') and any(np.allclose(goal[:2, 3], p, atol=1e-9) for p in solvable):
            n = len(goals) + 1; goals[n] = goal
            return [[float(n), 0., 0., 0., 0., 0.]], []
        return [], []
    model = SimpleNamespace(tcp=lambda q: goals.get(int(round(np.asarray(q)[0])), start) if np.asarray(q)[0] >= 1 else start)
    return SimpleNamespace(release_policy=POLICY, coordinate_model=model, endpoint_ik=endpoint_ik, ik_seeds=lambda q, s: [list(q)],
                           spread_seeds=lambda: [], site=dict(site=dict(workspace_bounds_m=[[-1, -1, -.15], [1, 1, 1]])),
                           posture_policy=None, release_for=None, q_release=None, release_evidence=None,
                           write_evidence=lambda path, value, *a, **k: written.append((Path(path).name, value)))


def derive(p):
    p._derive_tool_down_release_at = lambda *a, **k: SinglePlanner._derive_tool_down_release_at(p, *a, **k)
    rp.HEIGHT_CACHE.clear()
    return SinglePlanner.derive_tool_down_release(p, [0.] * 6, Path('.'))


def test_configured_point_without_ik_uses_the_next_region_point():
    points = rp.region_points(POLICY)
    assert points[0] == (-.10, -.30)
    second = points[1]
    written = []
    p = planner([second], written)
    q_release = derive(p)
    assert q_release is not None and p.q_release == q_release
    fallback = p.release_evidence['region_fallback']
    assert fallback['used_point'] == list(second) and fallback['order'] == 1
    assert fallback['failed'][0]['point'] == [-.10, -.30] and 'RELEASE_POSE_IK_NOT_FOUND' in fallback['failed'][0]['reason']
    assert np.allclose(p.release_evidence['release_point_m'][:2], second)
    assert written[-1][0] == 'release-pose.json' and 'region_fallback' in written[-1][1]


def test_every_point_without_ik_still_fails_the_target():
    p = planner([], [])
    with pytest.raises(ValueError, match='RELEASE_POSE_IK_NOT_FOUND'):
        derive(p)


def test_without_a_region_only_the_configured_point():
    written = []
    p = planner([(-.08, -.30)], written)
    p.release_policy = {k: v for k, v in POLICY.items() if k != 'position_region'}
    with pytest.raises(ValueError, match='RELEASE_POSE_IK_NOT_FOUND'):
        derive(p)
