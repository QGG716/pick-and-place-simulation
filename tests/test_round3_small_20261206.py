"""Round 3 section 7 (2026-12-06): small items.

- the vertical exit profiles and the outward rise use one near-vertical edge rule;
- offline-only switches: see test_software_gap_round2_20261205.test_deterministic_search_setting_and_field_refusal.
"""
import numpy as np

from unloading_sim.workbench.single_carton.planner import SinglePlanner, near_vertical_lift_axis


def _box(tilt_deg, about=(1., 0., 0.)):
    a = np.asarray(about, float); a /= np.linalg.norm(a); t = np.deg2rad(tilt_deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    R = np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [-0.7, 0.05, 0.3]
    h = np.array([.075, .1, .05])
    corners = [list(T[:3, 3] + R @ (np.array([sx, sy, sz]) * h)) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    return dict(pose=T.tolist(), size_m=list(2 * h), corners_m=corners)


def _inline_rule(box):
    """The rule as it was written inside detach_goals before round 3 (bit-for-bit reference)."""
    up = np.array([0., 0., 1.])
    R = np.asarray(box['pose'], float)[:3, :3]; axis = int(np.argmax(abs(R[2])))
    edge = R[:, axis] * np.sign(R[2, axis])
    return edge if edge[2] >= np.cos(np.deg2rad(10)) else up


def test_one_near_vertical_edge_rule_for_vertical_exit_profiles():
    actual = np.eye(4); actual[:3, 3] = [-0.62, 0.05, 0.3]
    candidate = dict(face=dict(normal=[1., 0., 0.]))
    rng = np.random.default_rng(7)
    for tilt in [0., 3., 9.99, 10.01, 25.] + list(rng.uniform(0, 30, 20)):
        about = rng.normal(size=3)
        box = _box(tilt, about)
        assert np.array_equal(near_vertical_lift_axis(box), _inline_rule(box))
        goals = dict(SinglePlanner.detach_goals(actual, box, candidate))
        axis = near_vertical_lift_axis(box)
        for name in ('VERTICAL_CLEARANCE', 'VERTICAL_FULL_HEIGHT'):
            if name in goals:
                step = goals[name][:3, 3] - actual[:3, 3]
                assert np.allclose(np.cross(step, axis), 0., atol=1e-12) and step @ axis > 0
