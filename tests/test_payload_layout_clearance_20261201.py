"""User request 2026-12-01 "加入携箱段箱子离挡板至少2cm，如果轨迹规划不出来，再减少至1cm".
GJK box-box distance against literal and brute-force geometry; no device."""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton import payload_clearance as pc


def pose(t=(0, 0, 0), R=np.eye(3)):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t; return T


def rot(axis, a):
    axis = np.asarray(axis, float) / np.linalg.norm(axis); K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def test_literal_distances():
    a = pc.box_corners(pose(), [.2, .2, .2])
    assert pc.convex_distance(a, pc.box_corners(pose((.35, 0, 0)), [.2, .2, .2])) == pytest.approx(.15, abs=1e-9)   # face-face
    assert pc.convex_distance(a, pc.box_corners(pose((.3, .3, 0)), [.2, .2, .2])) == pytest.approx(np.hypot(.1, .1), abs=1e-9)  # edge-edge
    assert pc.convex_distance(a, pc.box_corners(pose((.3, .3, .3)), [.2, .2, .2])) == pytest.approx(np.sqrt(3) * .1, abs=1e-9)  # corner
    assert pc.convex_distance(a, pc.box_corners(pose((.15, 0, 0)), [.2, .2, .2])) == 0.                                 # overlap


def surface(corners_pose, size, step=.004):
    h = np.asarray(size) / 2; pts = []
    for ax in range(3):
        o = [i for i in range(3) if i != ax]
        g = np.meshgrid(np.arange(-h[o[0]], h[o[0]] + 1e-9, step), np.arange(-h[o[1]], h[o[1]] + 1e-9, step))
        for s in (-1, 1):
            p = np.zeros((g[0].size, 3)); p[:, o[0]] = g[0].ravel(); p[:, o[1]] = g[1].ravel(); p[:, ax] = s * h[ax]; pts.append(p)
    p = np.vstack(pts); T = corners_pose
    return (T[:3, :3] @ p.T).T + T[:3, 3]


@pytest.mark.parametrize('seed', range(8))
def test_random_rotated_boxes_match_brute_force(seed):
    rng = np.random.default_rng(seed)
    A = pose(rng.normal(0, .02, 3), rot(rng.normal(size=3), rng.uniform(0, np.pi)))
    B = pose(rng.normal(0, .02, 3) + [.25, .05, 0], rot(rng.normal(size=3), rng.uniform(0, np.pi)))
    sa, sb = [.18, .13, .11], [.05, .3, .2]
    d = pc.convex_distance(pc.box_corners(A, sa), pc.box_corners(B, sb))
    from scipy.spatial import cKDTree
    brute = cKDTree(surface(B, sb)).query(surface(A, sa))[0].min()
    if brute > .01:
        assert d == pytest.approx(brute, abs=.004) and d <= brute + 1e-9


def test_check_reports_lower_bound_and_nearest_layout_object():
    world = [dict(id='wall', name='挡板', category='site_layout_cad', pose=pose((0, -.4, 0)).tolist(), size=[2., .01, 2.]),
             dict(id='other', category='carton', pose=pose((0, 0, 0)).tolist(), size=[.1, .1, .1])]
    # the carried envelope moves along -Y from y=0 to y=-0.30 (its -Y face from -0.07 to -0.37)
    states = list(np.linspace(0, -.30, 301))
    out = pc.check(states, lambda y: pose((0, y, 0)), [.15, .14, .2], world, .02)
    assert out['nearest']['id'] == 'wall' and out['at_state'] == 300
    assert out['min_lower_bound_m'] == pytest.approx(.395 - .37 - pc.STEP_M, abs=1e-9)
    assert 1 < out['checked'] <= 301
    far = pc.check(states, lambda y: pose((0, y + .2, 0)), [.15, .14, .2], world, .02)   # never within 7 cm
    assert far['min_lower_bound_m'] is None and far['nearest'] is None


def test_policy_validation():
    ok = dict(mode=pc.MODE, preferred_m=.02, minimum_m=.01, basis='user')
    assert pc.policy(dict(loaded_payload_layout_clearance=ok))['preferred_m'] == .02
    assert pc.policy({}) is None and pc.policy(dict(loaded_payload_layout_clearance=dict(mode='DISABLED'))) is None
    for bad in (dict(ok, minimum_m=.03), dict(ok, basis=''), dict(ok, mode='X'), dict(ok, extra=1)):
        with pytest.raises(ValueError):
            pc.policy(dict(loaded_payload_layout_clearance=bad))


def test_carried_box_uses_the_real_carton_with_its_front_face_on_the_measured_face():
    """User decision 2026-12-01 "离障检查按真实箱子尺寸 177×134×113 来算"."""
    target = pose((-.7, 0, .36), rot([0, 1, 0], np.pi / 2))            # box local +Z = world -X ... front faces world +X? check below
    normal = target[:3, :3] @ np.array([0, 0, 1.])                     # the front face is local +Z
    envelope = [.145, .191, .169]
    A = np.linalg.inv(pose((0, 0, 0))) @ target                          # flange = world origin for the test
    Ar, size = pc.carried_box(A, envelope, normal, target, [.177, .134, .113])
    assert sorted(np.round(size, 3)) == [.113, .134, .177] and size[2] == pytest.approx(.113) and size[1] == pytest.approx(.177)
    front = lambda T, S: np.max(pc.box_corners(T, S) @ normal)
    assert front(Ar, size) == pytest.approx(front(A, envelope), abs=1e-12)           # same front face
    back = lambda T, S: np.min(pc.box_corners(T, S) @ normal)
    assert back(Ar, size) - back(A, envelope) == pytest.approx(.169 - .113, abs=1e-12)  # depth goes back from it
    same, s2 = pc.carried_box(A, envelope, normal, target, None)
    assert np.allclose(same, A) and np.allclose(s2, envelope)


def test_policy_accepts_the_real_carton_size():
    ok = dict(mode=pc.MODE, preferred_m=.02, minimum_m=.01, carton_size_m=[.177, .134, .113], basis='user')
    assert pc.policy(dict(loaded_payload_layout_clearance=ok))['carton_size_m'] == [.177, .134, .113]
    for bad in ([.134, .177, .113], [.177, .134], [.177, .134, 1.]):
        with pytest.raises(ValueError):
            pc.policy(dict(loaded_payload_layout_clearance=dict(ok, carton_size_m=bad)))
