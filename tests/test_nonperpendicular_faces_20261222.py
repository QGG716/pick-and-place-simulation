"""geometry.nonperpendicular_faces_policy: a carton whose front and top are not square (user decision 2026-12-22)."""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton import geometry as G

POLICY = dict(mode='CUBOID_FITTED_TO_BOTH_FACES', max_error_deg=3, basis='SYNTHETIC')
F, H, WID = 400., 240, 320


def render(lean_deg, depth=.22, neighbour=None):
    """A front face (0.16 x 0.13 m, 0.5 m away) and a top seen from above; the top is ``lean_deg`` off square.

    ``neighbour``: height (m) of another surface above the rear part of the top, inside the same mask."""
    pitch = np.deg2rad(35); R = np.array([[1, 0, 0], [0, np.cos(pitch), -np.sin(pitch)], [0, np.sin(pitch), np.cos(pitch)]])
    v, u = np.mgrid[:H, :WID]; rays = np.stack([(u-WID/2)/F, (v-H/2)/F, np.ones_like(u, float)], -1)
    edge = np.array([0., -.02, .55]); front_n = R@np.array([0, 0, -1.]); up = R@np.array([0, -1., 0]); right = np.array([1., 0, 0])
    a = np.deg2rad(lean_deg); top_n = np.cos(a)*up+np.sin(a)*front_n; back = np.cross(top_n, right); back *= np.sign(back@-front_n)
    best = np.full((H, WID), np.inf)
    def draw(n, origin, axis, lo, hi):
        with np.errstate(divide='ignore', invalid='ignore'): t = (origin@n)/(rays@n)
        p = rays*t[..., None]-origin; s = p@axis
        ok = (t > 0) & (abs(p@right) <= .08) & (s >= lo) & (s <= hi) & (t < best); best[ok] = t[ok]
    draw(front_n, edge, -up, 0, .13); draw(top_n, edge, back, 0, depth)
    if neighbour: draw(top_n, edge+top_n*neighbour, back, depth/2, depth)
    mask = np.isfinite(best); points = np.where(mask[..., None], rays*np.where(mask, best, 0)[..., None], 0.)
    return points+np.random.default_rng(0).normal(0, .0003, points.shape)*mask[..., None], mask


def measure(points, mask, policy=None):
    token = G.NONPERPENDICULAR_FACES.set(policy)
    try: return G.recover(points, mask, np.eye(4))
    finally: G.NONPERPENDICULAR_FACES.reset(token)


def test_a_leaning_carton_is_measured_only_with_the_policy():
    points, mask = render(2.8)
    with pytest.raises(G.GeometryRejected, match='MASK_MIXED_NEIGHBOR_OR_NONCUBOID'): measure(points, mask)
    q = measure(points, mask, POLICY)['quality']
    assert q['nonperpendicular_faces']['front_square_consistency'] < .90 <= q['surface_consistency']
    assert abs(q['measured_thickness_m']-.22) < .01


def test_a_square_carton_is_identical_with_and_without_the_policy():
    points, mask = render(0.)
    assert measure(points, mask, POLICY) == measure(points, mask)


def test_faces_beyond_the_allowed_angle_and_a_real_neighbour_stay_refused():
    for scene in (render(4.), render(1.5, neighbour=.03)):       # refused by the unchanged 90 % test
        with pytest.raises(G.GeometryRejected, match='MASK_MIXED_NEIGHBOR_OR_NONCUBOID'): measure(*scene, POLICY)


def test_policy_values():
    assert G.nonperpendicular_faces_policy({}) is None
    assert G.nonperpendicular_faces_policy(dict(nonperpendicular_faces_policy=POLICY)) == POLICY
    for bad in (dict(POLICY, max_error_deg=5), dict(POLICY, max_error_deg=0), dict(POLICY, mode='X'), dict(POLICY, basis=' '),
                dict(POLICY, max_error_deg=True), {}):
        with pytest.raises(ValueError): G.nonperpendicular_faces_policy(dict(nonperpendicular_faces_policy=bad))
