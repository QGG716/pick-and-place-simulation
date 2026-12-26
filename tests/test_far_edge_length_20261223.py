"""Far edge length and seam height (jobs 0354be46, b1745f8f). Synthetic views only; physical acceptance NOT_RUN."""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton import far_edge_length as F

SHAPE = (480, 640)
CAMERA = np.array([0., 0., .6])
CENTER = np.array([-.55, 0., .12])
UP = np.array([0., 0., 1.])
AXES = np.array([[1., 0., 0.], [0., 1., 0.]])
LENGTH, WIDTH = .233, .133


def view(height=.16, lift=0., behind=None, seam=True, back=.004):
    """A carton with its front toward the camera, on another carton (front 4 mm back), floor at z -0.5."""
    look = CENTER - CAMERA; look /= np.linalg.norm(look); right = np.cross(look, UP); right /= np.linalg.norm(right)
    down = np.cross(look, right); v, u = np.indices(SHAPE)
    rays = look + right * ((u - 320) / 600)[..., None] + down * ((v - 240) / 600)[..., None]
    best = np.full(SHAPE, np.inf); label = np.zeros(SHAPE, int)

    def plane(point, normal, inside, value):
        d = ((point - CAMERA) @ normal) / (rays @ normal); p = CAMERA + rays * d[..., None]
        ok = (d > 0) & inside(p) & (d < best); best[ok] = d[ok]; label[ok] = value
    X = np.array([1., 0., 0.]); x0, x1 = CENTER[0] - LENGTH / 2, CENTER[0] + LENGTH / 2
    side = lambda p: np.abs(p[..., 1]) <= WIDTH / 2
    plane(np.array([0, 0, -.5]), UP, lambda p: np.ones(SHAPE, bool), 1)
    plane(CENTER, UP, lambda p: side(p) & (p[..., 0] >= x0) & (p[..., 0] <= x1), 2)
    plane(np.array([x1, 0, 0]), X, lambda p: side(p) & (p[..., 2] <= .12) & (p[..., 2] >= .12 - height), 3)
    plane(np.array([x1 - back, 0, 0]), X, lambda p: side(p) & (p[..., 2] < .12 - height) & (p[..., 2] >= -.14), 4)
    if behind is not None:
        plane(np.array([0, 0, behind]), UP, lambda p: side(p) & (p[..., 0] < x0) & (p[..., 0] > x0 - .2), 5)
    points = CAMERA + rays * best[..., None]
    far = (label == 2) & (points[..., 0] < x0 + .012)
    points[far] += UP * lift                      # the far returns read too high
    rgb = np.full((*SHAPE, 3), 120., float)
    if seam:
        rgb[(label == 4)] = 70.                       # the lower front is darker from the seam on
    rgb += np.random.default_rng(1).normal(0, 1.5, (*SHAPE, 1))
    return points, rays, rgb, np.isin(label, (2, 3, 4)), label


def edge(points, rays, mask, short=.007):
    return F.far_edge(mask, points, rays, CAMERA, CENTER, UP, AXES, [-LENGTH / 2 + short, -WIDTH / 2], [LENGTH / 2, WIDTH / 2])


def test_policies_are_off_by_default_and_validated():
    assert F.length_policy({}) is None and F.seam_policy(None) is None
    assert F.length_policy(dict(far_edge_length_policy=dict(mode='DISABLED'))) is None
    assert F.length_policy(dict(far_edge_length_policy=dict(mode=F.LENGTH_MODE, basis='x')))['mode'] == F.LENGTH_MODE
    for bad in (dict(mode=F.LENGTH_MODE), dict(mode='X', basis='x'), dict(mode=F.LENGTH_MODE, basis=' '), True):
        with pytest.raises(ValueError):
            F.length_policy(dict(far_edge_length_policy=bad))
    with pytest.raises(ValueError):
        F.seam_policy(dict(type_height_from_seam_policy=dict(mode=F.LENGTH_MODE, basis='x')))


def test_the_far_edge_comes_from_the_outline():
    points, rays, _, mask, _ = view(lift=.003)
    axis, sign, bound, record = edge(points, rays, mask)
    assert (axis, sign, record['status']) == (0, -1, 'EXTENDED')
    assert bound == pytest.approx(-LENGTH / 2, abs=.002)
    assert record['outline_length_m'] == pytest.approx(LENGTH, abs=.002)


def test_a_carton_behind_leaves_the_length_as_measured():
    points, rays, _, mask, _ = view(behind=.115)
    assert edge(points, rays, mask)[2:][0] is None
    assert edge(points, rays, mask)[3]['status'] == 'NOT_A_FREE_EDGE'


def test_a_mask_running_far_past_the_face_is_not_a_length():
    points, rays, _, mask, _ = view()
    assert edge(points, rays, mask, short=.02)[3]['status'] == 'GAIN_TOO_LARGE'


def test_no_change_when_depth_reaches_the_outline():
    points, rays, _, mask, _ = view()
    assert edge(points, rays, mask, short=-.003)[3]['status'] == 'DEPTH_REACHES_THE_OUTLINE'


@pytest.mark.parametrize('height', (.160, .168))
def test_the_seam_picks_the_height_wherever_the_lower_front_stands(height):
    for back in (0., .004, .007):
        points, rays, rgb, mask, _ = view(height=height, back=back)
        got, record = F.seam_height(mask, points, rays, CAMERA, rgb, CENTER, UP, (.168, .160))
        assert got == height, (back, record)


def test_without_a_seam_no_height_is_chosen():
    points, rays, rgb, mask, _ = view(seam=False)
    got, record = F.seam_height(mask, points, rays, CAMERA, rgb, CENTER, UP, (.160, .168))
    assert got is None and record['status'] == 'NO_CLEAR_SEAM'
    assert F.seam_height(mask, points, rays, CAMERA, rgb, CENTER, UP, (.160,))[1]['status'] == 'NOTHING_TO_CHOOSE'


def test_a_seam_that_fits_no_type_is_refused():
    points, rays, rgb, mask, _ = view(height=.173)
    got, record = F.seam_height(mask, points, rays, CAMERA, rgb, CENTER, UP, (.160, .168))
    assert got is None and record['status'] == 'SEAM_MATCHES_NO_SINGLE_HEIGHT', record


@pytest.mark.parametrize('height', (.162, .163, .164))
def test_a_taller_carton_is_never_taken_for_the_shorter_type(height):
    points, rays, rgb, mask, _ = view(height=height)
    assert F.seam_height(mask, points, rays, CAMERA, rgb, CENTER, UP, (.160, .168))[0] != .160
