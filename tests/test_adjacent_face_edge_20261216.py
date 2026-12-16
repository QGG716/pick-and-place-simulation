"""geometry.adjacent_face_edge_policy: a rounded common edge between the top and the front (user decision 2026-12-16)."""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton import geometry as G
from unloading_sim.workbench.single_carton import perception as P

POLICY = dict(mode='ROUNDED_EDGE_WIDER_BAND', band_m=.008, min_plane_pixels=900, basis='SYNTHETIC')


def faces(gap_front=0., gap_top=0., top_sign=1., step=.001, length=.12, patch=None):
    """Front face in the XZ plane (normal -Y) and top face in the XY plane (normal +Z) meeting along X at the origin.

    ``gap_*``: the nearest samples of each face to the edge; ``patch`` (start, stop): samples down to 1 mm there.
    ``top_sign`` -1: the top lies in front of the front face (a lower carton's top)."""
    x = np.arange(0., length, step)
    def sheet(gap, near):
        rows = []
        for k, v in enumerate(x):
            low = .001 if near is not None and near[0] <= v < near[1] else gap
            rows += [(v, t) for t in np.arange(max(low, .001), .08, step)]
        return np.array(rows)
    f, t = sheet(gap_front, patch), sheet(gap_top, patch)
    front = np.c_[f[:, 0], np.zeros(len(f)), -f[:, 1]]; top = np.c_[t[:, 0], top_sign*t[:, 1], np.zeros(len(t))]
    plane = lambda p, n: dict(center=p.mean(0), normal=np.array(n, float), support=p)
    return plane(front, (0, -1, 0)), plane(top, (0, 0, 1))


def with_policy(main, plane, policy=POLICY):
    state = dict(policy=G.adjacent_face_edge_policy(dict(adjacent_face_edge_policy=policy)), used=False)
    token = G.ADJACENT_FACE_EDGE.set(state)
    try:
        return G.adjacent_face_evidence(main, plane), state['used']
    finally:
        G.ADJACENT_FACE_EDGE.reset(token)


def test_rounded_edge_is_found_only_with_the_policy():
    main, top = faces(.005, .005, patch=(.05, .064))                      # as the field frame: 14 mm within 4 mm, the rest 5 mm off
    before = G.adjacent_face_evidence(main, top)
    assert not before['adjacent'] and before['reason'] == 'COMMON_EDGE_RUN_TOO_SHORT' and before['run_m'] < .02
    after, used = with_policy(main, top)
    assert used and after['adjacent'] and after['run_m'] > .10 and after['within_default_band'] == before


def test_a_sharp_edge_keeps_its_unchanged_record():
    main, top = faces()
    assert with_policy(main, top) == (G.adjacent_face_evidence(main, top), False)


def test_a_gap_wider_than_the_band_a_concave_edge_and_a_small_patch_stay_refused():
    assert not with_policy(*faces(.010, .010))[0]['adjacent']
    out, used = with_policy(*faces(.005, .005, top_sign=-1.))             # the top of a lower carton standing out in front
    assert not used and not out['adjacent'] and out['wider_band']['reason'] == 'NOT_A_CONVEX_EDGE'
    main, top = faces(.005, .005); top = dict(top, support=top['support'][:800])
    out, used = with_policy(main, top)
    assert not used and not out['adjacent'] and out['wider_band']['reason'] == 'INSUFFICIENT_PLANE_PIXELS'


def test_policy_values():
    assert G.adjacent_face_edge_policy({}) is None and G.adjacent_face_edge_policy(dict(adjacent_face_edge_policy=dict(mode='DISABLED'))) is None
    for bad in (dict(POLICY, band_m=.02), dict(POLICY, band_m=.004), dict(POLICY, basis=''), dict(POLICY, min_plane_pixels=10), dict(POLICY, x=1), dict(mode='WIDE')):
        with pytest.raises(ValueError):
            G.adjacent_face_edge_policy(dict(adjacent_face_edge_policy=bad))


@pytest.mark.parametrize('used, calls, result', [(True, 2, 'BOX'), (False, 1, 'REJECTED')])
def test_the_wider_band_never_costs_a_carton(monkeypatch, used, calls, result):
    seen = []
    def body(*_):
        state = G.ADJACENT_FACE_EDGE.get(); seen.append(state is not None)
        if state is None:
            return ('BOX', dict(id='as before'))
        state['used'] = used
        return ('REJECTED', 'HIDDEN_EXTENT_NOT_BOUNDED_BY_CURRENT_RGBD', None)
    monkeypatch.setattr(P, '_recover_one_body', body)
    out = P._recover_one(None, None, None, None, [None], 0, dict(adjacent_face_edge_policy=POLICY), 'MEASURED_PER_INSTANCE')
    assert out[0] == result and len(seen) == calls and G.ADJACENT_FACE_EDGE.get() is None
