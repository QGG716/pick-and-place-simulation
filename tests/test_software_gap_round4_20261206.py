"""Round 4 (user decision D12 2026-12-06): result-identical speed-ups behind explicit switches.

- candidate_generation_implementation PYTHON_BATCHED: valid_cups_many == [valid_cups(T) ...] bit for bit.
"""
import os
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial import cKDTree

from unloading_sim.workbench.single_carton import geometry as G


def _face_and_rings(rng):
    u = np.array([0., 1., 0.]); v = np.array([0., 0., 1.]); n = np.array([-1., 0., 0.])
    support = rng.uniform(-.09, .09, size=(4000, 2))
    face = dict(normal=n.tolist(), u=u.tolist(), v=v.tolist(), center_m=[1.0, 0.05, 0.4], size_m=[.18, .14],
                support_points_uv_m=support.tolist(), support_radius_m=.004, check_observed_margin=True)
    angles = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    rings = {}
    for i in range(3):
        for j in range(4):
            c = np.array([-.045 + .03 * j, -.03 + .03 * i, 0.])
            rings[f'cup{i}{j}'] = c + .011 * np.c_[np.cos(angles), np.sin(angles), np.zeros_like(angles)]
    return face, rings


def _pose(shift):
    T = np.eye(4)
    T[:3, :3] = np.column_stack(([0., 1., 0.], [0., 0., 1.], [1., 0., 0.]))   # tool x->base y, z->base +X (into the face)
    T[:3, 3] = [1.0, 0.05 + shift, 0.4]
    return T


def test_candidate_generation_setting_validation():
    assert G.candidate_generation_setting({}) is None
    assert G.candidate_generation_setting({'candidate_generation_implementation': 'PYTHON'}) is None
    assert G.candidate_generation_setting({'candidate_generation_implementation': {'mode': 'PYTHON_BATCHED', 'kd_workers': 4, 'basis': 'x'}}) == \
        dict(mode='PYTHON_BATCHED', kd_workers=4)
    for bad in ({'mode': 'FAST'}, {'mode': 'PYTHON_BATCHED', 'kd_workers': 0}, {'mode': 'PYTHON_BATCHED', 'extra': 1}, 'PYTHON_BATCHED'):
        with pytest.raises(ValueError):
            G.candidate_generation_setting({'candidate_generation_implementation': bad})


@pytest.mark.parametrize('workers', [1, 3])
def test_valid_cups_many_is_valid_cups_bit_for_bit(workers):
    rng = np.random.default_rng(4)
    face, rings = _face_and_rings(rng)
    normal = np.array([0., 0., 1.])
    tree = cKDTree(face['support_points_uv_m']); batch = G.ring_batch(rings)
    poses = [_pose(s) for s in np.round(np.arange(-.09, .0905, .001), 9)]
    poses += [_pose(0.) @ np.diag([1, 1, 1, 1.])]   # duplicate pose
    tilted = _pose(0.01); tilted[:3, :3] = tilted[:3, :3] @ np.array([[1, 0, 0], [0, np.cos(.02), -np.sin(.02)], [0, np.sin(.02), np.cos(.02)]])
    poses.append(tilted)   # fails the angle test
    many = G.valid_cups_many(poses, face, rings, normal, .003, support_tree=tree, batch=batch, workers=workers)
    single = [G.valid_cups(T, face, rings, normal, .003, support_tree=tree, batch=batch) for T in poses]
    assert many == single
    assert any(any(d.values()) for d in single) and any(not all(d.values()) for d in single)


def test_scene_build_python_fast_cache_is_the_same_function():
    from unloading_sim.workbench.single_carton import site_scene as SS
    assert SS.scene_build_implementation({'scene_build_implementation': 'PYTHON_FAST'}) == 'PYTHON_FAST'
    with pytest.raises(ValueError):
        SS.scene_build_implementation({'scene_build_implementation': 'FAST'})
    rng = np.random.default_rng(3)
    points = rng.normal(size=(48, 64, 3))
    pose = np.eye(4); pose[:3, :3] = np.linalg.qr(rng.normal(size=(3, 3)))[0]; pose[:3, 3] = rng.normal(size=3)
    box = dict(pose=pose.tolist())
    plain = SS._envelope_local(box, points)
    token = SS._LOCAL_CACHE.set({})
    try:
        first = SS._envelope_local(box, points); again = SS._envelope_local(dict(pose=pose.tolist()), points)
        other = SS._envelope_local(box, points.copy())
    finally:
        SS._LOCAL_CACHE.reset(token)
    assert first is again and not first.flags.writeable
    assert np.array_equal(first, plain) and first.tobytes() == plain.tobytes() and other is not first
