"""User decision 2026-12-01 "释放时 J1 与起点相同" (field job d7b30228: released at J1 71.8 deg
the link_1 camera saw the next carton cut at the image edge; from q_start at 90.3 deg it saw it whole)."""
import numpy as np
import pytest

from unloading_sim.workbench.coordinates import CoordinateModel, Installation
from unloading_sim.workbench.single_carton import release_pose as rp
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import ROOT, URDF, URDF_SHA


def model():
    c = load(ROOT/'configs/workbench/single_carton.example.json')
    inst = Installation.load(c['execution']['installation'])
    return CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)


# Literal joints of field record 16729295 (release at the configured point, J1 71.8 deg) and its q_start (J1 90.3 deg).
Q_RELEASE = np.deg2rad([71.79, 29.18, -111.33, -7.84, 90.0, -97.0])
Q_START = np.deg2rad([90.3, 24.0, -112.4, 90.8, 85.3, -91.4])


def test_shifting_j1_turns_the_tcp_pose_about_base_z():
    m = model()
    delta = rp.wrap(Q_START[0] - Q_RELEASE[0])
    assert np.degrees(delta) == pytest.approx(18.51, abs=1e-6)
    q_new = Q_RELEASE.copy(); q_new[0] += delta
    turned = rp.turn_about_base_z(m.world_from_base, delta) @ np.asarray(m.tcp(Q_RELEASE))
    np.testing.assert_allclose(np.asarray(m.tcp(q_new)), turned, atol=1e-9)
    assert q_new[0] == pytest.approx(Q_START[0])
    old, new = np.asarray(m.tcp(Q_RELEASE))[:3, 3], np.asarray(m.tcp(q_new))[:3, 3]
    assert new[2] == pytest.approx(old[2]) and np.hypot(*new[:2]) == pytest.approx(np.hypot(*old[:2]))


def test_wrap_and_policy():
    assert rp.wrap(np.radians(350)) == pytest.approx(np.radians(-10))
    base = dict(mode=rp.MODE, basis='b')
    assert rp.policy(dict(release_pose=dict(base, j1=rp.J1_SAME_AS_START, j1_basis='user')))['j1'] == 'SAME_AS_START'
    with pytest.raises(ValueError):
        rp.policy(dict(release_pose=dict(base, j1=rp.J1_SAME_AS_START)))
    with pytest.raises(ValueError):
        rp.policy(dict(release_pose=dict(base, j1='TURN')))
