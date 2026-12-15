"""The standalone FK equals the workbench FK (only runs inside the main repository)."""
import sys
from pathlib import Path

import numpy as np
import pytest

from eco65_calib.kinematics import Kinematics, JointMapping, PACKAGE_ROOT

MAIN_SRC = PACKAGE_ROOT.parents[1]/'src'


def test_mapping_degrees_to_radians():
    m = JointMapping.load(PACKAGE_ROOT/'config'/'joint_mapping.json')
    assert np.allclose(m.apply([90, 0, -90, 0, 45, 180]), np.radians([90, 0, -90, 0, 45, 180]))


def test_limits_refused():
    with pytest.raises(ValueError, match='limits'):
        Kinematics().frames([10., 0, 0, 0, 0, 0])


@pytest.mark.skipif(not (MAIN_SRC/'unloading_sim').is_dir(), reason='main repository not present')
def test_fk_matches_workbench_coordinate_model():
    sys.path.insert(0, str(MAIN_SRC))
    from unloading_sim.workbench.coordinates import CoordinateModel
    from unloading_sim.workbench.ui import URDF, URDF_SHA
    ref = CoordinateModel(URDF, URDF_SHA, np.eye(4), None); mine = Kinematics()
    rng = np.random.default_rng(0); lim = mine.limits
    for _ in range(200):
        q = rng.uniform(lim[:, 0], lim[:, 1])
        a, b = ref.frames(q), mine.frames(q)
        for link in ('link_1', 'link_6'):
            assert np.array_equal(a[link], b[link])
