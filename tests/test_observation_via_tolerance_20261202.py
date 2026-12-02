"""Task P2-7 (2026-12-02): "already at the observation pose" uses the arrival
tolerance AT_START_RAD, not 1e-6 rad. Planner stand-in, no native worker."""
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.candidate_strategy import screen_policy
from unloading_sim.workbench.single_carton.cycle import AT_START_RAD
from unloading_sim.workbench.single_carton.planner import SinglePlanner, approach_via_enabled

EXAMPLE = Path(__file__).resolve().parents[1]/'configs/workbench/single_carton.example.json'
HOME = np.deg2rad([92.4, 60., -110., 30., 90., -87.3])
QA = np.deg2rad([60., 30., -90., 10., 80., -40.]).tolist()


def precheck(offset_deg):
    site = load(EXAMPLE)
    assert screen_policy(site) is not None and not approach_via_enabled(site)
    lines = []

    def line(a, b, *args, **k):
        lines.append((list(a), list(b)))
        return dict(clear=len(lines) > 1)          # the direct line is blocked, every other one clear
    s = SimpleNamespace(clearance={}, site=site, posture_policy=None, detach_supports=lambda *a: [],
                        cycle_policy=dict(mode='OBSERVATION_RELEASE_SEPARATE', return_to='OBSERVATION_START_KEEP_J1'),
                        return_goal=lambda q: HOME.copy(), approach_line_check=line, write_evidence=lambda *a, **k: None,
                        context=lambda *a, **k: {}, native_call=lambda *a, **k: dict(native_valid=True, legacy_intersection_valid=True),
                        endpoint_ik=lambda pose, seeds, *a, **k: ([list(seeds[0])], []))
    q = HOME.copy(); q[2] += np.deg2rad(offset_deg)
    out = SinglePlanner.endpoint_precheck(s, q, [], dict(id='b'), dict(precontact_pose=None, tcp_pose=None), None, Path('.'),
                                          branches_override=[QA])
    return out, [r['stage'] for r in out['record']], lines


def test_tolerance_is_the_arrival_tolerance():
    assert abs(np.rad2deg(AT_START_RAD) - .5) < 1e-6


def test_start_within_tolerance_does_not_try_the_observation_via():
    out, stages, lines = precheck(.01)
    assert 'approach_observation_start_via' not in stages and len(lines) == 1
    assert out['approach_path_screen'] == 'FAIL'                 # unchanged handling of a blocked direct line


def test_start_5_degrees_away_still_tries_it():
    out, stages, lines = precheck(5.)
    assert 'approach_observation_start_via' in stages and len(lines) == 3
    assert out['approach_path_screen'] == 'VIA_PASS' and np.allclose(out['approach_via'], HOME)
