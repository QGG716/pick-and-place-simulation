#!/usr/bin/env python3
"""Every IK branch at a front-grip contact pose and how far each one can pull the carton straight out (kinematics only,
official URDF and limits, field TCP; no collision). 2026-12-13 eight-carton analysis.
Usage: PYTHONPATH=src python pull_branches.py <config> <detach-native.json> [pull_max_m]
"""
import sys, json, numpy as np
from scipy.optimize import least_squares
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import URDF, URDF_SHA
config = load(sys.argv[1]); inst = Installation.load(config['execution']['installation'])
model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
lim = np.asarray(model.robot.joint_limits, float)
r = json.load(open(sys.argv[2]))['request']; q0 = np.asarray(r['q_start'], float)
pull_max = float(sys.argv[3]) if len(sys.argv) > 3 else 0.30
T0 = np.asarray(model.tcp(q0)); d = -T0[:3, 2].copy(); d[2] = 0; d /= np.linalg.norm(d)


def solve(p, R, seed):
    def res(x):
        T = np.asarray(model.tcp(x)); return np.r_[(T[:3, :3] - R).ravel(), 5 * (T[:3, 3] - p)]
    sol = least_squares(res, seed, bounds=(lim[:, 0], lim[:, 1]), max_nfev=300)
    T = np.asarray(model.tcp(sol.x))
    ok = np.abs(T[:3, :3] - R).max() < 1e-4 and np.linalg.norm(T[:3, 3] - p) < 1e-4
    return sol.x if ok else None


rng = np.random.default_rng(0); sols = []
for k in range(400):
    seed = q0 if k == 0 else rng.uniform(lim[:, 0], lim[:, 1])
    x = solve(T0[:3, 3], T0[:3, :3], seed)
    if x is None: continue
    if not any(np.abs(x - s).max() < np.radians(2) for s in sols): sols.append(x)
print('contact TCP', np.round(T0[:3, 3], 3), 'pull dir', np.round(d, 3), 'branches', len(sols))
for x in sols:
    q = x.copy(); s = 0.; end = None
    while s <= pull_max + 1e-9:
        p = T0[:3, 3] + d * s
        y = solve(p, T0[:3, :3], q)
        if y is None or np.abs(y - q).max() > np.radians(8): end = s; break
        q = y; s += 0.005
    reach = (end if end is not None else pull_max)
    print(f'  q0 {np.round(np.degrees(x), 1)}  upper-arm {np.degrees(x[1]):6.1f}  pull ok to {reach:.3f} m'
          f'  end q {np.round(np.degrees(q), 1)}')

# Posture metrics of each branch (the planner's own gates: upper arm <= 45 deg from vertical, FRONT_ONLY).
from unloading_sim.workbench.single_carton import posture
site = dict(config); site.setdefault('posture_preference', config.get('posture_preference'))
policy = posture.bind(config, model)
if policy is not None:
    for x in sols:
        m = posture.metrics(policy, x, q0)
        print('  branch J1 %6.1f J2 %6.1f J3 %6.1f: upper_from_up %5.1f  arm_facing %s  front %s' % (
            *np.degrees(x[:3]), m['upper_from_up_deg'], round(m.get('arm_facing_deg', -1), 1), m.get('arm_faces_front')))
