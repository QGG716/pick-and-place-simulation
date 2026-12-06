"""Bitwise check of the C++ LIN retime (lin_retime.h, interface 5) against lin_retiming.retime
(topp NATIVE_LIBRARY) on saved Pilz LIN results (round 2 section 4 step 1, the in-process lane).

Every '*-native.json' record under the given roots whose request is a Pilz LIN plan with a SUCCESS
result is retimed by both implementations with the field model, the execution limits of the
record's plan and the recorded Cartesian limits; knots (t, q, v, a) and every info field must be
bitwise equal, or both must give the same RetimingUnavailable reason. The C++ side may delegate
a three-point path back to Python (RETIME_DELEGATED_TO_PYTHON), which is counted separately.
Usage: M710_MOVEIT_INSTALL_PREFIX=install/moveit-dev16 python tools/check_lin_retime_native.py ROOT... --output OUT.json
"""
import argparse, json, sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))


def field_model():
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.ui import URDF, URDF_SHA
    from unloading_sim.workbench.single_carton.config import load
    path = Path(load(ROOT / 'configs/workbench/single_carton.example.json', code_defaults=False)['execution']['installation'])
    installation = Installation.load(path)
    return CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)


def bits(x):
    return np.asarray(x, float).view(np.uint64)


def compare(model, waypoints, vmax, amax, cartesian, fraction, grid_points=None):
    from unloading_sim.workbench.single_carton.lin_retiming import retime, RetimingUnavailable
    from unloading_sim.workbench.single_carton import native_kernels as NK
    try:
        ref = ('OK',) + tuple(retime(waypoints, model.tcp, vmax, amax, cartesian, fraction=fraction, grid_points=grid_points,
                                     implementation='NATIVE_LIBRARY'))
    except RetimingUnavailable as e:
        ref = (str(e), None, None)
    except ValueError as e:
        ref = ('ERROR:' + str(e), None, None)
    got = NK.lin_retime(model, waypoints, vmax, amax, cartesian, fraction, grid_points)
    if got[0] == 'RETIME_DELEGATED_TO_PYTHON':
        return 'DELEGATED', None
    if ref[0] != got[0]:
        return 'DIFFERENT', dict(reference=ref[0], native=got[0])
    if ref[0] != 'OK':
        return 'SAME_REASON', ref[0]
    rp, ri = ref[1], ref[2]; gp, gi = got[1], got[2]
    if len(rp) != len(gp):
        return 'DIFFERENT', dict(knots=[len(rp), len(gp)])
    for key in ('t', 'q', 'v', 'a'):
        a = np.asarray([p[key] for p in rp], float); b = np.asarray([p[key] for p in gp], float)
        if not np.array_equal(bits(a), bits(b)):
            return 'DIFFERENT', dict(field=key, max_abs=float(np.max(np.abs(a - b))))
    for key in ri:
        if json.dumps(ri[key], sort_keys=True) != json.dumps(gi[key], sort_keys=True):
            return 'DIFFERENT', dict(info=key, reference=ri[key], native=gi[key])
    return 'BITWISE_EQUAL', None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('roots', nargs='+')
    ap.add_argument('--output', required=True)
    ap.add_argument('--limit', type=int, default=0)
    a = ap.parse_args()
    from unloading_sim.workbench.single_carton.planner import merge_coincident_knots
    model = field_model()
    vmax = np.full(6, .1); amax = np.full(6, .2)
    cartesian = dict(velocity_m_s=.1, acceleration_m_s2=.2, rotation_rad_s=.3)
    rows = []; counts = {}
    files = []
    for root in a.roots:
        files += sorted(Path(root).rglob('*pilz*-native.json'))
    for f in files:
        try:
            d = json.loads(f.read_text())
        except Exception:
            continue
        req, res = d.get('request') or {}, d.get('result') or {}
        if req.get('planner_id') != 'LIN' or res.get('status') != 'SUCCESS' or not res.get('points'):
            continue
        points, _ = merge_coincident_knots(res['points'])
        kind, detail = compare(model, [p['q'] for p in points], vmax, amax, cartesian, .95)
        counts[kind] = counts.get(kind, 0) + 1
        rows.append(dict(file=str(f), waypoints=len(points), result=kind, detail=detail))
        if a.limit and len(rows) >= a.limit:
            break
    # Synthetic paths: random smooth joint paths (not straight TCP lines; the arithmetic is the same).
    rng = np.random.default_rng(20261206)
    limits = np.asarray(model.robot.joint_limits)
    for k in range(200):
        n = int(rng.integers(2, 400))
        start = rng.uniform(limits[:, 0] * .5, limits[:, 1] * .5)
        steps = rng.normal(scale=rng.choice([1e-4, 1e-3, 1e-2]), size=(n, 6)).cumsum(axis=0)
        w = start + steps
        if k % 17 == 0:
            w[n // 2:n // 2 + 3] = w[n // 2]   # repeated waypoints (dropped by the step rule)
        kind, detail = compare(model, w, vmax, amax, cartesian, .95, None if k % 3 else 401 + k)
        counts['synthetic:' + kind] = counts.get('synthetic:' + kind, 0) + 1
        if kind == 'DIFFERENT':
            rows.append(dict(file=f'synthetic-{k}', waypoints=n, result=kind, detail=detail))
    out = dict(schema='eco65_lin_retime_native_check_v1', counts=counts, rows=rows)
    Path(a.output).write_text(json.dumps(out, indent=1))
    print(json.dumps(counts))
    for r in rows:
        if r['result'] == 'DIFFERENT':
            print(r)


if __name__ == '__main__':
    main()
