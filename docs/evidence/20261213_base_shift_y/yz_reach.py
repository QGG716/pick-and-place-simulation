#!/usr/bin/env python3
"""吸具平行 YZ 放横带 356 的运动学检查（2026-12-13）。

取一次规划里已解出的"吸具朝 -X"释放位姿，把箱子落点放在横带 356 上能放下的几个点，吸具朝 -X 或绕竖直转 180°（朝 +X），
TCP 高度为原规则高度、低 0.10 m、低 0.20 m，60 个随机初值数值逆解（官方 URDF 与关节限位），打印离关节限位余量最大的解。只做运动学。
用法：PYTHONPATH=src python yz_reach.py <配置> <release-region-outward.json>
"""
import sys, json, numpy as np
from scipy.optimize import least_squares
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import URDF, URDF_SHA
config = load(sys.argv[1]); inst = Installation.load(config['execution']['installation'])
model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
lim = np.asarray(model.robot.joint_limits, float)
rows = json.load(open(sys.argv[2]))['screened']
row = next(r for r in rows if r.get('q_release') and r.get('receiver'))
T0 = np.asarray(model.tcp(np.asarray(row['q_release'])))      # a solved -X release (tool horizontal)
c0 = np.array(row['point'])                                    # carton footprint centre there
off = T0[:2, 3] - c0                                           # TCP - carton centre (xy)
print('-X release q', np.round(np.degrees(row['q_release']), 1), 'tcp', np.round(T0[:3, 3], 3), 'offset', np.round(off, 4))
Rz = np.array([[-1, 0, 0], [0, -1, 0], [0, 0, 1.]])
def solve(R, p, n=60):
    rng = np.random.default_rng(0); sols = []
    for _ in range(n):
        def res(q):
            T = np.asarray(model.tcp(q)); return np.r_[(T[:3, :3] - R).ravel(), 5 * (T[:3, 3] - p)]
        r = least_squares(res, rng.uniform(lim[:, 0], lim[:, 1]), bounds=(lim[:, 0], lim[:, 1]), max_nfev=300)
        T = np.asarray(model.tcp(r.x))
        if np.abs(T[:3, :3] - R).max() < 1e-4 and np.linalg.norm(T[:3, 3] - p) < 1e-4: sols.append(r.x)
    if not sols: return None
    margin = lambda q: float(np.min(np.minimum(q - lim[:, 0], lim[:, 1] - q)))
    return max(sols, key=margin), max(margin(q) for q in sols), len(sols)
for axis, R, o in (('-X', T0[:3, :3], off), ('+X', Rz @ T0[:3, :3], -off)):
    for dz in (0.0, -0.10, -0.20):
        for c in ((-0.3416, 0.0105), (-0.3416, -0.0295), (-0.3416, 0.0505)):
            p = np.r_[np.array(c) + o, T0[2, 3] + dz]
            s = solve(R, p)
            print(axis, 'TCP z %.3f' % p[2], 'centre', c, 'tcp x %.3f' % p[0], '->',
                  'NO IK' if s is None else f'q {np.round(np.degrees(s[0]), 1)} joint margin {np.degrees(s[1]):.1f} deg ({s[2]} sols)')
