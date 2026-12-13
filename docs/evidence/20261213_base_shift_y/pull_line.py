#!/usr/bin/env python3
"""右箱直线外拉逐点逆解（2026-12-13，验证"底座沿 -Y 移能否解决顶层右箱的直线外拉问题"）。

从规划记录里脱离请求的起点（接触位姿）出发，吸具姿态不变，TCP 沿吸具轴的水平反方向每 5 mm 求一次数值逆解（官方 URDF、官方关节限位、
现场 TCP 标定；上一点作初值，单步关节变化 > 8° 也算断），打印 J1 / J5 和断点。只做运动学，不查碰撞。
用法：PYTHONPATH=src python pull_line.py <配置> <detach-native.json> [...]
"""
import sys, json, numpy as np
from scipy.optimize import least_squares
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import URDF, URDF_SHA
config = load(sys.argv[1]); inst = Installation.load(config['execution']['installation'])
model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
lim = np.asarray(model.robot.joint_limits, float)
for f in sys.argv[2:]:
    r = json.load(open(f))['request']; q = np.asarray(r['q_start'], float)
    T0 = np.asarray(model.tcp(q)); d = -T0[:3, 2].copy(); d[2] = 0; d /= np.linalg.norm(d)
    out = []; s = 0.; last = None
    while s <= 0.30 + 1e-9:
        p = T0[:3, 3] + d * s
        def res(x):
            T = np.asarray(model.tcp(x)); return np.r_[(T[:3, :3] - T0[:3, :3]).ravel(), 5 * (T[:3, 3] - p)]
        sol = least_squares(res, q, bounds=(lim[:, 0], lim[:, 1]), max_nfev=200)
        T = np.asarray(model.tcp(sol.x)); ok = np.abs(T[:3, :3] - T0[:3, :3]).max() < 1e-4 and np.linalg.norm(T[:3, 3] - p) < 1e-4
        if not ok or np.abs(sol.x - q).max() > np.radians(8):
            out.append(f'  断在外拉 {s:.3f} m，TCP x {p[0]:.3f}（上一点 J1 {np.degrees(q[0]):.1f}° J5 {np.degrees(q[4]):.1f}°）'); break
        q = sol.x
        if round(s * 100) % 5 == 0: out.append(f'  {s:.2f} m TCP x {p[0]:.3f} y {p[1]:.3f}: J1 {np.degrees(q[0]):6.1f}  J5 {np.degrees(q[4]):6.1f}')
        s += 0.005
    print(f.split('/')[2], f.split('/')[3], '接触 TCP', np.round(T0[:3, 3], 3)); print('\n'.join(out))
