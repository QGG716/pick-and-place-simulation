#!/usr/bin/env python3
"""顶吸可达性（用户 2026-12-11 对第 4 轮："一是0号和1号可以尝试顶吸，吸具的长边平行于x轴或y轴都行"）。

吸具竖直朝下（TCP +Z = 基座 -Z）、TCP 在给定高度、吸具长边沿 X 或沿 Y 时，TCP 离 J1 轴最远能到多少（官方 URDF、官方关节限位、
现场 TCP 标定；数值逆解，40 个随机种子取最远的精确解）。只做运动学，不查碰撞——碰撞只会让可达范围更小。
用法：REACH_Z=0.40,0.34,0.29 PYTHONPATH=src python docs/evidence/20261211_stack_closer/top_grip_reach.py <配置>（REACH_Z 缺省 = 原表的五个高度）
"""
import sys

import numpy as np
from scipy.optimize import least_squares

from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import URDF, URDF_SHA

config = load(sys.argv[1])
inst = Installation.load(config['execution']['installation'])
model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
assert np.allclose(np.asarray(inst.world_from_base, float), np.eye(4))
lim = np.asarray(model.robot.joint_limits, float)


def farthest(z, long_axis):
    rng = np.random.default_rng(1); best = None
    for _ in range(40):
        def res(q):
            T = np.asarray(model.tcp(q))
            return np.r_[10 * (T[:3, 2] - [0, 0, -1]), 10 * T[1, 3], 10 * (T[2, 3] - z), 10 * (abs(T[:3, 0] @ long_axis) - 1),
                         .05 * (T[0, 3] + 1.)]
        r = least_squares(res, rng.uniform(lim[:, 0], lim[:, 1]), bounds=(lim[:, 0], lim[:, 1]), max_nfev=400)
        T = np.asarray(model.tcp(r.x))
        if (np.linalg.norm(T[:3, 2] - [0, 0, -1]) < 1e-3 and abs(T[1, 3]) < 1e-3 and abs(T[2, 3] - z) < 1e-3
                and abs(abs(T[:3, 0] @ long_axis) - 1) < 1e-3):
            best = T[0, 3] if best is None else min(best, T[0, 3])
    return None if best is None else -best


import os
for z in [float(v) for v in os.environ.get("REACH_Z","0.29,0.20,0.10,0.0,-0.10").split(",")]:
    print(f'TCP 高度 {z:+.2f} m：长边沿 Y 最远 {farthest(z, np.array([0, 1., 0])):.3f} m，'
          f'长边沿 X 最远 {farthest(z, np.array([1., 0, 0])):.3f} m（离 J1 轴的水平距离）')
