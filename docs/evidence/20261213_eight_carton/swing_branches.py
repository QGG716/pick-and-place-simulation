#!/usr/bin/env python3
"""顶层右箱：抓取逆解分支 × 外拉终点 × 释放点逆解，被搬箱子在"外拉终点 → 释放点"关节直线上的摆幅（2026-12-13 八箱分析）。

只算运动学（官方 URDF、官方限位、现场 TCP 标定），箱子按规划记录里的附着（尺寸、相对法兰位姿）取 8 个角点，不查碰撞。
对每个分支：从接触位姿沿外拉方向按 5 mm 逐步跟踪逆解到外拉终点（规划器的外拉 = 沿拉出方向的尺寸 + 余量，抬升 rise），
再对前 N 个释放点的全部逆解（随机种子）算关节直线上 41 个点的角点：最大 y（右侧板内面 y 0.210）、箱子仍在箱堆前棱以里
（角点 x < 前棱 x）时的最低 z（中箱下面那只箱子顶面 0.287）、最高 z（顶盖 0.800）。
用法：PYTHONPATH=src python swing_branches.py <配置> <候选目录(含 detach-<profile>-native.json, release-region-<profile>.json)>
       <profile> <外拉长度 m,..> <rise m> [释放点个数]
"""
import json, sys
import numpy as np
from scipy.optimize import least_squares
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.single_carton import posture
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import URDF, URDF_SHA

cfg = load(sys.argv[1]); d = sys.argv[2]; prof = sys.argv[3]; pulls = [float(x) for x in sys.argv[4].split(',')]
rise = float(sys.argv[5]); npoints = int(sys.argv[6]) if len(sys.argv) > 6 else 6
inst = Installation.load(cfg['execution']['installation']); model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
lim = np.asarray(model.robot.joint_limits, float); tool = np.asarray(inst.tool.matrix, float); policy = posture.bind(cfg, model)
r = json.load(open(f'{d}/detach-{prof}-native.json'))
A = np.asarray(r['request']['attachment']['pose'], float); s = np.asarray(r['request']['attachment']['size'], float) / 2
loc = np.array([[x, y, z, 1] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * np.r_[s, 1]
qc = np.asarray(r['request']['q_start'], float); Tc = np.asarray(model.tcp(qc))
outward = -Tc[:3, 2].copy(); outward[2] = 0; outward /= np.linalg.norm(outward)
rest = (np.asarray(model.tcp(qc)) @ np.linalg.inv(tool) @ A @ loc.T).T[:, :3]; FRONT_X = -0.513
PANEL_Y = 0.210; ADJ_TOP = 0.287; COVER = 0.800


def corners(q):
    return (np.asarray(model.tcp(q)) @ np.linalg.inv(tool) @ A @ loc.T).T[:, :3]


def solve(T, seed):
    res = lambda x: np.r_[(np.asarray(model.tcp(x))[:3, :3] - T[:3, :3]).ravel(), 5 * (np.asarray(model.tcp(x))[:3, 3] - T[:3, 3])]
    x = least_squares(res, seed, bounds=(lim[:, 0], lim[:, 1]), max_nfev=300).x
    return x if np.abs(res(x)).max() < 1e-6 else None


def all_ik(T, n=200, seed=5):
    rng = np.random.default_rng(seed); out = []
    for _ in range(n):
        x = solve(T, rng.uniform(lim[:, 0], lim[:, 1]))
        if x is not None and not any(np.abs(x - y).max() < 1e-3 for y in out): out.append(x)
    return out


branches = all_ik(Tc, 300, 0)
print('contact TCP', np.round(Tc[:3, 3], 3), 'rest corners x %.3f..%.3f y %.3f..%.3f z %.3f..%.3f' % (
    rest[:, 0].min(), rest[:, 0].max(), rest[:, 1].min(), rest[:, 1].max(), rest[:, 2].min(), rest[:, 2].max()))
reg = json.load(open(f'{d}/release-region-{prof}.json'))
points = [it for it in reg['screened'] if 'q_release' in it][:npoints]
rel = [(it['point'], all_ik(np.asarray(model.tcp(np.asarray(it['q_release'], float))), 200, 1)) for it in points]
rows = []
for b in branches:
    m = posture.metrics(policy, b, np.zeros(6))
    tag = 'J %s up %.0f facing %.0f' % (np.round(np.degrees(b), 0).astype(int).tolist(), m['upper_from_up_deg'], m.get('arm_facing_deg', -1))
    for pull in pulls:
        q = b.copy(); ok = True; dist = 0.
        while dist < pull - 1e-9:
            dist = min(pull, dist + .005); T = Tc.copy(); T[:3, 3] += outward * dist + [0, 0, rise * dist / pull]
            y = solve(T, q)
            if y is None or np.abs(y - q).max() > np.radians(8): ok = False; break
            q = y
        if not ok:
            print(f'{tag}  pull {pull:.3f}: breaks at {dist:.3f} m'); continue
        for point, sols in rel:
            for q2 in sols:
                line = [corners(q + f * (q2 - q)) for f in np.linspace(0, 1, 41)]
                ymax = max(c[:, 1].max() for c in line); zmax = max(c[:, 2].max() for c in line)
                over = [c[c[:, 0] < FRONT_X + .005][:, 2].min() for c in line if (c[:, 0] < FRONT_X + .005).any()]
                zover = min(over) if over else None
                good = ymax < PANEL_Y - .0015 and (zover is None or zover > ADJ_TOP + .0015) and zmax < COVER - .0015
                rows.append(dict(branch=tag, pull=pull, point=point, q_end=np.round(np.degrees(q), 1).tolist(),
                                 q_release=np.round(np.degrees(q2), 1).tolist(), ymax=round(ymax, 3), zmax=round(zmax, 3),
                                 z_over_stack=None if zover is None else round(zover, 3), good=good,
                                 travel_deg=round(float(np.degrees(np.abs(q2 - q).sum())), 0)))
        best = [x for x in rows if x['branch'] == tag and x['pull'] == pull]
        g = [x for x in best if x['good']]
        print(f'{tag}  pull {pull:.3f}: end J {np.round(np.degrees(q), 0).astype(int).tolist()}  lines {len(best)} good {len(g)}'
              + (f"  e.g. point {g[0]['point']} rel {g[0]['q_release']} ymax {g[0]['ymax']} zmax {g[0]['zmax']} zover {g[0]['z_over_stack']}" if g else
                 (f"  least-y {min(best, key=lambda x: x['ymax'])['ymax']}" if best else '')))
json.dump(rows, open(f"{d}/../swing-branches-{prof}-rise{rise:.2f}.json", "w"), indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))
