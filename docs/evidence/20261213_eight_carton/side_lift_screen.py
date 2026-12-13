#!/usr/bin/env python3
"""顶层右箱：先竖直抬起 lift，再沿 -Y 横移 step，再沿 +X 外拉（拉出方向的尺寸 + 余量，抬升 rise），之后到释放点的关节直线（2026-12-13
"机械臂底座的位置只能有一个"）。只算运动学（官方 URDF 与限位、现场 TCP），箱子按规划记录里的附着取 8 个角点，不查碰撞：
从接触分支沿三段直线按 5 mm 逐步跟踪逆解（跳变 > 8° 记为断开），再对前 N 个释放点的全部逆解算关节直线上 41 个点：
最大 y（右侧板内面 0.210）、箱子在下层箱前棱以里（角点 x < front_x + 5 mm）时的最低 z（下层箱顶 0.287）、最高 z（顶盖 0.800）。
用法：PYTHONPATH=src python side_lift_screen.py <配置> <候选目录> <profile> <front_x> <pull m> <rise m> <lift m> <横移 m,..> [释放点个数]
"""
import json, sys
import numpy as np
from scipy.optimize import least_squares
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.single_carton import posture
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import URDF, URDF_SHA

cfg = load(sys.argv[1]); d = sys.argv[2]; prof = sys.argv[3]; FRONT_X = float(sys.argv[4]); pull = float(sys.argv[5])
rise = float(sys.argv[6]); lift = float(sys.argv[7]); steps = [float(x) for x in sys.argv[8].split(',')]
npoints = int(sys.argv[9]) if len(sys.argv) > 9 else 8
inst = Installation.load(cfg['execution']['installation']); model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
lim = np.asarray(model.robot.joint_limits, float); tool = np.asarray(inst.tool.matrix, float); policy = posture.bind(cfg, model)
r = json.load(open(f'{d}/detach-{prof}-native.json'))
A = np.asarray(r['request']['attachment']['pose'], float); s = np.asarray(r['request']['attachment']['size'], float) / 2
loc = np.array([[x, y, z, 1] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * np.r_[s, 1]
qc = np.asarray(r['request']['q_start'], float); Tc = np.asarray(model.tcp(qc))
outward = -Tc[:3, 2].copy(); outward[2] = 0; outward /= np.linalg.norm(outward)
side = np.cross([0, 0, 1.], outward); side /= np.linalg.norm(side)
side = side if side[1] < 0 else -side                                 # towards base -Y (away from the right panel)
PANEL_Y = 0.210; ADJ_TOP = 0.287; COVER = 0.800
corners = lambda q: (np.asarray(model.tcp(q)) @ np.linalg.inv(tool) @ A @ loc.T).T[:, :3]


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


def track(q, legs):
    """legs: list of (start offset, end offset) of the TCP position; returns (q_end, max J5 abs, broke_at)."""
    j5 = abs(q[4])
    for a, b in legs:
        L = np.linalg.norm(b - a); n = max(1, int(np.ceil(L / .005)))
        for k in range(1, n + 1):
            T = Tc.copy(); T[:3, 3] += a + (b - a) * k / n
            y = solve(T, q)
            if y is None or np.abs(y - q).max() > np.radians(8): return None, j5, (a + (b - a) * k / n).round(3).tolist()
            q = y; j5 = max(j5, abs(q[4]))
    return q, j5, None


reg = json.load(open(f'{d}/release-region-{prof}.json'))
points = [it for it in reg['screened'] if 'q_release' in it][:npoints]
rel = [(it['point'], all_ik(np.asarray(model.tcp(np.asarray(it['q_release'], float))), 200, 1)) for it in points]
gated = []
for b in all_ik(Tc, 300, 0):
    m = posture.metrics(policy, b, np.zeros(6))
    if m['upper_from_up_deg'] <= float(policy['upper_arm_max_from_vertical_deg']) + .05 and m.get('arm_facing_deg', 0) <= 90.05: gated.append(b)
print('contact TCP', np.round(Tc[:3, 3], 3), 'side axis', np.round(side, 3), 'gated contact branches', len(gated))
rows = []
for b in gated:
    for step in steps:
        z = np.array([0, 0, 1.])
        P0 = np.zeros(3); P1 = z * lift; P2 = P1 + side * step; P3 = P2 + outward * pull + z * rise
        legs = [(P0, P1), (P1, P2), (P2, P3)] if lift > 0 else [(P0, P2), (P2, P3)]
        q, j5, broke = track(b.copy(), legs)
        tag = f"J {np.round(np.degrees(b), 0).astype(int).tolist()} step {step:.3f}"
        if q is None:
            print(f'{tag}: breaks at offset {broke} (max |J5| so far {np.degrees(j5):.0f})'); continue
        good = []
        for point, sols in rel:
            for q2 in sols:
                line = [corners(q + f * (q2 - q)) for f in np.linspace(0, 1, 41)]
                ymax = max(c[:, 1].max() for c in line); zmax = max(c[:, 2].max() for c in line)
                over = [c[c[:, 0] < FRONT_X + .005][:, 2].min() for c in line if (c[:, 0] < FRONT_X + .005).any()]
                zover = min(over) if over else None
                ok = bool(ymax < PANEL_Y - .0015 and (zover is None or zover > ADJ_TOP + .0015) and zmax < COVER - .0015)
                row = dict(branch=tag, step=step, point=point, q_end=np.round(np.degrees(q), 1).tolist(), q_release=np.round(np.degrees(q2), 1).tolist(),
                           ymax=round(float(ymax), 3), zmax=round(float(zmax), 3), z_over_stack=None if zover is None else round(float(zover), 3),
                           good=ok, travel_deg=round(float(np.degrees(np.abs(q2 - q).sum())), 0))
                rows.append(row); good += [row] if ok else []
        good.sort(key=lambda x: x['travel_deg'])
        print(f'{tag}: end J {np.round(np.degrees(q), 0).astype(int).tolist()} max|J5| {np.degrees(j5):.0f}  good {len(good)}'
              + (f"  least travel: point {good[0]['point']} rel {good[0]['q_release']} ymax {good[0]['ymax']} zmax {good[0]['zmax']} zover {good[0]['z_over_stack']} travel {good[0]['travel_deg']}" if good else ''))
json.dump(rows, open(f'{d}/../side-lift-{prof}-lift{lift:.2f}.json', 'w'), indent=1)
