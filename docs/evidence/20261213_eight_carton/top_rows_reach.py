#!/usr/bin/env python3
"""第二层、底层顶吸：底座沿 -X 至少移多少，才能让 k 个吸盘通气孔落在实测顶面上（2026-12-13 八箱分析，用户"隔远了底层顶吸够不着"）。

只算运动学（官方 URDF、官方限位、现场 TCP 标定、规划器的大臂 45° + 朝前门），不查碰撞。底座沿 -X 移 D = 箱堆沿 +X 移 D。
吸具竖直压在顶面上，长边沿基座 X 或 Y；对每个 k（1..12），在顶面内 5 mm 网格上找"至少 k 个通气孔（半径 3 mm + 离边 3 mm）
在顶面内、TCP 离 J1 轴最近"的位置；接触位姿和它正上方 precontact 处的接近终点都要有带门的逆解；对 D 二分（±2 mm）。
用法：PYTHONPATH=src python top_rows_reach.py <配置> <scene 目录(geometry.json)> <该 scene 的已移距离 D0> <cups 来源 candidates.json>
       <输出 json> <箱号,..> [precontact,..]
"""
import json, math, sys
import numpy as np
from scipy.optimize import least_squares
from unloading_sim.workbench.coordinates import CoordinateModel, Installation
from unloading_sim.workbench.single_carton import posture
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import URDF, URDF_SHA

INSET = 0.006; SEEDS = 30
config = load(sys.argv[1]); scene = sys.argv[2]; D0 = float(sys.argv[3]); cand_path = sys.argv[4]; out_path = sys.argv[5]
names = sys.argv[6].split(','); pres = [float(x) for x in (sys.argv[7].split(',') if len(sys.argv) > 7 else ('0.06', '0.02'))]
GATES = [float(x) for x in (sys.argv[8].split(',') if len(sys.argv) > 8 else ('45',))]   # upper-arm gate(s), deg (180 = none)
KS = [int(x) for x in (sys.argv[9].split(',') if len(sys.argv) > 9 else ('1', '2', '3', '4', '6', '8', '9', '12'))]
inst = Installation.load(config['execution']['installation'])
model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
lim = np.asarray(model.robot.joint_limits, float); policy = posture.bind(config, model)
GATE = float(policy['upper_arm_max_from_vertical_deg']); REF = np.zeros(6)  # replaced per row below
cand = next(c for c in json.load(open(cand_path)) if len(c['rings_tcp']) == 12)    # a candidate sealing all 12 cups
cups = np.array([np.mean(np.asarray(r, float), axis=0) for r in cand['rings_tcp'].values()])
assert len(cups) == 12 and np.ptp(cups[:, 0]) > np.ptp(cups[:, 1])
boxes = {b['id'].split('-carton-')[-1]: b for b in json.load(open(f'{scene}/geometry.json'))['boxes']}


def top_face(box):
    z = np.asarray(box['pose'], float)[:3, 2]
    return next(f for f in box['faces'] if f.get('observed') and np.linalg.norm(np.asarray(f['normal'], float) - z) < 1e-7)


def gates_ok(q):
    m = posture.metrics(policy, q, REF)
    if GATE >= 180: return True
    return m['upper_from_up_deg'] <= GATE + .05 and (not posture.front_only(policy) or m.get('arm_facing_deg', 0.) <= 90.05)


def ik(T, warm=()):
    R = T[:3, :3]; p = T[:3, 3]

    def res(q):
        X = np.asarray(model.tcp(q)); m = posture.metrics(policy, q, REF)
        if GATE >= 180: return np.concatenate([100 * (X[:3, :3] - R).ravel(), 100 * (X[:3, 3] - p)])
        return np.concatenate([100 * (X[:3, :3] - R).ravel(), 100 * (X[:3, 3] - p),
                               [10 * math.radians(max(0., m['upper_from_up_deg'] - GATE)),
                                10 * math.radians(max(0., m.get('arm_facing_deg', 0.) - 90.)) if posture.front_only(policy) else 0.]])
    rng = np.random.default_rng(11)
    for s in list(warm) + [rng.uniform(lim[:, 0], lim[:, 1]) for _ in range(SEEDS)]:
        q = least_squares(res, s, bounds=(lim[:, 0], lim[:, 1]), max_nfev=400).x
        X = np.asarray(model.tcp(q))
        if np.linalg.norm(X[:3, 3] - p) < 1e-4 and np.abs(X[:3, :3] - R).max() < 1e-3 and gates_ok(q):
            return q
    return None


def placements(face, R, D):
    """{k: (r, T)} the TCP nearest the J1 axis with >= k openings inside the inset face, for the face moved to shift D."""
    c = np.asarray(face['center_m'], float) + [D - D0, 0., 0.]
    u, v = (np.asarray(face[k], float) for k in ('u', 'v')); hu, hv = np.asarray(face['size_m'], float) / 2 - INSET
    off = cups @ R.T; ou, ov = off @ u, off @ v
    best = {}
    for a in np.arange(-hu - .08, hu + .08 + 1e-9, .005):
        for b in np.arange(-hv - .08, hv + .08 + 1e-9, .005):
            k = int(((np.abs(a + ou) <= hu) & (np.abs(b + ov) <= hv)).sum())
            if k == 0: continue
            p = c + a * u + b * v; r = float(np.linalg.norm(p[:2]))
            for j in range(1, k + 1):
                if j not in best or r < best[j][0]: best[j] = (r, p)
    out = {}
    for j, (r, p) in best.items():
        T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p; out[j] = (r, T)
    return out


rows = []
for name in names:
    face = top_face(boxes[name]); n = np.asarray(face['normal'], float)
    for axis in ('X', 'Y'):
        e = np.eye(3)['XY'.index(axis)]; ux = e - n * (n @ e); ux /= np.linalg.norm(ux)
        R = np.column_stack((ux, np.cross(-n, ux), -n))
        kmax = max(placements(face, R, D0))
        for pre, GATE in [(a, g) for a in pres for g in GATES]:
            for k in sorted({x for x in KS if x <= kmax}):
                def feasible(D):
                    pl = placements(face, R, D)
                    if k not in pl: return False, None
                    r, T = pl[k]; P = T.copy(); P[:3, 3] += n * pre
                    qc = ik(T)
                    return (qc is not None and ik(P, warm=[qc] if qc is not None else []) is not None), T
                lo, hi = -0.05, 0.40
                if not feasible(hi)[0]:
                    row = dict(carton=name, long_side_along_base=axis, precontact_m=pre, gate_deg=GATE, openings=k, min_shift_m=None)
                else:
                    while hi - lo > 0.002:
                        mid = (lo + hi) / 2
                        if feasible(mid)[0]: hi = mid
                        else: lo = mid
                    T = feasible(hi)[1]
                    row = dict(carton=name, long_side_along_base=axis, precontact_m=pre, gate_deg=GATE, openings=k, min_shift_m=round(hi, 3),
                               tcp_from_j1_m=round(float(np.linalg.norm(T[:2, 3])), 3), top_z_m=round(float(T[2, 3]), 3))
                rows.append(row); print(json.dumps(row, ensure_ascii=False), flush=True)
json.dump(dict(scope='KINEMATICS_ONLY_NO_COLLISION_GATED_UPPER_ARM_45_FRONT_ONLY', opening_inset_m=INSET, rows=rows),
          open(out_path, 'w'), ensure_ascii=False, indent=1)
