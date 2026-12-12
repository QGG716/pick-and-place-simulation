#!/usr/bin/env python3
"""机械臂底座沿 -X 移多少，吸具才能碰到第二层 0、1 号箱的顶面（用户 2026-12-12："如果可以移动机械臂的底座，其沿-x移动多少
可以保证对0和1箱的顶吸…成功（一是吸具的长边沿x轴还是y轴，可以根据能否够得着和碰撞情况灵活选择，二是不要求吸盘全都附着到箱面，
先保证吸具能碰到箱子）"）。

只算运动学（官方 URDF、官方关节限位、现场 TCP 标定），不查碰撞（碰撞由规划器扫描验证）。底座沿 -X 移 D 与箱堆沿 +X 移 D 相同。
对每只箱、吸具长边沿基座 X / 沿基座 Y、接近终点高度（顶面上方 precontact 0.06 m 现行值 / 0.02 m 最小允许值）、有门（大臂 45° +
朝前）/ 无门：
  吸具竖直压在顶面上（吸具 Z = -顶面法向），TCP 放在"至少一个吸盘中心通气孔（半径 3 mm，离边 3 mm）落在实测顶面内"且离 J1 轴
  最近的位置；接触位姿和它正上方的接近终点都要有逆解；对 D 二分，得到最小 D（±1 mm）。另给"阵列中心在顶面中心"（现行顶吸）作对照。
用法：PYTHONPATH=src python touch_reach.py <配置> <不拉近的 scene 目录> <同一次批量的 carton-1 目录> <输出 json>
"""
import glob
import json
import math
import sys

import numpy as np
from scipy.optimize import least_squares

from unloading_sim.workbench.coordinates import CoordinateModel, Installation
from unloading_sim.workbench.single_carton import posture
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import URDF, URDF_SHA

SEEDS = 40
INSET = 0.006            # opening radius 3 mm + edge band 3 mm (seal_contour CENTRE_OPENING)
config = load(sys.argv[1]); scene = sys.argv[2]; batch = sys.argv[3]; out_path = sys.argv[4]
inst = Installation.load(config['execution']['installation'])
model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
lim = np.asarray(model.robot.joint_limits, float)
policy = posture.bind(config, model)
GATE = float(policy['upper_arm_max_from_vertical_deg'])
REF = np.zeros(6)

# Cup opening centres in the TCP frame (carton 0's centred candidate seals all 12).
cand = json.load(open(glob.glob(f'{batch}/*-carton-0-candidates.json')[0]))[0]
assert len(cand['rings_tcp']) == 12
cups = np.array([np.mean(np.asarray(r, float), axis=0) for r in cand['rings_tcp'].values()])
assert np.allclose(cups[:, 2], 0, atol=1e-6) and np.ptp(cups[:, 0]) > np.ptp(cups[:, 1])   # long side = TCP X

boxes = {b['id'].split('-carton-')[-1]: b for b in json.load(open(f'{scene}/geometry.json'))['boxes']}


def top_face(box):
    z = np.asarray(box['pose'], float)[:3, 2]
    return next(f for f in box['faces'] if f.get('observed') and np.linalg.norm(np.asarray(f['normal'], float) - z) < 1e-7)


def gates_ok(q):
    m = posture.metrics(policy, q, REF)
    return m['upper_from_up_deg'] <= GATE + .05 and (not posture.front_only(policy) or m.get('arm_facing_deg', 0.) <= 90.05)


def ik(T, gated, warm=()):
    R = T[:3, :3]; p = T[:3, 3]

    def res(q):
        X = np.asarray(model.tcp(q))
        r = [100 * (X[:3, :3] - R).ravel(), 100 * (X[:3, 3] - p)]
        if gated:
            m = posture.metrics(policy, q, REF)
            r.append([10 * math.radians(max(0., m['upper_from_up_deg'] - GATE)),
                      10 * math.radians(max(0., m.get('arm_facing_deg', 0.) - 90.)) if posture.front_only(policy) else 0.])
        return np.concatenate([np.ravel(x) for x in r])
    rng = np.random.default_rng(11)
    seeds = list(warm) + [rng.uniform(lim[:, 0], lim[:, 1]) for _ in range(SEEDS)]
    for s in seeds:
        q = least_squares(res, s, bounds=(lim[:, 0], lim[:, 1]), max_nfev=400).x
        X = np.asarray(model.tcp(q))
        if np.linalg.norm(X[:3, 3] - p) < 1e-4 and np.abs(X[:3, :3] - R).max() < 1e-3 and (not gated or gates_ok(q)):
            return q
    return None


def placement(face, R, D, mode):
    """TCP pose for the face shifted +D along base X: CENTRE, or NEAREST (TCP nearest the J1 axis with >= 1 opening inside)."""
    c = np.asarray(face['center_m'], float) + [D, 0., 0.]
    u, v = (np.asarray(face[k], float) for k in ('u', 'v')); hu, hv = np.asarray(face['size_m'], float) / 2 - INSET
    off = cups @ R.T                                     # opening offsets in base, TCP at origin
    ou, ov = off @ u, off @ v
    if mode == 'CENTRE':
        a, b = -float(np.mean(ou)), -float(np.mean(ov))  # array centre (= TCP) at the face centre
    else:
        best = None
        for k in range(len(cups)):                       # TCP face coords with opening k inside the inset face
            for a in np.linspace(-hu - ou[k], hu - ou[k], 61):
                for b in np.linspace(-hv - ov[k], hv - ov[k], 61):
                    r = np.linalg.norm((c + a * u + b * v)[:2])
                    if best is None or r < best[0]:
                        best = (r, a, b)
        _, a, b = best
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = c + a * u + b * v
    w = (T[:3, 3] + off - c); inside = (np.abs(w @ u) <= hu + 1e-9) & (np.abs(w @ v) <= hv + 1e-9)
    return T, int(inside.sum())


rows = []
for name in ('0', '1'):
    face = top_face(boxes[name]); n = np.asarray(face['normal'], float); a_ = -n
    for long_axis in ('X', 'Y'):
        e = np.eye(3)['XY'.index(long_axis)]; ux = e - n * (n @ e); ux /= np.linalg.norm(ux)
        R = np.column_stack((ux, np.cross(a_, ux), a_))
        for mode in ('NEAREST', 'CENTRE'):
            for pre in (0.06, 0.02):
                for gated in (True, False):
                    if mode == 'CENTRE' and (pre != 0.06 or not gated):
                        continue
                    if not gated and pre != 0.06:
                        continue

                    def feasible(D):
                        T, k = placement(face, R, D, mode)
                        P = T.copy(); P[:3, 3] += n * pre
                        qc = ik(T, gated)
                        qp = ik(P, gated, warm=[qc] if qc is not None else [])
                        return qc is not None and qp is not None, T, k, qc, qp
                    lo, hi = 0., 0.45
                    if feasible(lo)[0]:
                        hi = lo
                    else:
                        assert feasible(hi)[0], (name, long_axis, mode, pre, gated)
                        while hi - lo > 0.001:
                            mid = (lo + hi) / 2
                            if feasible(mid)[0]:
                                hi = mid
                            else:
                                lo = mid
                    ok, T, k, qc, qp = feasible(hi)
                    row = dict(carton=name, long_side_along_base=long_axis, placement=mode, precontact_m=pre, gates=gated,
                               min_base_shift_minus_x_m=round(hi, 3), openings_on_face=k,
                               tcp_at_contact_m=np.round(T[:3, 3] - [hi, 0., 0.], 3).tolist(),
                               tcp_from_j1_at_min_shift_m=round(float(np.linalg.norm(T[:2, 3])), 3),
                               upper_arm_from_vertical_deg=dict(contact=round(posture.metrics(policy, qc, REF)['upper_from_up_deg'], 1),
                                                                precontact=round(posture.metrics(policy, qp, REF)['upper_from_up_deg'], 1)))
                    rows.append(row); print(json.dumps(row, ensure_ascii=False), flush=True)
json.dump(dict(question='底座沿 -X 移多少吸具才能碰到第二层 0、1 号箱顶面', scope='KINEMATICS_ONLY_NO_COLLISION',
               base_shift_equals_stack_shift_plus_x=True, opening_inset_m=INSET, seeds=SEEDS, upper_arm_gate_deg=GATE, rows=rows),
          open(out_path, 'w'), ensure_ascii=False, indent=1)
