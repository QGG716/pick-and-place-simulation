#!/usr/bin/env python3
"""第二层顶吸、箱堆不拉近时没有逆解：是够不着，还是大臂门（用户 2026-12-12 "如果箱堆不拉近，则第二层的顶吸没有逆解，
原因是够不着还是大臂门限制了？"）。

只算运动学（官方 URDF、官方关节限位、现场 TCP 标定），不查碰撞。对规划器在不拉近时实际请求的每个接近终点
（approach-endpoint-ik-native.json 的 goal_pose，顶面上方 precontact 0.06 m）和它下方 0.06 m 的接触位姿：
  A. 只按关节限位：姿态精确，位置最近能到哪（差多少）；
  B. 再加大臂门（posture_preference.upper_arm_max_from_vertical_deg，大臂 link_2->link_3 离竖直）和朝前门（FRONT_ONLY）。
并沿每只箱子的方向（同一姿态、同一高度）求 A / B 两种情况下 TCP 离 J1 轴最远能到多少。
数值逆解：每项 SEEDS 个均匀随机种子（固定随机数），scipy least_squares 带关节上下限；门用罚项，最后按门严格复核。
用法：PYTHONPATH=src python reach_vs_gate.py <配置> <batch_feasibility 输出里的 carton-1 目录> [输出 json]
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

SEEDS = 80
config = load(sys.argv[1]); folder = sys.argv[2]; out_path = sys.argv[3] if len(sys.argv) > 3 else None
inst = Installation.load(config['execution']['installation'])
model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
assert np.allclose(np.asarray(inst.world_from_base, float), np.eye(4))
lim = np.asarray(model.robot.joint_limits, float)
policy = posture.bind(config, model)
GATE = float(policy['upper_arm_max_from_vertical_deg']); FRONT_ONLY = posture.front_only(policy)
REF = np.zeros(6)


def gates(q):
    m = posture.metrics(policy, q, REF)
    return m['upper_from_up_deg'], m.get('arm_facing_deg', 0.)


def gate_penalty(q):
    upper, facing = gates(q)
    return [10 * math.radians(max(0., upper - GATE)), 10 * math.radians(max(0., facing - 90.)) if FRONT_ONLY else 0.]


def gate_ok(q):
    upper, facing = gates(q)
    return upper <= GATE + .05 and (not FRONT_ONLY or facing <= 90.05)


def solve(residual, accept, score):
    """Best accepted solution over the seeds (lowest score), or None."""
    rng = np.random.default_rng(7); best = None
    for _ in range(SEEDS):
        r = least_squares(residual, rng.uniform(lim[:, 0], lim[:, 1]), bounds=(lim[:, 0], lim[:, 1]), max_nfev=600)
        if accept(r.x) and (best is None or score(r.x) < score(best)):
            best = r.x
    return best


def closest(goal, with_gates):
    """Smallest TCP position error to goal with its orientation held exactly (A), and with the gates (B)."""
    R = goal[:3, :3]; p = goal[:3, 3]

    def res(q):
        T = np.asarray(model.tcp(q))
        return np.r_[100 * (T[:3, :3] - R).ravel(), T[:3, 3] - p, gate_penalty(q) if with_gates else [0., 0.]]

    def ok(q):
        T = np.asarray(model.tcp(q))
        return np.abs(T[:3, :3] - R).max() < 1e-3 and (not with_gates or gate_ok(q))
    q = solve(res, ok, lambda q: float(np.linalg.norm(np.asarray(model.tcp(q))[:3, 3] - p)))
    if q is None:
        return None
    upper, facing = gates(q)
    return dict(position_error_m=round(float(np.linalg.norm(np.asarray(model.tcp(q))[:3, 3] - p)), 4),
                upper_arm_from_vertical_deg=round(upper, 1), arm_facing_deg=round(facing, 1), q_deg=np.round(np.degrees(q), 1).tolist())


def farthest(goal, with_gates):
    """Farthest TCP distance from the J1 axis along the goal's azimuth, same orientation and height."""
    R = goal[:3, :3]; p = goal[:3, 3]; u = np.r_[p[:2] / np.linalg.norm(p[:2]), 0.]; v = np.array([-u[1], u[0], 0.])

    def res(q):
        T = np.asarray(model.tcp(q)); t = T[:3, 3]
        return np.r_[100 * (T[:3, :3] - R).ravel(), 10 * (t @ v), 10 * (t[2] - p[2]), .05 * (1.2 - t @ u),
                     gate_penalty(q) if with_gates else [0., 0.]]

    def ok(q):
        T = np.asarray(model.tcp(q)); t = T[:3, 3]
        return (np.abs(T[:3, :3] - R).max() < 1e-3 and abs(t @ v) < 1e-3 and abs(t[2] - p[2]) < 1e-3
                and (not with_gates or gate_ok(q)))
    q = solve(res, ok, lambda q: -float(np.asarray(model.tcp(q))[:3, 3] @ u))
    if q is None:
        return None
    upper, facing = gates(q)
    return dict(reach_m=round(float(np.asarray(model.tcp(q))[:3, 3] @ u), 3), upper_arm_from_vertical_deg=round(upper, 1),
                arm_facing_deg=round(facing, 1))


rows = []
for path in sorted(glob.glob(f'{folder}/*-carton-*-[0-9]/approach-endpoint-ik-native.json')):
    d = json.load(open(path)); pre = np.asarray(d['request']['goal_pose'], float)
    name = path.split('/')[-2].split('-carton-')[-1]
    replies = [x.get('status') for x in d.get('replies') or []]
    contact = pre.copy(); contact[:3, 3] += pre[:3, 2] * 0.06        # tool +Z points into the top face
    for label, goal in (('precontact', pre), ('contact', contact)):
        t = goal[:3, 3]
        row = dict(carton_candidate=name, pose=label, tcp_m=np.round(t, 3).tolist(), distance_from_j1_m=round(float(np.hypot(*t[:2])), 3),
                   planner_ik=dict(seeds=len(replies), failed=replies.count('NATIVE_IK_FAILED')) if label == 'precontact' else None,
                   A_joint_limits_only=dict(closest=closest(goal, False), farthest=farthest(goal, False)),
                   B_with_upper_arm_and_facing_gates=dict(closest=closest(goal, True), farthest=farthest(goal, True)))
        rows.append(row); print(json.dumps(row, ensure_ascii=False), flush=True)
out = dict(question='第二层顶吸不拉近时没有逆解：够不着还是大臂门', upper_arm_gate_deg=GATE, front_only=FRONT_ONLY, seeds=SEEDS,
           scope='KINEMATICS_ONLY_NO_COLLISION', rows=rows)
if out_path:
    json.dump(out, open(out_path, 'w'), ensure_ascii=False, indent=1)
