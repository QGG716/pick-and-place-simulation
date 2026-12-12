#!/usr/bin/env python3
"""reach_vs_gate.json -> 中文表（README 用）。用法：python table.py reach_vs_gate.json"""
import json
import sys

d = json.load(open(sys.argv[1]))
print(f"大臂门 {d['upper_arm_gate_deg']}°，朝前门 {'开' if d['front_only'] else '关'}；只算运动学，不查碰撞；每项 {d['seeds']} 个种子\n")
print('| 箱-候选 | 位姿 | 离 J1 轴 | 高度 | A 只按限位：同高同向最远 | A：最近还差 | B 加大臂门+朝前门：同高同向最远 | B：最近还差 |')
print('|---|---|---|---|---|---|---|---|')
for r in d['rows']:
    a, b = r['A_joint_limits_only'], r['B_with_upper_arm_and_facing_gates']

    def far(x):
        f = x['farthest']
        return '无解' if f is None else f"{f['reach_m']:.3f} m（大臂 {f['upper_arm_from_vertical_deg']}°）"

    def near(x):
        c = x['closest']
        return '无解' if c is None else f"{c['position_error_m'] * 100:.1f} cm（大臂 {c['upper_arm_from_vertical_deg']}°）"
    pose = '接近终点（顶面上 6 cm）' if r['pose'] == 'precontact' else '接触'
    print(f"| {r['carton_candidate']} | {pose} | {r['distance_from_j1_m']:.3f} m | {r['tcp_m'][2]:.3f} m | {far(a)} | {near(a)} | {far(b)} | {near(b)} |")
