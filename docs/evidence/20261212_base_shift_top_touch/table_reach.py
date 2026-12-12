#!/usr/bin/env python3
"""touch_reach.json -> 中文表（README 用）。用法：python table_reach.py touch_reach.json"""
import json
import sys

d = json.load(open(sys.argv[1]))
print('| 箱 | 吸具长边沿 | 吸盘放法 | 接近终点高出顶面 | 门 | 底座最少沿 -X 移 | 落在顶面上的吸盘 | 大臂离竖直（接触 / 接近终点） |')
print('|---|---|---|---|---|---|---|---|')
for r in d['rows']:
    place = '只要一个吸盘碰到，TCP 尽量靠近 J1 轴' if r['placement'] == 'NEAREST' else '阵列中心对准顶面中心（现行顶吸）'
    up = r['upper_arm_from_vertical_deg']
    print(f"| {r['carton']} 号 | 基座 {r['long_side_along_base']} | {place} | {r['precontact_m']*100:.0f} cm | {'45°+朝前' if r['gates'] else '无'} "
          f"| **{r['min_base_shift_minus_x_m']:.3f} m** | {r['openings_on_face']} | {up['contact']}° / {up['precontact']}° |")
