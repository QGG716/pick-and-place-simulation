#!/usr/bin/env python3
"""Offline analysis variants (2026-12-13), never field configurations.

1. Robot base moved along base -Y by d relative to the machine and the stack (user 2026-12-13 "一是将机械臂底座向-y方向
   移动，能否解决顶层右箱的直线外拉问题"): single_carton.field_obsR_20261211_box233_ybase{NN}_analysis_20261213.json =
   _box233 + site_layout.offline_robot_base_shift [0, -d, 0] (every STEP part +d along Y in the base frame) + every
   configured base-frame coordinate of a machine part moved the same way (release point and region, both transverse belts,
   the side-step walls, the channel bounds of the target order; lateral = -y). The measured stack is moved by the replay
   tool (--stack-shift-y-m d). Combined with the 0.15 m base shift along -X of 2026-12-12 (--stack-closer-m 0.15, whole
   unit as before).
2. Release on a transverse belt with the tool parallel to the base YZ plane (user 2026-12-13 "二是第二层的1号箱的正吸失败，
   改为脱垛后以吸具平行于yz平面的姿态释放到横带上，能否成功"): single_carton.field_obsR_20261213_box233_belt_tool_yz.json =
   _box233 + release_pose.transverse_belts.tool_orientation TOOL_FACE_PARALLEL_TO_BASE_YZ; _belt_tool_yz_low the same with
   the carton bottom at z -0.12 m (3 cm above the workspace floor) instead of the tool-down rule's height.
"""
import copy
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
W = ROOT / 'outputs/workbench'
BASE = W / 'single_carton.field_obsR_20261211_box233.json'


def shifted(c, d):
    c = copy.deepcopy(c)
    basis = (f'Offline analysis only (user 2026-12-13 "将机械臂底座向-y方向移动，能否解决顶层右箱的直线外拉问题"): the robot '
             f'base moved {d:.2f} m along base -Y relative to the machine (side panels, belts, lift, top cover) and the stack; '
             f'implementer\'s model: the robot moves alone on its mount (moving the whole unit would push the right side '
             f'panel layout_part_341 into the stack, 2-4 cm from the right carton). Never a field configuration.')
    c['site_layout']['offline_robot_base_shift'] = dict(xyz_m=[0., -d, 0.], basis=basis)
    rp = c['release_pose']
    rp['position_xy_m'] = [rp['position_xy_m'][0], round(rp['position_xy_m'][1] + d, 6)]
    rp['position_region']['y_m'] = [round(v + d, 6) for v in rp['position_region']['y_m']]
    rp['position_region']['basis'] += f' | offline: moved +{d:.2f} m along Y with the robot base shift'
    for b in rp['transverse_belts']['belts']:
        b['y_m'] = [round(v + d, 6) for v in b['y_m']]
        b['geometry_basis'] += f' | offline: moved +{d:.2f} m along Y with the robot base shift'
    s = c['detach_side_step']
    s['walls_base_y_m'] = [round(v + d, 6) for v in s['walls_base_y_m']]
    s['walls_basis'] += f' | offline: moved +{d:.2f} m along Y with the robot base shift'
    t = c['continuous_job']['target_order']
    t['channel_lateral_bounds_m'] = [round(v - d, 6) for v in t['channel_lateral_bounds_m']]   # lateral = -y
    t['channel_basis'] += f' | offline: moved +{d:.2f} m along Y with the robot base shift (lateral -{d:.2f} m)'
    return c


def tool_yz(c):
    c = copy.deepcopy(c)
    c['release_pose']['transverse_belts']['tool_orientation'] = dict(
        mode='TOOL_FACE_PARALLEL_TO_BASE_YZ',
        basis='User 2026-12-13 "二是第二层的1号箱的正吸失败，改为脱垛后以吸具平行于yz平面的姿态释放到横带上，能否成功": on a '
              'transverse belt point the tool axis is base -X (plate parallel to the base YZ plane), rolled so that the carried '
              'carton stands upright; the belt point is the carton footprint centre, the carton bottom at the height of the '
              'tool-down rule; implementer\'s reading, offline analysis variant.')
    return c


def main():
    c = json.loads(BASE.read_text())
    out = []
    for d in (0.05, 0.10, 0.15):
        p = W / f'single_carton.field_obsR_20261211_box233_ybase{round(d * 100):02d}_analysis_20261213.json'
        p.write_text(json.dumps(shifted(c, d), indent=2, ensure_ascii=False) + '\n'); out.append(p)
    p = W / 'single_carton.field_obsR_20261213_box233_belt_tool_yz.json'
    p.write_text(json.dumps(tool_yz(c), indent=2, ensure_ascii=False) + '\n'); out.append(p)
    low = tool_yz(c); o = low['release_pose']['transverse_belts']['tool_orientation']
    o['carton_bottom_z_m'] = -0.12
    o['basis'] += (' | carton_bottom_z_m -0.12: carton bottom 3 cm above the workspace floor (z -0.15 m), the lowest the '
                   'scene allows (the belt surface -0.266 m lies below that floor); offline analysis after the tool-down '
                   'height failed (TCP x -0.26 .. -0.30 at the J1/J5 lock line, arm folded to J3 -155 deg).')
    p = W / 'single_carton.field_obsR_20261213_box233_belt_tool_yz_low.json'
    p.write_text(json.dumps(low, indent=2, ensure_ascii=False) + '\n'); out.append(p)
    for p in out:
        print(p.relative_to(ROOT))


if __name__ == '__main__':
    main()
