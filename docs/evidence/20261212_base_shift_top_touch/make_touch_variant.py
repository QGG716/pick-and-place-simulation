#!/usr/bin/env python3
"""Variant single_carton.field_obsR_20261212_box233_top_touch.json (offline only) = _box233_top_front +
contact_search.top_contact.placement (user 2026-12-12 "如果可以移动机械臂的底座，其沿-x移动多少可以保证对0和1箱的顶吸…成功（一是
吸具的长边沿x轴还是y轴，可以根据能否够得着和碰撞情况灵活选择，二是不要求吸盘全都附着到箱面，先保证吸具能碰到箱子）"):
long side along base +X / -X / +Y / -Y, the array moved in the top face on a 1 cm grid; for every number of sealing
openings (>= 1) the placement with the TCP nearest the J1 axis is one candidate."""
import json
from pathlib import Path

from unloading_sim.workbench.single_carton.config import load

W = Path('outputs/workbench')
v = json.loads((W / 'single_carton.field_obsR_20261211_box233_top_front.json').read_text())
top = v['contact_search']['top_contact']
top['long_side_toward'] = ['+X', '-X', '+Y', '-Y']
top['placement'] = dict(
    mode='IN_FACE_GRID_NEAREST_THE_J1_AXIS_PER_SEALING_COUNT', grid_step_m=0.01, min_sealing_cups=1,
    basis='User 2026-12-12 "吸具的长边沿x轴还是y轴，可以根据能否够得着和碰撞情况灵活选择" and "不要求吸盘全都附着到箱面，先保证吸具能碰到'
          '箱子": long side along each listed base axis, the array moved in the top face on a 1 cm grid, for each number of sealing '
          'openings (>= 1) the placement nearest the J1 axis; the grid, the one-per-count rule and the order (most sealing cups first, '
          'then the TCP nearest the J1 axis) are the implementer\'s values; offline what-if')
out = W / 'single_carton.field_obsR_20261212_box233_top_touch.json'
out.write_text(json.dumps(v, ensure_ascii=False, indent=1))
c = load(str(out))
print(out, json.dumps(c['contact_search']['top_contact']['placement'], ensure_ascii=False)[:120], c['holding_capacity']['check_mode'])
