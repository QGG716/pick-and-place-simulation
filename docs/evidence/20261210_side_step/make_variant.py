#!/usr/bin/env python3
"""single_carton.field_obsR_20261210_side_step.json = order_pieces + detach_side_step (user decision 2026-12-10, on the
proposal "靠箱壁的左箱或右箱，若走直线会碰到箱壁，可以考虑先沿着y轴横向移动再沿+x脱垛。以左箱为例，可以先向+Y运动再沿+X脱垛"
and its implementation as proposed - a backup after the straight pull, 3 cm away from the wall within the free gap, the
corner rounded without stopping: "按这个做"). Nothing else (checked). Needs install/moveit-dev21 like order_pieces.
Usage: make_variant.py <order_pieces variant> <output>
"""
import json
import sys

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))
assert 'variant_basis_20261210_order_pieces' in c and 'detach_side_step' not in c
c['detach_side_step'] = dict(
    mode='AWAY_FROM_SIDE_WALL_THEN_OUTWARD', step_m=0.03, min_step_m=0.01, margin_m=0.005, walls_base_y_m=[-0.497, 0.21],
    walls_basis=('STEP layout side panels "侧边1^外部挡板框架": layout_part_072 inner face y = -0.497 m (left hand facing -X), '
                 'layout_part_341 inner face y = +0.210 m (right hand), as continuous_job.target_order.channel_lateral_bounds_m'),
    basis=('User decision 2026-12-10 "靠箱壁的左箱或右箱，若走直线会碰到箱壁，可以考虑先沿着y轴横向移动再沿+x脱垛。以左箱为例，可以先向+Y运动再沿+X脱垛", '
           'implemented as proposed and accepted ("按这个做"): after every straight outward profile failed, a carton with no '
           'measured carton between it and its nearer side wall first moves away from that wall (the face\'s horizontal '
           'in-plane axis) by step_m, never more than the free gap to the next carton minus margin_m (below min_step_m: not '
           'tried), then is pulled out like the OUTWARD profile; the two native LINs are joined by a rounded corner without '
           'stopping, timed and audited as one detach under the detach rules, and join the transfer as one segment. '
           'Supersedes for this backup profile the 2026-11-28 code default "正吸的脱离方案只能是走直线". step 0.03 m, '
           'min 0.01 m, margin 0.005 m and the 1 cm corner are the implementer\'s values'))
c['variant_basis_20261210_side_step'] = ('single_carton.field_obsR_20261210_order_pieces.json + detach_side_step (user decision '
                                         '2026-12-10 "按这个做"); native install/moveit-dev21')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['detach_side_step', 'variant_basis_20261210_side_step'], changed
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
print('changed keys:', changed)
