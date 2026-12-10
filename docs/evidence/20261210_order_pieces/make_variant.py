#!/usr/bin/env python3
"""single_carton.field_obsR_20261210_order_pieces.json = neighbour_detach + two switches (user decisions 2026-12-10
"一是删掉已取箱的残块，二是若一层只有两箱，那就先左后右"; the third item, the approach via with the upper arm tilted back, was
withdrawn the same day: "到后倒点停一下，这不可接受，我会手动调整初始时的姿态，让直线接近不会再撞到左壁"). Nothing else (checked).
Needs install/moveit-dev21 like neighbour_detach (no new native change).
Usage: make_variant.py <neighbour_detach variant> <output>
"""
import json
import sys

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))
assert 'variant_basis_20261210_neighbour_detach' in c
batch = c['continuous_job']['batch']; order = c['continuous_job']['target_order']
assert 'taken_carton_pieces' not in batch and 'two_carton_layer' not in order and c.get('approach_via_point') is None
assert order['mode'] == 'TOP_LAYER_FIRST_MIDDLE_LEFT_RIGHT'
DECISION = 'User decision 2026-12-10 "一是删掉已取箱的残块，二是若一层只有两箱，那就先左后右"'
batch['taken_carton_pieces'] = dict(mode='REMOVED_WITH_TAKEN_CARTON', max_distance_m=0.01, basis=(
    DECISION + ' (item 1; offline replays of the 12-09 field frames 466f306f / 5303a106: the last carton\'s transfer was '
    'rejected at 6 % of every direct line by a 6 x 2 x 7 mm piece of observed returns in the seam with the middle carton '
    'taken earlier in the batch, bound to the target as its adjacent contact): in the batch predicted scene an '
    'adjacent-contact piece of observed returns whose nearest other measured carton is a taken one (within max_distance_m '
    'of its envelope) is removed with it. 0.01 m is the implementer\'s value'))
order['two_carton_layer'] = dict(order='LEFT_THEN_RIGHT', basis=(
    DECISION + ' (item 2; replays 102f3c75 / 96cc70b2: the middle tie took the right carton first and its loaded transfer '
    'to the belt on the left had the untaken left carton in the way): a layer with exactly two detected cartons is taken '
    'left first, then right; supersedes there the middle rule and the 2026-12-07 middle tie "先右后左"'))
c['variant_basis_20261210_order_pieces'] = ('single_carton.field_obsR_20261210_neighbour_detach.json + '
                                            'continuous_job.batch.taken_carton_pieces + target_order.two_carton_layer '
                                            '(user decisions 2026-12-10); native install/moveit-dev21')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['continuous_job', 'variant_basis_20261210_order_pieces'], changed
cj, ocj = c['continuous_job'], old['continuous_job']
assert sorted(k for k in set(cj) | set(ocj) if cj.get(k) != ocj.get(k)) == ['batch', 'target_order']
assert sorted(k for k in set(cj['batch']) | set(ocj['batch']) if cj['batch'].get(k) != ocj['batch'].get(k)) == ['taken_carton_pieces']
assert sorted(k for k in set(cj['target_order']) | set(ocj['target_order'])
              if cj['target_order'].get(k) != ocj['target_order'].get(k)) == ['two_carton_layer']
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
print('changed keys:', changed, '(continuous_job: batch.taken_carton_pieces, target_order.two_carton_layer)')
