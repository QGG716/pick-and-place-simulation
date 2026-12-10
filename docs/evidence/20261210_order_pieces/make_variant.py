#!/usr/bin/env python3
"""single_carton.field_obsR_20261210_order_pieces_lean.json = neighbour_detach + three switches (user decisions 2026-12-10
"一是删掉已取箱的残块，二是若一层只有两箱，那就先左后右，三是接近段大臂往后倒按你说的来"). Nothing else (checked).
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
DECISION = 'User decision 2026-12-10 "一是删掉已取箱的残块，二是若一层只有两箱，那就先左后右，三是接近段大臂往后倒按你说的来"'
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
c['approach_via_point'] = dict(mode='J1_AND_WRIST_FIRST', back_tilts_deg=[5, 10, 15], basis=(
    DECISION + ' (item 3, on the proposal "从观测位出发的接近，先让大臂（J2）往后倒，J1 摆到位后再伸到预接触位。倒的角度按 5°、10°、'
    '15° 依次试，取第一个通过的"; replays: the left-carton batch heads\' approach from the observation start brought cup lip '
    'part_002_lip within 1.5 mm of side panel layout_part_072 at J1 63-65 deg): when the direct approach line is blocked, '
    'start -> via -> approach end with the via = the start arm tilted back 5 / 10 / 15 deg (J2 +, J3 -), J1 and wrist '
    'already at the approach end; two Pilz PTPs joined at rest, full sent-path audit. Supersedes, under this setting, the '
    '2026-12-02 code default DISABLED ("接近段和携箱返回段搞成两段式也不可取"). The tilts are the implementer\'s proposal'))
c['variant_basis_20261210_order_pieces_lean'] = ('single_carton.field_obsR_20261210_neighbour_detach.json + '
                                                 'continuous_job.batch.taken_carton_pieces + target_order.two_carton_layer + '
                                                 'approach_via_point back tilts 5/10/15 deg (user decisions 2026-12-10); '
                                                 'native install/moveit-dev21')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['approach_via_point', 'continuous_job', 'variant_basis_20261210_order_pieces_lean'], changed
cj, ocj = c['continuous_job'], old['continuous_job']
assert sorted(k for k in set(cj) | set(ocj) if cj.get(k) != ocj.get(k)) == ['batch', 'target_order']
assert sorted(k for k in set(cj['batch']) | set(ocj['batch']) if cj['batch'].get(k) != ocj['batch'].get(k)) == ['taken_carton_pieces']
assert sorted(k for k in set(cj['target_order']) | set(ocj['target_order'])
              if cj['target_order'].get(k) != ocj['target_order'].get(k)) == ['two_carton_layer']
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
print('changed keys:', changed, '(continuous_job: batch.taken_carton_pieces, target_order.two_carton_layer)')
