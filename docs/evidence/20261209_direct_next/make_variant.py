#!/usr/bin/env python3
"""Field variant single_carton.field_obsR_20261209_direct_next.json (user decisions 2026-12-09 after field job 86949658 of
tree 20261208-bf91403, where every round went back to the observation start between cartons):

  continuous_job.batch.next_carton_start  RELEASE_POSE_DIRECT ("先解决问题一，前箱释放完，直接去下一箱")
  release_pose.edge_alignment             CARTON_EDGES_PARALLEL_TO_BASE_XY ("释放时要求箱子的边要平行于x轴或y轴，这样才能被纵带
                                          很好的运走")

Base: single_carton.field_obsR_20261208_multi_type.json (field tree 20261208-bf91403), or its successor
single_carton.field_obsR_20261209_memory_press15.json (= multi_type + memory_guard + approach 15 mm, field tree 20261209-ecfa1c1).
Everything else unchanged (checked: only continuous_job, release_pose and the basis key differ).
Usage: make_variant.py BASE OUT [--extrinsics PATH]
"""
import argparse, json, pathlib

p = argparse.ArgumentParser()
p.add_argument('base', type=pathlib.Path)
p.add_argument('out', type=pathlib.Path)
p.add_argument('--extrinsics')
a = p.parse_args()
v = json.loads(a.base.read_text(encoding='utf-8'))
before = json.loads(json.dumps(v))
assert 'variant_basis_20261208_multi_type' in v, 'base is not multi_type (or its memory_press15 successor)'
batch = v['continuous_job']['batch']
assert 'next_carton_start' not in batch and 'edge_alignment' not in v['release_pose']
assert v['cycle_structure'].get('return_to') == 'OBSERVATION_START_KEEP_J1' and v['cycle_structure'].get('withdraw') == 'NONE'
assert v['pre_execute_visual_recheck'] == 'DISABLED_BY_USER'

batch['next_carton_start'] = dict(mode='RELEASE_POSE_DIRECT', basis=(
    'User decision 2026-12-09 "先解决问题一，前箱释放完，直接去下一箱" (field job 86949658: after each release the arm went back to '
    'the observation start before the next carton). The next carton of the batch is planned from this carton\'s planned release '
    'pose (its empty return keeps the batch head\'s J1); after the release confirmation the arm waits empty at rest there until '
    'that plan is ready and the next approach starts from the release pose. The 6d local depth recheck is not run for such a '
    'carton (the link_1 camera sees the stack only at the batch head\'s J1; the user chose this knowing "批内每箱之间不再有复核"). '
    'A grip-failed round, a missing or expired plan, an expired frame or a start offset beyond the hard cap (or needing an '
    'approach with a via) takes the planned empty return as before; the batch\'s last carton returns as before'))
v['release_pose']['edge_alignment'] = dict(mode='CARTON_EDGES_PARALLEL_TO_BASE_XY', basis=(
    'User decision 2026-12-09 "释放时要求箱子的边要平行于x轴或y轴，这样才能被纵带很好的运走": the tool still faces -Z at the same '
    'region point and height rule; the release pose is turned about the vertical through the TCP by the smallest angle '
    '(|turn| <= 45 deg) that puts the carried carton\'s horizontal edges along base X/Y (then +90 / -90 / 180 deg when it has no '
    'IK solution); FK evidence within 0.5 deg (implementer\'s value). The carton orientation is the measured one carried rigidly '
    'from the contact: its measurement error stays'))
v['variant_basis_20261209_direct_next'] = (a.base.name + ' + continuous_job.batch.next_carton_start '
                                           'RELEASE_POSE_DIRECT + release_pose.edge_alignment (user decisions 2026-12-09); nothing else')
if a.extrinsics:
    v['camera_extrinsics'] = a.extrinsics
changed = sorted(k for k in set(v) | set(before) if v.get(k) != before.get(k))
assert changed == sorted(['continuous_job', 'release_pose', 'variant_basis_20261209_direct_next'] + (['camera_extrinsics'] if a.extrinsics else [])), changed
print('changed keys:', changed)
a.out.write_text(json.dumps(v, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print('wrote', a.out)
