"""single_carton.field_obsR_20261209_memory_press15.json = the multi_type field variant (tree 20261208-bf91403 /
20261209-5f64ab1) + memory_guard + the approach pressing 5 mm further (camera_extrinsics_field_correction
distance_m 0.010 -> 0.015). Nothing else changes (checked). Usage: make_variant.py <multi_type variant> <output>
"""
import json
import sys

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))

fix = c['camera_extrinsics_field_correction']
assert fix['mode'] == 'SHIFT_ALONG_HORIZONTAL_HEADING' and fix['distance_m'] == 0.01 and fix['vertical_m'] == 0.042
fix['distance_m'] = 0.015
fix['basis'] = ('User decision 2026-12-09 "接近段需要吸盘再多压向箱体5mm，你改一下标定文件": distance_m 0.010 -> 0.015 '
                '(the extrinsics file itself is unchanged; every measured point moves 15 mm farther along the camera heading, '
                'so the planned contact is 15 mm into the real face) | ' + fix['basis'])

c['memory_guard'] = dict(
    mode='ENABLED',
    basis=('User decision 2026-12-09 "内存耗尽导致停机这一点，要从软件上加防护" (field 14:24 task b767173e: one 5 ms send '
           'call 2.83 ms > 2 ms, SDK_SEND_OVERRUN, while the field PC was out of memory, global OOM 4 s later; '
           'feedback and pressure on time). Execution process memory locked; no cycle start below 4 GiB available; a '
           'batch preplan is cancelled below 2 GiB; planning process and workers oom_score_adj 500. The three values '
           'are the implementer\'s, pending user review; the 2 ms monitor threshold is unchanged.'),
    lock_execution_memory=True, start_min_available_gib=4.0, preplan_min_available_gib=2.0, planning_oom_score_adj=500)
c['variant_basis_20261209_memory_press15'] = (
    'single_carton.field_obsR_20261208_multi_type.json (tree 20261208-bf91403, unchanged in 20261209-5f64ab1) + '
    'memory_guard + camera_extrinsics_field_correction.distance_m 0.015 (user decisions 2026-12-09). Code: branch '
    'fix/eco65-standing-force-after-stop-20261209; native install/moveit-dev20 unchanged.')

changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['camera_extrinsics_field_correction', 'memory_guard', 'variant_basis_20261209_memory_press15'], changed
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
print('changed keys:', changed)
