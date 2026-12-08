#!/usr/bin/env python3
"""Field variant single_carton.field_obsR_20261208_field_merge.json (user decision 2026-12-08: "除了'放箱改到横带'和
'双相机视觉重叠区融合'这俩外，其余都合并并建树，K=1不打开").

Base: single_carton.field_obsR_20261207_support_skip_rebind.json of the field tree 20261207-b3567f4 (= _ui_sweep + default
size 175x133x113 + payload_support_contact RECORD_ONLY (dev20) + grip_failed_target + middle_tie RIGHT + start_rebind 0.5 deg).
Added, all three from single_carton.field_obsR_20261208_support_front_pull.json (user decisions 2026-12-07, confirmed
"可以，就这样"; both variants are additions to the same _default_size base, no key in common):
  geometry.support_front_policy                  VERTICAL_ALIGNED_TO_UPPER_FACE, 0.05 m
  detach_pull_extent + detach_outward_clearance_m ALONG_PULL_DIRECTION, [0.06]
  geometry.missing_boundary_policy.thickness_check GROW_TO_TYPE_EDGE, 0.012 m
and continuous_job.batch.hidden_behind_taken NOT_ADDED (user decision 2026-12-06 "整块不加，且箱间复核先不做", branch
feat/eco65-batch-unseen-behind-20261206; with debug_near_target_obstacles on, as here, it changed no 0f plan).
Not added: planner.detach_profile_switch ("K=1不打开"; config refuses it with one straight profile anyway) and
continuous_job.batch.taken_presence (absent = OFF; "已取箱不再做复核").
Usage: make_variant.py BASE OUT [--extrinsics PATH] [--sources DIR]
"""
import argparse, copy, json, pathlib

p = argparse.ArgumentParser()
p.add_argument('base', type=pathlib.Path)
p.add_argument('out', type=pathlib.Path)
p.add_argument('--extrinsics')
p.add_argument('--sources', type=pathlib.Path, default=pathlib.Path('/home/jd/下载/code/eco65 pick and place/outputs/workbench'),
               help='folder with the _default_size and support_front_pull variants (ignored outputs/workbench of the main tree)')
a = p.parse_args()
v = json.loads(a.base.read_text(encoding='utf-8'))
default = json.loads((a.sources / 'single_carton.field_obsR_20261207_default_size.json').read_text(encoding='utf-8'))
sfp = json.loads((a.sources / 'single_carton.field_obsR_20261208_support_front_pull.json').read_text(encoding='utf-8'))

# support_front_pull = _default_size + exactly these keys (checked, so nothing else of it is carried over unnoticed)
added = {('geometry', 'support_front_policy'), ('detach_pull_extent',), ('detach_outward_clearance_m',),
         ('geometry', 'missing_boundary_policy', 'thickness_check'), ('variant_basis_20261208',)}
def strip(d, keys):
    d = copy.deepcopy(d)
    for k in keys:
        node = d
        for part in k[:-1]:
            node = node[part]
        node.pop(k[-1], None)
    return d
assert strip(sfp, added) == default, 'support_front_pull is not _default_size + its three switches'
for key in ('variant_basis_20261207b', 'payload_support_contact'):
    assert key in v, 'base is not support_skip_rebind'
assert v['geometry']['missing_boundary_policy']['size_m'] == [0.175, 0.133, 0.113]

for k in sorted(added - {('variant_basis_20261208',)}):
    src, dst = sfp, v
    for part in k[:-1]:
        src, dst = src[part], dst[part]
    assert k[-1] not in dst or k == ('detach_outward_clearance_m',), k
    dst[k[-1]] = copy.deepcopy(src[k[-1]])

batch = v['continuous_job']['batch']
assert 'hidden_behind_taken' not in batch and 'taken_presence' not in batch
batch['hidden_behind_taken'] = dict(mode='NOT_ADDED', basis=(
    'User decision 2026-12-06 (relayed by the session "连续作业1和2的改动展示"): "第 1 箱背后那块原帧没看到的空间被剔除，我认为是合理的，'
    '原因是看不到就无法正确估计，而错误的估计会影响接下来其余箱的规划", scope "整块不加，且箱间复核先不做"; merged and put into the '
    'field tree on the user decision 2026-12-08 "其余都合并并建树"'))
assert 'detach_profile_switch' not in json.dumps(v.get('planner', {}))
if a.extrinsics:
    v['camera_extrinsics'] = a.extrinsics
v['variant_basis_20261208_field_merge'] = (
    'single_carton.field_obsR_20261207_support_skip_rebind.json + geometry.support_front_policy + detach_pull_extent with '
    'detach_outward_clearance_m [0.06] + missing_boundary_policy.thickness_check (as single_carton.field_obsR_20261208_support_front_pull.json) '
    '+ continuous_job.batch.hidden_behind_taken NOT_ADDED; user decision 2026-12-08 "除了放箱改到横带和双相机视觉重叠区融合这俩外，其余都合并并建树，'
    'K=1不打开" (no detach_profile_switch, no taken_presence).')
a.out.write_text(json.dumps(v, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print(a.out)
