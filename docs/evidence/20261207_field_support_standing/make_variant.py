#!/usr/bin/env python3
"""Field variant single_carton.field_obsR_20261207_support_skip_rebind.json (user decisions 2026-12-07 15:2x:
"一是支撑体碰撞只记录、已取箱不再做复核、先右后左、吸附失败跳过都进现场，二是观测起点不要做那么严格的要求，也没必要做那么严格的要求，
重点不是回到观测点，重点是尽快开展下一轮观测和规划").

Base: the running field tree's single_carton.field_obsR_20261207_default_size.json (= _ui_sweep + missing_boundary_policy
DEFAULT_SIZE 175x133x113, LENGTH_WIDTH_FACE_TOWARD_ROBOT). Added:
  payload_support_contact RECORD_ONLY        (as single_carton.field_obsR_20261207_default_size_support_record.json; needs the
                                              native capability payload_support_record_only_v1: install/moveit-dev20)
  continuous_job.grip_failed_target          (as single_carton.field_obsR_20261207_default_size_skip_right.json, 84af7a3)
  continuous_job.target_order.middle_tie     (same)
  standing_observation.start_rebind          (this change: LIVE_JOINTS_AT_BIND, 0.5 deg)
Not added: the taken-carton presence recheck (taken_gone, uncommitted elsewhere): "已取箱不再做复核".
Usage: make_variant.py BASE OUT [--extrinsics PATH] [--sources DIR]
"""
import argparse, json, pathlib

p = argparse.ArgumentParser()
p.add_argument('base', type=pathlib.Path)
p.add_argument('out', type=pathlib.Path)
p.add_argument('--extrinsics')
p.add_argument('--sources', type=pathlib.Path, default=pathlib.Path('/home/jd/下载/code/eco65 pick and place/outputs/workbench'),
               help='folder with the support_record and skip_right variants (ignored outputs/workbench of the main tree)')
a = p.parse_args()
WB = a.sources
v = json.loads(a.base.read_text(encoding='utf-8'))
support = json.loads((WB / 'single_carton.field_obsR_20261207_default_size_support_record.json').read_text(encoding='utf-8'))
skip = json.loads((WB / 'single_carton.field_obsR_20261207_default_size_skip_right.json').read_text(encoding='utf-8'))
assert v['geometry']['missing_boundary_policy']['size_m'] == [0.175, 0.133, 0.113], 'base is not the 175x133x113 default size'
for key in ('payload_support_contact',):
    assert key not in v
    v[key] = support[key]
job = v['continuous_job']
assert 'grip_failed_target' not in job and 'middle_tie' not in job['target_order']
job['grip_failed_target'] = skip['continuous_job']['grip_failed_target']
job['target_order']['middle_tie'] = skip['continuous_job']['target_order']['middle_tie']
s = v['standing_observation']
assert 'start_rebind' not in s
s['start_rebind'] = dict(mode='LIVE_JOINTS_AT_BIND', max_drift_deg=0.5, basis=(
    'User decision 2026-12-07 "观测起点不要做那么严格的要求，也没必要做那么严格的要求，重点不是回到观测点，重点是尽快开展下一轮观测和规划" '
    '(field jobs b1646022 / 634ed48a ended STANDING_OBSERVATION_ROBOT_MOVED 0.071 / 0.079 deg: the frame was taken during the '
    'return arrival dwell, the arm then settled about 0.08 deg). 0.5 deg = the existing non-waivable start hard cap and the arrival '
    'tolerance (implementer\'s choice); the execute start check (0.02 deg against the re-bound q_start) is unchanged.'))
if a.extrinsics:
    v['camera_extrinsics'] = a.extrinsics
v['variant_basis_20261207b'] = (
    'single_carton.field_obsR_20261207_default_size.json + payload_support_contact RECORD_ONLY (native dev20, '
    'payload_support_record_only_v1) + continuous_job.grip_failed_target SKIP_REST_OF_JOB + target_order.middle_tie RIGHT 0.02 m '
    '(84af7a3) + standing_observation.start_rebind LIVE_JOINTS_AT_BIND 0.5 deg; user decisions 2026-12-07 15:2x; the taken-carton '
    'presence recheck is not added ("已取箱不再做复核").')
a.out.write_text(json.dumps(v, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print(a.out)
