#!/usr/bin/env python3
"""single_carton.field_obsR_20261211_grip_retry.json = side_step + two continuous-job switches (user 2026-12-11, after field
job 5d1d12cc of tree 20261210-0ad9b02, vacuum pump off: "三是抓取失败是正常的，'箱间深度复核'是不是太严格了，四是'本次作业吸附失败过'，
这条取消，失败箱子仍然要进下一轮的规划"). Nothing else (checked). Needs install/moveit-dev21 like side_step.
Usage: make_variant.py <side_step variant> <output>
"""
import json
import sys

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))
job = c['continuous_job']
assert 'variant_basis_20261210_side_step' in c and job['grip_failed_target']['mode'] == 'SKIP_REST_OF_JOB'
assert 'recheck_tolerance' not in job['batch']
job['grip_failed_target'] = dict(
    mode='SEARCHED_AGAIN_NEXT_OBSERVATION', match_tolerance_m=job['grip_failed_target']['match_tolerance_m'],
    basis=('User decision 2026-12-11 "\'本次作业吸附失败过\'，这条取消，失败箱子仍然要进下一轮的规划" (field job 5d1d12cc: the '
           'grip-failed cartons were left out of every later look). Inside the batch the failed carton stays on the stack '
           'as observed and the next carton of the same frame is planned again with it in place (as SKIP_REST_OF_JOB, '
           'user decision 2026-12-07); a later observation searches it again in the normal order. Three consecutive '
           'grip failures still end the job (GRIP_FAILED_REPEATEDLY)'))
job['batch']['recheck_tolerance'] = dict(
    mode='MASK_EDGE_BAND_AND_SPECKLE', target_edge_band_px=7, coherent_pixels=30,
    basis=('User question 2026-12-11 "抓取失败是正常的，\'箱间深度复核\'是不是太严格了" (field job 5d1d12cc batch 1: the left '
           'carton had not moved - median depth difference 0.0 mm - but 7.5 % of its 28431 mask pixels differed by more '
           'than 4 mm, almost all along its outline (2.7 % inside a 7 px border) against the 5 % limit, and a 12 px patch '
           '4 mm in front at its lower corner failed the free-space item at >= 9 px). target_unchanged judges the mask '
           'without a 7 px border band (4 mm, 5 %, colour and 95 % coverage unchanged); free space fails on a coherent '
           'new region of >= 30 px (about 5 x 5 mm at 0.6 m; 4 mm, taken space and sweep unchanged). 7 px / 30 px are '
           'the implementer\'s values'))
c['variant_basis_20261211_grip_retry'] = ('single_carton.field_obsR_20261210_side_step.json + continuous_job.grip_failed_target '
                                          'SEARCHED_AGAIN_NEXT_OBSERVATION + continuous_job.batch.recheck_tolerance (user '
                                          '2026-12-11); native install/moveit-dev21')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['continuous_job', 'variant_basis_20261211_grip_retry'], changed
inner = sorted(k for k in set(job) | set(old['continuous_job']) if job.get(k) != old['continuous_job'].get(k))
assert inner == ['batch', 'grip_failed_target'], inner
assert sorted(k for k in set(job['batch']) | set(old['continuous_job']['batch'])
              if job['batch'].get(k) != old['continuous_job']['batch'].get(k)) == ['recheck_tolerance']
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
print('changed keys:', changed, 'continuous_job:', inner)
