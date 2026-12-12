#!/usr/bin/env python3
"""底座沿 -X 移动扫描的汇总：每档每只箱，每个顶吸候选停在哪一步（接近 / 接触 / 脱离 / 转运 …）、能否碰到箱子（接近和接触都过了）。
用法：python summarize_touch.py outputs/base-shift-top-touch-20261212 [输出 json]"""
import collections
import glob
import json
import os
import re
import sys

root = sys.argv[1]; out_path = sys.argv[2] if len(sys.argv) > 2 else None


def endpoint_of(k_dir, target, i):
    """The candidate's endpoint precheck: NO_IK (no approach-end IK solution), GATED (every solution removed by a gate),
    ENDPOINT_COLLISION, PASS (approach end and contact both valid), or NOT_SCREENED."""
    p = f'{k_dir}/{target}-{i}/endpoint-precheck.json'
    if not os.path.exists(p):
        return 'NOT_SCREENED'
    st = {x['stage']: x for x in json.load(open(p))}
    a = st.get('approach') or {}
    if a.get('ik') is not None and not a['ik'].get('solutions'):
        return 'NO_IK'
    if a.get('conclusion') != 'PASS' and any(st.get(g, {}).get('removed') for g in ('approach_upper_arm_gate', 'approach_arm_facing_gate')):
        return 'GATED'
    if a.get('conclusion') == 'PASS' and (st.get('contact') or {}).get('conclusion') == 'PASS':
        return 'PASS'
    return 'ENDPOINT_COLLISION' if a.get('conclusion') == 'PASS' or 'native_valid' in a else a.get('conclusion', 'UNKNOWN')


def sent_ok(k_dir, target, i):
    """Touched = the approach and the contact sent paths both passed their full audit (native_valid)."""
    ok = []
    for stage in ('approach', 'contact'):
        p = f'{k_dir}/{target}-{i}/{stage}-sent-check.json'
        ok.append(os.path.exists(p) and json.load(open(p)).get('native_valid') is True)
    return all(ok)


def stage_of(reason):
    head = reason.split(':')[0]
    pairs = re.findall(r'\\*"pair\\*": \[\\*"([^"\\]+)\\*", \\*"([^"\\]+)\\*"\]', reason) + re.findall(r"'pair': \['([^']+)', '([^']+)'\]", reason)
    labels = re.findall(r'(NATIVE_SOLVER_BUDGET_EXHAUSTED|NATIVE_PLANNING_FAILED|POSE_GOAL_POSTURE_GATE_REJECTED|IK_NOT_FOUND|TRANSFER_LINE|'
                        r'LOADED_ENDPOINT|EMPTY_RETURN|SENT_PATH_REJECTED|NO_RELEASE_REGION_POINT_PASSED|CLEARANCE_INSUFFICIENT|'
                        r'INTERSECTION_OR_CONTACT|CARRIED_CARTON_FOOTPRINT_NOT_INSIDE_THE_TRANSVERSE_BELT|ACTUAL_NATIVE_CONTACT_FK_SEAL_REJECTED)', reason)
    return head, collections.Counter(labels).most_common(3), collections.Counter((a.split('-carton-')[-1][-30:], b.split('-carton-')[-1][-30:]) for a, b in pairs).most_common(3)


rows = []
for d in sorted(glob.glob(f'{root}/d*/e0db8266')):
    shift = int(d.split('/')[-2][1:]) / 100
    for k_dir in sorted(glob.glob(f'{d}/batch/carton-*')):
        failures = []
        for name in ('planning-failures.json', 'skipped-target-failures.json'):
            p = f'{k_dir}/{name}'
            if os.path.exists(p):
                x = json.load(open(p)); failures += x['failures'] if isinstance(x, dict) else x
        planned = None
        if os.path.exists(f'{k_dir}/complete-plan.json'):
            plan = json.load(open(f'{k_dir}/complete-plan.json'))['plan']
            planned = (plan['binding']['physical_cycle']['target']['id'], plan['candidate_index'], plan.get('duration_s'))
        for cf in sorted(glob.glob(f'{k_dir}/*-carton-*-candidates.json')):
            target = os.path.basename(cf)[:-len('-candidates.json')]; carton = target.split('-carton-')[-1]
            cands = json.load(open(cf)); fail = {f['candidate']: f['reason'] for f in failures if f.get('target') == target and 'candidate' in f}
            for c in cands:
                t = c['contact_search']['top_contact']; i = c['index']
                if planned and planned[0] == target and planned[1] == i:
                    outcome, labels, pairs = 'PLAN_READY', [], []
                elif i in fail:
                    outcome, labels, pairs = stage_of(fail[i])
                else:
                    outcome, labels, pairs = 'NOT_SEARCHED', [], []
                rows.append(dict(base_shift_m=shift, batch_k=int(k_dir.split('-')[-1]), carton=carton, candidate=i,
                                 endpoint=endpoint_of(k_dir, target, i),
                                 long_side=t['long_side_toward'], in_face_offset_m=(t.get('placement') or {}).get('in_face_offset_m'),
                                 moved_m=(t.get('placement') or {}).get('moved_from_face_centre_m', 0.),
                                 sealing_cups=(t.get('placement') or {}).get('sealing_cups', len(c['active_ids'])),
                                 tcp_from_j1_m=round((t.get('placement') or {}).get('tcp_from_j1_axis_m', float('nan')), 3),
                                 outcome=outcome, touched=sent_ok(k_dir, target, i),
                                 labels=labels, pairs=pairs, motion_s=planned[2] if outcome == 'PLAN_READY' else None))
summary = collections.OrderedDict()
for r in rows:
    key = (r['base_shift_m'], r['carton'])
    s = summary.setdefault(key, dict(candidates=0, touched=0, planned=None, stages=collections.Counter(), endpoints=collections.Counter(),
                                     best_touch=None, best_endpoint=None))
    s['candidates'] += 1; s['stages'][r['outcome']] += 1; s['endpoints'][r['endpoint']] += 1
    if r['endpoint'] == 'PASS' and (s['best_endpoint'] is None or r['sealing_cups'] > s['best_endpoint']['sealing_cups']):
        s['best_endpoint'] = r
    if r['touched']:
        s['touched'] += 1
        if s['best_touch'] is None or r['sealing_cups'] > s['best_touch']['sealing_cups']:
            s['best_touch'] = r
    if r['outcome'] == 'PLAN_READY':
        s['planned'] = r
for (shift, carton), s in summary.items():
    b = s['best_touch']; p = s['planned']
    e = s['best_endpoint']
    print(f"底座 -X {shift:.2f} m  {carton} 号：候选 {s['candidates']}，端点 {dict(s['endpoints'])}"
          + (f"（端点能过的最多 {e['sealing_cups']} 个吸盘，长边 {e['long_side']}，面内移 {e['in_face_offset_m']} m，TCP 离 J1 轴 {e['tcp_from_j1_m']} m）" if e else '')
          + f"，规划实际碰到 {s['touched']}，各步 {dict(s['stages'])}"
          + (f"；碰到时最多 {b['sealing_cups']} 个吸盘（长边 {b['long_side']}，面内移 {b['in_face_offset_m']} m，停在 {b['outcome']} {b['labels']} {b['pairs']}）" if b else '')
          + (f"；完整计划：候选 {p['candidate']} 长边 {p['long_side']} 面内移 {p['in_face_offset_m']} m {p['sealing_cups']} 个吸盘 运动 {p['motion_s']} s" if p else ''))
if out_path:
    json.dump(dict(rows=rows, summary=[dict(base_shift_m=k[0], carton=k[1], candidates=v['candidates'], touched=v['touched'],
                                            stages=dict(v['stages']), endpoints=dict(v['endpoints']), best_endpoint=v['best_endpoint'],
                                            best_touch=v['best_touch'], planned=v['planned'])
                                       for k, v in summary.items()]), open(out_path, 'w'), ensure_ascii=False, indent=1)
