#!/usr/bin/env python3
"""Round 3 measurement variants derived from the merged variant 20261207 (outputs/workbench, ignored; copies under
docs/evidence/20261206_round3/<item>/variants):
 4.2  _cpu    cpu_affinity P_LANES_E_AUDITS (lanes 0-5, audits 8-15, CPUs 6-7 kept free)
 4.1  _s_seg / _s_dt / _s_rp / _s_all   candidate_loop_implementation, one slice each and all three (dev18)
 6.1  _k3 / _k5   detach_profile_switch k (OFFLINE configurations: field_variant_basis removed, offline_configuration set)"""
import json, pathlib
ROOT = pathlib.Path(__file__).resolve().parents[4]
EV = ROOT / 'docs/evidence/20261206_round3'
SRC = ROOT / 'outputs/workbench/single_carton.field_obsR_software_gap_20261207.json'
base = json.loads(SRC.read_text(encoding='utf-8'))
LOOP_B = ('Round 3 task 4.1 (D9, user 2026-12-06 "直接做整条车道"): slice measurement on the merged variant 20261207, '
          'install/moveit-dev18; offline only')
out = {}
out[('4_cpu', '_cpu')] = dict(base, cpu_affinity=dict(mode='P_LANES_E_AUDITS', lane_cpus=[0, 1, 2, 3, 4, 5], audit_cpus=list(range(8, 16)),
    keep_free_cpus=[6, 7], basis='Round 3 task 4.2: lanes on the performance cores, audits on the efficiency cores, one performance core '
    'kept free for the unpinned SCHED_FIFO sender (scheduling only)'))
for tag, parts in (('seg', ['SEGMENT']), ('dt', ['DETACH_TRANSFER']), ('rp', ['REGION_POINT']), ('all', ['SEGMENT', 'DETACH_TRANSFER', 'REGION_POINT'])):
    out[('4_slices', '_s_' + tag)] = dict(base, candidate_loop_implementation=dict(mode='NATIVE_IN_PROCESS', parts=parts, basis=LOOP_B))
for k in (3, 5):
    v = {key: val for key, val in base.items() if key != 'field_variant_basis'}
    v['offline_configuration'] = dict(basis=f'Round 3 task 6.1 report (k={k}), derived from field variant 20261207: ' + base['field_variant_basis'][:300])
    v['detach_profile_switch'] = dict(mode='AFTER_K_OWN_SUPPORT_TRANSFER_LINE_REJECTS', k=k,
                                      basis='Round 3 task 6.1: report only, the user decides after the report')
    out[('6_1_detach_switch', f'_k{k}')] = v
for (item, suffix), v in out.items():
    name = SRC.name.replace('.json', suffix + '.json')
    text = json.dumps(v, ensure_ascii=False, indent=2) + '\n'
    (ROOT / 'outputs/workbench' / name).write_text(text, encoding='utf-8')
    (EV / item / 'variants').mkdir(parents=True, exist_ok=True)
    (EV / item / 'variants' / name).write_text(text, encoding='utf-8')
    print(name)
