#!/usr/bin/env python3
"""Round 4 measurement variants derived from round 3's merged variant 20261207 (outputs/workbench, ignored; copies under
docs/evidence/20261206_round4/variants). Offline ones carry offline_configuration instead of field_variant_basis.
  _r4_det         deterministic_search TEST_ONLY_ATTEMPT_COUNTS (3.2 equivalence in deterministic mode), offline
  _r4_s_all_det   + candidate_loop_implementation all three slices (dev18 or later), offline
  _r4_cand        + candidate_generation_implementation PYTHON_BATCHED, kd_workers 4 (3.3 timing)
  _r4_cand_cpu    + cpu_affinity P_LANES_E_AUDITS as round 3 4.2 (lanes 0-5, audits 8-15, 6-7 free)
  _r4_plan        planning switches with unchanged results: candidate batching (kd 4) + binding_track_reuse (3.3)
  _r4_plan_cpu    _r4_plan + cpu_affinity as round 3 4.2
  _r4_percep_r3   perception: box_recovery_early_reject + PYTHON_VECTORIZED + SHARED_MEMORY + scene PYTHON_VECTORIZED (2.1)
  _r4_percep_fast _r4_percep_r3 with scene_build_implementation PYTHON_FAST (2.3) and binding_track_reuse (the layout merge
                  in perceive tracks the same 1515 STEP inputs as the plan's layout check)
  _r4_percep_nat  _r4_percep_fast with box_recovery_implementation NATIVE_LIBRARY (2.1/2.2, needs install/moveit-dev19)
  _r4_percep_nat_p6 / _p8   _r4_percep_nat with box_recovery_processes 6 / 8 (a configured count; 4-7 detections per frame)"""
import json, pathlib
ROOT = pathlib.Path(__file__).resolve().parents[4]
EV = ROOT / 'docs/evidence/20261206_round4/variants'
SRC = ROOT / 'outputs/workbench/single_carton.field_obsR_software_gap_20261207.json'
base = json.loads(SRC.read_text(encoding='utf-8'))
B = 'Round 4 task (user decision D12 2026-12-06), measurement only'


def offline(v, why):
    v = {k: x for k, x in v.items() if k != 'field_variant_basis'}
    v['offline_configuration'] = dict(basis=f'{why}; derived from field variant 20261207: ' + base['field_variant_basis'][:300])
    return v


det = dict(mode='TEST_ONLY_ATTEMPT_COUNTS', basis='Round 4 task 3.2: deterministic equivalence runs only')
slices = dict(mode='NATIVE_IN_PROCESS', parts=['SEGMENT', 'DETACH_TRANSFER', 'REGION_POINT'], basis=B + ': 3.2 slices')
cand = dict(mode='PYTHON_BATCHED', kd_workers=4, basis=B + ': 3.3 candidate generation, k-d queries of all placements in one call')
cpu = dict(mode='P_LANES_E_AUDITS', lane_cpus=[0, 1, 2, 3, 4, 5], audit_cpus=list(range(8, 16)), keep_free_cpus=[6, 7],
           basis='Round 3 task 4.2 setting (scheduling only)')
track = dict(mode='REUSE_WHILE_DEV_INO_SIZE_MTIME_NS_CTIME_NS_UNCHANGED', basis=B + ': 3.3 track() reuses the AGENTS 3f stored hash')
percep = dict(box_recovery_early_reject=dict(mode='CLIPPED_MASK_SKIPS_MEASUREMENT', basis=B + ': round 3 5.2 switch'),
              box_recovery_implementation='PYTHON_VECTORIZED',
              box_recovery_transport=dict(mode='SHARED_MEMORY', basis=B + ': round 3 5.4 switch'),
              scene_build_implementation='PYTHON_VECTORIZED')
out = {
    '_r4_det': offline(dict(base, deterministic_search=det), 'Round 4 task 3.2 deterministic equivalence run'),
    '_r4_s_all_det': offline(dict(base, deterministic_search=det, candidate_loop_implementation=slices), 'Round 4 task 3.2 deterministic equivalence run, three slices'),
    '_r4_cand': dict(base, candidate_generation_implementation=cand),
    '_r4_cand_cpu': dict(base, candidate_generation_implementation=cand, cpu_affinity=cpu),
    '_r4_plan': dict(base, candidate_generation_implementation=cand, binding_track_reuse=track),
    '_r4_plan_cpu': dict(base, candidate_generation_implementation=cand, binding_track_reuse=track, cpu_affinity=cpu),
    '_r4_percep_r3': dict(base, **percep),
    '_r4_percep_fast': dict(base, **dict(percep, scene_build_implementation='PYTHON_FAST'), binding_track_reuse=track),
    '_r4_percep_nat': dict(base, **dict(percep, scene_build_implementation='PYTHON_FAST', box_recovery_implementation='NATIVE_LIBRARY'),
                           binding_track_reuse=track),
}
for n in (6, 8):
    out[f'_r4_percep_nat_p{n}'] = dict(out['_r4_percep_nat'], box_recovery_processes=n,
                                      box_recovery_processes_basis=B + f': 2.1 child count {n} (configured, not a machine constant)')
EV.mkdir(parents=True, exist_ok=True)
for suffix, v in out.items():
    name = SRC.name.replace('.json', suffix + '.json')
    text = json.dumps(v, ensure_ascii=False, indent=2) + '\n'
    (ROOT / 'outputs/workbench' / name).write_text(text, encoding='utf-8')
    (EV / name).write_text(text, encoding='utf-8')
    print(name)
