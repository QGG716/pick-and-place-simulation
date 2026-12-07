#!/usr/bin/env python3
"""Round 4 dated field variant single_carton.field_obsR_software_gap_20261208.json (user decision D12 2026-12-06: "carries only
switches that passed equivalence and gain beyond the 0.17 s pairing noise").

Base: round 3's field candidate single_carton.field_obsR_software_gap_20261207_ui_sweep.json (merged variant + round 3 3.2
UI-process switches + batch_recheck_sweep; round 3 left the result-unchanged perception switches to this variant).
Added (each byte/bit identical on field records, each gaining more than 0.17 s against the base's setting):
  box_recovery_early_reject CLIPPED_MASK_SKIPS_MEASUREMENT + box_recovery_implementation PYTHON_VECTORIZED (round 3 5.2/5.3:
      54/54 identical; 4 children 1.013 -> 0.744 s per frame); real path in round 4 queue A (with the scene switch below)
  scene_build_implementation PYTHON_FAST (round 4 2.3: 54/54 scenes byte-identical, build_scene serial median 1.381 -> 1.036 s
      against PYTHON)
  binding_track_reuse (round 4 3.3, AGENTS 3f rule: perceive's layout merge 0.214 -> 0.059 s; queue C 0a 25/25 identical,
      planning before-search unchanged 0.483 -> 0.488 s). Scene PYTHON_FAST and binding_track_reuse were measured on the real
      path as one step (queue B: -0.304 s paired median, 25/25 frames faster); by segment -0.147 s (build_scene) and -0.155 s
      (merge_layout, spread p95 - median 0.008 s), each alone below 0.17 s - kept as a pair, written up for the user (README).
Not added: box_recovery_implementation NATIVE_LIBRARY (identical, but -0.08 s against PYTHON_VECTORIZED on the real path, below
the noise; needs the dev19 library), box_recovery_transport SHARED_MEMORY (round 3 5.4: no gain), candidate_generation
PYTHON_BATCHED (-0.076 s paired median), cpu_affinity (round 3 4.2: -0.07 s), the lane slices (round 3 4.1 / round 4 3.2:
slower), detach_profile_switch (a criterion change, the user's decision).
Writes outputs/workbench/<name> (ignored, as every field variant) and a copy under docs/evidence/20261206_round4/variants.
"""
import json, pathlib
ROOT = pathlib.Path(__file__).resolve().parents[4]
SRC = ROOT / 'outputs/workbench/single_carton.field_obsR_software_gap_20261207_ui_sweep.json'
NAME = 'single_carton.field_obsR_software_gap_20261208.json'
B = 'Round 4 (user decision D12 2026-12-06, task_eco65_software_gap_round4_20261206.md)'
v = json.loads(SRC.read_text(encoding='utf-8'))
added = dict(
    box_recovery_early_reject=dict(mode='CLIPPED_MASK_SKIPS_MEASUREMENT',
        basis=B + ': round 3 5.2 switch, 54/54 field frames identical (docs/evidence/20261206_round3/5_2_early_reject)'),
    box_recovery_implementation='PYTHON_VECTORIZED',
    scene_build_implementation='PYTHON_FAST',
    binding_track_reuse=dict(mode='REUSE_WHILE_DEV_INO_SIZE_MTIME_NS_CTIME_NS_UNCHANGED',
        basis=B + ': 3.3 track() reuses the AGENTS 3f stored hash (layout merge and plan layout check); real path with scene PYTHON_FAST as one step -0.304 s paired (queue B), 0a 25/25 identical (queue C)'),
)
for k in added:
    assert v.get(k) is None, f'{k} already set in the base'
v.update(added)
v['field_variant_basis'] = (B + ': round 3 field candidate 20261207_ui_sweep plus the result-unchanged switches that gained more than '
    'the 0.17 s pairing noise: box_recovery_early_reject + box_recovery_implementation PYTHON_VECTORIZED (round 3 5.2/5.3), '
    'scene_build_implementation PYTHON_FAST (round 4 2.3), binding_track_reuse (round 4 3.3); evidence '
    'docs/evidence/20261206_round4/README.md. Base: ' + v['field_variant_basis'])
text = json.dumps(v, ensure_ascii=False, indent=2) + '\n'
for d in (ROOT / 'outputs/workbench', ROOT / 'docs/evidence/20261206_round4/variants'):
    (d / NAME).write_text(text, encoding='utf-8')
print(NAME, sorted(added))
