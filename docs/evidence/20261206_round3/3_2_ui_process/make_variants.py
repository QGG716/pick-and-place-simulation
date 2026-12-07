#!/usr/bin/env python3
"""Round 3 task 3.2: the merged variant with the three UI-process switches on
(single_carton.field_obsR_software_gap_20261207_ui.json, offline e2e measurement and candidate for the field)."""
import json, pathlib
ROOT = pathlib.Path(__file__).resolve().parents[4]
SRC = ROOT / 'outputs/workbench/single_carton.field_obsR_software_gap_20261207.json'
OUT = ROOT / 'outputs/workbench/single_carton.field_obsR_software_gap_20261207_ui.json'
B = 'Round 3 task 3.2 (2026-12-06): no Python work of the batch head in the UI process while a cycle runs (field job eb2f57f6)'
v = json.loads(SRC.read_text(encoding='utf-8'))
v['record_only_audits'] = dict(v['record_only_audits'], runner=dict(mode='PLAN_PROCESS', basis=B))
v['rejected_contact_evidence'] = dict(v['rejected_contact_evidence'], writer=dict(mode='CHILD_PROCESS', basis=B))
v['ui_gc'] = dict(mode='COLLECT_FREEZE_BEFORE_CYCLE', basis=B + '; gc.collect + gc.freeze at PLAN_READY before each cycle')
v['field_variant_basis'] = v['field_variant_basis'].replace('Round 3 task eco65_software_gap_round3_20261206.md section 3.1: merged variant',
    'Round 3 task eco65_software_gap_round3_20261206.md sections 3.1 + 3.2: merged variant with record_only_audits.runner PLAN_PROCESS, '
    'rejected_contact_evidence.writer CHILD_PROCESS and ui_gc COLLECT_FREEZE_BEFORE_CYCLE;', 1)
text = json.dumps(v, ensure_ascii=False, indent=2) + '\n'
OUT.write_text(text, encoding='utf-8')
(pathlib.Path(__file__).parent / 'variants').mkdir(exist_ok=True)
(pathlib.Path(__file__).parent / 'variants' / OUT.name).write_text(text, encoding='utf-8')
print(OUT)
