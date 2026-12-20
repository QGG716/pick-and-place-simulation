"""Reproduce the offline R2 config from the original local variant."""
import json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
source=ROOT/'outputs/workbench/layered.json'
c=json.loads(source.read_text())
c['layered_pick'].update(lift_187_record_only=True,prepare_per_layer=True,
                        separate_preparation_budget=True,second_top_reachable_max_seals=True,
                        lift_transverse_record_only=True)
c['layered_pick']['basis'] += ' | User 2026-12-20 second round and transverse belts record-only during lift. Offline only.'
out=ROOT/'outputs/workbench/layered-r2.json'
out.write_text(json.dumps(c,ensure_ascii=False,indent=2)+'\n')
print(out)
