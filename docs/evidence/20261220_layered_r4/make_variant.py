import json
from pathlib import Path

root = Path(__file__).resolve().parents[3] / 'outputs/workbench'
config = json.loads((root / 'layered-r3.json').read_text())
config['layered_pick'].update(lift_stack_record_only=True, upper_followup_transverse=True,
                              refine_top_reach=True, low_belt_transfer=True, refresh_hidden_top=True)
(root / 'layered-r4.json').write_text(json.dumps(config, ensure_ascii=False, indent=2)+'\n')
