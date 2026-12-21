"""R6 offline only. R5 is read, never overwritten."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]/'outputs/workbench'
FLAGS = ('rolling_layer', 'streamline_planning', 'strict_pose_budget')
MODES = {'r6': (True, True, True), 'r6-return': (False, True, True),
         'r6-strict': (False, False, True), 'r6-fast': (False, True, False),
         'r6-roll': (True, False, False), 'r6-off': (False, False, False)}

if __name__ == '__main__':
    for mode, values in MODES.items():
        config = json.loads((ROOT/'layered-r5.json').read_text())
        config['layered_pick'].update(zip(FLAGS, values))
        (ROOT/('layered-'+mode+'.json')).write_text(json.dumps(config,ensure_ascii=False,indent=2)+'\n')
