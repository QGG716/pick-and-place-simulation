"""Create standalone offline variants without modifying R4 or any field file."""
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[3]/'outputs/workbench'
SWITCHES=('defer_first_top','compact_candidates','batch_lift_envelope',
          'omit_lift_diagnostics','reuse_identical_audits','direct_layer_pair')
MODES={'r5-off':0,'r5-order':1,'r5-compact':2,'r5-diag':3,'r5-main':4,'r5':6}


def make():
    for variant, n in MODES.items():
        config=json.loads((ROOT/'layered-r4.json').read_text())
        config['layered_pick'].update({name:i<n for i,name in enumerate(SWITCHES)})
        (ROOT/('layered-'+variant+'.json')).write_text(json.dumps(config,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':
    make()
