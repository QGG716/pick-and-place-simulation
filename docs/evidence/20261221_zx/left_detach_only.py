"""Offline, obstruction diagnostic only. Stop before release search. No execution permit or hardware."""
import sys
import json
from pathlib import Path
from unittest.mock import patch

from unloading_sim.workbench.single_carton import field_layered
from unloading_sim.workbench.single_carton.planner import SinglePlanner
from unloading_sim.workbench.single_carton.layered import LOW_DETACH

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'tools'))
import replay_single_carton_record as replay

prepare=field_layered.prepare


def prep_only(config,*args,**kwargs):
    # Verify the normal refusal, then bind only for the independent partial-path audit.
    try:
        prepare(config,*args,**kwargs)
    except ValueError as exc:
        if str(exc)!='FIELD_LAYER_REOBSERVE:REOBSERVE_BOTTOM_ENVELOPE_CONSUMES_RELEASE_GAP':
            raise
    else:
        raise ValueError('EXPECTED_RELEASE_GAP_REFUSAL')
    partial=dict(config,layered_pick=dict(config['layered_pick'],low_belt_transfer=False))
    return prepare(partial,*args,**kwargs)


def stop_before_transfer(self,q,qe,r,name,world,box,candidate,sub,progress,cancelled,plan,scale,primary,release_supports,
                         clients=None,extraction=None,**kwargs):
    if name!=LOW_DETACH or extraction is None:
        raise ValueError('NO_OTHER_PROFILE_IN_DIAGNOSTIC')
    for s in (r['approach'],r['contact'],extraction):
        self.sent_check(dict(s,record='diagnostic-'+s['record']),sub,progress,cancelled,workers=[primary])
    (sub/'partial-only.json').write_text(json.dumps(dict(result='APPROACH_CONTACT_ZX_DETACH_ONLY',
        profile=extraction['low_carton_detach'],release='REJECTED_NOT_PLANNED',physical_execution='NOT_RUN'),
        indent=2,ensure_ascii=False))
    raise ValueError('DIAGNOSTIC_STOP_BEFORE_RELEASE_SEARCH')


if __name__=='__main__':
    source,config,out=map(Path,sys.argv[1:])
    assert json.loads((source/'observation.json').read_text())['observation_id'].startswith('6efe0083-')
    sys.argv=['replay_single_carton_record.py',str(source),'--config',str(config),'--output',str(out),
              '--targets','2','--frozen-scene','--prewarm-workers','--plan-cycle-entry','--planning-deadline-s','90']
    with patch.object(field_layered,'prepare',prep_only),patch.object(SinglePlanner,'region_transfer',stop_before_transfer),\
         patch.object(SinglePlanner,'allowed_detach_goals',lambda *args:[]):
        replay.main()
    assert not list(out.glob('complete-plan*.json'))
