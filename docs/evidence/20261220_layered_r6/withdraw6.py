"""Separate offline counterfactual. Require an audited withdrawal on every release."""
from pathlib import Path
import sys

import numpy as np
from replay import read, save
from audit import quality, trajectory
from chain6 import group, SEALED


def run(root):
    root=root.resolve()
    assert root.is_relative_to(Path('outputs').resolve())
    root.mkdir(parents=True)
    config=read(Path('outputs/workbench/layered-r6.json'))
    config['cycle_structure'].update(withdraw='LIN_OFF_RELEASED_CARTON',
        withdraw_basis='OFFLINE_R6_INJECT_MANDATORY_WITHDRAW_BEFORE_DIRECT')
    variant=root/'mandatory-withdraw.json'
    save(variant,config)
    pool=[]
    rows=[]
    try:
        for key in ('e324c69d-0','synthetic-3','b3107332-1'):
            group(root,key,variant,pool)
            log=root/(key+'-timeline.json')
            log.with_suffix('.sha256').write_text(SEALED.pop(log)+'\n')
            data=read(log)
            events=data['events']
            result=dict(key=key,path=str(log),stop=data['stop'],direct=[],errors=[])
            for i,e in enumerate(events):
                if e.get('error'):
                    result['errors'].append(e['error'][:300])
                if e['status']!='PLAN_READY':
                    continue
                quality(root/e['key'],e)
                link=e['link']
                assert 'withdraw' in e['executed_motion']
                if link['route']!='DIRECT':
                    continue
                plan=trajectory(root/e['key'])
                segment=plan['segments'][-2]
                assert segment['stage']==link['start_at']=='withdraw'
                assert segment['package']['evidence']['sent_path_collision']=='PASS'
                q=segment['package']['prepared']['points'][-1]['q']
                release=plan['segments'][-1]['package']['evidence']['released_carton']
                landed=release['landed']['released_carton']
                obstacle=link['condition']['previous_drop']['object']
                assert obstacle['id']==link['previous_landing_id']
                assert obstacle['size']==landed['size']
                np.testing.assert_allclose(obstacle['pose'],landed['pose'],rtol=0,atol=1e-8)
                assert {'approach','contact'}<=set(link['condition']['stages_with_previous_drop'])
                assert np.max(np.abs(np.subtract(q,e['q_release'])))>1e-4
                nxt=events[i+1]
                assert nxt['chain_start_source']=='AUDITED_WITHDRAW'
                for actual in (link['q'],nxt['q_start'],e['simulation']['q_end']):
                    np.testing.assert_allclose(actual,q,rtol=0,atol=1e-7)
                result['direct'].append(dict(q_release=e['q_release'],q_withdraw=q,next_start=nxt['q_start'],
                    withdraw_s=e['executed_motion']['withdraw'],previous_drop=obstacle,
                    support=e['chosen']['landing']['support_id'],from_box=e['target'],to_box=nxt['target']))
            rows.append(result)
            save(root/'summary.json',rows)
            if result['direct']:
                return
    finally:
        for worker in pool:
            worker.close()
            worker.wait_closed(60.)
    raise AssertionError('NO_AUDITED_WITHDRAWAL_FOLLOWED_BY_DIRECT')

if __name__=='__main__':
    run(Path(sys.argv[1]))
