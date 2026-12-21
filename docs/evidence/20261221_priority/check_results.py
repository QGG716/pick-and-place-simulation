"""Verify original measurements, first choices, audits, handover and all commanded joint samples."""
from pathlib import Path
import sys
import json
import numpy as np
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton.detach_priority import SHORT, LOW_DETACH


def read(path):
    return json.loads(path.read_text())


def check(z, old):
    plans = {}
    results = {}
    for name in ['base4','new4','alt4','new5','baseNext5','next5','repeatNext5']:
        root = z/name
        p = plans[name] = plan_record.load(root/'complete-plan-NOT-EXECUTABLE.json')
        assert p['hardware_execution']=='NOT_RUN'
        assert all(s['package']['evidence']['sent_path_collision']=='PASS' for s in p['segments'])
        evidence=p['segments'][2]['package']['evidence']
        result=results[name]=dict(target=p['target']['id'],profile=evidence['detach_profile'])
        assert result['profile']==(SHORT if name.endswith('4') else LOW_DETACH)
        search=read(next(root.rglob('*-layered-search.json')))
        assert search['planning_order']==[0] and search['candidates'][0]['result']=='FULL_PLAN_PASSED'
        result['planned_grasps']=len(search['planning_order'])
        if not name.startswith('base'):
            hit=read(next(root.rglob('detach-priority.json')))
            assert hit['profile']==result['profile']
            result['match']=hit
        log=(z/(name+'.log')).read_text()
        if name.endswith('4'):
            result['pulls']=log.count('原生规划 detach-top_grip_front_pull')
            assert result['pulls']==(2 if name=='base4' else 1)
        else:
            result['pulls']=log.count('原生规划 detach-zx-outward')
            assert result['pulls']==log.count('原生规划 detach-zx-lift')==(2 if name=='baseNext5' else 1)
        if (root/'replay-report.json').exists():
            r=read(root/'replay-report.json')
            assert r['source_record_unchanged']
            result['seconds']=r['plan_cycle_entry']['entry_to_plan_ready_s']
            release=r['field_release_check']
        else:
            r=read(root/'checked.json')
            assert r['diagnostic_budget'] is None and r['elapsed_s']<20
            result['seconds']=r['elapsed_s']
            release=r['release']
        assert release['receiver']=='layout_part_356' and abs(release['gap_m']-.05)<1e-6
        if name in ('next5','repeatNext5'):
            gate=p['receiver_drop_assumption']
            assert gate['conditional_detach'] and gate['stages_with_previous_drop']==['approach','contact']
            occupied=read(next(root.rglob('detach-zx-sent-check.json')))
            failure=occupied.get('path_failure') or occupied['failure']
            assert set(failure['pair'])=={result['target'],gate['previous_drop']['object']['id']}
            clear=read(next(root.rglob('detach-zx-cleared-sent-check.json')))
            assert clear['native_valid'] and clear['legacy_intersection_valid']
            assert not clear.get('path_failure') and not clear.get('failure')
            assert evidence['planner']['loaded_motion']['detach_record']=='detach-zx-cleared'
            np.testing.assert_allclose(p['q_start'],plans['new5']['q_release'],atol=1.e-9,rtol=0)
            result['conditional_detach']=True
    assert results['alt4']['target']!=results['new4']['target']
    plans['original5']=plan_record.load(old/'head_final/complete-plan-NOT-EXECUTABLE.json')
    for name,base in [('new4','base4'),('new5','original5'),('next5','baseNext5'),('repeatNext5','baseNext5')]:
        counts=[]
        a,b=plans[name],plans[base]
        assert len(a['segments'])==len(b['segments'])==4
        for current,previous in zip(a['segments'],b['segments']):
            assert current['stage']==previous['stage']
            def joints(s):
                return [r['q'] for r in s['package']['prepared']['points']]
            np.testing.assert_array_equal(joints(current),joints(previous))
            counts.append(len(joints(current)))
        results[name]['identical_joint_samples_per_stage']=counts
    rows=read(z/'new5/replay-report.json')['field_preparation']['targets']
    left=next(r for r in rows if r['index']==2)
    assert left['rejected']=='REOBSERVE_BOTTOM_ENVELOPE_CONSUMES_RELEASE_GAP'
    assert all(r['remaining_m']<0 for r in left['margins'])
    results['left5']=dict(status=left['rejected'],remaining_mm=1000*left['margins'][0]['remaining_m'])
    return dict(physical_execution='NOT_RUN',results=results)


if __name__=='__main__':
    print(json.dumps(check(*map(Path,sys.argv[1:])),indent=2,ensure_ascii=False))
