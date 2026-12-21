"""Verify exact branch evidence, measurements and immutable source identity across four captures."""
from pathlib import Path
import sys
import json
import numpy as np
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton import wrist_priority as wp


def read(p):
    return json.loads(p.read_text())


def check(out,review):
    cases=read(review/'upper-front/results.json')['cases']
    for name,ex in zip(('evening1','evening0','afternoon1','minusZ','afternoon0'),cases,strict=True):
        f=out/name if name=='minusZ' else out/'p0'/name
        report=read(f/'replay-report.json')
        state=report['plan_cycle_entry']
        p=plan_record.load(f/'complete-plan-NOT-EXECUTABLE.json')
        assert report['source_record_unchanged'] and report['task_id']==ex['task_id']
        assert state['outcome']=='PLAN_READY' and state['permits_invalidated_before_return']
        assert report['field_release_check'] and p['full_path_validated'] and p['candidate_index']==0
        assert p['target']['id'].split('-carton')[0]==ex['frame']
        assert p['candidate']['contact_search']['single_contact']['long_side_toward']==ex['long_side']
        assert len(p['candidate']['active_ids'])==9 and p['target']['grip_face']=='front'
        assert [s['stage'] for s in p['segments']]==['approach','contact','detach_transfer','return_empty']
        assert all(s['package']['evidence']['sent_path_collision']=='PASS' for s in p['segments'])
        ledger=read(next(f.glob('*layered-search.json')))
        assert ledger['counts']['concrete_poses']==1 and ledger['planning_order']==[0]
        assert [v['seed_count'] for v in ledger['native_dispatches'] if v['name']=='approach-endpoint-ik']==[65]
        score=wp.score([s['package'] for s in p['segments']],p['posture_preference'])
        assert np.allclose(score['approach']['joints_deg'],ex['approach_travel_deg'],atol=.01)
        assert abs(score['approach']['tcp_rotation_deg']-ex['approach_tool_rotation_deg'])<.01
        assert score['full']['j5_range_deg'][0]>0 and abs(score['duration_s']-ex['duration_s'])<.01
        if name!='minusZ':
            ev=p['segments'][2]['package']['evidence']
            assert ev['detach_outward_rise']['amount_m']==ex['rise_m']
            assert ev['straight_detach_lin']['sent_path_collision']=='PASS'
            match=ledger['front_matches'][0]
            assert match['applied'] and match['source']==ex['match']
            req=read(f/(p['target']['id']+'-0')/(ev['straight_detach_lin']['record']+'-native.json'))['request']
            assert np.allclose(match['goal'],req['goal_pose']) and match['requested_rise_m']==ex['rise_m']
        print(name,ex['long_side'],score['approach']['joints_deg'][3:],score['duration_s'])


if __name__=='__main__':
    check(*map(Path,sys.argv[1:]))
