"""Quantities taken only from the 7eb37f43 job and its real-frame replays."""
from pathlib import Path
import json
import numpy as np
from unloading_sim.workbench import plan_record


def read(path):
    return json.loads(path.read_text())


def main():
    jobs=Path('/home/jd/eco65-field/20261221-6ef8dfe/outputs/single_carton/jobs')
    job=read(next(jobs.glob('7eb37f43*/job.json')))
    tasks=[jobs.parent/r['task_id'] for r in job['rounds']]
    base=Path('outputs/zx')
    field=[]
    for n,task in enumerate(tasks[:4],1):
        p=plan_record.load(task/'complete-plan.json')
        b=p['target']
        approach=p['segments'][0]['package']['prepared']['points']
        e=p['segments'][2]['package']['evidence']
        field.append(dict(round=n,frame=job['rounds'][n-1]['observation_id'],box=b['detection_index'],
            top_mm=round(1000*b['layer_measurement']['top_m'],2),bottom_mm=round(1000*b['layer_measurement']['bottom_rest_m'],2),
            face=b['grip_face'],cups=len(p['candidate']['active_ids']),
            approach_j5_deg=[round(float(np.degrees(q['q'][4])),2) for q in (approach[0],approach[-1])],
            profile=e['detach_profile'],before_turn_mm=round(1000*e['planner']['loaded_motion']['turn']['straight_m'],1)))
    rhs=next(tasks[3].glob('*-4-0'))
    wrong=read(rhs/'detach-top_grip_front_pull-end-precheck.json')
    wrong=wrong.get('path_failure') or wrong['failure']
    field[3]['longer_pull_endpoint']={k:wrong[k] for k in ['pair','required_pair_clearance_m','surface_distance_m']}
    fifth=[]
    plans=[]
    for root in ['head_final','pair20']:
        p=plan_record.load(base/root/'complete-plan-NOT-EXECUTABLE.json')
        for s in p['segments']:
            assert s['package']['evidence']['sent_path_collision']=='PASS'
        assert p['hardware_execution']=='NOT_RUN'
        e=p['segments'][2]['package']['evidence']
        assert e['detach_profile']=='BASE_Z_THEN_BASE_X'
        x=e['planner']['loaded_motion']['low_carton_detach']
        plans.append(p)
        fifth.append(dict(box=p['target']['detection_index'],full_plan=True,face=p['target']['grip_face'],
                        cups=len(p['candidate']['active_ids']),rise_mm=1000*x['rise_m'],pull_goal_mm=1000*x['outward_m'],
                        previous_receiver_gate=bool(p.get('receiver_drop_assumption',{}).get('conditional_detach'))))
    np.testing.assert_allclose(plans[0]['q_release'],plans[1]['q_start'],rtol=0,atol=1e-9)
    assert fifth[1]['previous_receiver_gate']
    r=read(base/'head_final/replay-report.json')
    assert r['source_record_unchanged']
    refusal=next(x for x in r['field_preparation']['targets'] if x['index']==2)
    assert refusal['rejected']=='REOBSERVE_BOTTOM_ENVELOPE_CONSUMES_RELEASE_GAP'
    left=next((base/'partial').glob('*-2-0'))
    partial=read(left/'partial-only.json')
    for k in ('approach','contact','detach-zx'):
        check=read(left/f'diagnostic-{k}-sent-check.json')
        assert check['native_valid'] and check['legacy_intersection_valid'] and not check['path_failure'] and not check['failure']
    assert not list((base/'partial').glob('complete-plan*.json'))
    fifth.append(dict(box=2,full_plan=False,partial=partial['result'],refusal=refusal['rejected'],margins=refusal['margins'],
                     rise_mm=1000*partial['profile']['rise_m'],pull_goal_mm=1000*partial['profile']['outward_m']))
    pair=read(base/'pair20/checked.json')
    assert pair['diagnostic_budget'] is None and pair['elapsed_s']<20
    return dict(job=job['job_id'],field=field,frame=job['rounds'][4]['observation_id'],height_mm=422,
                fifth=fifth,head_release=r['field_release_check'],next_preplan=pair,original_deadline_s=20,
                sixth='WAIT_FOR_REAL_OBSERVATION',physical_execution='NOT_RUN')


if __name__=='__main__':
    print(json.dumps(main(),ensure_ascii=False,indent=2))
