"""Reconstruct the third-to-fourth handover using saved plans and local stubs only."""
from pathlib import Path
from threading import Event
from types import SimpleNamespace as NS
import json,sys
import numpy as np
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.continuous.job import ContinuousJob
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton import field_layered as fl,motion_limits as ml
from unloading_sim.workbench.single_carton.vacuum import DEBUG_REMOVAL

def read(path):
    return json.loads(path.read_text())

def events(t):
    return [json.loads(s) for s in (t/'events.jsonl').read_text().splitlines()]

def replay(root, new_config=None):
    j=read(root/'job.json')
    records=root.parents[1]
    a_dir=records/j['rounds'][2]['task_id']
    pre=next(e for e in events(root) if e['kind']=='batch_preplan_finished')
    assert pre['batch']==3 and pre['planned']
    b_dir=next(p for p in records.glob('*/field-layered-ticket.json') if
        (p.parent/'events.jsonl').exists() and any(e.get('batch_head_task_id')==a_dir.name for e in events(p.parent))).parent
    a=plan_record.load(a_dir/'complete-plan.json')
    b=plan_record.load(b_dir/'complete-plan.json')
    old=next(e for e in events(a_dir) if e['kind']=='next_carton_start_decision')
    assert old['reason']=='PRESSURE_UNCONFIRMED_REOBSERVE'
    now=old['host_monotonic_s']
    ready=next(e['host_monotonic_s'] for e in events(b_dir) if e['kind']=='planning')
    frame=read(a_dir/'observation.json')
    obs=NS(generation=frame['generation'],frame=NS(observation_id=frame['observation_id']),lift_state=frame['lift_state'])
    c=load(Path(j['config_path']))
    v,acc=ml.joint_limits_rad(ml.settings(c['motion_limits']))
    pl=NS(limits=NS(arrays=lambda:(None,None,np.array(v),np.array(acc))),site=c,authority=NS(session='replay'),task_generation=1)
    job=ContinuousJob.__new__(ContinuousJob)
    job.manager=NS(lift_height_changed=lambda _:False,backend=NS(observation_generation=obs.generation),plan=a,planner=pl)
    job.config=c;job.settings=c['continuous_job'];job.clock=lambda:now;job.stop_requested=Event()
    head=dict(observation=obs,frame_s=frame['stamp']['received_monotonic_ns']/1e9)
    preview=NS(session='replay',generation=1,preview=fl.route_preview(b))
    handle=dict(observation=obs,preplan=preview,plan_ready_s=ready,task_id=b_dir.name)
    holder=dict(set=True,pre=dict(previous_task=a_dir.name,handle=handle,direct=True,thread=NS(is_alive=lambda:False),cancel=Event()))
    status=read(a_dir/'result.json')
    cyc=NS(grip_failed=False,clock=job.clock,entered=now-old['waited_s'],record_only=True,plan=a,
           release_s=status['release_confirmed_monotonic_s'],release_attempted=status['cycle_release_command_attempted'],
           release_confirmed=status['release_confirmed'],release_sent=status['cycle_release_command_sent'],
           vacuum=NS(holding=status['holding'],check_shared_board=lambda:None),record=lambda **kw:None,
           pressure_evidence=lambda:status['pressure_evidence'])
    original=job._next_start_decision(holder,head,cyc,old['q_actual'])
    assert original['reason']==old['reason'];holder['pre']['cancel'].clear()
    if new_config is None:
        c['vacuum']['debug_carton_removal']=dict(mode=DEBUG_REMOVAL,basis='offline')
    else:
        site=load(new_config)
        assert site['vacuum']['debug_carton_removal']['mode']==DEBUG_REMOVAL
        assert site['motion_limits']==c['motion_limits']
        job.config=pl.site=site
        job.settings=site['continuous_job']
    cyc.debug_removal=True
    outcome=job._next_start_decision(holder,head,cyc,old['q_actual'])
    assert outcome['action']=='DIRECT' and not holder['pre']['cancel'].is_set()
    return dict(scope='DECISION_REPLAY_ONLY_STABLE_SESSION_AND_HEIGHT_ASSUMED',motion='NOT_RUN',
                previous=original,debug=outcome,ready_before_decision_s=now-ready)
if __name__=='__main__':
    print(json.dumps(replay(*map(Path,sys.argv[1:])),indent=2))
