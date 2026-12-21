"""Exercise the real successor process with a saved non-executable head. No device interfaces."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
import json
import sys
import time
import numpy as np

from unloading_sim.workbench import plan_record
from unloading_sim.workbench.contracts import Stamp, DeviceTime, RGBDFrame
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
from unloading_sim.workbench.single_carton import batch, field_layered as field
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.perception import Observation
from unloading_sim.workbench.single_carton.planner import SinglePlanner
from unloading_sim.workbench.single_carton.runtime import released_drop_object, TaskManager
from unloading_sim.workbench.single_carton.plan_process import PlanProcess, policy


def main(config_path, source, target, out, diagnostic_budget=None):
    source, out = Path(source), Path(out).resolve()
    out.mkdir(parents=True,exist_ok=False)
    config=load(Path(config_path))
    config['record_root']=config['execution']['record_root']=str(out)
    def read(name):
        return json.loads((source/(name+'.json')).read_text())
    head=plan_record.load(source/'complete-plan-NOT-EXECUTABLE.json')
    data=read('observation')
    boxes=read('geometry')['boxes']
    scene=read('site-scene')
    with np.load(source/'observation.npz') as img, np.load(source/'segmentation.npz') as masks:
        frame=RGBDFrame(data['observation_id'],data['serial'],data['stream'],data['rgb_number'],data['depth_number'],
            DeviceTime(),DeviceTime(),replace(Stamp.receive(),received_monotonic_ns=data['stamp']['received_monotonic_ns']),
            data['intrinsics'],data['depth_scale_m'],img['rgb'],img['depth'])
        result=NS(observation_id=frame.observation_id,masks={int(k[5:]):masks[k] for k in masks.files})
    obs=Observation(frame,tuple(data['q_start']),tuple(data['q_capture']),dict(source='LIVE'),(),data['generation'],
                    data['T_world_camera'],data['T_world_tcp_start'],lift_state=data['lift_state'],lift_evidence=data['lift_evidence'])
    field.verified_height(config,obs)
    ins=Installation.load(config['execution']['installation'])
    model=CoordinateModel(URDF,URDF_SHA,ins.world_from_base,ins.tool)
    planner=SinglePlanner(config,load_mapping(config['execution']['mapping']),Authority('eco65_single_carton_segment_v1'),model)
    process=PlanProcess(config,planner,policy(config))
    try:
        planner.build()
        assert process.ready.wait(240) and not process.error,process.status()
        print('ready',flush=True)
        field.check_plan(planner,head)
        planner.next_drop_obstacle=field.landing_obstacle(head,released_drop_object(head,'head'))
        taken=[head['target']['id']]
        setting=config['continuous_job']['batch']
        predicted,remaining,_=batch.predicted_scene(scene,boxes,taken,np.asarray(obs.world_camera)[:3,3],
            hidden_behind=setting.get('hidden_behind_taken'),taken_pieces=setting.get('taken_carton_pieces'))
        head_record=dict(observation=obs,boxes=boxes,task_id='head',result=result)
        manager=NS(planner=planner,plan_process=process,plan=head,config=config,model=model,
            backend=NS(observation_generation=obs.generation),lift_height_changed=lambda _:None)
        budget=float(diagnostic_budget or setting['preplan_budget']['max_s'])
        started=time.monotonic()
        targets=[int(i) for i in str(target).split(',')]
        handle=TaskManager.preplan(manager,targets,q_start=field.successor_start(head),boxes=remaining,
            scene=predicted,head=head_record,batch=dict(taken=taken,remaining=list(targets)),
            deadline=started+budget,return_j1_rad=head['q_return'][0],progress=print)
        pre=handle['preplan']
        preview=field.check_handover(manager,head_record,handle,'head',preview=True)
        assert pre._reply is None
        cost=field.compare_routes(head,preview,planner,3.)
        field.check_handover(manager,head_record,handle,'head')
        plan=pre.promote()
        for seg in plan['segments']:
            planner.authority.verify(seg['package'],planner.binding())
        plan_record.write(out/'complete-plan-NOT-EXECUTABLE.json',plan,default=str)
        evidence=dict(diagnostic_budget=diagnostic_budget,elapsed_s=time.monotonic()-started,
                      release=field.check_plan(planner,plan),stages=[x['stage'] for x in plan['segments']],
                      physical_acceptance='NOT_RUN',route_if_ready=cost['route'],saving_s=cost['saving_s'])
        handle['journal'].close()
        print(json.dumps(evidence))
        (out/'checked.json').write_text(json.dumps(evidence,indent=2))
    finally:
        process.close()
        planner.authority.invalidate()
        planner.close()


if __name__=='__main__':
    main(*sys.argv[1:])
