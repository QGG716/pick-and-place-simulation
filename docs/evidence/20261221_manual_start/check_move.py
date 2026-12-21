"""Replay a saved scene in an isolated planner with an ephemeral authority. No device interfaces."""
from dataclasses import replace
from pathlib import Path
import json
import sys
import numpy as np

from unloading_sim.workbench.contracts import Stamp, DeviceTime, RGBDFrame
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
from unloading_sim.workbench.single_carton import manual_start
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.perception import Observation
from unloading_sim.workbench.single_carton.planner import SinglePlanner


def main(config_path, source, out):
    source, out = Path(source), Path(out).resolve()
    out.mkdir(parents=True,exist_ok=False)
    config=load(Path(config_path))
    config['record_root']=config['execution']['record_root']=str(out)
    def read(name):
        return json.loads((source/(name+'.json')).read_text())
    data=read('observation')
    boxes=read('geometry')['boxes']
    scene=read('site-scene')
    with np.load(source/'observation.npz') as img:
        frame=RGBDFrame(data['observation_id'],data['serial'],data['stream'],data['rgb_number'],data['depth_number'],
            DeviceTime(),DeviceTime(),replace(Stamp.receive(),received_monotonic_ns=data['stamp']['received_monotonic_ns']),
            data['intrinsics'],data['depth_scale_m'],img['rgb'],img['depth'])
    obs=Observation(frame,tuple(data['q_start']),tuple(data['q_capture']),dict(source='LIVE'),(),data['generation'],
                    data['T_world_camera'],data['T_world_tcp_start'],lift_state=data['lift_state'],lift_evidence=data['lift_evidence'])
    ins=Installation.load(config['execution']['installation'])
    model=CoordinateModel(URDF,URDF_SHA,ins.world_from_base,ins.tool)
    planner=SinglePlanner(config,load_mapping(config['execution']['mapping']),Authority('eco65_single_carton_segment_v1'),model)
    try:
        planner.build()
        result=manual_start.plan(planner,obs,boxes,out,lambda text:print(text,flush=True),lambda:False,scene)
        package=result['segments'][0]['package']
        planner.authority.verify(package,planner.binding())
        prepared=package['prepared']
        path=np.asarray([x['q'] for x in prepared['points']])
        assert prepared['start_joint_check']['enabled'] and result['sent_path_collision']=='PASS'
        assert np.max(abs(path[0]-obs.q_start)) < 1e-7
        assert np.max(abs(path[-1]-np.deg2rad(manual_start.GOAL_DEG))) < 1e-7
        print(json.dumps(dict(source=source.name,boxes=len(boxes),obstacles=len(scene['world']),
              start_deg=np.rad2deg(path[0]).round(3).tolist(),goal_deg=np.rad2deg(path[-1]).round(3).tolist(),
              duration_s=result['duration_s'],points=len(path),collision=result['sent_path_collision'],
              execution='NOT_RUN'),ensure_ascii=False),flush=True)
    finally:
        planner.authority.invalidate()
        planner.close()


if __name__=='__main__':
    main(*sys.argv[1:])
