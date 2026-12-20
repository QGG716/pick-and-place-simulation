"""Replay preparation up to the actual sweep call. Repeat independently of motion planning."""
import json
from pathlib import Path
import sys
import time
import numpy as np
from types import SimpleNamespace as NS

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'20261220_layered_r3'))
from replay import cases, inputs, save
from unloading_sim.workbench.single_carton import layered_job as job, layered_lift as ll
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.planner import SinglePlanner
from unloading_sim.workbench.single_carton.lift_height import offline_state
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA, ROOT
from unloading_sim.workbench.coordinates import Installation, CoordinateModel


def tasks():
    config=load(ROOT/'outputs/workbench/layered-r4.json')
    installation=Installation.load(config['execution']['installation'])
    model=CoordinateModel(URDF,URDF_SHA,installation.world_from_base,installation.tool)
    planner=SinglePlanner(config,load_mapping(config['execution']['mapping']),Authority('eco65_single_carton_segment_v1'),model)
    planner.build()
    try:
        for c in cases():
            obs,scene,boxes,head=inputs(c)
            target=next(b for b in boxes if b['detection_index']==c['target'])
            faces,details=job.frozen_faces(head,obs,target,config['layered_pick'])
            if not faces or not job.lr.transverse(details['height']):
                continue
            cfg,state=offline_state(config,ROOT,obs.get('lift_state'))
            cfg=ll.simulated_config(cfg)
            height=ll.LiftHeight(cfg,ROOT)
            gap=cfg['pair_clearance']['clearance_m']
            if all(job.release_margin(f,height.sensor['uncertainty_m'],gap)['remaining_m']<=0 for f in faces):
                continue
            session=job.LayerSession()
            session.select(faces,boxes,cfg['layered_pick']['upper_from_m'])
            limits=ll.travel(height)
            mm=ll.board_target(height,limits,state['h_m'])
            lo,hi=limits['h_m']
            a,b=(job.lr.surfaces(height,h,planner.release_policy) for h in (lo,hi))
            requests={u['id']:ll.target(session.bottom,u['top_z_m'],v['top_z_m']) for u,v in zip(a,b)}
            first=job.lr.points(faces,planner.release_policy,[x for x in a if requests[x['id']]['target_m'] is not None])[0]['receiver']
            desired=ll.board_target(height,limits,lo+(requests[first['id']]['target_m']-first['top_z_m'])/height.T_base_cad[2,1])
            if abs(desired-mm)<=job.lift.settings(cfg)['arrival_tolerance_mm']:
                continue
            yield c['key'],planner,(height,obs['q_start'],height.canonical(mm)['h_m'],height.canonical(desired)['h_m'],boxes+faces,scene)
    finally:
        planner.close()


def equal(x,y):
    if isinstance(x,dict):
        assert x.keys()==y.keys(),(x.keys(),y.keys())
        for key in x:equal(x[key],y[key])
    elif isinstance(x,list):
        assert len(x)==len(y)
        for a,b in zip(x,y):equal(a,b)
    elif type(x)==float:
        assert abs(x-y)<=1e-10,(x,y)
    else:
        assert x==y,(x,y)


def comparable(r,omit):
    return {k:comparable(v,omit) for k,v in r.items()
            if k!='geometry_cache' and (not omit or k not in ('diagnostic_sampling','samples'))} if isinstance(r,dict) else (
        [comparable(v,omit) for v in r] if isinstance(r,list) else r)


def main(path):
    rows=[]
    assert not path.exists()
    for key,p,args in tasks():
        row=dict(key=key,repeats=[])
        for turn in range(4):
            times={}
            for mode in ('scalar','batch','normal'):
                p.site['layered_pick'].update(batch_lift_envelope=mode!='scalar',omit_lift_diagnostics=mode=='normal')
                start,cpu=time.monotonic(),time.thread_time()
                r=ll.sweep(p,*args)
                stats=r['geometry_cache']
                times[mode]=dict(cpu_s=time.thread_time()-cpu,wall_s=time.monotonic()-start,
                                 boxes_cpu_s=stats['cpu_s'],counts=stats['diagnostics'])
                if mode=='scalar':
                    ref=r
                else:
                    omit=mode=='normal'
                    equal(comparable(ref,omit),comparable(r,omit))
                    if omit:
                        assert all(x['samples']==0 for x in stats['diagnostics'].values())
                        assert all(x['diagnostic_sampling']=='NOT_SAMPLED' for x in
                                   r['record_only']+r['record_only_robot_findings'])
                if turn==1:
                    row[mode]=r
            if turn:
                row['repeats'].append(times)
        rows.append(row)
        print(key,r['status'],len(r['record_only']),flush=True)
        save(path,rows)
    assert len(rows)==13


if __name__=='__main__':
    main(Path(sys.argv[1]))
