"""Count distinct local transforms at the actual R4/R5 scoring and analytical reach lines.

Replay only the slots requested by the corresponding measured run. No IK,
motion planner, execution, timing inference or mutation of a replay file.
"""
from pathlib import Path
import inspect
import json
import sys
import numpy as np

from sweeps import cases, inputs, job, load, ROOT, SinglePlanner, Installation, CoordinateModel, URDF, URDF_SHA, Authority, load_mapping
from unloading_sim.workbench.single_carton import layered_direct as direct

lines,first=inspect.getsourcelines(direct.choose)
places={first+i for i,line in enumerate(lines) if 'score=(-count' in line or 'if any(np.linalg.norm(xy-c)' in line}


def replay(root,mode):
    cfg=load(ROOT/'outputs/workbench'/('layered-r4.json' if mode=='r4' else 'layered-r5.json'))
    installation=Installation.load(cfg['execution']['installation'])
    model=CoordinateModel(URDF,URDF_SHA,installation.world_from_base,installation.tool)
    planner=SinglePlanner(cfg,load_mapping(cfg['execution']['mapping']),Authority('eco65_single_carton_segment_v1'),model)
    planner.build()
    planner.layered_active=True
    results={}
    try:
        for c in cases():
            key=c['key']
            d=root/mode/'main'/key
            if 'INPUT_CHANGED' in json.loads((d/'result.json').read_text()).get('error',''):
                d=root/'recheck/main'/key
            report=max((json.loads(f.read_text()) for f in (d/'plan').rglob('*layered-search.json')),
                key=lambda r:len(r['candidates']),default={})
            if not report:
                results[key]=0
                continue
            obs,_,boxes,head=inputs(c)
            target=next(b for b in boxes if b['detection_index']==c['target'])
            faces,_=job.frozen_faces(head,obs,target,cfg['layered_pick'])
            planner.wrist_reference=obs['q_start']
            planner.direct_observation_id=obs['observation_id']
            planner.direct_pose_ledgers={}
            positions=set()
            def trace(frame,event,arg):
                if frame.f_code is not direct.choose.__code__:return
                if event=='line' and frame.f_lineno in places:
                    v=frame.f_locals
                    t=v['fc']+v['uv']@v['xy']-v['R']@v['center']
                    positions.add((v['top'],*np.round(np.r_[v['R'].ravel(),t],7)))
                return trace
            for face in faces:
                face=dict(face,layered_points=report['points'])
                ctx=direct.context(planner,face,None)
                end=[v for v in report['slots'] if v[0]==face['grip_face']]
                if not end:continue
                try:
                    sys.settrace(trace)
                    for _ in planner.contact_candidates(face):
                        if end[-1] in ctx['data']['slots']:break
                finally:
                    sys.settrace(None)
            copy=ctx['data']
            assert copy['slots']==report['slots'],(key,copy['slots'],report['slots'])
            assert copy['geometry_work']==report['geometry_work']
            assert len(copy['candidates'])==len(report['candidates'])
            for a,b in zip(copy['candidates'],report['candidates']):
                np.testing.assert_allclose(a['tcp'],b['tcp'],atol=1e-10,rtol=0)
                assert a['seals']==b['seals']
            results[key]=len(positions)
    finally:
        planner.close()
    print(mode,sum(results.values()))
    return results


if __name__=='__main__':
    root=Path(sys.argv[1])
    for mode in sys.argv[2:] or ['r4','full']:
        (root/(mode+'-positions.json')).write_text(json.dumps(replay(root,mode),indent=2)+'\n')
