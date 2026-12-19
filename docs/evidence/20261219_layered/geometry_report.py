"""A separate geometry-only explanation for blocked targets. No IK, native requests, or permits."""
import numpy as np

from replay import Path, cases, inputs, save
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.geometry import contact_candidates
from unloading_sim.workbench.single_carton.layered_job import frozen_faces
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench.ui import URDF, URDF_SHA
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.single_carton.planner import SinglePlanner
from unloading_sim.workbench.ui import load_mapping


def main():
    config=load('outputs/workbench/layered.json')
    installation=Installation.load(config['execution']['installation'])
    model=CoordinateModel(URDF,URDF_SHA,installation.world_from_base,installation.tool)
    planner=SinglePlanner(config,load_mapping(config['execution']['mapping']),Authority('eco65_single_carton_segment_v1'),model)
    result={}
    try:
        planner.build()
        lo,hi,_,_=planner.limits.arrays()
        for c in cases():
            o,_,boxes,head=inputs(c)
            box=next(b for b in boxes if b['detection_index']==c['target'])
            faces,r=frozen_faces(head,o,box,config['layered_pick'])
            q=o['q_start']
            start=model.tcp(q),q[5],(lo[5],hi[5])
            rows=[]
            for b in faces:
                try:
                    cs=contact_candidates(b,planner.source['tool'],config['topology'],config['contact_search'],layered_start=start)
                except ValueError as exc:
                    rows.append(dict(face=b['grip_face'],not_available=str(exc)))
                    continue
                for candidate in cs:
                    meta=candidate['contact_search']
                    placement=meta.get('top_contact') or meta['single_contact']
                    rows.append(dict(face=b['grip_face'],tcp=candidate['tcp_pose'],direction=placement['long_side_toward'],
                        cups=len(candidate['active_ids']),radius_m=placement['placement']['tcp_from_j1_axis_m']))
            assert len([x for x in rows if 'tcp' in x])<=3
            result[c['key']]=dict(height=r['height'],geometry_only=rows)
    finally:
        planner.close()
    save(Path('outputs/geometry-only.json'),result)


if __name__=='__main__':
    main()
