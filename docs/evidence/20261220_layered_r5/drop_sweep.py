"""Counterfactual 6264 sweep at A's recorded release joints, independent of the route decision."""
from pathlib import Path
import sys
from sweeps import load, ROOT, Installation, CoordinateModel, URDF, URDF_SHA, SinglePlanner, load_mapping, Authority, ll, save, inputs
from replay import read
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton.runtime import released_drop_object


def run(root):
    a,b=read(root/'6264ddda-0-timeline.json')['events'][:2]
    first,second=(plan_record.load(root/e['key']/'plan/complete-plan-NOT-EXECUTABLE.json') for e in (a,b))
    previous=released_drop_object(first,a['key'])['object']
    scene=second['binding']['physical_cycle']['site_scene']
    boxes=[box for box in inputs(b)[2] if box['id'] not in b['chain_prediction']['taken']]
    assert len(boxes)>0
    config=ll.simulated_config(load(ROOT/'outputs/workbench/layered-r5.json'))
    ins=Installation.load(config['execution']['installation'])
    model=CoordinateModel(URDF,URDF_SHA,ins.world_from_base,ins.tool)
    p=SinglePlanner(config,load_mapping(config['execution']['mapping']),Authority('eco65_single_carton_segment_v1'),model)
    try:
        p.build()
        height=ll.LiftHeight(config,ROOT)
        start,end=(height.canonical(mm)['h_m'] for mm in (a['request_mm'],b['request_mm']))
        out={}
        for name,extra in [('occupied',[previous]),('cleared',[])]:
            record=ll.sweep(p,height,first['q_release'],start,end,boxes+[second['target']],
                            dict(scene,world=scene['world']+extra))
            out[name]=record
            print(name,record['status'],record.get('pair'))
        assert out['occupied']['status']=='SWEEP_STACK_BLOCKED' and previous['id'] in out['occupied']['pair']
        assert out['cleared']['status']=='CLEAR'
        save(root/'6264-release-sweep.json',out)
    finally:
        p.close()


if __name__=='__main__':
    run(Path(sys.argv[1]))
