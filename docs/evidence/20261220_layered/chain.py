"""Continuous frozen-scene simulation, no new camera evidence or device I/O."""
import argparse,copy
from pathlib import Path
from contextlib import redirect_stdout,redirect_stderr
from replay import cases,inputs,one,read,save
from unloading_sim.workbench.single_carton.layered_job import LayerSession
from unloading_sim.workbench.continuous.job import target_order,settings
from unloading_sim.workbench.single_carton.config import load
import numpy as np

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    parser.add_argument('--only',nargs='+',default=['e324c69d-0','53f19ce0-2','b3107332-1','6264ddda-0'])
    parser.add_argument('--append',action='store_true')
    args=parser.parse_args();root=args.output
    root.mkdir(parents=True,exist_ok=args.append)
    config=load('outputs/workbench/layered-r2.json')
    for key in args.only:
        if (root/(key+'-timeline.json')).exists():raise ValueError('GROUP_ALREADY_RECORDED:'+key)
        initial=next(c for c in cases() if c['key']==key)
        obs,scene,boxes,head=inputs(initial)
        session=LayerSession();pool=[];events=[];orders=[];failed=set();batch_top=None;stop='EMPTY'
        try:
            while len(events)<len(boxes):
                left=[b for b in boxes if b['id'] not in session.taken]
                if not left:break
                order=target_order(left,read(head/'geometry.json').get('rejected',[]),settings(config)['target_order'],np.asarray(obs['T_world_camera'])[:3,3])
                orders.append(order)
                if not order['layers']:
                    stop='NO_ELIGIBLE_TARGET';break
                layer=order['layers'][0]
                ids=[i for i in layer['order'] if i not in failed]
                if not ids:
                    stop='NO_COMPLETE_PLAN_IN_CURRENT_LAYER';break
                new_layer=batch_top is None or abs(layer['top_m']-batch_top)>.05
                batch_top=layer['top_m']
                # Original policy: 90 s at a layer/batch head, 20 s in-batch;
                # each target gets its fixed share, no transfer of saved budget.
                budget=(90. if new_layer else 20.)/len(ids)
                success=False
                for target in ids:
                    c=copy.deepcopy(initial);c['target']=target
                    c['key']=key+'-chain-'+str(len(events));c['budget']=budget
                    c['preplan']=not new_layer;c['queue']=ids
                    c['simulation_basis']='STATIC_FROZEN_SCENE_RECEIVER_CLEAR_ASSUMED'
                    out=root/c['key'];out.mkdir()
                    with (out/'run.log').open('w') as f,redirect_stdout(f),redirect_stderr(f):
                        one(c,out,'layered',pool,session)
                    r=read(out/'result.json');events.append(r)
                    print(c['key'],r['status'],r.get('error',''),flush=True)
                    if r['status']=='PLAN_READY':
                        success=True;break
                    failed.add(target)
                    if 'motion_budget_start_s' not in r:
                        stop='LAYER_PREPARATION_REJECTED';break
                if not success:
                    if stop!='LAYER_PREPARATION_REJECTED':stop='NO_COMPLETE_PLAN_IN_CURRENT_LAYER'
                    break
            else:stop='ALL_VISIBLE_TARGETS_ATTEMPTED'
        finally:
            for p in pool:p.close();p.wait_closed(60)
            save(root/(key+'-timeline.json'),dict(events=events,layers=session.events,orders=orders,stop=stop,
                simulated_lift_moves=sum(e.get('kind')=='SIMULATED_MOVE' for e in (session.board.events if session.board else [])),
                remaining=[b['detection_index'] for b in boxes if b['id'] not in session.taken],
                physical_acceptance='NOT_RUN'))
if __name__=='__main__':main()
