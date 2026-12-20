"""Continuous frozen-scene simulation, no new camera evidence or device I/O."""
import argparse,copy
from pathlib import Path
from contextlib import redirect_stdout,redirect_stderr
from replay import cases,inputs,one,read,save
from unloading_sim.workbench.single_carton.layered_job import LayerSession
from unloading_sim.workbench.continuous.job import target_order,settings
from unloading_sim.workbench.single_carton.config import load
import numpy as np

def next_observation(initial, boxes, session, pending):
    """Only cross a batch boundary reached by the same recorded removals."""
    from unloading_sim.workbench.single_carton.layered_job import match_exposed_top
    rounds = {}
    for row in cases():
        if row['job'] == initial['job'] and row['round'] >= initial['round']:
            rounds.setdefault(row['round'], row)
    removed = {b['detection_index'] for b in boxes if b['id'] in session.taken}
    expected = set()
    for i, row in enumerate(rounds.values(), initial['round']):
        if row['round'] != i:
            return None
        if i == initial['round'] or row['preplan']:
            expected.add(row['historical_target'])
            continue
        if expected != removed:
            return None
        obs, scene, fresh, head = inputs(row)
        if scene['observation_id'] == read(Path(initial['task'])/'observation.json')['observation_id']:
            return None
        matches = [match_exposed_top(old, fresh) for old in pending]
        if None in matches or len(set(matches)) != len(matches):
            return None
        link = dict(source=initial['key'], destination=row['key'], removed=sorted(removed),
                    matched_indices=[[b['detection_index'], m] for b,m in zip(pending,matches)],
                    basis='NEXT_RECORDED_BATCH_GEOMETRIC_MATCH_OFFLINE_ONLY')
        return row, obs, scene, fresh, head, link
    return None


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    parser.add_argument('--only',nargs='+',default=['e324c69d-0','53f19ce0-2','b3107332-1','6264ddda-0'])
    parser.add_argument('--append',action='store_true')
    parser.add_argument('--variant',choices=('layered-r3.json','layered-r4.json'),default='layered-r3.json')
    args=parser.parse_args();root=args.output
    root.mkdir(parents=True,exist_ok=args.append)
    config=load(Path('outputs/workbench')/args.variant)
    for key in args.only:
        if (root/(key+'-timeline.json')).exists():raise ValueError('GROUP_ALREADY_RECORDED:'+key)
        initial=next(c for c in cases() if c['key']==key)
        obs,scene,boxes,head=inputs(initial)
        session=LayerSession();pool=[];events=[];orders=[];failed=set();batch_top=None;stop='EMPTY'
        try:
            refreshes=[]; pending=[]; link=None
            while True:
                left=[b for b in boxes if b['id'] not in session.taken]
                if not left:
                    stop='ALL_VISIBLE_TARGETS_ATTEMPTED';break
                order=target_order(left,read(head/'geometry.json').get('rejected',[]),settings(config)['target_order'],np.asarray(obs['T_world_camera'])[:3,3])
                orders.append(order)
                if not order['layers']:
                    stop='NO_ELIGIBLE_TARGET';break
                layer=order['layers'][0]
                ids=[i for i in layer['order'] if i not in failed]
                if not ids:
                    if not pending:
                        stop='NO_COMPLETE_PLAN_IN_CURRENT_LAYER';break
                    replacement=next_observation(initial,boxes,session,pending)
                    if replacement is None:
                        stop='FRESH_OBSERVATION_REQUIRED';break
                    initial,obs,scene,boxes,head,link=replacement
                    refreshes.append(link)
                    session.taken.clear();session.removed.clear()
                    pending=[];failed.clear();batch_top=None
                    continue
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
                    if link:c['recorded_refresh']=link
                    out=root/c['key'];out.mkdir()
                    with (out/'run.log').open('w') as f,redirect_stdout(f),redirect_stderr(f):
                        one(c,out,'layered',pool,session,variant=args.variant)
                    r=read(out/'result.json');events.append(r)
                    print(c['key'],r['status'],r.get('error',''),flush=True)
                    if r['status']=='PLAN_READY':
                        success=True;break
                    failed.add(target)
                    if r.get('refresh_required'):
                        pending.append(next(b for b in left if b['detection_index']==target))
                        if r['refresh_required']=='HIDDEN_TOP':
                            # A new layer is exposed. Reobserve before issuing a front fallback.
                            failed.update(ids)
                            break
                        continue
                    if 'motion_budget_start_s' not in r:
                        stop='LAYER_PREPARATION_REJECTED';break
                if not success:
                    if pending and stop!='LAYER_PREPARATION_REJECTED':continue
                    if stop!='LAYER_PREPARATION_REJECTED':stop='NO_COMPLETE_PLAN_IN_CURRENT_LAYER'
                    break

        finally:
            for p in pool:p.close();p.wait_closed(60)
            save(root/(key+'-timeline.json'),dict(events=events,layers=session.events,orders=orders,stop=stop,refreshes=refreshes,
                simulated_lift_moves=sum(e.get('kind')=='SIMULATED_MOVE' for e in (session.board.events if session.board else [])),
                remaining=[b['detection_index'] for b in boxes if b['id'] not in session.taken],
                physical_acceptance='NOT_RUN'))
if __name__=='__main__':main()
