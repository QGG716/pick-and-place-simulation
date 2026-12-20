"""Continuous offline runs. Supply only same-frame costs from an independent return control."""
import argparse
import copy
import json
import sys
import time
from pathlib import Path
from contextlib import redirect_stdout,redirect_stderr

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'20261220_layered_r3'))
from replay import cases, inputs, one, read, save
from chain import next_observation
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton.layered_job import LayerSession
from unloading_sim.workbench.single_carton.layered_link import LayerLink, durations
from unloading_sim.workbench.continuous.job import target_order,settings
from unloading_sim.workbench.single_carton.config import load

GROUPS=['e324c69d-0','b3107332-1','6264ddda-0','53f19ce0-2']


def reference_cost(control, key):
    def lookup(a, b):
        # Never import a pose, scene, cost or plan from a later observation.
        events=read(control/(key+'-timeline.json'))['events']
        for i,old in enumerate(events):
            if (old['status']!='PLAN_READY' or old['task']!=a['task'] or old['target']!=a['target'] or
                    old['sha256']!=a['sha256'] or old['request_mm']!=a['request_mm'] or
                    not np.allclose(old['q_start'],a['q_start'],rtol=0,atol=1e-7)):
                continue
            for nxt in events[i+1:]:
                if nxt['task']!=old['task']:break
                if nxt['status']!='PLAN_READY':continue
                if (nxt['target']==b['target'] and nxt['request_mm']==b['request_mm'] and
                        nxt['sha256']==b['sha256'] and nxt['budget']==b['budget'] and
                        np.allclose(nxt['q_start'],old['simulation']['q_end'],rtol=0,atol=1e-7)):
                    values=durations(plan_record.load(control/nxt['key']/'plan/complete-plan-NOT-EXECUTABLE.json'))
                    return values
                break
        return None
    return lookup


def group(root,key,control,pool,short=False,baseline=False):
    variant='layered-r5-off.json' if baseline else 'layered-r5.json'
    config=load(Path('outputs/workbench')/variant)
    initial=next(c for c in cases() if c['key']==key)
    obs,scene,boxes,head=inputs(initial)
    session=LayerSession()
    session.frame_started=time.monotonic()
    events,orders,refreshes,pending=[],[],[],[]
    failed=set()
    batch_top=source=None
    stop='EMPTY'
    try:
        while True:
            left=[b for b in boxes if b['id'] not in session.taken]
            if not left:
                stop='ALL_VISIBLE_TARGETS_ATTEMPTED'
                break
            order=target_order(left,read(head/'geometry.json').get('rejected',[]),settings(config)['target_order'],np.asarray(obs['T_world_camera'])[:3,3])
            orders.append(order)
            if not order['layers']:
                stop='NO_ELIGIBLE_TARGET'
                break
            layer=order['layers'][0]
            ids=[i for i in layer['order'] if i not in failed]
            if not ids:
                if not pending:
                    stop='NO_COMPLETE_PLAN_IN_CURRENT_LAYER'
                    break
                t=time.monotonic()
                replacement=next_observation(initial,boxes,session,pending)
                refresh_wall=time.monotonic()-t
                if replacement is None:
                    stop='FRESH_OBSERVATION_REQUIRED'
                    break
                initial,obs,scene,boxes,head,source=replacement
                refreshes.append(dict(source,replay_read_wall_s=refresh_wall))
                session.taken.clear()
                session.removed.clear()
                session.frame_started=time.monotonic()
                pending=[]
                failed.clear()
                batch_top=None
                continue
            new_layer=batch_top is None or abs(layer['top_m']-batch_top)>.05
            batch_top=layer['top_m']
            budget=(90. if new_layer else 20.)/len(ids)
            success=False
            for target in ids:
                c=copy.deepcopy(initial)
                c.update(target=target,key=key+'-chain-'+str(len(events)),budget=budget,
                         preplan=not new_layer,queue=ids,simulation_basis='FROZEN_SCENE_SIMULATED_CLEARANCE')
                if source:c['recorded_refresh']=source
                out=root/c['key']
                out.mkdir()
                session.failed=failed.copy()
                session.link=link=LayerLink(root,c['key']+'-next',reference_cost(control,key))
                with (out/'run.log').open('w') as f,redirect_stdout(f),redirect_stderr(f):
                    one(c,out,'layered',pool,session,variant=variant)
                r=read(out/'result.json')
                events.append(r)
                print(c['key'],r['status'],link.evidence['route'],link.evidence.get('discard',r.get('error',''))[:230],flush=True)
                if r['status']=='PLAN_READY':
                    success=True
                    if link.rows:
                        for skip in link.evidence.get('pending',[]):
                            failed.add(skip['target'])
                            pending.append(next(b for b in left if b['detection_index']==skip['target']))
                        for row in link.rows:
                            save(root/row['key']/'result.json',row)
                            events.append(row)
                    elif link.attempted:
                        # The attempted successor has spent its share. A's return
                        # is audited, but a fresh frame is required for another attempt.
                        stop='PREPLAN_DISCARDED_AFTER_RETURN'
                        return
                    if short and sum(e['status']=='PLAN_READY' for e in events)>=2:
                        stop='PAIR_TRIAL_END'
                        return
                    break
                if r.get('simulation'):
                    stop='SIMULATION_STOP_NO_REGRIP'
                    return
                failed.add(target)
                if r.get('refresh_required'):
                    pending.append(next(b for b in left if b['detection_index']==target))
                    if r['refresh_required']=='HIDDEN_TOP':
                        failed.update(ids)
                        break
                    continue
                if 'motion_budget_start_s' not in r:
                    stop='LAYER_PREPARATION_REJECTED'
                    break
            if not success:
                if pending and stop!='LAYER_PREPARATION_REJECTED':continue
                if stop!='LAYER_PREPARATION_REJECTED':stop='NO_COMPLETE_PLAN_IN_CURRENT_LAYER'
                break
    finally:
        save(root/(key+'-timeline.json'),dict(events=events,layers=session.events,orders=orders,stop=stop,refreshes=refreshes,
            simulated_lift_moves=sum(e.get('kind')=='SIMULATED_MOVE' for e in (session.board.events if session.board else [])),
            remaining=[b['detection_index'] for b in boxes if b['id'] not in session.taken],
            physical_acceptance='NOT_RUN'))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    p.add_argument('control',type=Path)
    p.add_argument('--only',nargs='+',default=GROUPS)
    p.add_argument('--repeats',type=int,default=0)
    a=p.parse_args()
    assert a.root.resolve().is_relative_to(Path('outputs').resolve())
    pool=[]
    try:
        for i in range(a.repeats+1):
            out=a.root/('repeat-'+str(i)) if i else a.root
            out.mkdir(parents=True)
            for key in (a.only[:2] if i else a.only):
                group(out.resolve(),key,a.control.resolve(),pool,i>0)
                if i:
                    back=out/'return'
                    back.mkdir(exist_ok=True)
                    group(back.resolve(),key,a.control.resolve(),pool,True,True)
    finally:
        for worker in pool:
            worker.close()
            worker.wait_closed(60.)
