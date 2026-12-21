"""Observed inputs only. Route choice belongs to LayerSession."""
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
from fixture import synthetic
from hashlib import sha256
from unloading_sim.workbench.single_carton.layered_job import LayerSession

from unloading_sim.workbench.single_carton.config import load

GROUPS=['e324c69d-0','b3107332-1','6264ddda-0','53f19ce0-2','synthetic-3']



ALLOWED=None
ROLLING=True
ACCESS=[]
SEALED={}

def seal(path,data):
    payload=(json.dumps(data,indent=2,ensure_ascii=False,default=str)+"\n").encode()
    path.write_bytes(payload)
    SEALED[path]=sha256(payload).hexdigest()
def watch(event,args):
    if event!='open' or isinstance(args[0],int):return
    name,mode,flags=args
    if not isinstance(name,str) or flags & 3 == 1:return
    path=Path(name)
    if 'complete-plan' in name or path.name.endswith('-timeline.json') or 'cost-cache' in name:
        raise PermissionError('HISTORICAL_PLAN_OR_COST:'+name)
    if ALLOWED is not None:
        if ('/eco65-field/' in name or path.name in ('geometry.json','observation.json','observation.npz',
                'segmentation.npz','site-scene.json','job.json','result.json','results.json')):
            if str(path.resolve()) not in ALLOWED and '/single_carton/calibration/' not in name:
                raise PermissionError('NONCURRENT_INPUT:'+name)
            ACCESS.append(str(path.resolve()))
        if ROLLING and any(part in ('return','control','r6-return') for part in path.parts):
            raise PermissionError('CONTROL_READ:'+name)


def challenge():
    global ALLOWED
    ALLOWED=set()
    denied=[]
    try:
        for path in ('control/probe.json','older/complete-plan.json','cost-cache/value',
                     'not-current/observation.json','later/geometry.json','control/key-timeline.json'):
            try:
                Path(path).read_bytes()
            except PermissionError:
                denied.append(path)
            else:
                raise AssertionError('READ_BARRIER_BYPASSED')
    finally:
        ALLOWED=None
    return denied


def group(root,key,variant,pool,model='known_size'):
    global ALLOWED,ROLLING
    config=load(Path('outputs/workbench')/variant)
    ROLLING=config['layered_pick']['rolling_layer']
    initial=next(c for c in cases() if c['key']==('b3107332-1' if key=='synthetic-3' else key))
    if key=='synthetic-3':initial=synthetic(initial,root,model)
    obs,scene,boxes,head=inputs(initial)
    session=LayerSession()
    session.frame_started=time.monotonic()
    events,orders,refreshes=[],[],[]
    source=None
    stop='EMPTY'
    try:
        while True:
            left=[b for b in boxes if b['id'] not in session.taken]
            if not left:
                stop='ALL_VISIBLE_TARGETS_ATTEMPTED'
                break
            order,requests=session.frame_requests(config,left,read(head/'geometry.json').get('rejected',[]),
                                                  obs['T_world_camera'])
            orders.append(order)
            if not order['layers']:
                stop='NO_ELIGIBLE_TARGET'
                break
            if not requests:
                if not session.pending:
                    stop='NO_COMPLETE_PLAN_IN_CURRENT_LAYER'
                    break
                t=time.monotonic()
                replacement=next_observation(initial,boxes,session,session.pending)
                refresh_wall=time.monotonic()-t
                if replacement is None:
                    stop='FRESH_OBSERVATION_REQUIRED'
                    break
                initial,obs,scene,boxes,head,source=replacement
                refreshes.append(dict(source,replay_read_wall_s=refresh_wall))
                session.new_frame()
                continue
            success=False
            for request in requests:
                c=copy.deepcopy(initial)
                c.update(request,key=key+'-chain-'+str(len(events)),simulation_basis='FROZEN_SCENE_SIMULATED_CLEARANCE')
                if source:c['recorded_refresh']=source
                out=root/c['key']
                out.mkdir()
                session.rows=[]
                c={k:c[k] for k in ('key','task','job','round','target','budget','queue','preplan','sha256',
                    'recorded_refresh','synthetic','simulation_basis') if k in c}
                ALLOWED={str(Path(f).resolve()) for f in c['sha256']}
                before=len(ACCESS)
                with (out/'run.log').open('w') as f,redirect_stdout(f),redirect_stderr(f):
                    one(c,out,'layered',pool,session,variant=variant)
                ALLOWED=None
                r=read(out/'result.json')
                r['access']=sorted(set(ACCESS[before:]))
                events.append(r)
                for row in [r]+session.rows:
                    link=row.get('link',{})
                    print(key,row['target'],row.get('status'),link.get('route'),row.get('seals'),
                          str(row.get('error') or link.get('discard',''))[:160],flush=True)
                    if row is not r:
                        save(root/row['key']/'result.json',row)
                        events.append(row)
                if session.stop_reason or r.get('error') and r.get('simulation'):
                    stop=session.stop_reason or 'SIMULATION_STOP_NO_REGRIP'
                    return
                if r['status']=='PLAN_READY':
                    success=True
                    break
                if r.get('simulation'):
                    stop='SIMULATION_STOP_NO_REGRIP'
                    return
                session.reject_request(left,request,r.get('refresh_required'))
                if r.get('refresh_required'):
                    if r['refresh_required']=='HIDDEN_TOP':
                        break
                    continue
                if 'motion_budget_start_s' not in r:
                    stop='LAYER_PREPARATION_REJECTED'
                    break
            if not success:
                if session.pending and stop!='LAYER_PREPARATION_REJECTED':continue
                if stop!='LAYER_PREPARATION_REJECTED':stop='NO_COMPLETE_PLAN_IN_CURRENT_LAYER'
                break
    finally:
        ALLOWED=None
        seal(root/(key+'-timeline.json'),dict(events=events,variant=variant,synthetic=key=='synthetic-3',layers=session.events,orders=orders,stop=stop,refreshes=refreshes,
            simulated_lift_moves=sum(e.get('kind')=='SIMULATED_MOVE' for e in (session.board.events if session.board else [])),
            remaining=[b['detection_index'] for b in boxes if b['id'] not in session.taken],
            physical_acceptance='NOT_RUN'))



if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    p.add_argument('modes',nargs='+')
    p.add_argument('--only',nargs='+',default=GROUPS)
    p.add_argument('--repeats',type=int,default=1)
    p.add_argument('--warmup',action='store_true')
    p.add_argument('--height-only',action='store_true')
    a=p.parse_args()
    assert a.root.resolve().is_relative_to(Path('outputs').resolve())
    sys.addaudithook(watch)
    a.root.mkdir(parents=True)
    save(a.root/'barrier.json',dict(denied=challenge()))
    pool=[]
    try:
        if a.warmup:
            warm=a.root.resolve()/'warmup'
            warm.mkdir(parents=True)
            group(warm,GROUPS[0],'layered-r6.json',pool)
            path=warm/(GROUPS[0]+'-timeline.json')
            path.with_suffix('.sha256').write_text(SEALED.pop(path)+'\n')
        for i in range(a.repeats):
            for j,key in enumerate(a.only):
                for mode in (a.modes if (i+j)%2==0 else reversed(a.modes)):
                    out=a.root.resolve()/str(i)/mode
                    out.mkdir(parents=True,exist_ok=True)
                    print('start',i,mode,key,flush=True)
                    group(out,key,'layered-'+mode+'.json',pool,'height_only' if a.height_only else 'known_size')
                    path=out/(key+'-timeline.json')
                    # The post-run evaluator checks this digest in a separate process.
                    fingerprint=SEALED.pop(path)
                    path.with_suffix('.sha256').write_text(fingerprint+'\n')
    finally:
        for worker in pool:
            worker.close()
            worker.wait_closed(60.)
