"""Offline paired comparisons. Run from a prepared tree, resident workers, separate records per task."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time
import numpy as np
from types import SimpleNamespace

FIELD = Path('/home/jd/eco65-field')
CONFIG = FIELD / '20261218-ed7b5b3-slow/outputs/workbench/single_carton.field_obsR_20261218_merged_lift_gemini335l.calib-20261216-144109-5bf5f7.json'
JOBS = [('18-f09c4b1','d2897573'), ('16-f03c7c1','587bd756'), ('17-3dd040c-gate80','ccd5557e'), ('18-f09c4b1','3c7b9b70')]


def read(f):
    return json.loads(f.read_text())


def save(f, data):
    f.write_text(json.dumps(data, indent=2, ensure_ascii=False, default=str)+'\n')


def cases():
    for tree, job in JOBS:
        root = FIELD / ('202612'+tree) / 'outputs/single_carton'
        data = read(next((root/'jobs').glob(job+'*/job.json')))
        for r in data['rounds']:
            if not r.get('task_id'):
                continue
            d = root / r['task_id']
            pre = r['batch_position'] > 1
            if not pre:
                queue = r['batch_queue']
            else:
                queue = queue[queue.index(last)+1:]
            last = r.get('target_detection_index')
            indices = queue[:queue.index(last)+1] if last is not None else queue
            for idx in indices:
                yield dict(task=str(d), key=d.name[:8]+'-'+str(idx), job=job, round=r['round'],
                           target=idx, preplan=pre, queue=queue, budget=(20 if pre else 90)/len(queue),
                           historical_target=last, cycle_state=r.get('cycle_state'), physical=r.get('physical_result'),
                           pressure=r.get('pressure_evidence'), release_confirmed=r.get('release_confirmed'))


def inputs(case):
    d = Path(case['task'])
    obs = read(d/'observation.json')
    head = d.parent / obs.get('batch_head_task_id',d.name)
    scene = read(d/'site-scene.json')
    assert scene['observation_id'] == obs['observation_id'] == read(head/'observation.json')['observation_id']
    taken = set((scene.get('batch_prediction') or {}).get('taken', []))
    boxes = [b for b in read(head/'geometry.json')['boxes'] if b['id'] not in taken]
    files = [head/'geometry.json', head/'observation.npz',head/'segmentation.npz',d/'observation.json',d/'site-scene.json',CONFIG]
    case['sha256'] = {str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in files}
    return obs, scene, boxes, head


def one(case, output, mode, pool, session=None, disable=(), variant="layered-r3.json"):
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner, PlanningBudgetExhausted
    from unloading_sim.workbench.single_carton.lift_height import offline_state
    from unloading_sim.workbench.single_carton.site_layout import merge_registered_layout
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA, ROOT
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    from unloading_sim.workbench.contracts import Stamp
    from unloading_sim.workbench.single_carton.top_grip import measured_top_z
    obs, scene, boxes, head = inputs(case)
    if session is not None and session.q is not None:
        obs=dict(obs,q_start=list(session.q))
        from unloading_sim.workbench.single_carton.batch import predicted_scene
        batch=load(ROOT/'outputs/workbench'/variant)['continuous_job']['batch']
        scene,boxes,prediction=predicted_scene(scene,boxes,session.taken,
            np.asarray(obs['T_world_camera'])[:3,3],
            hidden_behind=batch.get('hidden_behind_taken'),taken_pieces=batch.get('taken_carton_pieces'))
        case['chain_prediction']=prediction
        case['chain_start_source']='PREVIOUS_NEW_PLAN_END'
    target = next(b for b in boxes if b['detection_index']==case['target'])
    case.update(q_start=obs['q_start'], return_j1=obs.get('return_j1_rad'), frozen_lift=obs.get('lift_state'),
                measured_top=measured_top_z(target), mode=mode, physical_acceptance='NOT_RUN')
    config = load(CONFIG if mode=='base' else ROOT/'outputs/workbench'/variant)
    for key in disable:
        config['layered_pick'][key]=False
    case['disabled_switches']=list(disable)
    case['layered_configuration']=config.get('layered_pick')
    config['record_root'] = str(output/'workers')
    config, state = offline_state(config, ROOT, obs.get('lift_state'))
    if mode!='base':
        from unloading_sim.workbench.single_carton.layered_lift import simulated_config,LiftHeight,board_target,travel
        if mode=='cap_demo':
            config['layered_pick']['lift']['safe_overall_m']=[.2,.46]
            case['counterfactual']='SEPARATE_SIMULATED_LIMIT_DEMO_NOT_PAIRED'
        config=simulated_config(config)
        height=LiftHeight(config,ROOT)
        mm=board_target(height,travel(height),state['h_m'])
        if mode=='preset':
            source=read(ROOT/'outputs/layered'/case['key']/'result.json')
            assert source['sha256']==case['sha256'] and 'request_mm' in source
            mm=source['request_mm']
            case['counterfactual']='SEPARATE_STATIC_SCENE_ALREADY_AT_TARGET_NO_LIFT_OR_SWEEP_CLAIM'
        state=height.canonical(mm)
        if session is not None and session.board is not None:
            state=height.canonical(session.board.mm)
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF,URDF_SHA,installation.world_from_base,installation.tool)
    authority = Authority('eco65_single_carton_segment_v1')
    planner = SinglePlanner(config,load_mapping(config['execution']['mapping']),authority,model)
    plan_dir = output/'plan'
    plan_dir.mkdir(exist_ok=True)
    planner.build()
    if pool and not pool[0].is_closed():
        planner.resident=pool.pop()
    planner.resident_pool().wait_ready(240.)
    def log(s):
        print(s,flush=True)
    try:
        scene = dict(scene,world=[o for o in scene['world'] if o.get('category')!='site_layout_cad'])
        scene = merge_registered_layout(scene,SimpleNamespace(lift_state=state),None,config,planner,None,lambda *a:None,ROOT)
        observation = SimpleNamespace(q_start=tuple(obs['q_start']),world_tcp_start=model.tcp(obs['q_start']).tolist(),
            frame=SimpleNamespace(stamp=Stamp.receive(),observation_id=scene['observation_id']),
            robot_sample={'source':'LIVE'}, lift_state=state,return_j1_rad=obs.get('return_j1_rad'),
            metadata=lambda:dict(source='OFFLINE_SYNTHETIC_SESSION_NOT_EXECUTABLE',observation_id=obs['observation_id'],
                                 q_start=obs['q_start'], q_capture=obs['q_capture'],lift_state=state))
        case['status']='NO_PLAN'
        start=time.monotonic()
        try:
            if mode=='base':
                call=planner.plan_cycle_isolated if case['preplan'] else planner.plan_cycle
                result=call(observation,boxes,plan_dir,log,[case['target']],scene=scene,deadline=start+case['budget'])
                if case['preplan']:
                    plan=result.plan
                    result.wait_cleanup(120.)
                    result.discard()
                else:
                    plan=result
            else:
                from unloading_sim.workbench.single_carton.layered_job import replay_carton
                plan=replay_carton(planner,observation,boxes,scene,target,head,obs,plan_dir,log,case,start+case['budget'],session=session)
            if plan:
                case.update(status='PLAN_READY',candidate=plan['candidate_index'],seals=len(plan['candidate']['active_ids']),
                    stages=[(s['stage'],s['package']['evidence']['sent_path_collision']) for s in plan['segments']],
                    release=plan['release'],grip='top' if plan['candidate']['contact_search'].get('top_contact',{}).get('grip')=='TOP_FACE' else 'front',
                    q_release=plan['q_release'])
        except (ValueError, RuntimeError, TimeoutError, PlanningBudgetExhausted) as e:
            case['error']=type(e).__name__+': '+str(e)[:1800]
            log(case['error'])
        finally:
            case['elapsed_s']=time.monotonic()-start
            authority.invalidate()
            planner.wait_record_audits(600.)
            if (plan_dir/'complete-plan.json').is_file():
                (plan_dir/'complete-plan.json').rename(plan_dir/'complete-plan-NOT-EXECUTABLE.json')
        assert not authority._plans
        assert all(hashlib.sha256(Path(f).read_bytes()).hexdigest()==v for f,v in case['sha256'].items())
        save(output/'result.json',case)
    finally:
        with planner.task_lock:
            if planner.resident is not None and not planner.resident.is_closed() and not str(case.get('error','')).startswith('PlanningBudget'):
                pool.append(planner.resident)
                planner.resident=None
        resident=planner.resident
        planner.close()
        if resident is not None:
            assert resident.wait_closed(60.)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('mode',choices=['base','layered','preset','cap_demo'])
    p.add_argument('output',type=Path)
    p.add_argument('--only',nargs='+')
    p.add_argument('--variant',choices=('layered-r3.json','layered-r4.json'),default='layered-r3.json')
    p.add_argument('--disable',nargs='+',default=[],choices=['lift_187_record_only','lift_transverse_record_only',
                   'prepare_per_layer','separate_preparation_budget','second_top_reachable_max_seals','direct_lazy_poses'])
    a=p.parse_args()
    if a.mode=='cap_demo' and a.only!=['53f19ce0-2']:
        p.error('The cap demonstration uses only 53f19ce0-2')
    if a.mode=='preset' and not a.only:
        p.error('Select lower targets explicitly with --only for this separate diagnostic')
    if not a.output.resolve().is_relative_to((Path.cwd()/'outputs').resolve()) and not (
            a.mode=='base' and Path.cwd().name=='ref' and a.output.resolve().parent==Path.cwd().parent):
        p.error('Use a separate output folder under the development tree outputs')
    from contextlib import redirect_stdout,redirect_stderr
    pool=[]
    try:
        for c in cases():
            key=c['key']
            if a.only and key not in a.only:
                continue
            dst=a.output.resolve()/key
            if (dst/'result.json').exists():
                continue
            while subprocess.run(['pgrep','-f','^.*python[0-9.]* (-u )?-m unloading_sim.workbench($| )'],stdout=subprocess.DEVNULL).returncode==0:
                time.sleep(15)
            dst.mkdir(parents=True)
            print('start',key,flush=True)
            with (dst/'run.log').open('w') as file, redirect_stdout(file), redirect_stderr(file):
                one(c,dst,a.mode,pool,disable=a.disable,variant=a.variant)
            result=read(dst/'result.json')
            print(key,result['status'],round(result['elapsed_s'],2),str(result.get('error',''))[:95],flush=True)
    finally:
        for workers in pool:
            workers.close()
            workers.wait_closed(60.)
