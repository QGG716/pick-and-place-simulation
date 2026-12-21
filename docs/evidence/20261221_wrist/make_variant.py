"""Build a separate replay configuration. Only verified geometry and search preferences leave the examples."""
from pathlib import Path
import json
import sys
import numpy as np
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton import detach_priority as dp, wrist_priority as wp, layered
from unloading_sim.workbench.single_carton.config import load


def read(path):
    return json.loads(path.read_text())


def require(ok, reason):
    if not ok:
        raise ValueError('INCONSISTENT_REFERENCE_'+reason)


def extract(folder):
    report=read(folder/'replay-report.json')
    entry=report['plan_cycle_entry']
    p=plan_record.load(folder/'complete-plan-NOT-EXECUTABLE.json')
    box=p['target']
    name=box['id']
    obs=read(folder/'observation.json')
    require(entry['outcome']=='PLAN_READY' and entry['permits_invalidated_before_return'] and
            report['source_record_unchanged'] and report['field_release_check'] and p['full_path_validated']
            and entry['candidate_index']==p['candidate_index'] and
            name==f"{obs['observation_id']}-carton-{box['detection_index']}" and
            any(b['id']==name for b in report['boxes']), 'TARGET')
    stages=['approach','contact','detach_transfer','return_empty']
    require([s['stage'] for s in p['segments']]==[s['stage'] for s in entry['segments']]==stages,'STAGES')
    start=np.asarray(p['q_start'])
    side=int(np.sign(start[4]))
    require(all(np.allclose(start,x,atol=1e-7,rtol=0) for x in
                [report['q_start'],report['record_q_start'],obs['q_start']]), 'START')
    last=start
    for seg,log in zip(p['segments'],entry['segments']):
        package=seg['package']
        ev=package['evidence']
        pts=np.array([point['q'] for point in package['prepared']['points']])
        require(ev['sent_path_collision']=='PASS' and log['points']==len(pts) and
                np.isfinite(pts).all() and np.all(pts[:,4]*side>0) and
                np.allclose(pts[0],last,atol=1e-7,rtol=0) and
                ev['context']['single_carton_contact']['target_id']==name,'PATH_'+seg['stage'])
        last=pts[-1]
        if seg['stage']=='contact':
            contact=last
        if seg['stage']=='detach_transfer':
            loaded=ev
    require(np.allclose(last,p['q_return']) and loaded['detach_profile']=='OUTWARD' and
            loaded['straight_detach_lin']['sent_path_collision']=='PASS','RETURN')
    c=p['candidate']
    rise=loaded['detach_outward_rise'].get('amount_m',.01)
    ref=dict(source=name,axis=c['contact_search']['single_contact']['long_side_toward'],
             start_j5_sign=side,seals=len(c['active_ids']),rise_m=rise,**dp.features(box,contact))
    wp.validate({wp.KEY:[ref]})
    require(wp.match([ref],box,start) and wp.branch(ref,c,contact),'BRANCH')
    req=read(folder/f"{name}-{p['candidate_index']}"/'detach-native.json')['request']
    require(req['single_carton_contact']['target_id']==name and np.allclose(req['q_start'],contact),'DETACH')
    from unloading_sim.workbench.single_carton.planner import pull_extent, add_outward_rise
    goal=np.array(c['tcp_pose'])
    goal[:3,3]+=np.asarray(c['face']['normal'])*(pull_extent(box,c,'ALONG_PULL_DIRECTION')[0]+.06)
    add_outward_rise(goal,np.array(c['tcp_pose']),box,loaded['detach_outward_rise']['mode'],rise)
    require(np.allclose(req['goal_pose'],goal,atol=.0001,rtol=0),'GOAL')
    return ref


def main(src,review,dest,stage='p0'):
    cfg=read(src)
    refs=[extract(review/name) for name in ('b_z','c_same2')]
    require(refs==read(review/'upper-front/refs.json'),'FEATURES')
    settings=cfg['layered_pick']
    settings[dp.KEY]=read(Path(__file__).resolve().parents[1]/'20261221_priority/references.json')
    settings['wrist_across_poses']=True
    if stage!='generic':
        settings[wp.KEY]=refs
    if stage=='parallel':
        settings['parallel_landing_via']=True
        stage='final'
    if stage=='final':
        settings['landing_escape_first']=True
        stage='p2'
    if stage in ('p1','p2','straight'):
        settings.update(screen_landed_top=True,top_transfer_lead=stage!='straight',reachable_top_first=stage in ('p2','straight'))
    layered.settings(dict(load(src),layered_pick=settings))
    with dest.open('x') as f:
        json.dump(cfg,f,ensure_ascii=False,indent=2)


if __name__=='__main__':
    main(*map(Path,sys.argv[1:4]),*sys.argv[4:])
