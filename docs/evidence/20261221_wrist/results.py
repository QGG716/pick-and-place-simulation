"""Independent ledger / permit checks. Run with outputs/wrist and the f980184f priority result directory."""
import sys
import json
from pathlib import Path
import numpy as np
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton import wrist_priority as wp, field_layered as field

A=Path('/home/jd/eco65-field/20261221-6ef8dfe/outputs/single_carton')
B=Path('/home/jd/eco65-field/20261221-deb30df/outputs/single_carton')
TASKS={'evening1':(A,'98ca5a9f626e4758bca2ecac4b44a348','9c057210',1),
       'evening0':(A,'8039146c416046c4851e1ff684268f57','22c584a3',0),
       'afternoon1':(B,'e8461be08b4f4322bc98704960649741','fb2de2fc',1),
       'afternoon0':(B,'7e34913e01674a4bab46d225a39cc8b6','34f2a4c7',0),
       'upper':(A,'c6f2107f50704e0a91e1039c66fe80ff','e34b9d66',0),
       'third':(A,'d585e1f609e541ac967203203388e04a','f39cb1a3',None)}


def read(f):
    return json.loads(f.read_text())


def ledger(folder):
    ledgers={}
    for f in folder.rglob('*-layered-search.json'):
        l=read(f)
        old=ledgers.get(f.name,{})
        if len(old.get('events',()))<=len(l['events']):ledgers[f.name]=l
    result={}
    for name,l in ledgers.items():
        n=l['native_dispatches']
        rows=l['candidates']
        points=l.get('used_points',[])
        comb=l.get('release_combinations',[])
        assert len(rows)<=2 and len(points)<=2 and len(comb)<=4
        starts=[k for k in n if k['name']=='approach-endpoint-ik']
        assert all(k['seed_count']==65 for k in starts)
        def fields(r):
            return {k:r[k] for k in ('face','toward','axis','slot','seals','basis','screen_reason','result') if k in r}
        result[name.split('-carton-')[1].split('-')[0]]=dict(
            candidates=list(map(fields,rows)),full_dispatches=len(l['planning_order']),
            branch_resumes=l.get('branch_resumes',0),approach_seeds=sum(k['seed_count'] for k in starts),
            all_batched_ik_seeds=sum(k['seed_count'] for k in n),
            complete_chain_starts=len(l['branches']) if 'branches' in l else None,
            contact_lin_attempts=sum(x['name']=='contact-pilz-ladder' for x in n),
            detach_lin_attempts=[x['name'] for x in n if x['name'].startswith('detach') and 'pilz-ladder' in x['name']],
            points=points,combinations=len(comb),point_visits=sum(k['event']=='RELEASE_CHECK' for k in l['events']),
            branch_failures=[{k:str(v)[:450] for k,v in o.items()} for o in l.get('branch_failures',[])],
            reach=l.get('geometry_work',{}).get('top_regions'),times_s=l['times'])
    return result


def plan(folder,field_record=False):
    name='complete-plan.json' if field_record else 'complete-plan-NOT-EXECUTABLE.json'
    p=plan_record.load(folder/name)
    segments=p['segments']
    stages=[s['stage'] for s in segments]
    assert p['full_path_validated'] and stages[0]=='approach' and stages[-1]=='return_empty'
    if not field_record:assert p['hardware_execution']=='NOT_RUN'
    last=p['q_start']
    for seg in segments:
        pack=seg['package']
        assert pack['evidence']['sent_path_collision']=='PASS'
        points=pack['prepared']['points']
        np.testing.assert_allclose(points[0]['q'],last,rtol=0,atol=1e-6)
        last=points[-1]['q']
    np.testing.assert_allclose(last,p['q_return'],rtol=0,atol=1e-6)
    motion=wp.score([s['package'] for s in segments],p['posture_preference'])
    assert abs(p['duration_s']-motion['duration_s'])<1.e-6
    t=p['target']
    c=p['candidate']
    cs=c['contact_search']
    top=abs(c['face']['normal'][2])>.9
    gr=cs['top_contact' if top else 'single_contact']
    release=p['release_pose']['evidence']
    chosen=(release.get('release_region') or {}).get('chosen') or {}
    ev=segments[2]['package']['evidence']
    lm=ev['planner']['loaded_motion']
    assert ev['straight_detach_lin']['sent_path_collision']=='PASS'
    nominal=(ev.get('detach_outward_rise') or {}).get('amount_m',gr.get('detach',{}).get('rise_m',.01))
    return dict(target=t['id'],face='top' if top else 'front',
                axis=gr['long_side_toward'],seals=len(c['active_ids']),profile=ev['detach_profile'],
                turn={k:lm['turn'].get(k) for k in ('back_m','straight_m','pull_m')},
                rise_setting_m=None if ev['detach_profile']=='BASE_Z_THEN_BASE_X' else nominal,
                release_tcp_m=release.get('release_point_m'),receiver=chosen.get('receiver') or 'longitudinal',
                release_xy_m=chosen.get('point'),sent_path_pass=stages,**motion)


def recorded(folder):
    events=[json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    event={x['kind']:x for x in events}
    begin=event.get('field_layer_preparation') or event['perception']
    end=event.get('planning') or event['rejected']
    ready=end['kind']=='planning'
    return dict(outcome='PLAN_READY' if ready else 'NO_PLAN',wall_s=end['host_monotonic_s']-begin['host_monotonic_s'],
                observation_build_s=event['standing_observation'].get('build_s'),warm_s=None,
                search=ledger(folder),plan=plan(folder,True) if ready else None)


def replay(folder):
    r=read(folder/'replay-report.json')
    e=r['plan_cycle_entry']
    assert e['permits_invalidated_before_return'] and r['source_record_unchanged'] and r['physical_result']=='NOT_RUN'
    assert r['frozen_scene'] and e['outcome'] in ('PLAN_READY','NO_PLAN')
    ready=e['outcome']=='PLAN_READY'
    if ready:
        assert r['field_release_check']
        if 'gap_m' in r['field_release_check']:assert abs(r['field_release_check']['gap_m']-.05)<1.e-6
    return dict(outcome=e['outcome'],source=r['source_commit'],task_id=r['task_id'],
                wall_s=e['entry_to_return_s'],warm_s=r.get('worker_prewarm_s'),frozen_load_s=r['perception_and_scene_s'],
                workers=r['planning_mechanisms']['native_check_workers'],auditors=r['planning_mechanisms']['pipelined_audit_workers'],
                permits_invalidated=True,source_unchanged=True,search=ledger(folder),
                reject=r.get('plan_cycle_entry_error','')[:320],plan=plan(folder) if ready else None)


def verify_pair(folder,head):
    check=read(folder/'checked.json')
    assert check['diagnostic_budget'] is None and check['elapsed_s']<=20 and abs(check['release']['gap_m']-.05)<1e-6
    p=plan_record.load(folder/'complete-plan-NOT-EXECUTABLE.json')
    first=plan_record.load(head/'complete-plan-NOT-EXECUTABLE.json')
    np.testing.assert_allclose(p['q_start'],field.successor_start(first),rtol=0,atol=1.e-9)
    gate=p['receiver_drop_assumption']
    assert gate['previous_drop']['source_object_id']==first['target']['id']
    for s in p['segments'][:2]:
        assert gate['previous_drop']['object']['id'] in {o['id'] for o in s['package']['evidence']['context']['world']}
    return dict(check=check,plan=plan(folder),search=ledger(folder),gate=gate)


def compare(a,b):
    plans=[plan_record.load(d/'complete-plan-NOT-EXECUTABLE.json') for d in (a,b)]
    assert plans[0]['target']['id']==plans[1]['target']['id']
    counts=[]
    for t,u in zip(*(p['segments'] for p in plans),strict=True):
        assert t['stage']==u['stage']
        def q(s):return [pt['q'] for pt in s['package']['prepared']['points']]
        np.testing.assert_array_equal(q(t),q(u))
        counts.append(len(q(t)))
    return counts


def main(w,prior,stage='final'):
    data={}
    rounds=read(A/'jobs/d9b3a5c399544154b10a1d7fbaf67928/job.json')['rounds']
    for name,(base,task,prefix,n) in TASKS.items():
        f=base/task
        obs=read(f/'observation.json')['observation_id']
        assert obs.startswith(prefix)
        if base==A:
            assert any(r['task_id']==task and r['observation_id']==obs and r.get('target_detection_index')==n for r in rounds)
        data['field/'+name]=recorded(f)
        if n is not None:assert data['field/'+name]['plan']['target']==f'{obs}-carton-{n}'
        for key in ([name] if name!='third' else ['third','third0','third1']):
            old='base' if name not in ('upper','third') else 'clean'
            new=stage if stage=='final' else 'p0' if name!='third' else 'p2'
            for group in [old,new]:
                r=data[group+'/'+key]=replay(w/group/key)
                assert r['task_id']==task
                if r['plan']:
                    expected=n if n is not None else int(key[-1]) if key!='third' else 0
                    assert r['plan']['target']==f'{obs}-carton-{expected}'
                elif group==new:raise AssertionError((group,key,r['reject']))
    for k in ('minusZ','p1/third0','p1/third1','straight/third1','straight/predicted'):
        data[k]=replay(w/k)
    group=stage if stage=='final' else 'p2'
    for k in ['predicted','fourth','fifth']:
        data[group+'/'+k]=replay(w/group/k)
    for k in ('evening1','evening0','afternoon1','afternoon0','upper'):
        if stage=='final':
            data['p0/'+k]=replay(w/'p0'/k)
            data['final/'+k]['identical_to_p0']=compare(w/'final'/k,w/'p0'/k)
    for k in ('third','third0','third1','predicted'):
        if stage=='final':
            data['p2/'+k]=replay(w/'p2'/k)
            data['final/'+k]['identical_to_p2']=compare(w/'final'/k,w/'p2'/k)
    for k in ('pair1','pair2','pair3','next5'):
        if not (w/k/'checked.json').exists():continue
        data[k]=verify_pair(w/k,w/group/('fifth' if k=='next5' else 'third0'))
    for k,previous in [(group+'/fourth','new4'),(group+'/fifth','new5'),('next5','next5')]:
        data[k]['identical_to_priority']=compare(w/k,prior/previous)
    left=next(x for x in read(w/group/'fifth/replay-report.json')['field_preparation']['targets'] if x['index']==2)
    assert left['rejected']=='REOBSERVE_BOTTOM_ENVELOPE_CONSUMES_RELEASE_GAP'
    data['left5']=dict(reason=left['rejected'],margins=left['margins'])
    assert data['next5']['gate']['conditional_detach']
    assert data['next5']['gate']['stages_with_previous_drop']==['approach','contact']
    busy=read(next((w/'next5').rglob('detach-zx-sent-check.json')))
    hit=busy.get('path_failure') or busy['failure']
    assert set(hit['pair'])=={data['next5']['plan']['target'],data['next5']['gate']['previous_drop']['object']['id']}
    cleared=read(next((w/'next5').rglob('detach-zx-cleared-sent-check.json')))
    assert cleared['native_valid'] and not cleared.get('path_failure') and not cleared.get('failure')
    for k in ('generic/evening1','generic/evening0'):
        if (w/k/'replay-report.json').exists():
            data[k]=replay(w/k)
    if (w/'alt4/checked.json').exists():
        check=read(w/'alt4/checked.json')
        assert check['diagnostic_budget'] is None and check['elapsed_s']<20
        data['alt4']=dict(check=check,search=ledger(w/'alt4'),plan=plan(w/'alt4'),
                          identical_to_priority=compare(w/'alt4',prior/'alt4'))
    return data


if __name__=='__main__':
    print(json.dumps(main(*map(Path,sys.argv[1:3]),*sys.argv[3:]),indent=2,ensure_ascii=False))
