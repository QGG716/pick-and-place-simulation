"""Verify raw R5 results before reporting them. No motion planning or incoming plan files are reused."""
import argparse
from collections import Counter, defaultdict
import hashlib
import importlib.util
import json
from pathlib import Path
from statistics import median
import sys

import numpy as np
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.single_carton.layered_link import durations

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'20261220_layered_r3'))
from replay import cases, read, save
from bench import FOCUS

spec=importlib.util.spec_from_file_location('round_four',HERE.parent/'20261220_layered_r4/audit.py')
four=importlib.util.module_from_spec(spec)
spec.loader.exec_module(four)

MODES=['r4','order','compact','full','tuned','off']


def stats(values):
    v=list(values)
    return dict(sum=sum(v),median=median(v),worst=max(v),count=len(v)) if v else {}


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True).encode()).hexdigest()


def trajectory(folder):
    assert not (folder/'plan/complete-plan.json').exists()
    return plan_record.load(folder/'plan/complete-plan-NOT-EXECUTABLE.json')


def quality(folder,c):
    assert not (folder/'plan/complete-plan.json').exists()
    if c['status']!='PLAN_READY':
        return dict(error=c.get('error','')[:600],refresh=c.get('refresh_required'))
    sim=c['simulation']
    assert sim['state']=='COMPLETE' and sim['authorized'] and not sim['may_hold']
    assert sim['pressure']['held'] and sim['pressure']['released']
    assert sim['valves']==['SIMULATED_GRIP','SIMULATED_RELEASE']
    assert c['motion_planning_s']<=c['budget']+.1
    p=trajectory(folder)
    assert p['full_path_validated'] and all(s['package']['evidence']['sent_path_collision']=='PASS' for s in p['segments'])
    assert all(flag=='PASS' for _,flag in c['stages'])
    np.testing.assert_allclose(p['q_start'],c['q_start'],atol=1e-8,rtol=0)
    chosen=c['chosen']
    assert chosen['check']['valid'] and len(c['release']['corners_m'])==8
    receiver=chosen.get('receiver')
    if receiver:
        assert chosen['landing']['support_id']=='site_layout_'+receiver and abs(sim['gap_m']-.050)<=.001
    stages=durations(p)
    if (c.get('link') or {}).get('executed'):
        assert sim['decision']['action']=='DIRECT' and sim['ended_at']
        del stages['return_empty']
    check=dict(cups=c['seals'],face=c['grip'],receiver=receiver or 'LONGITUDINAL',
        release_xy=chosen['point'],gap_mm=sim.get('gap_m')*1000 if 'gap_m' in sim else None,
        tcp=p['candidate']['tcp_pose'],release_tcp=chosen['goal_tcp'],orientation=chosen['check']['tool_orientation'],
        fk_error_m=chosen['check']['position_error_m'],corners_sha=digest(c['release']['corners_m']),
        release_confirmed=sim.get('release_confirmed',sim['pressure']['released']),
        active_ids=p['candidate']['active_ids'],pressure={k:sim['pressure'][k] for k in ('held','released')},
        sent_audits=[x[0] for x in c['stages']],motion_s=sum(stages.values()),segments_s=stages,
        return_reference=p['q_return'],native_digest=digest(p['native_libraries']))
    if not receiver:
        from longitudinal import diagnostic
        check['longitudinal']=diagnostic(p,c['simulated_state'])
    if c['height'].get('upper_followup_transverse'):
        check['withdrawal']=four.yz_metrics(folder)
    return check


def group_audits(rows):
    stages=defaultdict(Counter)
    for a in rows:
        name=a['stage']
        if name.startswith('record/'):
            name='record_only'
        elif a['record'].endswith('-end-precheck'):
            name='detach_end_precheck'
        v=stages[name]
        v.update(dispatch=1,complete=int(a['completed']),incomplete=int(not a['completed']),chunks=a['chunks'],
            replies=a['replies'],reused=a['reused'],reused_edges=a.get('reused_edges',0),probe_states=a['states'],thread_cpu_s=a['cpu_s'],
            wait_s=a['wait_s'],chunk_wall_sum_s=a['native_wall_s'])
        if 'rejected_chunks' in a:
            v.update(rejected_chunks=a['rejected_chunks'],started=a['started'])
    return stages


def proof(folder):
    # Source and consumer saved the same complete probe array, slice and
    # permission set. The worker's handle is local but the scene digest is not.
    rows=[]
    for path in (folder/'plan').glob('*-payload-neighbour-record-sent-transfer*-native.json'):
        row=read(path)
        if row['status']!='IDENTICAL_TASK_AUDIT':continue
        source=Path(row['source'])
        assert source.is_relative_to(folder.resolve()/'plan')
        old=read(source)
        a,b=row['request'],old['request']
        for k in (a.keys() & b.keys())-{'probe_path_ref'}:
            assert a[k]==b[k],(path,k)
        assert a['scene_fingerprint']==b['scene_fingerprint']
        assert set(a)^set(b)<={'world','scene_handle','request_budget_s','absolute_deadline_monotonic_s',
                              'deadline_clock_reference_monotonic_s'}
        x,y=a['probe_path_ref'],b['probe_path_ref']
        assert all(x[k]==y[k] for k in ('start_state','end_state','sha256','format'))
        for f,r in ((path,x),(source,y)):
            assert hashlib.sha256((f.parent/r['file']).read_bytes()).hexdigest()==r['sha256']
        assert old['result']['native_valid'] and old['result']['legacy_intersection_valid']
        assert not old['result'].get('path_failure')
        rows.append(dict(key=row['key'],file=path.name,source=source.name,interval=row['interval'],
                         probe_sha=x['sha256'],scene=a['scene_fingerprint']))
    return rows


def main_row(folder):
    c=read(folder/'result.json')
    assert c['physical_acceptance']=='NOT_RUN'
    search=max((read(path) for path in (folder/'plan').rglob('*layered-search.json')),
               key=lambda g:len(g['candidates']),default={})
    poses=search.get('candidates',[])
    dispatch=search.get('planning_order',[])
    native=search.get('native_dispatches',[])
    events=search.get('events',[])
    points=search.get('points',[])
    pairs=search.get('release_combinations',[])
    work=c['work']
    calls=work['calls']
    compact=c['layered_configuration'].get('compact_candidates',False)
    limit=2 if compact else 3
    assert len(poses)<=limit and len(points)<=limit and len(pairs)<=limit**2
    assert len(dispatch)==len(set(dispatch)) and calls.get('valid_cups',0)==len(poses)
    assert not calls.get('valid_cups_many') and not calls.get('solve')
    if compact:
        assert len(search.get('used_points',[]))<=2
        assert sum(e['event']=='RELEASE_CHECK' for e in events)==calls.get('option',0)
        if len(poses)==1 and poses[0]['result']=='FULL_PLAN_PASSED':
            assert len(search['slots'])==1
    if c['key'] in FOCUS and c['layered_configuration'].get('defer_first_top'):
        assert dispatch==[1] and [e['event'] for e in events][:6]==[
            'REGISTER','PRECHECK','DEFER','REGISTER','PRECHECK','DISPATCH']
        assert calls.get('plan_candidate_segments')==1
        assert not any('approach-ompl' in r['name'] for r in native)
    summary=quality(folder,c)
    series=group_audits(work['audit'])
    audits=sum(v['dispatch'] for k,v in series.items() if k not in ('record_only','detach_end_precheck'))
    assert audits==(folder/'run.log').read_text().count('最终发送轨迹'),(folder,audits)
    rec=folder/'plan/record-only-audits.json'
    after={}
    if rec.exists():
        log=read(rec)
        after=dict(wall_s=log['wall_s'],error=log.get('worker',{}).get('error'),
                   results=Counter((r['result'] or {}).get('status') for r in log['results']))
    reuse=proof(folder)
    if folder.parent.parent.name=='full' and folder.parent.name=='main' and c['status']=='PLAN_READY':
        assert rec.exists() and not after['error'] and not after['results'].get('RECORD_FAILED_NOT_A_DECISION'),folder
        assert series['record_only']['dispatch']==sum(after['results'].values())
        assert len(reuse)==series['record_only']['reused']
        assert series['record_only']['incomplete']==0
    ik=[r for r in native if 'ik' in r['operation']]
    counters=dict(poses=len(poses),releases=len(search.get('used_points',[])) if 'events' in search else len({
        (v.get('belt'),tuple(v['point'])) for v in pairs}),points=len(points),combinations=len(pairs),dispatch=len(dispatch),
        ik_requests=len(ik),ik_seeds=sum(r['seed_count'] for r in ik),audits=audits,
        **search.get('geometry_work',{}))
    clock=search.get('times',{})
    clock.update(motion_plan=c.get('motion_planning_s',0.),prepare=c.get('preparation_s',0.),
                 full_plan=c.get('planning_s',c['elapsed_s']),command=summary.get('motion_s',0.),
                 virtual=c.get('total_virtual_s',0.),endpoint_ik=work['wall_s'].get('endpoint_ik',0.),
                 wait=sum(r['wait_s'] for r in work['audit']))
    return dict(key=c['key'],layer=c['height']['layer'],job=c['job'],status=c['status'],initial_mm=c['initial_mm'],
        target_mm=c.get('request_mm'),budget=c['budget'],sha256=c['sha256'],q_start=c['q_start'],frozen_lift=c['frozen_lift'],
        resources=c['resources'],quality=summary,counts=counters,work=calls,audit=series,record_worker=after,reuse=sorted(reuse,key=lambda x:x["interval"]),
        release_margins=c.get('release_margins'),times_s=clock,order=dispatch,events=[[e['event'],e.get('index')] for e in events],
        attempts=[dict(index=r['index'],seals=r['seals'],face=r['face'],slot=r['slot'],screen=r['screen'],
            reason=r.get('screen_reason'),result=r.get('result')) for r in poses],
        native_planners=[r['name'] for r in native if r['operation']=='plan'])


def totals(rows):
    work,counts=Counter(),Counter()
    audits=defaultdict(Counter)
    for r in rows:
        counts.update(r['counts'])
        work.update(r['work'])
        for k,v in r['audit'].items():audits[k].update(v)
    return dict(n=len(rows),passed=sum(r['status']=='PLAN_READY' for r in rows),counts=counts,work=work,audit=audits,
        timing={k:stats(r['times_s'].get(k,0.) for r in rows) for k in sorted(set().union(*(r['times_s'] for r in rows)))})


def folder_for(root,mode,key):
    folder=root/mode/'main'/key
    if mode=='r4' and 'INPUT_CHANGED' in read(folder/'result.json').get('error',''):
        return root/'recheck/main'/key
    # Keep the original timed-out trace. Only an independent replay with the same inputs
    # and budget can provide the cause beyond the timeout.
    return folder


def matched(root):
    rows={};focus={}
    for mode in MODES:
        rows[mode]={c['key']:main_row(folder_for(root,mode,c['key'])) for c in cases()}
        assert len(rows[mode])==22
        if mode in ('r4','full'):
            pos=read(root/(mode+'-positions.json'))
            for k,r in rows[mode].items():r['counts']['unique_scored']=pos[k]
        for k,r in rows[mode].items():
            old=rows['r4'][k]
            for name in ('sha256','q_start','frozen_lift','initial_mm','target_mm','budget','resources','job','layer'):
                assert old[name]==r[name],(mode,k,name)
        if mode in ('compact','tuned','off'):continue
        focus[mode]={}
        for key in sorted(FOCUS):
            trials=[main_row(root/mode/('repeat-'+str(i))/key) for i in range(1,4)]
            for t in trials:
                assert t['status']=='PLAN_READY'
                for name in ('sha256','q_start','initial_mm','target_mm','budget','resources'):
                    assert t[name]==rows[mode][key][name]
                for name in ('cups','receiver','face','orientation','release_xy'):
                    assert t['quality'][name]==rows['r4'][key]['quality'][name]
            focus[mode][key]=dict(timing=totals(trials)['timing'],records=[
                dict(times_s=r['times_s'],calls=r['work'],order=r['order']) for r in trials])
    common=[k for k in rows['r4'] if all(rows[m][k]['status']=='PLAN_READY' for m in MODES)]
    changes=[]
    for m in MODES[1:]:
        for k in rows[m]:
            o,r=rows['r4'][k],rows[m][k]
            if o['status']!=r['status']:changes.append([m,k,'status'])
            if k not in common:continue
            for key in ('face','cups','receiver','release_xy','orientation','sent_audits','release_confirmed'):
                if o['quality'][key]!=r['quality'][key]:changes.append([m,k,key])
            if o['quality'].get('longitudinal'):
                a,b=o['quality']['longitudinal'],r['quality']['longitudinal']
                assert a['part']==b['part'] and abs(a['envelope_to_inclined_cad_mm']-b['envelope_to_inclined_cad_mm'])<.001
            for key in ('tcp','release_tcp','gap_mm'):
                if o['quality'][key] is None and r['quality'][key] is None:continue
                if not np.allclose(o['quality'][key],r['quality'][key],atol=1e-6,rtol=0):changes.append([m,k,key])
    summary={m:dict(all=totals(list(rows[m].values())),common=totals([rows[m][k] for k in common]),
        by_layer={layer:totals([r for r in rows[m].values() if r['layer']==layer]) for layer in ('UPPER','LOWER')})
        for m in MODES}
    return dict(main=rows,common=common,summary=summary,changes=changes,focus=focus)


def chain(root,key):
    timeline=read(root/(key+'-timeline.json'))
    previous=None
    mm=None
    actions=[]
    stops=[]
    wall=virtual=0.
    for c in timeline['events']:
        if previous is not None:
            np.testing.assert_allclose(previous,c['q_start'],atol=1e-7,rtol=0)
        if mm is not None and c.get('initial_mm') is not None:
            assert c['initial_mm']==mm
        folder=root/c['key']
        if c['status']!='PLAN_READY':
            assert not c.get('simulation'),(root,c['key'],c.get('error'))
            stops.append(dict(key=c['key'],target=c['target'],reason=c.get('error','')[:180]))
            wall+=c.get('elapsed_s',0.)
            continue
        q=quality(folder,c)
        previous=c['simulation']['q_end']
        mm=c['request_mm']
        row=dict(key=c['key'],frame=Path(c['task']).name[:8],target=c['target'],height_mm=mm,
                 start=c['q_start'],end=previous,budget_s=c['budget'],plan_s=c.get('planning_s'),
                 motion_plan_s=c.get('motion_planning_s'),prep_s=c.get('preparation_s'),
                 virtual_s=c['total_virtual_s'],lift_s=c.get('lift_motion_virtual_s',0.),quality=q)
        data=c.get('link') or {}
        if data:
            row['link']={k:v for k,v in data.items() if k not in ('condition','q','a_motion','b_motion')}
            if data.get('executed'):
                cond=data['condition']
                assert data['route']=='DIRECT' and data['comparison']['saving_s']>0
                assert data['overlap_wall_s']>0 and data['planning_s']<=data['budget_s']
                assert set(cond['stages_with_previous_drop'])>={'approach','contact'}
                assert len(data['gate']['checks'])>=2 and data['gate']['checks'][-1]['remaining_s']==0
                assert abs(data['gate']['assumed_clear_s']-c['simulation']['release_s']-3)<1e-6
                assert data['gate']['checks'][-1]['now_s']>=data['gate']['assumed_clear_s']
                row['link']['conditional']=cond.get('conditional_detach',False)
                row['link']['stages_with_previous_drop']=cond['stages_with_previous_drop']
                row['link']['conflicts']=cond.get('conflicts',[])
        if c.get('chain_start_source') in ('AUDITED_WITHDRAW','AUDITED_RELEASE'):
            a=actions[-1]
            assert a['link']['executed'] and a['frame']==row['frame'] and a['height_mm']==mm
            np.testing.assert_allclose(q['return_reference'],a['quality']['return_reference'],rtol=0,atol=1e-7)
            assert abs(q['motion_s']+a['quality']['motion_s']-a['link']['comparison']['direct_pair_s'])<1.e-8
        else:
            # The virtual time integrated on the simulated board already includes
            # the plan wait and (for A) the entire direct B cycle.
            virtual+=data.get('total_virtual_s',c['total_virtual_s'])
            wall+=c['planning_s']
        actions.append(row)
    reading=sum(e.get('replay_read_wall_s',0.) for e in timeline['refreshes'])
    return dict(actions=actions,non_actions=stops,stop=timeline['stop'],moves=timeline['simulated_lift_moves'],
        refreshes=timeline['refreshes'],motion_s=sum(a['quality']['motion_s'] for a in actions),
        unhidden_planning_wall_s=wall,virtual_s=virtual,refresh_file_wall_s=reading,
        estimated_cycle_s=wall+virtual+reading,observation_capture_s=None)


def continuity(root):
    results={}
    for key in ('e324c69d-0','b3107332-1','6264ddda-0','53f19ce0-2'):
        main=chain(root/'linked',key)
        back=chain(root/'return',key)
        def ids(x):
            return [(a['frame'],a['target'],a['quality']['cups'],a['quality']['receiver']) for a in x['actions']]
        assert ids(main)==ids(back),(key,ids(main),ids(back))
        group=results[key]=dict(linked=main,control=back)
        if key.startswith('6264'):
            a,b=main['actions']
            assert a['link']['route']=='RETURN' and 'HEIGHT_CHANGE' in a['link']['discard']
            assert a['quality']['receiver']=='LONGITUDINAL' and b['quality']['receiver']=='layout_part_387'
            assert b['quality']['orientation']=='TOOL_FACE_PARALLEL_TO_BASE_YZ'
            assert b['quality']['withdrawal']['withdrawal_mm']>0
        if key.startswith(('e324','b310')):
            repeat=[]
            for i in range(1,4):
                d=root/'linked'/('repeat-'+str(i))
                joined,control=chain(d,key),chain(d/'return',key)
                assert ids(joined)==ids(control)==ids(main)[:2]
                a,b=joined['actions']
                info=a['link']
                assert info.get('executed') and info['route']=='DIRECT'
                assert abs(info['comparison']['return_pair_s']-control['motion_s'])<1e-6
                repeat.append(dict(joined_motion=joined['motion_s'],return_motion=control['motion_s'],
                    joined_cycle=joined['estimated_cycle_s'],return_cycle=control['estimated_cycle_s'],
                    overlap_wall=info['overlap_wall_s'],wait_plan=info['wait_plan_s'],preplan_wall=info['preplan_wall_s'],
                    joined_between=info['comparison']['direct_between_s'],return_between=info['comparison']['return_between_s'],
                    joined_feedback=info['feedback_virtual_s'],joined_lift=info['lift_virtual_s'],
                    clear_wait=info['gate']['wait_before_grip_s'],b_budget=b['budget_s']))
            group.update(repeat=repeat,seconds={k:stats(r[k] for r in repeat) for k in repeat[0]})
    return results


def sweeps(root,rows):
    data=read(root/'sweeps-v2.json')
    assert len(data)==13
    for group in data:
        for mode in ('r4','full'):
            c=read(folder_for(root,mode,group['key'])/'result.json')
            a=next(e for e in c['board_events'] if 'h_interval_m' in e)
            b=group['scalar' if mode=='r4' else 'normal']
            from sweeps import comparable,equal
            equal(comparable(a,False),comparable(b,False))
    results={}
    for m in ('scalar','batch','normal'):
        times={k:stats(sum(g['repeats'][i][m][k] for g in data) for i in range(3))
               for k in ('cpu_s','wall_s','boxes_cpu_s')}
        counts={k:{x:sum(g['repeats'][0][m]['counts'][k][x] for g in data) for x in ('records','samples')}
                for k in ('LIFT_PART','LIFT_STACK','ROBOT')}
        results[m]=dict(times=times,counts=counts)
    return results


def main():
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    p.add_argument('--out',type=Path)
    args=p.parse_args()
    root=args.root.resolve()
    data=matched(root)
    data['sweeps']=sweeps(root,data['main'])
    data['sweep_trials']={g['key']:{mode:{k:stats(t[mode][k] for t in g['repeats'])
        for k in ('cpu_s','wall_s','boxes_cpu_s')} for mode in ('scalar','batch','normal')}
        for g in read(root/'sweeps-v2.json')}
    data['baselines_rechecked']=[c['key'] for c in cases()
        if folder_for(root,'r4',c['key'])!=root/'r4'/'main'/c['key']]
    data['switches']={mode:read(folder_for(root,mode,'e324c69d-0')/'result.json')['layered_configuration']
                      for mode in MODES}
    data['drop_sweep']=read(root/'linked/6264-release-sweep.json')
    data['chains']=continuity(root)
    data['withdrawal']=read(root/'withdrawal.json')
    sys.path.insert(0,str(HERE.parents[2]/'tools'))
    from layered_review_records import support_failures
    folder=root/'full/main/17d0fe97-3/plan'
    reports=list(folder.rglob('*-layered-search.json'))
    data['support_failures']=[hit for report in reports for hit in
        support_failures(report.parent,report.name.removesuffix('-layered-search.json'))]
    assert data['support_failures']
    assert all(v['audit']['withdraw']['complete'] and not v['audit']['withdraw']['incomplete']
               for v in data['withdrawal'].values())
    data['supplement']={}
    for mode in ('record-r4','compact-recheck'):
        data['supplement'][mode]=[main_row(f.parent) for f in sorted((root/mode/'main').glob('*/result.json'))]
    data['physical_acceptance']='NOT_RUN'
    for m in MODES:
        assert data['summary'][m]['all']['passed']==20,(m,data['summary'][m]['all']['passed'])
        assert data['summary'][m]['by_layer']['UPPER']['passed']==8
        assert data['main'][m]['02c15f23-0']['quality']['refresh']=='BOTTOM_ENVELOPE'
        if m!='compact' or not data['supplement']['compact-recheck']:
            assert 'ALL_PROFILES_REJECTED' in data['main'][m]['17d0fe97-3']['quality']['error']
    assert len(data['common'])==20
    # Re-read the previously rejected intervals from the exact-budget repeat.
    assert all('ALL_PROFILES_REJECTED' in x['quality']['error']
               for x in data['supplement']['compact-recheck'] if x['key']=='17d0fe97-3')
    for m in ('full','tuned','off'):
        for k in data['common']:
            a,b=data['main']['r4'][k],data['main'][m][k]
            assert sorted(a['quality']['active_ids'])==sorted(b['quality']['active_ids']),(m,k,'active_ids')
            assert b['quality']['release_confirmed'] and a['quality']['native_digest']==b['quality']['native_digest']
    for k in ('e324c69d-0','b3107332-1'):
        a=data['main']['tuned'][k]
        assert a['audit']['record_only']['incomplete']==0
        assert len(a['reuse'])==len(data['main']['full'][k]['reuse'])
        assert not a['record_worker']['error']
    assert not data['changes'],data['changes']
    save(args.out or root/'results.json',data)
    for m in MODES:print(m,data['summary'][m]['all']['passed'],data['summary'][m]['common']['counts'])
    print('quality changes',data['changes'])


if __name__=='__main__':
    main()
