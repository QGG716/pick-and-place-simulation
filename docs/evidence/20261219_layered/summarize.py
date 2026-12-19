"""Verify paired identities, native evidence, shortlists and permissions. Write a compact, portable record."""
from collections import Counter
from statistics import median
import re
import numpy as np

from replay import Path, cases, read, save

OUT=Path('outputs')
HERE=Path(__file__).resolve().parent


def pick(d,*keys):
    return {key:d[key] for key in keys if key in d}


def ref(root,v):
    if isinstance(v,dict) and '$same_as' in v:
        node=root
        for name in v['$same_as'].split('/')[1:]:
            node=node[int(name)] if isinstance(node,list) else node[name]
        return node
    return v


def choice(p):
    c=p['binding']['physical_cycle']['candidate']
    t=c['contact_search']
    is_top=t.get('top_contact',{}).get('grip')=='TOP_FACE'
    a=t['top_contact'] if is_top else t.get('single_contact') or {}
    r=p['release_pose']['evidence']['release_region']
    goal=r['chosen']
    return dict(holding=pick(c.get('holding_capacity',{}),'status','minimum_margin','hardware_validation'),
        index=p['candidate_index'],face='top' if is_top else 'front',seals=len(c['active_ids']),
        contact_tcp=c['tcp_pose'],direction=a.get('long_side_toward'),radius_m=float(np.linalg.norm(np.array(c['tcp_pose'])[:2,3])),
        receiver=goal.get('receiver','longitudinal'),xy=ref(p,goal['point']),release_tcp=ref(p,goal['goal_tcp']),
        points=r['points'],full_audit=p['full_path_validated'],q_return=p.get('q_return'),
        **{k:ref(p,v) for k,v in pick(goal,'landing','coordinates','belt_footprint').items()})


def simple_pair(v):
    return re.sub(r'[a-f0-9-]{36}-carton-', 'carton-', str(v))


def region_rows(folder):
    for path in sorted(folder.rglob('release-region-*.json')):
        if path.name.endswith('-native.json'):
            continue
        d=read(path)
        if 'screened' in d and isinstance(d['screened'],list):
            yield path,d


def history(c):
    folder=Path(c['task'])
    row=pick(c,'historical_target')
    if c['historical_target']==c['target']:
        row.update(pick(c,'physical','cycle_state','release_confirmed'))
        if c['pressure']:
            row['pressure']=pick(c['pressure'],'rule','held','released')
        if (folder/'complete-plan.json').exists():
            p=read(folder/'complete-plan.json')
            row['choice']=choice(p.get('plan',p))
    if c['key']=='e324c69d-0':
        row['candidate_count']=len(read(next(folder.glob('*-carton-0-candidates.json'))))
    if c['key']=='17d0fe97-3':
        row['regions']=[(f.name,d['points'],len(d['screened'])) for f,d in region_rows(folder) if '-carton-3-' in str(f)]
    return row


def plan_data(folder,x):
    row=pick(x,'status','stages','error','elapsed_s','planning_s','preparation_s','initial_mm','request_mm',
             'simulated_clearance','scene_reconfirmation','board_events','receivers','counterfactual')
    if x['status']=='PLAN_READY':
        row['choice']=choice(read(folder/'complete-plan-NOT-EXECUTABLE.json')['plan'])
        assert row['choice']['full_audit'] and all(s[1]=='PASS' for s in x['stages'])
    return row


def base(folder,x):
    row=plan_data(folder,x)
    row['generated']={str(p.parent.relative_to(folder)):len(read(p)) for p in folder.rglob('*-candidates.json')}
    row['regions']=[]
    for f,d in region_rows(folder):
        pairs=Counter()
        for r in d['screened']:
            for key,val in r.get('screen',{}).items():
                if isinstance(val,dict) and val.get('pair'):
                    pairs[simple_pair([key,*val['pair']])]+=1
                    break
        row['regions'].append(dict(name=f.name,points=d['points'],screened=len(d['screened']),pairs=pairs.most_common(4)))
    return row


def layered(folder,x):
    out=plan_data(folder,x)
    out['time_to_plan_or_stop_s']=x.get('planning_s',x['elapsed_s'])
    if 'simulation' in x:
        sim=x['simulation']
        out['simulation']=pick(sim,'state','reason','valves','may_hold','authorized','pressure_source','release_sent',
                               'release_attempted','gap_m','physical','tracking','q_end')
        out['simulation']['pressure']=pick(sim['pressure'],'rule','held','released')
        if x['status']=='PLAN_READY':
            assert sim['state']=='COMPLETE' and sim['authorized'] and sim['release_sent'] and not sim['may_hold']
            assert np.allclose(out['choice']['q_return'],sim['q_end'],atol=.001)
    if 'feedback' in x:
        out['feedback']=pick(x['feedback'],'reading_m','overall_height_m','h_m','latest_age_s','window_samples','window_spread_m')
    points=x.get('points',x.get('proposed_points',[]))
    out['points']=[dict(receiver=(p.get('receiver') or {}).get('id','longitudinal'),xy=p['xy'],coordinates=p['coordinates']) for p in points]
    out['points_confirmed']='points' in x
    out['candidates']=[]
    out['planning_order']=[]
    out['failures']=[]
    folders={}
    for f in sorted(folder.rglob('*-layered-search.json')):
        report=read(f)
        assert report['points']==points
        for c in report['candidates']:
            place=c['placement']
            item=pick(c,'index','face','seals','tcp','screen','screen_reason','direct','travel_rad','result','reason','vacuum')
            item.update(direction=place['long_side_toward'],placement=place['placement'])
            out['candidates'].append(item)
            sub=f.parent/(f.name.removesuffix('-layered-search.json')+'-'+str(c['index']))
            folders[sub]=c['index']
        out['planning_order']+=report['planning_order']
        for v in report['failures']:
            detail=pick(v,'reason','candidate','whole_carton')
            detail['reason']=simple_pair(detail['reason'])[:550]
            if detail not in out['failures']:
                out['failures'].append(detail)
    combos=set()
    directions={}
    rows=[]
    for f,d in region_rows(folder):
        assert d['points']<=3
        for r in d['screened']:
            i=folders[f.parent]
            j=r['order']
            assert np.allclose(points[j]['xy'],r['point'])
            assert r.get('receiver')==(points[j]['receiver'] or {}).get('id')
            combos.add((i,j))
            g=r.get('layered_goal',{})
            item=dict(candidate=i,point=j,profile=d['profile'],**pick(r,'result','receiver','landing'))
            if 'reason' in r:item['reason']=simple_pair(r['reason'])[:260]
            item.update(pick(g,'mode','tcp','ik_solutions'))
            if 'belt_footprint' in r and r['belt_footprint']:
                item['measured_projection']=r['belt_footprint']
            rows.append(item)
    counts=Counter()
    distinct=set()
    for sub,i in folders.items():
        if not sub.is_dir():
            continue
        for f in sub.glob('*-native.json'):
            if '-sent' in f.name or 'probe-path' in f.name:
                continue
            rec=read(f)
            request=rec.get('request',{})
            if request.get('op')=='ik':
                counts['ik_requests']+=1
                counts['ik_seeds']+=len(rec.get('seeds',[]))
                counts['solutions']+=len(rec.get('distinct_solutions',[]))
                if f.name.startswith('release-region-ik-'):
                    j=int(f.stem.split('-')[-2])
                    assert j<len(points)
                    combos.add((i,j))
                    R=np.asarray(request['goal_pose'])[:3,:3]
                    assert np.allclose(directions.setdefault((i,j),R),R,atol=1e-7)
                    counts['release_ik_requests']+=1
                if f.name.startswith('approach-endpoint-ik'):
                    distinct.add(i)
            if request.get('op')=='plan':
                counts['path_plan_records']+=1
                if f.name.startswith('detach-') and 'transfer' not in f.name and 'ladder' not in f.name:
                    counts['detach_path_records']+=1
    out.update(regions=rows,record_counts=dict(counts),combos=sorted(combos),approach_ik_candidates=sorted(distinct))
    assert len(points)<=3 and len(combos)<=9 and len(out['candidates'])<=3
    assert len({(c['face'],tuple(np.round(np.asarray(c['tcp']).ravel(),7))) for c in out['candidates']})==len(out['candidates'])
    if 'choice' in out:
        a=out['choice']
        if x['height']['layer']=='UPPER':
            assert a['face']=='front' and a['receiver']=='longitudinal'
        else:
            assert a['receiver'] in ('layout_part_356','layout_part_387') and abs(out['simulation']['gap_m']-.05)<.001
        axis=[-1,0,0] if a['face']=='front' and a['receiver']!='longitudinal' else [0,0,-1]
        assert np.allclose(np.asarray(a['release_tcp'])[:3,2],axis,atol=1e-6)
    return out


def stats(rows,key):
    times=[r[key].get('time_to_plan_or_stop_s',r[key]['elapsed_s']) for r in rows]
    n=sum(r[key]['status']=='PLAN_READY' for r in rows)
    return dict(ready=n,failed=len(rows)-n,median_s=median(times),max_s=max(times),slowest=rows[times.index(max(times))]['key'])


def main():
    geometry=read(OUT/'geometry-only.json')
    rows=[]
    for c in cases():
        k=c['key']
        paths=[OUT/m/k for m in ('base','layered')]
        a,b=[read(f/'result.json') for f in paths]
        assert all(a[v]==b[v] for v in ['sha256','q_start','return_j1','budget','queue','frozen_lift'])
        assert b['height']==geometry[k]['height']
        row=dict(**pick(c,'job','round','key','target','preplan','queue','budget'),historical=history(c),
                 q_start=a['q_start'],return_j1=a['return_j1'],sha256={Path(name).name:v for name,v in a['sha256'].items()},
                 start_height_source='FROZEN' if a['frozen_lift'] else 'REFERENCE_NO_READING',
                 **geometry[k],base=base(paths[0]/'plan',a),layered=layered(paths[1]/'plan',b))
        if k in ('e324c69d-0','17d0fe97-3','17d0fe97-1'):
            p=OUT/'preset'/k
            x=read(p/'result.json')
            assert x['sha256']==b['sha256'] and x['q_start']==b['q_start'] and x['budget']==b['budget']
            assert x['initial_mm']==b['request_mm'] and not x['board_events']
            row['separate_static_diagnostic']=layered(p/'plan',x)
        rows.append(row)
    demo=OUT/'cap_demo'/'53f19ce0-2'
    run=read(demo/'result.json')
    original=read(OUT/'layered'/'53f19ce0-2'/'result.json')
    assert run['sha256']==original['sha256'] and run['q_start']==original['q_start']
    assert all(v['status']=='CAPPED_AT_MAXIMUM' and v['clipped_m']>0 for v in run['receivers'].values())
    cap=layered(demo/'plan',run)
    cap.update(key=run['key'],limits=run['limits'])
    report=dict(separate_cap_demo=cap,baseline_commit='ed7b5b3c703c86c2e3ecf126c47cbf8e6b9d1d01',physical_acceptance='NOT_RUN',
                simulated_limits=b['limits'],base=stats(rows,'base'),layered=stats(rows,'layered'),records=rows)
    save(HERE/'results.json',report)
    print(report['base'],report['layered'])


if __name__=='__main__':
    main()
