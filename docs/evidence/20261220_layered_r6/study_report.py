"""Compare paired poses, solved packages and veto audits. Offline evaluator, never a selection input."""
from collections import Counter
from hashlib import sha256
from pathlib import Path
from statistics import median
import sys
import numpy as np
from replay import read, save
from audit import main_row
from bench6 import FOCUS, SLOW

HERE=Path(__file__).resolve().parent
MODES={'r5':'base','r6-fast':'study/r6-fast','r6-strict':'study/r6-strict','r6':'study/r6'}
MOTION='motion_plan'


def row(folder):
    result=read(folder/'result.json')
    summary=main_row(folder)
    raw=summary['counts']
    key=folder.name
    assert raw['poses']<=2 and raw['releases']<=2 and raw['combinations']<=4
    counts=result.get('concrete')
    if counts:
        assert counts['poses']==raw['poses']
        assert counts['points']==raw['releases'] and counts['combinations']==raw['combinations']
        if result['layered_configuration']['strict_pose_budget']:
            assert sum(kind=='elbow' for kind,i in counts['calls'])==raw.get('reach_checks',0)
        assert sum(kind=='seal' for kind,i in counts['calls'])==raw['poses']
    audit=summary['audit']
    rec=summary['record_worker']
    overhead=result.get('overhead',{})
    simultaneous=[]
    for f in (folder/'plan').rglob('release-region-*.json'):
        if 'native' in f.name:continue
        for point in read(f).get('screened',[]):
            if point.get('same_point_workers'):
                assert point['order']==0 and point['same_point_workers']<=3
                simultaneous.append([point['same_point_workers'],point.get('speculative_checks',[])])
    return dict(status=summary['status'],key=key,layer=summary['layer'],counts=raw,options=counts,
        quality=summary['quality'],sha=sha256((folder/'result.json').read_bytes()).hexdigest(),
        clock=summary['times_s'],audit=audit,record=rec,order=summary['order'],attempts=summary['attempts'],
        hashes=overhead.get('fingerprints'),hash_cpu=overhead.get('fingerprint_thread_cpu_s'),
        queue_sum=sum(r[2] for r in overhead.get('chunk_queue_s',[])),
        queue_max=max((r[2] for r in overhead.get('chunk_queue_s',[])),default=None),
        same_point=simultaneous,reused=len(summary['reuse']))


def compare(a,b):
    assert a['status']==b['status'],(a['key'],b['status'])
    if a['status']!='PLAN_READY':
        if a['key']=='02c15f23-0':assert b['quality']['refresh']=='BOTTOM_ENVELOPE'
        else:assert a['key']=='17d0fe97-3' and 'ALL_PROFILES_REJECTED' in b['quality']['error']
        return
    for k in ('face','cups','receiver','active_ids','pressure','release_confirmed','native_digest'):
        assert a['quality'][k]==b['quality'][k],(a['key'],k)
    for k in ('tcp','release_tcp','release_xy','return_reference'):
        np.testing.assert_allclose(a['quality'][k],b['quality'][k],atol=1e-7,rtol=0,err_msg=a['key']+k)
    if a['quality']['gap_mm'] is not None:
        assert abs(a['quality']['gap_mm']-b['quality']['gap_mm'])<1e-4
    for k in ('poses','releases','combinations','dispatch','audits'):
        assert a['counts'][k]==b['counts'][k],(a['key'],k)
    assert a['order']==b['order']


def totals(rows):
    allrows=list(rows.values())
    ok=[r for r in allrows if r['status']=='PLAN_READY']
    t=Counter()
    for r in ok:
        t.update(r['clock'])
    groups={}
    for r in ok:
        for stage,v in r['audit'].items():
            name=('record' if stage=='record_only' else 'precheck' if stage=='detach_end_precheck'
                  else 'auxiliary' if stage=='detach' else 'sent')
            groups.setdefault(name,Counter()).update(v)
    return dict(success=len(ok),upper=sum(r['layer']=='UPPER' for r in ok),times=t,
        audited=sum(r['counts']['audits'] for r in ok),groups=groups,
        all_elapsed=sum(r['clock']['full_plan'] for r in allrows),
        query_counts={k:sum(r['counts'].get(k,0) for r in allrows) for k in
                      ('poses','releases','combinations','reach_checks','region_clips','ik_requests','ik_seeds')},
        same_point=sum(len(r['same_point']) for r in ok),
        unused=Counter(k for r in ok for _,u in r['same_point'] for k in u),
        hash_cpu=sum(r['hash_cpu'] or 0 for r in ok),queue_sum=sum(r['queue_sum'] for r in ok))


def compare_all(root):
    data={}
    for mode,d in MODES.items():
        print(mode,flush=True)
        rows={p.parent.name:row(p.parent) for p in sorted((root/d/'main').glob('*/result.json'))}
        assert len(rows)==22
        if mode!='r5':
            for k,r in rows.items():compare(data['r5']['rows'][k],r)
        data[mode]=dict(rows=rows,totals=totals(rows))
        print(data[mode]['totals']['times'],flush=True)
        assert data[mode]['totals']['success']==20
    save(HERE/'study.json',data)
    return data


def repeated(root,study='timing'):
    baseline='r6-strict' if study=='timing' else 'r6-fast'
    selected=FOCUS|SLOW if study=='timing' else FOCUS
    groups={}
    for i in range(4):
        for mode in (baseline,'r6'):
            d=root/study/mode/('main' if i==0 else 'repeat-'+str(i))
            rows={p.parent.name:row(p.parent) for p in sorted(d.glob('*/result.json'))}
            assert set(rows)==selected
            groups.setdefault(mode,[]).append(dict(index=i,rows=rows,totals=totals(rows),
              focus=totals({k:r for k,r in rows.items() if k in FOCUS})))
    save(HERE/(study+'.json'),groups)
    for i in range(4):
        for k,r in groups[baseline][i]['rows'].items():compare(r,groups['r6'][i]['rows'][k])
    return groups


def sweep_check(root):
    rows=read(root/'sweeps.json')
    assert len(rows)==13
    output=[]
    for row in rows:
        assert all(not v['samples'] for rep in row['repeats'] for v in rep['normal']['counts'].values())
        output.append(dict(key=row['key'],status=row['normal']['status'],
            pairs=[v['pair'] for v in row['normal']['record_only']+row['normal']['record_only_robot_findings']],
            normal=row['repeats'][0]['normal']['counts'],diagnostic=row['repeats'][0]['batch']['counts']))
    save(HERE/'sweeps.json',output)


if __name__=='__main__':
    root=Path(sys.argv[1])
    for part in sys.argv[2:] or ['sweeps','full','warm','strict']:
        dict(sweeps=sweep_check,full=compare_all,warm=repeated,strict=lambda path:repeated(path,'strict'))[part](root)
