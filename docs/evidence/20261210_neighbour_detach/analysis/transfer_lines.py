import json, math, collections, sys
from pathlib import Path
R=Path('outputs/rest-seam-20261209/new')
cases=[('102f3c75','carton-0'),('466f306f','carton-4'),('5303a106','carton-0'),('5303a106','carton-2'),('96cc70b2','carton-1'),('e04a89d7','carton-1')]
for fr,tg in cases:
    for D in sorted(R.glob(f'{fr}/carton-*/*-{tg}-[0-9]*')):
        if not D.is_dir(): continue
        print('=====',fr,tg,D.parent.name,D.name[-12:])
        for rr in sorted(D.glob('release-region-*.json')):
            if 'native' in rr.name: continue
            r=json.loads(rr.read_text())
            pairs=collections.Counter(); dmin=[]
            qs=None
            for s in r['screened']:
                reason=s.get('reason') or ''
                kind=reason.split(':')[0]
                sc=s.get('screen') or {}
                tl=sc.get('transfer_line') or {}
                pr=tl.get('pair'); 
                key=(kind, tuple(x[-14:] for x in pr) if pr else None)
                pairs[key]+=1
                if tl.get('surface_distance_m') is not None: dmin.append((tl['surface_distance_m'], tl.get('fraction')))
                if s.get('q_release'): qs=s['q_release']
            print(' ',rr.name, 'profile',r.get('profile'),'points',r.get('points'),'result',r.get('result'))
            for k,v in pairs.most_common(): print('    ',v,k)
            if dmin: print('     dist mm min/max %.1f/%.1f  fraction range %.2f-%.2f'%(1000*min(d for d,_ in dmin),1000*max(d for d,_ in dmin),min(f for _,f in dmin),max(f for _,f in dmin)))
            prof=r.get('profile','').lower()
            tl0=D/f'release-region-transfer-line-{prof}-0-native.json'
            if tl0.exists():
                t=json.loads(tl0.read_text()); q0=t['request']['q_start']
                q1=t['request'].get('goal') or t['request'].get('q_goal') or t['request'].get('targets')
                print('     detach end q deg', [round(math.degrees(x),1) for x in q0])
            if qs: print('     last release q deg', [round(math.degrees(x),1) for x in qs])
