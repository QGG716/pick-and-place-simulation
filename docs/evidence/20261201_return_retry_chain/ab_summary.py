import json,sys,statistics as st
from pathlib import Path
root=Path(sys.argv[1]);rows={}
for d in sorted(root.glob('*-*-*')):
    if not d.is_dir():continue
    rid,v,rep=d.name.split('-')
    f=d/'replay-report.json'
    if not f.exists():continue
    r=json.load(open(f));p=r.get('plan_cycle_entry') or {}
    seg={s['stage']:s for s in p.get('segments') or []}
    ret=seg.get('return') or {}
    lr=(ret.get('planner') or {}).get('loaded_return_retry') or {}
    stages={}
    for c in d.glob('*-carton-*-0'):
        for s in ('via','above','centre','lift'):
            g=c/f'return-{s}-detach-retry.json'
            if g.exists():
                rr=json.load(open(g));k=[i for i,x in enumerate(rr) if x['conclusion']=='PASS']
                stages[s]=f"{len(rr)}/{k[0] if k else '-'}"
    rows.setdefault(rid,{}).setdefault(v,[]).append(dict(outcome=p.get('outcome'),t=p.get('entry_to_plan_ready_s'),
        used=lr.get('planner'),ret_s=ret.get('send_duration_s'),stages=stages,failures=[f.get('step') for f in lr.get('failures') or []]))
allt={'old':[],'new':[]}
for rid,vs in rows.items():
    print(rid)
    for v in ('old','new'):
        for x in vs.get(v,[]):
            if x.get('t') and x['outcome']=='PLAN_READY':allt[v].append(x['t'])
            print(f"   {v}: {x['outcome']} {(x.get('t') or 0):.1f}s used={x['used']} failed={x['failures']} return={x['ret_s']}s screens={x['stages']}")
for v,ts in allt.items():
    if ts:print(v,'n',len(ts),'mean',round(st.mean(ts),2),'median',round(st.median(ts),2))
json.dump(dict(rows=rows),open(root/'ab-summary.json','w'),indent=1,ensure_ascii=False)
