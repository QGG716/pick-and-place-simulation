import json,re,sys,hashlib
from pathlib import Path
S=Path(__file__).parent
rows=[]
def line_t(log,pat):
    for l in open(log,encoding='utf-8'):
        if pat in l:return float(re.search(r'\[\s*([\d.]+)s\]',l).group(1))
def seg_digest(plan):
    segs=plan.get('segments') or []
    out=[]
    for s in segs:
        pts=s.get('points') or s.get('trajectory') or s.get('sent') or None
        out.append((s.get('name') or s.get('stage'),hashlib.sha256(json.dumps(pts,sort_keys=True).encode()).hexdigest()[:12] if pts is not None else None,
                    s.get('duration_s')))
    return out
for t in ('d480b523','a3d790dc','1d1bddc7','470c5790','cf821db5'):
    res={}
    for v in ('old','new'):
        d=S/f'{v}-{t}';rep=d/'replay-report.json'
        if not rep.is_file():res[v]=None;continue
        r=json.loads(rep.read_text());c=r.get('complete_plan') or {}
        pri=json.loads((d/'candidate-priority.json').read_text()) if (d/'candidate-priority.json').is_file() else []
        res[v]=dict(status=c.get('status'),cand=c.get('candidate_index'),order=[p['candidate'] for p in pri],
            pri=[(p['candidate'],p['screen'],p['holding_capacity_tier'],round(p['holding_capacity_margin'],9) if p['holding_capacity_margin'] is not None else None,p.get('passive_cups_facing_neighbour')) for p in pri],
            release=json.dumps(c.get('release'),sort_keys=True)[:0] or hashlib.sha256(json.dumps(c.get('release'),sort_keys=True).encode()).hexdigest()[:12],
            segs=[(x['stage'],x['points'],x['send_duration_s']) for x in c.get('segments') or []],
            npy={f.name:hashlib.sha256(f.read_bytes()).hexdigest()[:12] for f in sorted(d.glob(f"*-carton-*-{c.get('candidate_index')}/*.npy"))},planning_s=r.get('planning_s'),
            prescreen_start=line_t(S/f'{v}-{t}.log','并行预检'),prescreen_end=line_t(S/f'{v}-{t}.log','预检完成'))
    o,n=res['old'],res['new']
    if not o or not n:print(t,'missing',bool(o),bool(n));continue
    same={k:o[k]==n[k] for k in ('status','cand','order','pri','release','segs','npy')}
    print('   probe-path files',len(o['npy']))
    print(t,'old cand',o['cand'],'new cand',n['cand'],'same:',same)
    print('   预检开始 %.1f -> %.1f s | 预检完成 %.1f -> %.1f s | 规划总计 %.2f -> %.2f s'%(o['prescreen_start'],n['prescreen_start'],o['prescreen_end'],n['prescreen_end'],o['planning_s'],n['planning_s']))
    if not same['segs']:print('   segs old',o['segs'],'\n   segs new',n['segs'])
    if not same['pri']:print('   pri old',o['pri'],'\n   pri new',n['pri'])
