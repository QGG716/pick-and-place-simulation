import json, math, sys
from pathlib import Path
R=Path('outputs/rest-seam-20261209/new')
def find(o, out, path=''):
    if isinstance(o, dict):
        if 'pair' in o and ('reason' in o or 'surface_distance_m' in o):
            out.append((path, o.get('pair'), o.get('reason'), o.get('surface_distance_m'), o.get('required_pair_clearance_m'), o.get('fraction'), o.get('q_rad')))
        for k,v in o.items():
            if k in ('request',): continue
            find(v, out, path+'/'+k)
    elif isinstance(o, list):
        for i,v in enumerate(o[:50]): find(v, out, path+'[%d]'%i)
def status(t):
    r=t.get('result') if isinstance(t,dict) and 'result' in t else t
    if not isinstance(r,dict): return ''
    return {k:r[k] for k in ('status','planner_status','error_code','failure_class','outcome','planning_status','message','stage_status','solution_found','failure') if k in r and not isinstance(r[k],(dict,list))}
stage=sys.argv[1]
for c in sys.argv[2:]:
    fr,tg=c.split(':')
    D=[d for d in R.glob(f'{fr}/carton-*/*-{tg}-0') if d.is_dir()][0]
    print('=====',fr,tg)
    for p in sorted(D.glob(f'{stage}*.json')):
        if '-sent-p' in p.name: continue
        t=json.loads(p.read_text()); out=[]; find(t,out)
        print('  ',p.name, status(t))
        for o in out[:3]:
            print('      ',o[0][-50:], [x[-28:] for x in (o[1] or [])], o[2], 'd=%s req=%s f=%s'%(o[3],o[4],o[5]), 'J1=%.1f'%math.degrees(o[6][0]) if o[6] else '')
