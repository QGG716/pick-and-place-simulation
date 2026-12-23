import json,glob,sys,collections,numpy as np
from unloading_sim.workbench.single_carton.stack_support import shared_lower_world as W
k=int(sys.argv[1]);C=collections.Counter();bad=[]
S=dict(mode='LATERAL_CONTACT_PLANES',max_gap_m=.01,basis='x');N=dict(S,shared_lower_side='SIDE_THAT_SEPARATES',shared_lower_side_basis='x')
for f in sorted(glob.glob('/home/jd/eco65-field/*/outputs/single_carton/*/geometry.json'))[k::6]:
    d=f.rsplit('/',1)[0]
    try:B=json.load(open(f))['boxes'];w=json.load(open(d+'/native-scene.json'))['world'];P=((json.load(open(d+'/site-scene.json')).get('adjacent_contact') or {}).get('planes')) or []
    except Exception:C['unreadable']+=1;continue
    C['frames']+=1
    for b in B:
        up=abs(b['pose'][2][2])>.707;kind='top' if up else 'front'
        try:a,ra=W(w,b,B,P,S);z,rz=W(w,b,B,P,N)
        except Exception as e:C[kind+' error '+type(e).__name__]+=1;continue
        if not ra and not rz:continue
        same=[(x['normal_world'],x['result']) for x in ra]==[(x['normal_world'],x['result']) for x in rz] and json.dumps(a)==json.dumps(z)
        C[kind+(' same' if same else ' changed')]+=1
        if not same and not up:bad.append(d)
print(json.dumps(dict(C)),bad[:3])
