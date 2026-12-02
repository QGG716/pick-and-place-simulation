import json,glob,os,sys,statistics as st
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'src'))
from unloading_sim.workbench import plan_record as pr
O=Path(__file__).resolve().parents[3]/'outputs/single_carton_development/obsR-20261202'
variants=sys.argv[1].split(',') if len(sys.argv)>1 else ['region','fixed']
rows={}
for v in variants:
    for rep in sorted(glob.glob(str(O/v/'*'/'replay-report.json'))):
        d=Path(rep).parent; t=d.name; r=json.load(open(rep)); e=r.get('plan_cycle_entry') or {}
        row=dict(outcome=e.get('outcome') or 'ERROR',plan=e.get('entry_to_plan_ready_s') or e.get('entry_to_return_s'))
        if row['outcome']=='PLAN_READY':
            p=pr.load(d/'complete-plan-NOT-EXECUTABLE.json')
            seg={s['stage']:s['package']['prepared']['send_duration_s'] for s in p['segments']}
            row.update(motion=sum(seg.values()),seg=seg,target=p['target']['id'][-8:],
                       detach=p['segments'][2]['package']['evidence'].get('detach_profile'),
                       point=(p['release_pose']['evidence'].get('release_region') or {}).get('chosen',{}).get('point') or p['release_pose']['evidence'].get('release_point_m'),
                       order=(p['release_pose']['evidence'].get('release_region') or {}).get('chosen',{}).get('order'),
                       screened=len((p['release_pose']['evidence'].get('release_region') or {}).get('screened') or []))
        else:
            fails=[f.get('reason','') for f in r.get('failures',[])]
            row['why']=(r.get('plan_cycle_entry_error') or '')[:200]+' | '+' || '.join(x[:160] for x in fails[:3])
        rows.setdefault(t,{})[v]=row
for t,vs in rows.items():
    line=t
    for v in variants:
        x=vs.get(v)
        if x is None: line+=f' | {v}: -'; continue
        if x['outcome']=='PLAN_READY':
            line+=f" | {v}: OK {x['plan']:4.1f}s mot {x['motion']:5.1f} appr {x['seg']['approach']:4.1f} det {x['seg']['detach']:4.1f} trf {x['seg']['transfer']:4.1f} ret {x['seg']['return_empty']:4.1f} {x['target']} {x['detach']} pt {x['point']} #{x['order']}/{x['screened']}"
        else: line+=f" | {v}: {x['outcome']} {x['plan'] or 0:4.1f}s {x['why'][:230]}"
    print(line)
for v in variants:
    ok=[x[v] for x in rows.values() if v in x and x[v]['outcome']=='PLAN_READY']; n=sum(v in x for x in rows.values())
    if ok: print(v,f'{len(ok)}/{n} PLAN_READY; plan median {st.median([x["plan"] for x in ok]):.1f}s max {max(x["plan"] for x in ok):.1f}s; motion median {st.median([x["motion"] for x in ok]):.1f}s')
    fails=[x[v]['plan'] or 0 for x in rows.values() if v in x and x[v]['outcome']!='PLAN_READY']
    if fails: print(v,'failed planning times',[round(f,1) for f in fails])
