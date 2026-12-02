import json,glob,sys,statistics as st
import numpy as np
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'src'))
from unloading_sim.workbench import plan_record as pr
O=Path(__file__).resolve().parents[3]/'outputs/single_carton_development/obsR-20261202'/sys.argv[1]
oks=[]
for rep in sorted(glob.glob(str(O/'*'/'replay-report.json'))):
    d=Path(rep).parent; r=json.load(open(rep)); e=r.get('plan_cycle_entry') or {}
    q0=np.degrees(r['q_start']).round(1).tolist()
    if e.get('outcome')!='PLAN_READY':
        print(d.name,'start',q0,'FAIL',str(r.get('plan_cycle_entry_error') or [f.get('reason','')[:160] for f in r.get('failures',[])][:2])[:300]);continue
    p=pr.load(d/'complete-plan-NOT-EXECUTABLE.json')
    seg={s['stage']:s for s in p['segments']}
    via=(seg['approach']['package']['evidence']['planner'].get('approach_via') or {}).get('via')
    mot=sum(s['package']['prepared']['send_duration_s'] for s in p['segments'])
    oks.append(e['entry_to_plan_ready_s'])
    print(d.name,'start',q0,'-> return',np.degrees(p['q_return']).round(1).tolist(),f"OK plan {e['entry_to_plan_ready_s']:.1f}s",
          f"appr {seg['approach']['package']['prepared']['send_duration_s']:.1f}s{' VIA_OBS' if via else ''} ret {seg['return_empty']['package']['prepared']['send_duration_s']:.1f}s motion {mot:.1f}s",
          p['target']['id'][-8:])
if oks: print('PLAN_READY',len(oks),'median %.1f max %.1f'%(st.median(oks),max(oks)))
